// SPDX-License-Identifier: AGPL-3.0-only
//! Zero-allocation detector for recorded RCP command envelopes in bag frames.
//!
//! Plain `cerulion bag play` refuses any channel that carries an RCP command
//! frame so a recording cannot move a live robot driver or release its e-stop.
//! Detection runs during [`crate::bag_cmd::scan_bag`] with zero per-frame heap
//! allocation and stops checking a channel once it is flagged.

/// Shortest valid JSON object carrying both `"tool"` and `"args"`:
/// `{"tool":0,"args":0}` is 19 bytes.
const MIN_ENVELOPE_LEN: usize = 19;

/// Maximum container nesting tracked on the stack while skipping values
/// (16 * 64 = 1024 levels, well above `serde_json`'s default limit of 128).
const MAX_SKIP_DEPTH: usize = 1024;

/// Return `true` when `payload` (the wire bytes after the `WireHeader`) decodes
/// as a `std_msgs/String` carrying a JSON object with top-level `"tool"` and
/// `"args"` keys.
///
/// Decodes the `std_msgs/String` offset table (`WIRE_FIXED_SIZE = 0`, index 0)
/// with the same bounds rule subscribers use: any padding before `offset` or
/// trailing bytes after `offset + len` are accepted.
#[inline]
pub(crate) fn payload_is_rcp_command(payload: &[u8]) -> bool {
    if payload.len() < 8 {
        return false;
    }
    let (off, len) = cerulion_core::shm_runtime::read_offset_entry(payload, 0, 0);
    let off = off as usize;
    let len = len as usize;
    if len < MIN_ENVELOPE_LEN {
        return false;
    }
    let Some(end) = off.checked_add(len) else {
        return false;
    };
    if end > payload.len() {
        return false;
    }
    json_is_rcp_command_bytes(&payload[off..end])
}

/// Return `true` when `bytes` is valid UTF-8 holding an RFC 8259 JSON object
/// with top-level `"tool"` and `"args"` keys (with any values, in any order,
/// with any extra or duplicate keys, and with JSON-escaped key spellings).
pub(crate) fn json_is_rcp_command_bytes(bytes: &[u8]) -> bool {
    // Fast rejection before UTF-8 validation: non-JSON frames fail on the first
    // non-whitespace byte without scanning the whole payload.
    let mut start = 0;
    while start < bytes.len() && is_ws(bytes[start]) {
        start += 1;
    }
    if bytes.get(start) != Some(&b'{') {
        return false;
    }
    if std::str::from_utf8(bytes).is_err() {
        return false;
    }

    let mut s = Scanner { bytes, pos: start };
    s.scan_top_level_object()
}

#[inline]
fn is_ws(b: u8) -> bool {
    matches!(b, b' ' | b'\t' | b'\r' | b'\n')
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum TopKey {
    Tool,
    Args,
    Other,
}

struct Scanner<'a> {
    bytes: &'a [u8],
    pos: usize,
}

impl<'a> Scanner<'a> {
    #[inline]
    fn peek(&self) -> Option<u8> {
        self.bytes.get(self.pos).copied()
    }

    #[inline]
    fn skip_ws(&mut self) {
        while self.pos < self.bytes.len() && is_ws(self.bytes[self.pos]) {
            self.pos += 1;
        }
    }

    fn scan_top_level_object(&mut self) -> bool {
        if self.peek() != Some(b'{') {
            return false;
        }
        self.pos += 1;
        self.skip_ws();
        if self.peek() == Some(b'}') {
            self.pos += 1;
            self.skip_ws();
            return false;
        }

        let mut seen_tool = false;
        let mut seen_args = false;

        loop {
            match self.parse_top_level_key() {
                Some(TopKey::Tool) => seen_tool = true,
                Some(TopKey::Args) => seen_args = true,
                Some(TopKey::Other) => {}
                None => return false,
            }
            self.skip_ws();
            if self.peek() != Some(b':') {
                return false;
            }
            self.pos += 1;
            self.skip_ws();
            if !self.skip_value() {
                return false;
            }
            self.skip_ws();
            match self.peek() {
                Some(b',') => {
                    self.pos += 1;
                    self.skip_ws();
                }
                Some(b'}') => {
                    self.pos += 1;
                    self.skip_ws();
                    return self.pos == self.bytes.len() && seen_tool && seen_args;
                }
                _ => return false,
            }
        }
    }

    fn parse_top_level_key(&mut self) -> Option<TopKey> {
        if self.peek() != Some(b'"') {
            return None;
        }
        self.pos += 1;
        let mut buf = [0u8; 4];
        let mut len = 0usize;
        let mut overflow = false;

        while self.pos < self.bytes.len() {
            let b = self.bytes[self.pos];
            self.pos += 1;
            match b {
                b'"' => {
                    if !overflow && len == 4 {
                        if &buf == b"tool" {
                            return Some(TopKey::Tool);
                        }
                        if &buf == b"args" {
                            return Some(TopKey::Args);
                        }
                    }
                    return Some(TopKey::Other);
                }
                b'\\' => {
                    let esc = self.parse_escape()?;
                    match esc {
                        Some(ascii) if !overflow && len < 4 => {
                            buf[len] = ascii;
                            len += 1;
                        }
                        _ => overflow = true,
                    }
                }
                0x00..=0x1F => return None,
                _ => {
                    if !overflow && len < 4 {
                        buf[len] = b;
                        len += 1;
                    } else {
                        overflow = true;
                    }
                }
            }
        }
        None
    }

    /// Consume the character(s) after a backslash in a JSON string.
    /// Returns `Some(Some(b))` for an ASCII byte `b`, `Some(None)` for a valid
    /// non-ASCII `\uXXXX` escape, or `None` for invalid JSON escape syntax.
    fn parse_escape(&mut self) -> Option<Option<u8>> {
        let esc = *self.bytes.get(self.pos)?;
        self.pos += 1;
        match esc {
            b'"' => Some(Some(b'"')),
            b'\\' => Some(Some(b'\\')),
            b'/' => Some(Some(b'/')),
            b'b' => Some(Some(0x08)),
            b'f' => Some(Some(0x0C)),
            b'n' => Some(Some(b'\n')),
            b'r' => Some(Some(b'\r')),
            b't' => Some(Some(b'\t')),
            b'u' => {
                let code = self.parse_hex4()?;
                if code <= 0x7F {
                    Some(Some(code as u8))
                } else {
                    Some(None)
                }
            }
            _ => None,
        }
    }

    fn parse_hex4(&mut self) -> Option<u16> {
        if self.pos + 4 > self.bytes.len() {
            return None;
        }
        let mut val = 0u16;
        for i in 0..4 {
            let d = match self.bytes[self.pos + i] {
                b'0'..=b'9' => (self.bytes[self.pos + i] - b'0') as u16,
                b'a'..=b'f' => (self.bytes[self.pos + i] - b'a' + 10) as u16,
                b'A'..=b'F' => (self.bytes[self.pos + i] - b'A' + 10) as u16,
                _ => return None,
            };
            val = (val << 4) | d;
        }
        self.pos += 4;
        Some(val)
    }

    fn skip_string(&mut self) -> bool {
        if self.peek() != Some(b'"') {
            return false;
        }
        self.pos += 1;
        while self.pos < self.bytes.len() {
            let b = self.bytes[self.pos];
            self.pos += 1;
            match b {
                b'"' => return true,
                b'\\' => {
                    if self.parse_escape().is_none() {
                        return false;
                    }
                }
                0x00..=0x1F => return false,
                _ => {}
            }
        }
        false
    }

    fn skip_number(&mut self) -> bool {
        if self.peek() == Some(b'-') {
            self.pos += 1;
        }
        match self.peek() {
            Some(b'0') => {
                self.pos += 1;
            }
            Some(b'1'..=b'9') => {
                self.pos += 1;
                while matches!(self.peek(), Some(b'0'..=b'9')) {
                    self.pos += 1;
                }
            }
            _ => return false,
        }
        if self.peek() == Some(b'.') {
            self.pos += 1;
            if !matches!(self.peek(), Some(b'0'..=b'9')) {
                return false;
            }
            while matches!(self.peek(), Some(b'0'..=b'9')) {
                self.pos += 1;
            }
        }
        if matches!(self.peek(), Some(b'e' | b'E')) {
            self.pos += 1;
            if matches!(self.peek(), Some(b'+' | b'-')) {
                self.pos += 1;
            }
            if !matches!(self.peek(), Some(b'0'..=b'9')) {
                return false;
            }
            while matches!(self.peek(), Some(b'0'..=b'9')) {
                self.pos += 1;
            }
        }
        true
    }

    fn skip_literal(&mut self, lit: &[u8]) -> bool {
        if self.bytes.get(self.pos..self.pos + lit.len()) == Some(lit) {
            self.pos += lit.len();
            true
        } else {
            false
        }
    }

    /// Iteratively skip one JSON value (primitive, array, or object) with zero
    /// heap allocation.
    fn skip_value(&mut self) -> bool {
        // Bit-stack of container kinds: 1 = object, 0 = array.
        let mut is_object = [0u64; MAX_SKIP_DEPTH / 64];
        let mut depth = 0usize;

        'value: loop {
            self.skip_ws();
            match self.peek() {
                Some(b'"') => {
                    if !self.skip_string() {
                        return false;
                    }
                }
                Some(b'-' | b'0'..=b'9') => {
                    if !self.skip_number() {
                        return false;
                    }
                }
                Some(b't') => {
                    if !self.skip_literal(b"true") {
                        return false;
                    }
                }
                Some(b'f') => {
                    if !self.skip_literal(b"false") {
                        return false;
                    }
                }
                Some(b'n') => {
                    if !self.skip_literal(b"null") {
                        return false;
                    }
                }
                Some(b'[') => {
                    self.pos += 1;
                    self.skip_ws();
                    if self.peek() == Some(b']') {
                        self.pos += 1;
                    } else {
                        if depth >= MAX_SKIP_DEPTH {
                            return false;
                        }
                        is_object[depth / 64] &= !(1u64 << (depth % 64));
                        depth += 1;
                        continue 'value;
                    }
                }
                Some(b'{') => {
                    self.pos += 1;
                    self.skip_ws();
                    if self.peek() == Some(b'}') {
                        self.pos += 1;
                    } else {
                        if depth >= MAX_SKIP_DEPTH {
                            return false;
                        }
                        is_object[depth / 64] |= 1u64 << (depth % 64);
                        depth += 1;
                        if !self.skip_string() {
                            return false;
                        }
                        self.skip_ws();
                        if self.peek() != Some(b':') {
                            return false;
                        }
                        self.pos += 1;
                        continue 'value;
                    }
                }
                _ => return false,
            }

            // We just finished one value. Unwind enclosing containers.
            loop {
                if depth == 0 {
                    return true;
                }
                self.skip_ws();
                let top_idx = depth - 1;
                let in_obj = (is_object[top_idx / 64] & (1u64 << (top_idx % 64))) != 0;
                match self.peek() {
                    Some(b',') => {
                        self.pos += 1;
                        self.skip_ws();
                        if in_obj {
                            if !self.skip_string() {
                                return false;
                            }
                            self.skip_ws();
                            if self.peek() != Some(b':') {
                                return false;
                            }
                            self.pos += 1;
                        }
                        continue 'value;
                    }
                    Some(b'}') if in_obj => {
                        self.pos += 1;
                        depth -= 1;
                    }
                    Some(b']') if !in_obj => {
                        self.pos += 1;
                        depth -= 1;
                    }
                    _ => return false,
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn string_payload(s: &str, pad_before: usize, pad_after: usize) -> Vec<u8> {
        let b = s.as_bytes();
        let off = 8 + pad_before;
        let mut out = vec![0xAA; off + b.len() + pad_after];
        out[0..4].copy_from_slice(&(off as u32).to_le_bytes());
        out[4..8].copy_from_slice(&(b.len() as u32).to_le_bytes());
        out[off..off + b.len()].copy_from_slice(b);
        out
    }

    #[test]
    fn detects_rcp1_and_rcp2_command_envelopes() {
        let positives = [
            r#"{"call_id":1,"tool":"move_joints","args":{"targets":{"pan":{"position":0.5,"speed":1.0}},"stop_generation":0}}"#,
            r#"{"call_id":2,"tool":"hold","args":{"stop_generation":1}}"#,
            r#"{"call_id":3,"tool":"estop","args":{"reason":"operator","stop_generation":1}}"#,
            r#"{"call_id":4,"tool":"estop_clear","args":{"reason":"resume","stop_generation":1}}"#,
            r#"{"call_id":5,"tool":"arm.step","args":{"q_target":[0,0,0,0,0,0],"gripper":0.5}}"#,
            r#"{"call_id":6,"tool":"arm.reset","args":{"seed":42},"caller":{"id":"desk"}}"#,
            r#"{"tool":"future.tool","args":{}}"#,
            r#"{"args":{},"tool":"reordered"}"#,
            " \n\t { \"tool\" : \"x\" , \"args\" : null } \r\n ",
            r#"{"tool":"a","tool":"b","args":1,"args":2}"#,
            r#"{"\u0074ool":"x","\u0061rgs":{}}"#,
            r#"{"\u0074\u006F\u006f\u006C":"x","\u0061\u0072\u0067\u0073":false}"#,
            r#"{"tool":null,"args":1e999999}"#,
            r#"{"tool":"x","args":"\uD800"}"#,
        ];
        for s in positives {
            assert!(
                json_is_rcp_command_bytes(s.as_bytes()),
                "expected positive for: {s}"
            );
            assert!(
                payload_is_rcp_command(&string_payload(s, 0, 0)),
                "expected payload positive for: {s}"
            );
            assert!(
                payload_is_rcp_command(&string_payload(s, 12, 20)),
                "expected padded payload positive for: {s}"
            );
        }
    }

    #[test]
    fn handles_deep_nesting_above_serde_json_limit() {
        let deep = format!(
            r#"{{"tool":"x","args":{open}0{close}}}"#,
            open = "[".repeat(300),
            close = "]".repeat(300)
        );
        assert!(json_is_rcp_command_bytes(deep.as_bytes()));
    }

    #[test]
    fn rejects_non_command_and_malformed_inputs() {
        let negatives = [
            "",
            "plain text",
            "{}",
            r#"{"tool":"arm.step"}"#,
            r#"{"args":{"seed":1}}"#,
            r#"{"call_id":1,"tool":"arm.step","ok":true,"error":null,"state":{}}"#,
            r#"{"call_id":1,"outcome":"completed","observation_seq":1,"stop":{"latched":false,"generation":0,"motion":"stopped"}}"#,
            r#"{"seq":1,"stamp_ns":0,"motion":"holding","stop":{"latched":false,"generation":0},"joints":{}}"#,
            r#"{"nested":{"tool":"move_joints","args":{}}}"#,
            r#"[{"tool":"move_joints","args":{}}]"#,
            r#""{\"tool\":\"x\",\"args\":{}}""#,
            r#"{"tool":"x","args":{"#,
            r#"{"tool":"x","args":{},}"#,
            r#"{"tool":"x","args":{}} trailing"#,
            r#"{"tool":"x","args":[1,2}}"#,
            r#"{"tool":"x","args":01}"#,
            r#"{"tool":"x","args":1.}"#,
            r#"{"tool":"x","args":1e}"#,
            "{\"tool\":\"x\",\"args\":\"\x01\"}",
            r#"{"tool":"x","args":"\q"}"#,
            r#"{"\u0054ool":"x","args":{}}"#,
        ];
        for s in negatives {
            assert!(
                !json_is_rcp_command_bytes(s.as_bytes()),
                "expected negative for: {s}"
            );
        }

        // Invalid UTF-8 and out-of-bounds offset/len.
        assert!(!json_is_rcp_command_bytes(
            b"{\"tool\":\"\xff\",\"args\":{}}"
        ));
        assert!(!payload_is_rcp_command(&[]));
        assert!(!payload_is_rcp_command(&[0u8; 7]));
        let mut bad_bounds = vec![0u8; 32];
        bad_bounds[0..4].copy_from_slice(&8u32.to_le_bytes());
        bad_bounds[4..8].copy_from_slice(&100u32.to_le_bytes());
        assert!(!payload_is_rcp_command(&bad_bounds));
    }
}
