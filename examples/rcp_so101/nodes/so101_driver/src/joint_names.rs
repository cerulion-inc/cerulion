// SPDX-License-Identifier: AGPL-3.0-only
//! The generated JointState accessor exposes its string array as bytes.

fn take_u32(bytes: &mut &[u8]) -> Option<u32> {
    let (word, rest) = bytes.split_first_chunk::<4>()?;
    *bytes = rest;
    Some(u32::from_le_bytes(*word))
}

pub(crate) fn decode(mut bytes: &[u8]) -> Option<Vec<String>> {
    let count = take_u32(&mut bytes)? as usize;
    // Every counted element needs a four-byte length even if it is empty.
    if count > bytes.len() / 4 {
        return None;
    }
    let mut names = Vec::with_capacity(count);
    for _ in 0..count {
        let len = take_u32(&mut bytes)? as usize;
        let (name, rest) = bytes.split_at_checked(len)?;
        names.push(std::str::from_utf8(name).ok()?.to_owned());
        bytes = rest;
    }
    bytes.is_empty().then_some(names)
}

pub(crate) fn encode<'a>(
    names: impl ExactSizeIterator<Item = &'a str>,
    bytes: &mut Vec<u8>,
) -> Option<()> {
    let count = u32::try_from(names.len()).ok()?;
    bytes.clear();
    bytes.extend_from_slice(&count.to_le_bytes());
    for name in names {
        let len = u32::try_from(name.len()).ok()?;
        bytes.extend_from_slice(&len.to_le_bytes());
        bytes.extend_from_slice(name.as_bytes());
    }
    Some(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn joint_state_names_use_a_count_and_length_prefixed_utf8() {
        let bytes = b"\x02\0\0\0\x07\0\0\0gripper\x0a\0\0\0wrist_roll";
        let names = ["gripper", "wrist_roll"];
        assert_eq!(decode(bytes).unwrap(), names);
        let mut encoded = Vec::new();
        encode(names.into_iter(), &mut encoded).unwrap();
        assert_eq!(encoded, bytes);
        encode(["a"].into_iter(), &mut encoded).unwrap();
        assert_eq!(encoded, b"\x01\0\0\0\x01\0\0\0a");
    }
}
