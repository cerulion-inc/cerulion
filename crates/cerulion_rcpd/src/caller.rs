// SPDX-License-Identifier: AGPL-3.0-only
//! The caller a tool call is receipted and journaled under.
//!
//! A call that arrives over the streamable HTTP transport may carry a
//! [`CALLER_HEADER`]. The HTTP layer admits a request only after its bearer
//! token matches, so the header comes from a holder of the token: on a robot,
//! `cerulion-remoted`, which sets it to the paired identity of the remote desk
//! it forwards for. [`RcpServer`](crate::server::RcpServer) runs the call inside
//! [`scope`]; while it runs, [`current`] returns that caller, and every receipt
//! the call writes names it, as does the call frame published on the journal.
//! Outside a scope (stdio, or HTTP without the header) [`current`] returns
//! [`DEFAULT_CALLER`] and the call frame carries no `caller` field.

use std::future::Future;

/// The HTTP request header naming the remote caller.
pub const CALLER_HEADER: &str = "x-cerulion-caller";

/// The HTTP request header carrying `cerulion-remoted`'s e-stop generation
/// (`<16-hex-epoch>:<decimal-seq>`), used to order concurrent remote `estop`
/// and `estop_clear` calls across separate HTTP connections.
pub const ESTOP_GEN_HEADER: &str = "x-cerulion-estop-gen";

/// The caller a receipt names when no remote caller is in scope.
pub const DEFAULT_CALLER: &str = crate::tools::CALLER;

/// The longest accepted caller, bytes.
pub const MAX_CALLER_LEN: usize = 200;

/// Epoch-scoped e-stop generation attached by `cerulion-remoted`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct EstopGeneration {
    /// Non-zero per-instance random epoch distinguishing daemon restarts.
    pub epoch: u64,
    /// Monotonic engage sequence within `epoch`.
    pub seq: u64,
}

impl EstopGeneration {
    /// Format as the wire value for [`ESTOP_GEN_HEADER`].
    #[must_use]
    pub fn to_header_value(self) -> String {
        format!("{:016x}:{}", self.epoch, self.seq)
    }

    /// Parse a strict `<16-hex-epoch>:<decimal-seq>` header value.
    #[must_use]
    pub fn parse(raw: &str) -> Option<Self> {
        let (epoch_hex, seq_dec) = raw.split_once(':')?;
        if epoch_hex.len() != 16 || !epoch_hex.bytes().all(|b| b.is_ascii_hexdigit()) {
            return None;
        }
        if seq_dec.is_empty() || !seq_dec.bytes().all(|b| b.is_ascii_digit()) {
            return None;
        }
        let epoch = u64::from_str_radix(epoch_hex, 16).ok()?;
        if epoch == 0 {
            return None;
        }
        let seq = seq_dec.parse::<u64>().ok()?;
        Some(Self { epoch, seq })
    }
}

tokio::task_local! {
    static CALLER: String;
    static ESTOP_GEN: EstopGeneration;
}

/// Whether `caller` is 1 to [`MAX_CALLER_LEN`] bytes from
/// `[A-Za-z0-9:._@/-]`.
pub fn valid_caller(caller: &str) -> bool {
    !caller.is_empty()
        && caller.len() <= MAX_CALLER_LEN
        && caller.bytes().all(|b| {
            b.is_ascii_alphanumeric() || matches!(b, b':' | b'.' | b'_' | b'@' | b'/' | b'-')
        })
}

/// Run `fut` with `caller` as the remote caller.
pub async fn scope<F: Future>(caller: String, fut: F) -> F::Output {
    CALLER.scope(caller, fut).await
}

/// Run `fut` with `generation` as the remote e-stop generation.
pub async fn estop_gen_scope<F: Future>(generation: EstopGeneration, fut: F) -> F::Output {
    ESTOP_GEN.scope(generation, fut).await
}

/// The remote e-stop generation in scope, if any.
pub fn estop_gen() -> Option<EstopGeneration> {
    ESTOP_GEN.try_with(|g| *g).ok()
}

/// The remote caller in scope, if any.
pub fn remote() -> Option<String> {
    CALLER.try_with(Clone::clone).ok()
}

/// The remote caller in scope, else [`DEFAULT_CALLER`].
pub fn current() -> String {
    remote().unwrap_or_else(|| DEFAULT_CALLER.to_string())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn caller_charset_and_length_are_enforced() {
        assert!(valid_caller("iroh:ab12/acct:cd34"));
        assert!(valid_caller(&"a".repeat(MAX_CALLER_LEN)));
        assert!(!valid_caller(""));
        assert!(!valid_caller(&"a".repeat(MAX_CALLER_LEN + 1)));
        for bad in ["a b", "a\nb", "a\"b", "a,b", "é", "a;b"] {
            assert!(!valid_caller(bad), "{bad:?}");
        }
    }

    #[tokio::test]
    async fn current_is_the_scoped_caller_inside_and_the_default_outside() {
        assert_eq!(current(), DEFAULT_CALLER);
        assert_eq!(remote(), None);
        let inside = scope("iroh:x".to_string(), async { (current(), remote()) }).await;
        assert_eq!(inside, ("iroh:x".to_string(), Some("iroh:x".to_string())));
        assert_eq!(current(), DEFAULT_CALLER);
    }

    #[test]
    fn estop_generation_header_round_trips_and_rejects_malformed() {
        let generation = EstopGeneration {
            epoch: 0x0123_4567_89ab_cdef,
            seq: 42,
        };
        assert_eq!(generation.to_header_value(), "0123456789abcdef:42");
        assert_eq!(
            EstopGeneration::parse(&generation.to_header_value()),
            Some(generation)
        );
        for bad in [
            "",
            "0000000000000000:1",
            "1234:1",
            "0123456789abcdef:",
            "0123456789abcdef:-1",
            "0123456789abcdef:1:2",
            "zzzzzzzzzzzzzzzz:1",
        ] {
            assert_eq!(EstopGeneration::parse(bad), None, "{bad:?}");
        }
    }
}
