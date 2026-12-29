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
use std::time::Instant;

/// The HTTP request header naming the remote caller.
pub const CALLER_HEADER: &str = "x-cerulion-caller";

/// The HTTP request header carrying `cerulion-remoted`'s e-stop generation
/// (`<16-hex-epoch>:<decimal-seq>`), used to order concurrent remote `estop`
/// and `estop_clear` calls across separate HTTP connections.
pub const ESTOP_GEN_HEADER: &str = "x-cerulion-estop-gen";

/// The HTTP request header carrying the active control lease identifier
/// attached by `cerulion-remoted`.
pub const LEASE_ID_HEADER: &str = "x-cerulion-lease-id";

/// The HTTP request header carrying the monotonic control-lease fencing token
/// (`>= 1` decimal u64) attached by `cerulion-remoted`.
pub const FENCING_TOKEN_HEADER: &str = "x-cerulion-fencing-token";

/// The HTTP request header carrying the active control lease's remaining
/// monotonic TTL in milliseconds (`u64`), evaluated by `cerulion-remoted`
/// immediately before sending the request.
pub const LEASE_REMAINING_MS_HEADER: &str = "x-cerulion-lease-remaining-ms";

/// The HTTP request header carrying `cerulion-remoted`'s current monotonic
/// fencing counter (`u64`) when authorizing lease-free mutating calls in
/// default mode (no active lease and `require_lease == false`).
pub const LEASE_CLEAR_GEN_HEADER: &str = "x-cerulion-lease-clear-gen";

/// The HTTP request header indicating that the caller is blocked from running
/// mutating tools (for example, `lease_held:<holder>` or `lease_required`),
/// while allowing `ToolHost` to continue serving read-only manifest tools.
pub const LEASE_BLOCKED_HEADER: &str = "x-cerulion-lease-blocked";

/// The caller a receipt names when no remote caller is in scope.
pub const DEFAULT_CALLER: &str = crate::tools::CALLER;

/// The longest accepted caller, bytes.
pub const MAX_CALLER_LEN: usize = 200;

/// The longest accepted control-lease identifier, bytes.
pub const MAX_LEASE_ID_LEN: usize = 128;

/// The longest accepted control-lease blocked reason header, bytes.
pub const MAX_LEASE_BLOCKED_LEN: usize = 200;

/// Arrival timestamp recorded when `cerulion-rcpd` parsed the request headers.
/// Production records [`Instant::now`]; deterministic tests inject a
/// controllable monotonic nanosecond clock on [`crate::tools::ToolHost`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ArrivalTime {
    /// Production monotonic instant.
    Instant(Instant),
    /// Deterministic monotonic nanosecond timestamp (tests).
    FixedNs(u64),
}

/// Control-lease metadata attached by `cerulion-remoted` on forwarded calls.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct LeaseContext {
    /// Unique identifier of the active control lease.
    pub lease_id: String,
    /// Monotonic fencing token issued when this lease was granted or preempted.
    pub fencing_token: u64,
    /// Remaining monotonic TTL in milliseconds measured at send time, if given.
    pub remaining_ms: Option<u64>,
    /// Local monotonic arrival timestamp recorded when headers were extracted,
    /// used to reject calls queued behind `call_lock` past `remaining_ms`.
    pub received_at: Option<ArrivalTime>,
}

/// Control-lease admission state carried on a forwarded HTTP request from
/// `cerulion-remoted` to `cerulion-rcpd`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum LeaseDirective {
    /// Caller held an active control lease at send time.
    Active(LeaseContext),
    /// No control lease was active at send time and lease-free admission is
    /// permitted at `high_water_token`.
    Clear {
        /// Monotonic fencing counter observed by `cerulion-remoted`.
        high_water_token: u64,
    },
    /// Caller is blocked from mutating tools (`reason` is e.g.
    /// `lease_held:<holder>` or `lease_required`); read-only manifest tools
    /// remain permitted.
    Blocked {
        /// Sanitized machine-readable refusal reason.
        reason: String,
    },
}

/// Whether `lease_id` is 1 to [`MAX_LEASE_ID_LEN`] ASCII bytes from
/// `[A-Za-z0-9:._-]`.
#[must_use]
pub fn valid_lease_id(lease_id: &str) -> bool {
    !lease_id.is_empty()
        && lease_id.len() <= MAX_LEASE_ID_LEN
        && lease_id
            .bytes()
            .all(|b| b.is_ascii_alphanumeric() || matches!(b, b':' | b'.' | b'_' | b'-'))
}

/// Parse a strict positive decimal `u64` fencing token (`>= 1`).
#[must_use]
pub fn parse_fencing_token(raw: &str) -> Option<u64> {
    parse_non_negative_u64(raw).filter(|token| *token >= 1)
}

/// Parse a strict non-negative decimal `u64` (`0..=u64::MAX`).
#[must_use]
pub fn parse_non_negative_u64(raw: &str) -> Option<u64> {
    if raw.is_empty() || !raw.bytes().all(|b| b.is_ascii_digit()) {
        return None;
    }
    raw.parse::<u64>().ok()
}

/// Whether `reason` is 1 to [`MAX_LEASE_BLOCKED_LEN`] ASCII bytes from
/// `[A-Za-z0-9:._@-]`.
#[must_use]
pub fn valid_lease_blocked(reason: &str) -> bool {
    !reason.is_empty()
        && reason.len() <= MAX_LEASE_BLOCKED_LEN
        && reason
            .bytes()
            .all(|b| b.is_ascii_alphanumeric() || matches!(b, b':' | b'.' | b'_' | b'@' | b'-'))
}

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
    static UNREADABLE_ESTOP_GEN: ();
    static LEASE_DIRECTIVE: LeaseDirective;
}

/// Snapshot of every caller task-local for propagation across `tokio::spawn`.
#[derive(Debug, Clone)]
pub(crate) struct ScopeSnapshot {
    caller: Option<String>,
    estop_gen: Option<EstopGeneration>,
    unreadable_estop_gen: bool,
    lease_directive: Option<LeaseDirective>,
}

impl ScopeSnapshot {
    /// Capture every task-local in this module from the current task.
    pub(crate) fn capture() -> Self {
        Self {
            caller: remote(),
            estop_gen: estop_gen(),
            unreadable_estop_gen: unreadable_estop_gen(),
            lease_directive: lease_directive(),
        }
    }

    /// Run `fut` with the captured task-locals restored.
    pub(crate) async fn run<F: Future>(self, fut: F) -> F::Output {
        let fut = async move {
            match self.lease_directive {
                Some(directive) => lease_directive_scope(directive, fut).await,
                None => fut.await,
            }
        };
        let fut = async move {
            if self.unreadable_estop_gen {
                unreadable_estop_gen_scope(fut).await
            } else {
                fut.await
            }
        };
        let fut = async move {
            match self.estop_gen {
                Some(generation) => estop_gen_scope(generation, fut).await,
                None => fut.await,
            }
        };
        match self.caller {
            Some(caller) => scope(caller, fut).await,
            None => fut.await,
        }
    }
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

/// Run `fut` as an `estop` whose [`ESTOP_GEN_HEADER`] was repeated or
/// malformed, so it has no known place in the remote order.
pub(crate) async fn unreadable_estop_gen_scope<F: Future>(fut: F) -> F::Output {
    UNREADABLE_ESTOP_GEN.scope((), fut).await
}

/// Whether the call in scope carried an unreadable e-stop generation.
pub(crate) fn unreadable_estop_gen() -> bool {
    UNREADABLE_ESTOP_GEN.try_with(|()| ()).is_ok()
}

/// Run `fut` with `directive` as the remote control-lease admission directive.
pub async fn lease_directive_scope<F: Future>(directive: LeaseDirective, fut: F) -> F::Output {
    LEASE_DIRECTIVE.scope(directive, fut).await
}

/// Run `fut` with `lease` as the remote active control-lease context.
pub async fn lease_scope<F: Future>(lease: LeaseContext, fut: F) -> F::Output {
    lease_directive_scope(LeaseDirective::Active(lease), fut).await
}

/// The remote e-stop generation in scope, if any.
pub fn estop_gen() -> Option<EstopGeneration> {
    ESTOP_GEN.try_with(|g| *g).ok()
}

/// The remote control-lease admission directive in scope, if any.
pub fn lease_directive() -> Option<LeaseDirective> {
    LEASE_DIRECTIVE.try_with(Clone::clone).ok()
}

/// The remote active control-lease context in scope, if any.
pub fn lease_context() -> Option<LeaseContext> {
    match lease_directive() {
        Some(LeaseDirective::Active(ctx)) => Some(ctx),
        _ => None,
    }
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

    #[test]
    fn lease_id_and_fencing_token_validation_is_strict() {
        assert!(valid_lease_id("lease-1"));
        assert!(valid_lease_id("lease:ab_12.3"));
        assert!(valid_lease_id(&"a".repeat(MAX_LEASE_ID_LEN)));
        assert!(!valid_lease_id(""));
        assert!(!valid_lease_id(&"a".repeat(MAX_LEASE_ID_LEN + 1)));
        for bad in ["lease 1", "lease/1", "lease\n1", "lease;1", "lease\"1"] {
            assert!(!valid_lease_id(bad), "{bad:?}");
        }

        assert_eq!(parse_fencing_token("1"), Some(1));
        assert_eq!(parse_fencing_token("42"), Some(42));
        assert_eq!(parse_fencing_token(&u64::MAX.to_string()), Some(u64::MAX));
        for bad in [
            "",
            "0",
            "-1",
            "+1",
            "1a",
            " 1",
            "1 ",
            "18446744073709551616",
        ] {
            assert_eq!(parse_fencing_token(bad), None, "{bad:?}");
        }
    }

    #[tokio::test]
    async fn lease_scope_exposes_context_only_inside_scope() {
        assert_eq!(lease_context(), None);
        assert_eq!(lease_directive(), None);
        let ctx = LeaseContext {
            lease_id: "lease-5".to_string(),
            fencing_token: 5,
            remaining_ms: Some(1_000),
            received_at: None,
        };
        let inside = lease_scope(ctx.clone(), async { lease_context() }).await;
        assert_eq!(inside, Some(ctx));
        assert_eq!(lease_context(), None);

        let clear = lease_directive_scope(
            LeaseDirective::Clear {
                high_water_token: 3,
            },
            async { (lease_directive(), lease_context()) },
        )
        .await;
        assert_eq!(
            clear,
            (
                Some(LeaseDirective::Clear {
                    high_water_token: 3
                }),
                None
            )
        );
        assert!(valid_lease_blocked("lease_held:deadbeef"));
        assert!(valid_lease_blocked("lease_required"));
        assert!(!valid_lease_blocked(""));
        assert!(!valid_lease_blocked("lease held"));
    }

    #[tokio::test]
    async fn scope_snapshot_propagates_all_task_locals_across_spawn() {
        let gen = EstopGeneration {
            epoch: 0x0123_4567_89ab_cdef,
            seq: 7,
        };
        let lease = LeaseDirective::Clear {
            high_water_token: 11,
        };
        let seen = scope(
            "iroh:desk".to_string(),
            estop_gen_scope(
                gen,
                unreadable_estop_gen_scope(lease_directive_scope(lease.clone(), async {
                    let snapshot = ScopeSnapshot::capture();
                    tokio::spawn(snapshot.run(async {
                        (
                            remote(),
                            estop_gen(),
                            unreadable_estop_gen(),
                            lease_directive(),
                        )
                    }))
                    .await
                    .unwrap()
                })),
            ),
        )
        .await;
        assert_eq!(
            seen,
            (Some("iroh:desk".to_string()), Some(gen), true, Some(lease))
        );
    }
}
