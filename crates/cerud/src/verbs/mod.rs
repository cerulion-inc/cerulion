// SPDX-License-Identifier: AGPL-3.0-only
//! The verb framework and the first three working verbs.
//!
//! A verb is a mechanical operation the ops service exposes. Each implements
//! [`VerbHandler`]: a stable name, and an `execute` taking JSON args and
//! returning a JSON result (or a [`crate::CerudError`]). The [`VerbRegistry`] maps
//! names to handlers; [`crate::server`] looks up + dispatches after the authz
//! check, and receipts every call.

use std::collections::BTreeMap;
use std::sync::atomic::AtomicBool;
use std::sync::Arc;
use std::time::Duration;

use crate::error::CerudResult;
use crate::transport::CallerIdentity;

pub mod inventory;
pub mod log_tail;
pub mod restart;

pub use inventory::InventoryVerb;
pub use log_tail::LogTailVerb;
pub use restart::RestartVerb;

/// Outcome of checking whether the remote client's transport still acknowledges
/// a separate one-way probe stream before publishing starts.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LivenessProbeOutcome {
    /// The peer acknowledged the probe stream (or sent `STOP_SENDING`, which
    /// also proves its transport stack is reachable).
    Alive,
    /// The probe timed out or failed before any acknowledgement arrived.
    Unconfirmed,
    /// The running flag cleared while probing (e-stop, shutdown, or connection
    /// close).
    Interrupted,
}

/// Callback that probes client transport reachability within a total timeout
/// budget while watching `running` for e-stop, shutdown, or connection close.
pub type ClientLivenessProbe =
    Arc<dyn Fn(&AtomicBool, Duration) -> LivenessProbeOutcome + Send + Sync>;

/// Per-session execution context supplied by [`crate::server::OpsServer`] to
/// [`VerbHandler::execute_with_context`].
#[derive(Clone, Default)]
pub struct ExecutionContext {
    /// Set to `true` when the client connection closes or the session deadline
    /// expires. Long-running verbs poll this to stop promptly.
    pub cancel: Option<Arc<AtomicBool>>,
    /// Optional transport-level client reachability probe run before the first
    /// frame goes out when a request has aged past the freshness threshold.
    pub liveness_probe: Option<ClientLivenessProbe>,
    /// When the server finished reading this request. `None` when the verb is
    /// run outside an ops connection, and the verb then times from its start.
    pub request_read_at: Option<std::time::Instant>,
}

/// A mechanical ops verb.
pub trait VerbHandler: Send + Sync {
    /// The stable verb name (matches the `Request::verb` string + the authz
    /// scope name).
    fn name(&self) -> &'static str;

    /// Run the verb with `args`, returning its JSON result.
    fn execute(&self, args: &serde_json::Value) -> CerudResult<serde_json::Value>;

    /// Run the verb with the transport-authenticated [`CallerIdentity`] in scope.
    ///
    /// [`crate::server`] dispatches EVERY verb through this method (never
    /// [`VerbHandler::execute`] directly), so a verb whose behavior is bound to
    /// the authenticated peer — the remote-plane pairing/claim bootstrap verbs,
    /// whose proof is the authenticated device key itself — overrides this to
    /// read `caller`. It defaults to [`VerbHandler::execute`], so a caller-agnostic
    /// verb (inventory, log-tail, restart) needs no change and simply ignores the
    /// identity. Keeping the caller OUT of `args` is deliberate: the identity is
    /// supplied by the transport, never by client-controlled arguments.
    fn execute_with_caller(
        &self,
        caller: &CallerIdentity,
        args: &serde_json::Value,
    ) -> CerudResult<serde_json::Value> {
        let _ = caller;
        self.execute(args)
    }

    /// Run the verb with both the authenticated [`CallerIdentity`] and the
    /// per-session [`ExecutionContext`].
    ///
    /// [`crate::server`] dispatches every verb through this method. It defaults
    /// to [`VerbHandler::execute_with_caller`], so verbs that do not need
    /// per-session cancellation require no changes.
    fn execute_with_context(
        &self,
        caller: &CallerIdentity,
        args: &serde_json::Value,
        ctx: &ExecutionContext,
    ) -> CerudResult<serde_json::Value> {
        let _ = ctx;
        self.execute_with_caller(caller, args)
    }

    /// Whether this verb has an externally-visible side effect (restarts a
    /// unit, swaps a symlink, ...). The server writes a durable INTENT receipt
    /// BEFORE dispatching a mutating verb, so a crash after the side effect
    /// still leaves an audit trail.
    ///
    /// REQUIRED (no default) so adding a new verb forces an explicit
    /// mutating/read-only decision at compile time — a future mutating verb
    /// cannot silently inherit `false` and run fail-open with no intent receipt.
    fn is_mutating(&self) -> bool;
}

/// A registry mapping verb names to handlers. `BTreeMap` keeps iteration
/// (e.g. [`VerbRegistry::names`]) deterministic.
#[derive(Default)]
pub struct VerbRegistry {
    handlers: BTreeMap<String, Box<dyn VerbHandler>>,
}

impl VerbRegistry {
    /// An empty registry.
    pub fn new() -> Self {
        VerbRegistry::default()
    }

    /// Register a handler under its own name. A duplicate name replaces the
    /// prior handler (the caller controls registration order).
    pub fn register(&mut self, handler: Box<dyn VerbHandler>) -> &mut Self {
        self.handlers.insert(handler.name().to_string(), handler);
        self
    }

    /// Look up a handler by verb name.
    pub fn get(&self, name: &str) -> Option<&dyn VerbHandler> {
        self.handlers.get(name).map(|b| b.as_ref())
    }

    /// The registered verb names, sorted.
    pub fn names(&self) -> Vec<&str> {
        self.handlers.keys().map(|s| s.as_str()).collect()
    }

    /// How many verbs are registered.
    pub fn len(&self) -> usize {
        self.handlers.len()
    }

    /// Whether the registry is empty.
    pub fn is_empty(&self) -> bool {
        self.handlers.is_empty()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A caller-agnostic verb that only implements [`VerbHandler::execute`]. It is
    /// used to pin that the provided [`VerbHandler::execute_with_caller`] delegates
    /// to `execute` (so every existing verb keeps working unchanged) while making
    /// the authenticated caller available to verbs that need it.
    struct EchoCallerVerb;
    impl VerbHandler for EchoCallerVerb {
        fn name(&self) -> &'static str {
            "echo"
        }
        fn is_mutating(&self) -> bool {
            false
        }
        fn execute(&self, args: &serde_json::Value) -> CerudResult<serde_json::Value> {
            Ok(serde_json::json!({ "via": "execute", "args": args }))
        }
    }

    #[test]
    fn execute_with_caller_defaults_to_execute() {
        // The provided caller-aware method delegates to `execute` for a verb that
        // does not override it — the zero-churn contract for caller-agnostic verbs.
        let v = EchoCallerVerb;
        let args = serde_json::json!({ "k": 1 });
        let verified = CallerIdentity::verified("deadbeef");
        let local = CallerIdentity::local_dev();
        // Same result regardless of who the caller is (the default ignores it).
        let expected = serde_json::json!({ "via": "execute", "args": { "k": 1 } });
        assert_eq!(v.execute_with_caller(&verified, &args).unwrap(), expected);
        assert_eq!(v.execute_with_caller(&local, &args).unwrap(), expected);
        assert_eq!(v.execute(&args).unwrap(), expected);
    }

    /// A caller-aware verb whose [`VerbHandler::execute`] fails, as `claim` and
    /// `pair` do without an authenticated caller. It answers only through
    /// [`VerbHandler::execute_with_caller`].
    struct CallerOnlyVerb;
    impl VerbHandler for CallerOnlyVerb {
        fn name(&self) -> &'static str {
            "caller-only"
        }
        fn is_mutating(&self) -> bool {
            false
        }
        fn execute(&self, _args: &serde_json::Value) -> CerudResult<serde_json::Value> {
            panic!("caller-only verb reached execute without the caller")
        }
        fn execute_with_caller(
            &self,
            caller: &CallerIdentity,
            _args: &serde_json::Value,
        ) -> CerudResult<serde_json::Value> {
            Ok(serde_json::json!({ "via": "execute_with_caller", "caller": format!("{caller:?}") }))
        }
    }

    #[test]
    fn execute_with_context_defaults_to_execute_with_caller() {
        let v = EchoCallerVerb;
        let args = serde_json::json!({ "k": 1 });
        let verified = CallerIdentity::verified("deadbeef");
        let ctx = ExecutionContext::default();
        assert_eq!(
            v.execute_with_context(&verified, &args, &ctx).unwrap(),
            v.execute_with_caller(&verified, &args).unwrap()
        );
        // A verb that overrides `execute_with_caller` must be reached through it.
        let caller_only = CallerOnlyVerb;
        assert_eq!(
            caller_only
                .execute_with_context(&verified, &args, &ctx)
                .unwrap(),
            caller_only.execute_with_caller(&verified, &args).unwrap()
        );
        assert_eq!(
            caller_only
                .execute_with_context(&verified, &args, &ctx)
                .unwrap()["via"],
            "execute_with_caller"
        );
    }
}
