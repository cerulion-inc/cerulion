// SPDX-License-Identifier: AGPL-3.0-only
//! The ops plane over iroh: `cerulion/ops/1` → [`cerud::server::OpsServer`].
//!
//! An accepted `cerulion/ops/1` connection carries ONE bidirectional QUIC stream
//! per request/response session. This module bridges that async QUIC stream to
//! `cerud`'s SYNCHRONOUS `serve_connection` seam exactly as `cerud`'s
//! `transport.rs` anticipates: accept the bidi stream, wrap it in the
//! [`QuicOpsStream`] adapter (a channel-backed, cancel-safe `Read + Write` byte
//! pipe), and hand it to `cerud` on a [`tokio::task::spawn_blocking`] task with a
//! [`CallerIdentity::verified`] built from the TLS-authenticated `remote_id`.
//!
//! ## Do NOT double-frame
//!
//! `cerud` does its OWN big-endian `u32` + JSON framing INSIDE the stream. The ops
//! plane therefore bypasses `cerulion_link::write_frame` entirely — [`QuicOpsStream`]
//! moves RAW bytes; `cerud` frames them. Layering the link's little-endian frame
//! on top would frame the stream twice and corrupt it.
//!
//! ## The verb surface
//!
//! [`OpsServing::new`] registers `cerud`'s mechanical verbs (`inventory`,
//! `log-tail`, `restart`) alongside the remote-plane bootstrap + safety verbs
//! (`claim`, `pair`, `code-pair-start`, `code-pair-finish`, `engage-estop`, in
//! [`crate::pairing_verbs`]) into ONE registry. Every verb is gated by the
//! [`PairingAuthorizer`] over the LIVE trust state — so a `claim`/`pair` takes
//! effect at the next request WITHOUT a restart — and receipted by `cerud`'s
//! hash-chained audit log.
//!
//! The daemon's `restart` reads the robot's e-stop through a
//! [`cerud::verbs::restart::RestartGate`] over the shared [`EstopLease`]:
//! before its args are read and its stop command runs, and again after the
//! stop and before the start command. While the latch is engaged or an engage
//! is counted ([`EstopLease::holds`]), the first check answers
//! `unavailable: the robot's e-stop is engaged, so restart is refused` and runs
//! nothing, and the second answers `unavailable: ` followed by
//! [`RESTART_STOPPED_NOT_STARTED`] and runs no start command. Each check
//! takes the lease's lock at most once, for one read, and never holds it
//! across a command, so an engage after the second check does not stop the
//! graph the start command starts.
//!
//! ## Concurrent serving + the un-starvable e-stop channel
//!
//! Serializing ops sessions behind one permit (as a single hash-chained receipt
//! sink would require) is a safety hazard: a reconnect-loop
//! attacker could hold the permit up to the session deadline, DELAYING a
//! legitimate remote `engage-estop`. There is no whole-session
//! serialization here. `cerud`'s [`OpsServer`] is `Send + Sync` with the receipt
//! log behind a brief-append `Mutex`, so ONE [`Arc<OpsServer>`] serves EVERY
//! session CONCURRENTLY. A stalled/hostile session — parked on a blocking read,
//! holding NO lock — cannot delay another session. In particular a paired
//! `engage-estop` runs on its OWN concurrent session: the safety EFFECT
//! (`lease.engage_estop`) runs BEFORE its audit receipt (e-stop is
//! non-mutating, so no intent receipt precedes it). Before the effect it waits
//! on the lease's lock for at most the one act-verb send that holds it and one
//! brief check by each running act verb: the engage is counted on the shared
//! [`EstopLease`] before it waits, and an act verb that reads the count under
//! the lock sends nothing. After the effect it waits for the brief receipt
//! append. No wait is for a whole session. This is "e-stop = permission floor,
//! any session, always wins" applied to the transport layer. Hash-chain
//! integrity holds under concurrent appends because the sink's `Mutex`
//! serializes each `record` as one atomic append.
//!
//! Each session is still BOUNDED by [`OPS_SESSION_DEADLINE`] (an authed-then-
//! stalled peer's connection is CLOSED at the deadline, unwedging its blocking
//! read so its task ends and its resources free) — a per-session resource bound,
//! not a serialization point. Unpaired `OpsBootstrapOnly`, refused, and
//! skeleton connections share a 64-permit concurrency cap in [`crate::daemon`],
//! and unpaired bootstrap sessions must also deliver their opening frame within
//! [`OPS_BOOTSTRAP_FIRST_FRAME_DEADLINE`] (5 s) before entering the blocking
//! pool. Paired `OpsAdmit` sessions are exempt from that 64-permit cap so
//! throwaway peers cannot fill the runtime's blocking pool ahead of a paired
//! `engage-estop`; paired sessions still share the runtime's 512-thread
//! blocking pool with one another.
//!
//! ## Fail-closed on a poisoned receipt sink
//!
//! If a session panics mid hash-chain receipt write, `cerud`'s receipt `Mutex`
//! POISONS (the audit log may be half-written). `cerud`'s `record_receipt` then
//! fails EACH append closed (returns a loud `CerudError::Receipt`, never a silent
//! corrupt append), and — for an accurate operator signal — [`OpsServing`] also
//! fast-fails a NEW session before it serves: it checks
//! [`OpsServer::receipt_sink_poisoned`] and, if poisoned, refuses the session and
//! closes the QUIC connection with the ACCURATE reason `ops receipt sink poisoned`
//! (not the generic deadline reason). A poisoned integrity-critical audit sink is
//! not a recoverable condition — the daemon must restart (a fresh
//! `ReceiptLog::open` recovers the torn tail).

use std::io::{self, Read, Write};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::Arc;
use std::time::Duration;

use cerulion_link::{accept_frame_stream, Accepted, Connection, QuicOpsStream};
use tokio::io::{AsyncRead, AsyncReadExt};

use cerud::authz::Authorizer;
use cerud::error::{CerudError, CerudResult};
use cerud::receipt::ReceiptLog;
use cerud::server::{OpsServer, RequestAdmissionGuard, RequestAdmissionTracker};
use cerud::transport::{CallerIdentity, OpsConnection};
use cerud::verbs::restart::{RestartGate, RestartStep};
use cerud::verbs::{
    ClientLivenessProbe, ExecutionContext, InventoryVerb, LivenessProbeOutcome, LogTailVerb,
    RestartVerb, VerbHandler, VerbRegistry,
};
use cerulion_msgio::text::VerbError;

use crate::authorizer::PairingAuthorizer;
use crate::clock::RemotedClock;
use crate::error::RemotedError;
use crate::estop_lease::EstopLease;
use crate::estop_policy::{restart_check, RestartCheck};
use crate::host::OpsHost;
use crate::lease_verbs::{AcquireLeaseVerb, LeaseStatusVerb, ReleaseLeaseVerb, RenewLeaseVerb};
use crate::pairing_verbs::{
    ClaimVerb, ClearEstopVerb, CodePairFinishVerb, CodePairStartVerb, EngageEstopVerb, PairVerb,
    PresentGrantVerb, SharedCodePairSessions,
};
use crate::shutdown::ShutdownStage;
use crate::trust::SharedTrust;
use crate::verbs;

/// Tracks accepted `engage-estop` requests for hosts without an
/// [`RcpdEstop`](crate::rcp::RcpdEstop) (such as [`OpsHost::EmbeddedTeleop`])
/// so graceful shutdown drains any already-accepted `engage-estop` before
/// returning.
pub(crate) struct EngageInFlight {
    count: Arc<AtomicUsize>,
    notify: Arc<tokio::sync::Notify>,
}

impl EngageInFlight {
    pub(crate) fn new() -> Self {
        Self {
            count: Arc::new(AtomicUsize::new(0)),
            notify: Arc::new(tokio::sync::Notify::new()),
        }
    }

    fn guard(&self) -> RequestAdmissionGuard {
        self.count.fetch_add(1, Ordering::AcqRel);
        let count = Arc::clone(&self.count);
        let notify = Arc::clone(&self.notify);
        RequestAdmissionGuard::new(move || {
            if count.fetch_sub(1, Ordering::AcqRel) == 1 {
                notify.notify_waiters();
            }
        })
    }

    /// Wait up to `bound` for all tracked `engage-estop` requests to settle.
    /// Returns immediately with zero delay when idle.
    pub(crate) async fn drain(&self, bound: Duration) {
        let deadline = tokio::time::Instant::now() + bound;
        loop {
            let notified = self.notify.notified();
            tokio::pin!(notified);
            notified.as_mut().enable();
            if self.count.load(Ordering::Acquire) == 0 {
                break;
            }
            if tokio::time::timeout_at(deadline, notified).await.is_err() {
                break;
            }
        }
    }
}

enum EstopAdmissionTracker {
    Rcpd(Arc<crate::rcp::RcpdEstop>),
    Local(Arc<EngageInFlight>),
}

impl RequestAdmissionTracker for EstopAdmissionTracker {
    fn on_frame_read(&self) -> Option<RequestAdmissionGuard> {
        match self {
            EstopAdmissionTracker::Rcpd(rcpd) => {
                let guard = rcpd.in_flight_guard();
                Some(RequestAdmissionGuard::new(move || drop(guard)))
            }
            EstopAdmissionTracker::Local(local) => Some(local.guard()),
        }
    }

    fn keep_for_verb(&self, verb: &str) -> bool {
        verb == verbs::ENGAGE_ESTOP
    }
}

/// Sentinel returned by the blocking session worker when the shared
/// [`OpsServer`]'s hash-chained receipt sink is poisoned (a prior session
/// panicked mid receipt write). Checked both before `spawn_blocking` and again
/// inside the worker immediately before `serve_connection` so a session queued
/// behind a busy blocking pool cannot acknowledge a handshake after the sink
/// poisons.
struct ReceiptSinkPoisoned;

/// Per-session wall bound. An authed-then-stalled peer must not hold a session's
/// blocking task + connection indefinitely (a resource-hold DoS on the always-on
/// daemon — the bootstrap surface admits any TLS-authed key). Generous for a real
/// deploy/log-tail exchange, but bounded: on expiry the connection is closed,
/// unwedging the blocking session so its task ends and its resources free. It no
/// longer gates OTHER sessions (serving is concurrent), so it never delays the
/// `engage-estop` safety floor.
pub const OPS_SESSION_DEADLINE: Duration = Duration::from_secs(120);

/// Wall bound for an unpaired `OpsBootstrapOnly` session to open its bidi
/// stream and deliver its opening `cerud` frame before entering the blocking
/// pool. A throwaway peer that opens a connection and stalls on 0 or 1 byte is
/// closed at this deadline without occupying a blocking-pool thread.
pub const OPS_BOOTSTRAP_FIRST_FRAME_DEADLINE: Duration = Duration::from_secs(5);

/// Chunk size used when reading a bootstrap session's opening frame payload so
/// a peer advertising a large frame length and stalling allocates at most one
/// chunk before timing out.
const FIRST_FRAME_CHUNK_BYTES: usize = 4096;

/// Synchronous `Read + Write` adapter that drains preloaded first-frame bytes
/// before delegating subsequent reads to `inner`, while passing writes through.
struct PreloadedRead<S> {
    preloaded: Vec<u8>,
    offset: usize,
    inner: S,
}

impl<S> PreloadedRead<S> {
    fn new(preloaded: Vec<u8>, inner: S) -> Self {
        Self {
            preloaded,
            offset: 0,
            inner,
        }
    }
}

impl<S: Read> Read for PreloadedRead<S> {
    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        if self.offset < self.preloaded.len() {
            let remaining = &self.preloaded[self.offset..];
            let n = remaining.len().min(buf.len());
            buf[..n].copy_from_slice(&remaining[..n]);
            self.offset += n;
            if self.offset == self.preloaded.len() {
                self.preloaded = Vec::new();
                self.offset = 0;
            }
            return Ok(n);
        }
        self.inner.read(buf)
    }
}

impl<S: Write> Write for PreloadedRead<S> {
    fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
        self.inner.write(buf)
    }

    fn flush(&mut self) -> io::Result<()> {
        self.inner.flush()
    }
}

#[derive(Debug)]
enum FirstFrameError {
    /// Peer closed the stream before delivering the complete first frame.
    UnexpectedEof,
    /// Underlying stream read failed (for example, stream reset).
    Io(io::Error),
}

/// Read the opening `cerud` frame (`[u32 BE len][payload]`) asynchronously
/// before spawning a blocking session task.
///
/// If the declared length exceeds [`cerud::protocol::MAX_FRAME_BYTES`], returns
/// only the 4-byte length prefix without allocating `len` bytes or waiting for
/// payload bytes so `cerud::protocol::read_frame` still rejects the frame with
/// `FrameTooLarge`.
async fn read_first_ops_frame<R: AsyncRead + Unpin>(
    recv: &mut R,
) -> Result<Vec<u8>, FirstFrameError> {
    let mut len_buf = [0u8; 4];
    let mut read_len = 0;
    while read_len < len_buf.len() {
        let n = recv
            .read(&mut len_buf[read_len..])
            .await
            .map_err(FirstFrameError::Io)?;
        if n == 0 {
            return Err(FirstFrameError::UnexpectedEof);
        }
        read_len += n;
    }

    let len = u32::from_be_bytes(len_buf) as usize;
    if len > cerud::protocol::MAX_FRAME_BYTES {
        return Ok(len_buf.to_vec());
    }

    let mut out = Vec::with_capacity(4 + len.min(FIRST_FRAME_CHUNK_BYTES));
    out.extend_from_slice(&len_buf);
    let mut remaining = len;
    let mut chunk = [0u8; FIRST_FRAME_CHUNK_BYTES];
    while remaining > 0 {
        let want = remaining.min(chunk.len());
        let n = recv
            .read(&mut chunk[..want])
            .await
            .map_err(FirstFrameError::Io)?;
        if n == 0 {
            return Err(FirstFrameError::UnexpectedEof);
        }
        out.extend_from_slice(&chunk[..n]);
        remaining -= n;
    }
    Ok(out)
}

enum BootstrapPreloadError {
    Accept(cerulion_link::LinkError),
    FirstFrame(FirstFrameError),
}

/// The daemon's `restart` refusal when the robot's e-stop holds after the
/// verb's stop command ran: the start command does not run. The verb's
/// error is `unavailable: ` followed by this text.
pub const RESTART_STOPPED_NOT_STARTED: &str = "the robot's e-stop was engaged during the restart, \
                                               so the graph was not started again after its stop";

/// The daemon's `restart` refusal when host shutdown was requested after the
/// verb's stop command ran: the start command does not run. The verb's
/// error is `unavailable: ` followed by this text.
pub const RESTART_STOPPED_SHUTTING_DOWN: &str =
    "the host is shutting down during the restart, so the graph was not started again after its stop";

/// The ops-plane serving context: ONE shared [`OpsServer`] (the mechanical +
/// bootstrap verb registry, the pairing authorizer over the live trust state, and
/// the hash-chained receipt sink). Built once at daemon boot;
/// [`OpsServing::serve_session`] drives each accepted `cerulion/ops/1` connection
/// through it CONCURRENTLY — the receipt sink serializes only the brief append,
/// so no session ever blocks another (see the module docs).
pub struct OpsServing {
    serving_holds: Option<crate::serving_hold::ServingHolds>,
    /// Shared, `&self`-served across concurrent sessions. Its receipt sink is a
    /// brief-append `Mutex` (in `cerud`), so concurrent appends stay chain-valid
    /// without any whole-session serialization here.
    server: Arc<OpsServer>,
    /// The per-session wall bound (see [`OPS_SESSION_DEADLINE`]). Overridable in
    /// tests via [`OpsServing::with_deadline_for_test`] so the stalled-session
    /// unwedge can be pinned without a 2-minute wait.
    deadline: Duration,
    /// The opening-frame wall bound for unpaired `OpsBootstrapOnly` sessions
    /// (see [`OPS_BOOTSTRAP_FIRST_FRAME_DEADLINE`]). Overridable in tests via
    /// [`OpsServing::with_bootstrap_first_frame_deadline_for_test`].
    bootstrap_first_frame_deadline: Duration,
    /// The stage the serving loop runs after its accept loop stops and before
    /// the daemon tears down ([`crate::shutdown`]).
    shutdown: ShutdownStage,
    /// Test-only hook fired immediately after `spawn_blocking` enqueues a
    /// session worker, so tests can deterministically poison the receipt sink
    /// while the worker is queued behind a full blocking pool.
    #[cfg(any(test, feature = "test-seam"))]
    on_blocking_queued_for_test: Option<Arc<dyn Fn() + Send + Sync>>,
}

impl OpsServing {
    /// Build the ops-serving context: register `cerud`'s mechanical verbs +
    /// the remote-plane bootstrap/safety verbs, gate them with the pairing
    /// authorizer over `shared` (the LIVE trust state), and open the receipt log.
    ///
    /// `lease` is the shared control lease the `engage-estop` floor engages;
    /// the e-stop verb and the act verbs share one [`EstopLease`] over it, so
    /// an engage waiting for its lock is counted where the act verbs read it.
    /// A bare `Arc<Mutex<ControlLease>>` becomes an `EstopLease` with a count
    /// of its own; pass a clone of an `EstopLease` to share its count with
    /// another plane, as the daemon does with the rcp plane. `restart` reads
    /// the e-stop on `lease` before its stop and again before its start. This
    /// plane's `engage-estop` sends no `estop` to rcpd: the daemon adds that
    /// send from its rcp link ([`crate::rcp`]).
    /// `sessions` is the CPace fallback session store; `clock` is the robot's
    /// TRUSTED clock the pairing verbs verify against; `log_root` is the
    /// `log-tail` allow-list root; `receipt_path` is the audit log.
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        shared: SharedTrust,
        lease: impl Into<EstopLease>,
        sessions: SharedCodePairSessions,
        clock: RemotedClock,
        receipt_path: &Path,
        log_root: PathBuf,
        server_name: impl Into<String>,
    ) -> Result<Self, RemotedError> {
        Self::for_host(
            OpsHost::Daemon {
                lease: lease.into(),
                rcpd: None,
                shutdown: None,
            },
            shared,
            sessions,
            clock,
            receipt_path,
            log_root,
            server_name,
        )
    }

    /// [`OpsServing::new`] with the verb set of `host`: a library host registers
    /// [`DaemonOnlyVerb`] under the `restart`, `engage-estop` and act verb
    /// names, so the authorizer still classifies each call and a permitted
    /// caller gets a clear refusal instead of an unknown verb.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn for_host(
        host: OpsHost,
        shared: SharedTrust,
        sessions: SharedCodePairSessions,
        clock: RemotedClock,
        receipt_path: &Path,
        log_root: PathBuf,
        server_name: impl Into<String>,
    ) -> Result<Self, RemotedError> {
        Self::for_host_with_tracking(
            host,
            shared,
            sessions,
            clock,
            receipt_path,
            log_root,
            server_name,
            None,
            #[cfg(any(test, feature = "test-seam"))]
            None,
            #[cfg(any(test, feature = "test-seam"))]
            None,
        )
    }

    /// [`Self::for_host`] with optional local `engage-estop` in-flight tracking
    /// (for hosts without `rcpd`, such as `EmbeddedTeleop`) and test seams.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn for_host_with_tracking(
        host: OpsHost,
        shared: SharedTrust,
        sessions: SharedCodePairSessions,
        clock: RemotedClock,
        receipt_path: &Path,
        log_root: PathBuf,
        server_name: impl Into<String>,
        engage_in_flight: Option<Arc<EngageInFlight>>,
        #[cfg(any(test, feature = "test-seam"))] hold_engage_authz_for_test: Option<
            crate::authorizer::EngageAuthzHoldForTest,
        >,
        #[cfg(any(test, feature = "test-seam"))] before_decode_for_test: Option<
            Arc<dyn Fn() + Send + Sync>,
        >,
    ) -> Result<Self, RemotedError> {
        let shutdown = ShutdownStage::default();
        let rcpd_for_tracker = host.rcpd_estop();
        #[cfg(feature = "test-seam")]
        crate::shutdown::register_probe_for_test(&shutdown, rcpd_for_tracker.clone());
        let admission_tracker: Option<Arc<dyn RequestAdmissionTracker>> = if let Some(rcpd) =
            rcpd_for_tracker
        {
            Some(Arc::new(EstopAdmissionTracker::Rcpd(rcpd)))
        } else {
            engage_in_flight.map(|local| Arc::new(EstopAdmissionTracker::Local(local)) as Arc<_>)
        };
        let verbs = verb_registry(host, &shared, sessions, clock, log_root);
        let authorizer = PairingAuthorizer::from_shared(shared);
        #[cfg(any(test, feature = "test-seam"))]
        let authorizer = authorizer.with_hold_engage_authz_for_test(hold_engage_authz_for_test);
        let authorizer: Box<dyn Authorizer> = Box::new(authorizer);
        let receipts = ReceiptLog::open(receipt_path).map_err(|e| {
            RemotedError::Ops(format!(
                "opening the ops receipt log {}: {e}",
                receipt_path.display()
            ))
        })?;
        let mut server = OpsServer::new(server_name, authorizer, verbs, receipts);
        if let Some(tracker) = admission_tracker {
            server = server.with_admission_tracker(tracker);
        }
        #[cfg(any(test, feature = "test-seam"))]
        if let Some(hook) = before_decode_for_test {
            server = server.with_before_decode_for_test(hook);
        }
        Ok(OpsServing {
            serving_holds: None,
            server: Arc::new(server),
            deadline: OPS_SESSION_DEADLINE,
            bootstrap_first_frame_deadline: OPS_BOOTSTRAP_FIRST_FRAME_DEADLINE,
            shutdown,
            #[cfg(any(test, feature = "test-seam"))]
            on_blocking_queued_for_test: None,
        })
    }

    /// The stage the serving loop runs after its accept loop stops, while this
    /// plane's receipt sink is alive (the endpoint too after a stop request;
    /// see [`crate::shutdown`]); each
    /// [`ShutdownParticipant`](crate::shutdown::ShutdownParticipant) registered
    /// on it is driven to settlement there.
    pub fn shutdown_stage(&self) -> &ShutdownStage {
        &self.shutdown
    }

    /// Native idle admission for a daemon; absent on an embedded ops host.
    pub fn serving_holds(&self) -> Option<&crate::serving_hold::ServingHolds> {
        self.serving_holds.as_ref()
    }

    pub(crate) fn with_serving_holds(
        mut self,
        holds: Option<crate::serving_hold::ServingHolds>,
    ) -> Self {
        self.serving_holds = holds;
        self
    }

    /// Override the per-session deadline (tests only) so the deadline-unwedge +
    /// permit-release path can be pinned in milliseconds instead of 2 minutes.
    #[doc(hidden)]
    pub fn with_deadline_for_test(mut self, deadline: Duration) -> Self {
        self.deadline = deadline;
        self
    }

    /// Override the bootstrap first-frame deadline (tests only) so the
    /// first-frame timeout and permit-release path can be pinned in
    /// milliseconds instead of 5 seconds.
    #[doc(hidden)]
    pub fn with_bootstrap_first_frame_deadline_for_test(mut self, deadline: Duration) -> Self {
        self.bootstrap_first_frame_deadline = deadline;
        self
    }

    /// Test-only: register a hook fired immediately after `spawn_blocking`
    /// queues a session worker, so tests can observe the queued window
    /// deterministically without sleeping.
    #[doc(hidden)]
    #[cfg(any(test, feature = "test-seam"))]
    pub fn with_on_blocking_queued_for_test(
        mut self,
        hook: impl Fn() + Send + Sync + 'static,
    ) -> Self {
        self.on_blocking_queued_for_test = Some(Arc::new(hook));
        self
    }

    /// Test-only: POISON the shared receipt-sink mutex (as a session that panicked
    /// mid hash-chain receipt write would), so the fail-closed poison-refusal path
    /// can be pinned without crafting a real mid-write panic. Delegates to `cerud`'s
    /// `OpsServer::poison_receipt_sink_for_test` — the receipt `Mutex` lives inside
    /// the shared `OpsServer`.
    ///
    /// **EXCLUDED FROM PRODUCTION** via `#[cfg(any(test, feature = "test-seam"))]`
    /// (the crate's `test-seam` feature forwards to `cerud/test-seam`): the whole
    /// poison-INJECTION path — this delegator AND the cerud seam it calls — is
    /// compiled out of a plain `cargo build`. The read-only poison CHECK the live
    /// `serve_session` uses (`OpsServer::receipt_sink_poisoned`) stays available.
    #[doc(hidden)]
    #[cfg(any(test, feature = "test-seam"))]
    pub fn poison_receipt_sink_for_test(&self) {
        self.server.poison_receipt_sink_for_test();
    }

    /// Acquire a session-level admission guard from the ops server's tracker
    /// (covering both `RcpdEstop` and local `EngageInFlight`) when a new ops
    /// connection is accepted, before it is spawned or waits on
    /// `accept_frame_stream` / `spawn_blocking`.
    pub(crate) fn begin_session_admission(&self) -> Option<RequestAdmissionGuard> {
        self.server.begin_session_admission()
    }

    /// Serve ONE accepted `cerulion/ops/1` connection to its clean close (or the
    /// session deadline), CONCURRENTLY with every other in-flight session — there
    /// is no whole-session serialization. The shared [`OpsServer`] is
    /// `&self`-served and its receipt sink serializes only the brief append, so a
    /// stalled or hostile session (parked on a blocking read, holding NO lock)
    /// never delays another session — in particular never the `engage-estop`
    /// safety floor.
    ///
    /// Shutdown drains track each accepted ops session from connection accept
    /// through `handshake`, `read_frame`, and `decode`, keeping the guard
    /// across `engage-estop` execution and response write, while dropping it
    /// right after `decode` for non-`engage-estop` verbs so shutdown never
    /// waits on an unrelated slow verb. By design, frames pipelined behind an
    /// already-executing non-`engage-estop` verb are untracked while that verb
    /// runs.
    ///
    /// The session — accepting the bidi stream AND running `serve_connection` — is
    /// bounded by ONE session-deadline window (the [`OPS_SESSION_DEADLINE`]
    /// default, or the [`OpsServing::with_deadline_for_test`] override): a peer
    /// that opens the connection then stalls is dropped at the deadline so its
    /// blocking task ends and its resources free. That bound is now a per-session
    /// resource guard, not a serialization point.
    ///
    /// If the shared receipt sink is POISONED (a prior session panicked mid hash-
    /// chain write), the session is refused fail-closed and the connection is
    /// closed with the accurate reason `ops receipt sink poisoned` — appending to a
    /// possibly-corrupt audit log is never attempted.
    pub async fn serve_session(self: Arc<Self>, accepted: Accepted) {
        self.serve_session_with_first_frame_deadline(accepted, None, None)
            .await;
    }

    /// [`Self::serve_session`] carrying a pre-acquired session admission guard
    /// from the accept loop.
    pub(crate) async fn serve_session_with_admission(
        self: Arc<Self>,
        accepted: Accepted,
        admission_guard: Option<RequestAdmissionGuard>,
    ) {
        self.serve_session_with_first_frame_deadline(accepted, None, admission_guard)
            .await;
    }

    /// Serve ONE accepted unpaired `OpsBootstrapOnly` connection with a short
    /// opening-frame deadline before spawning onto the blocking pool.
    pub(crate) async fn serve_bootstrap_session_with_admission(
        self: Arc<Self>,
        accepted: Accepted,
        admission_guard: Option<RequestAdmissionGuard>,
    ) {
        let first_frame_deadline = self.bootstrap_first_frame_deadline;
        self.serve_session_with_first_frame_deadline(
            accepted,
            Some(first_frame_deadline),
            admission_guard,
        )
        .await;
    }

    async fn serve_session_with_first_frame_deadline(
        self: Arc<Self>,
        accepted: Accepted,
        first_frame_deadline: Option<Duration>,
        admission_guard: Option<RequestAdmissionGuard>,
    ) {
        // Track the session from entry (before `accept_frame_stream` and any
        // bootstrap first-frame preload) so no accepted ops session can be
        // observed as idle by a shutdown drain before reaching `spawn_blocking`.
        // Every early return below drops `admission_guard` automatically.
        let admission_guard = admission_guard.or_else(|| self.begin_session_admission());
        let Accepted {
            connection,
            remote_id,
            ..
        } = accepted;
        let deadline = self.deadline;
        let caller = CallerIdentity::verified(hex::encode(remote_id.as_bytes()));

        // ONE overall deadline for the whole session (accept + serve).
        let overall = tokio::time::sleep(deadline);
        tokio::pin!(overall);

        // 1) Accept the ONE bidi stream. For unpaired bootstrap sessions, also
        //    read the opening cerud frame asynchronously under the shorter
        //    first-frame deadline so 0-byte and 1-byte stallers never occupy a
        //    blocking-pool thread.
        let (send, recv, preloaded) = if let Some(ff_deadline) = first_frame_deadline {
            let ff_budget = ff_deadline.min(deadline);
            match tokio::time::timeout(ff_budget, async {
                let (send, mut recv) = accept_frame_stream(&connection)
                    .await
                    .map_err(BootstrapPreloadError::Accept)?;
                let first_frame = read_first_ops_frame(&mut recv)
                    .await
                    .map_err(BootstrapPreloadError::FirstFrame)?;
                Ok::<_, BootstrapPreloadError>((send, recv, first_frame))
            })
            .await
            {
                Ok(Ok((send, recv, first_frame))) => (send, recv, first_frame),
                Ok(Err(BootstrapPreloadError::Accept(e))) => {
                    tracing::warn!(remote_id = %remote_id, error = %e,
                        "cerulion_remoted ops: failed to accept the bidi stream; closing");
                    close(&connection);
                    return;
                }
                Ok(Err(BootstrapPreloadError::FirstFrame(FirstFrameError::UnexpectedEof))) => {
                    tracing::debug!(
                        remote_id = %remote_id,
                        "cerulion_remoted ops: bootstrap peer closed before completing its first frame"
                    );
                    connection.close(0u32.into(), b"ops bootstrap incomplete first frame");
                    return;
                }
                Ok(Err(BootstrapPreloadError::FirstFrame(FirstFrameError::Io(e)))) => {
                    tracing::warn!(
                        remote_id = %remote_id,
                        error = %e,
                        "cerulion_remoted ops: bootstrap first-frame read failed; closing"
                    );
                    connection.close(0u32.into(), b"ops bootstrap first-frame error");
                    return;
                }
                Err(_elapsed) => {
                    tracing::warn!(
                        remote_id = %remote_id,
                        deadline_secs = ff_budget.as_secs(),
                        "cerulion_remoted ops: bootstrap session exceeded first-frame deadline; closing"
                    );
                    close_bootstrap_first_frame(&connection);
                    return;
                }
            }
        } else {
            let (send, recv) = tokio::select! {
                r = accept_frame_stream(&connection) => match r {
                    Ok(pair) => pair,
                    Err(e) => {
                        tracing::warn!(remote_id = %remote_id, error = %e,
                            "cerulion_remoted ops: failed to accept the bidi stream; closing");
                        close(&connection);
                        return;
                    }
                },
                _ = &mut overall => {
                    tracing::warn!(remote_id = %remote_id, deadline_secs = deadline.as_secs(),
                        "cerulion_remoted ops: no bidi stream within the deadline; closing");
                    close(&connection);
                    return;
                }
            };
            (send, recv, Vec::new())
        };

        // Fail closed before spawning a blocking task if the shared receipt
        // sink mutex is already poisoned, and check again inside the worker
        // immediately before `serve_connection` in case it poisons while the
        // worker is queued behind a busy blocking pool.
        if self.server.receipt_sink_poisoned() {
            refuse_poisoned_receipt_sink(&remote_id, &connection);
            return;
        }

        // 2) Bridge async QUIC -> cerud's SYNC seam on a blocking task. cerud
        //    frames its own bytes inside the stream; QuicOpsStream is a raw
        //    byte pipe (wrapped in PreloadedRead when the opening frame was
        //    already read asynchronously).
        let (ops_stream, mut writer_done) = QuicOpsStream::new_with_writer_handle(send, recv);
        let stream: Box<dyn cerud::transport::OpsStream> = if preloaded.is_empty() {
            Box::new(ops_stream)
        } else {
            Box::new(PreloadedRead::new(preloaded, ops_stream))
        };
        struct AbortOnDrop(tokio::task::JoinHandle<()>);
        impl Drop for AbortOnDrop {
            fn drop(&mut self) {
                self.0.abort();
            }
        }
        let cancel = Arc::new(AtomicBool::new(false));
        let cancel_on_close = Arc::clone(&cancel);
        let closed_conn = connection.clone();
        let _close_watcher = AbortOnDrop(tokio::spawn(async move {
            let _ = closed_conn.closed().await;
            cancel_on_close.store(true, Ordering::Release);
        }));
        let runtime_handle = tokio::runtime::Handle::current();
        let probe_conn = connection.clone();
        let liveness_probe: ClientLivenessProbe =
            Arc::new(move |running: &AtomicBool, timeout: Duration| {
                if !running.load(Ordering::Relaxed) {
                    return LivenessProbeOutcome::Interrupted;
                }
                let conn = probe_conn.clone();
                runtime_handle.block_on(async move {
                    let probe_fut = async {
                        let mut send = conn.open_uni().await.map_err(|_| ())?;
                        send.write_all(&[0u8]).await.map_err(|_| ())?;
                        send.finish().map_err(|_| ())?;
                        // Both Ok(None) (peer ACKed data + FIN) and Ok(Some(_))
                        // (peer sent STOP_SENDING) prove the peer's QUIC stack is reachable.
                        send.stopped().await.map_err(|_| ())?;
                        Ok::<(), ()>(())
                    };
                    let watch_running = async {
                        loop {
                            if !running.load(Ordering::Relaxed) {
                                return;
                            }
                            tokio::time::sleep(Duration::from_millis(10)).await;
                        }
                    };
                    tokio::select! {
                        biased;
                        _ = watch_running => LivenessProbeOutcome::Interrupted,
                        res = tokio::time::timeout(timeout, probe_fut) => match res {
                            Ok(Ok(())) => LivenessProbeOutcome::Alive,
                            Ok(Err(())) | Err(_) => {
                                if !running.load(Ordering::Relaxed) {
                                    LivenessProbeOutcome::Interrupted
                                } else {
                                    LivenessProbeOutcome::Unconfirmed
                                }
                            }
                        },
                    }
                })
            });
        let session_ctx = ExecutionContext {
            cancel: Some(Arc::clone(&cancel)),
            liveness_probe: Some(liveness_probe),
            request_read_at: None,
        };

        let server = self.server.clone();
        let mut join = tokio::task::spawn_blocking(move || {
            if server.receipt_sink_poisoned() {
                drop(admission_guard);
                Err(ReceiptSinkPoisoned)
            } else {
                Ok(server.serve_connection_with_admission(
                    OpsConnection { stream, caller },
                    session_ctx,
                    admission_guard,
                ))
            }
        });
        #[cfg(any(test, feature = "test-seam"))]
        if let Some(hook) = &self.on_blocking_queued_for_test {
            hook();
        }

        let drain_writer = tokio::select! {
            res = &mut join => match res {
                Ok(Ok(Ok(()))) => {
                    tracing::debug!(remote_id = %remote_id, "cerulion_remoted ops: session ended cleanly");
                    true
                }
                Ok(Ok(Err(e))) => {
                    tracing::warn!(remote_id = %remote_id, error = %e, "cerulion_remoted ops: session ended with error");
                    true
                }
                Ok(Err(ReceiptSinkPoisoned)) => {
                    refuse_poisoned_receipt_sink(&remote_id, &connection);
                    false
                }
                Err(join_err) => {
                    tracing::error!(remote_id = %remote_id, error = %join_err, "cerulion_remoted ops: session task panicked");
                    false
                }
            },
            _ = &mut overall => {
                tracing::warn!(remote_id = %remote_id, deadline_secs = deadline.as_secs(),
                    "cerulion_remoted ops: session exceeded its deadline; closing the connection to \
                     unwedge the blocking session (an authed-then-stalled peer must not hold its \
                     session task/connection indefinitely) — other sessions are unaffected");
                cancel.store(true, Ordering::Release);
                close(&connection);
                // Now bounded: the blocking read errors on the reset stream and
                // serve_connection returns, freeing the session's blocking task.
                let _ = join.await;
                let _ = writer_done.await;
                return;
            }
        };

        if drain_writer {
            // Keep the QUIC connection open until the writer drains any final
            // reply, finishes the send stream, and sees peer acknowledgement
            // (or connection close), bounded by the session deadline.
            tokio::select! {
                _ = &mut writer_done => {}
                _ = &mut overall => {
                    tracing::warn!(
                        remote_id = %remote_id,
                        deadline_secs = deadline.as_secs(),
                        "cerulion_remoted ops: writer drain exceeded its deadline; closing the connection"
                    );
                    close(&connection);
                    let _ = writer_done.await;
                }
            }
        }
    }
}

/// The ops verb registry of `host`: cerud's mechanical verbs, the remote-plane
/// bootstrap and safety verbs and the act verbs, with `restart`, `engage-estop`
/// and the act verbs refused by name on an embedded host. Both hosts register
/// the same names. The daemon's `restart` carries an [`EstopRestartGate`] over
/// the daemon's lease.
fn verb_registry(
    host: OpsHost,
    shared: &SharedTrust,
    sessions: SharedCodePairSessions,
    clock: RemotedClock,
    log_root: PathBuf,
) -> VerbRegistry {
    let mut verbs = VerbRegistry::new();
    // cerud's mechanical ops verbs.
    let host_shutdown = host.shutdown_flag();
    let mut cloud_access = crate::robot_settings::CloudAccessVerb::new(shared.clone());
    if let Some(flag) = host_shutdown {
        cloud_access = cloud_access.with_shutdown_flag(flag);
    }
    verbs
        .register(Box::new(InventoryVerb))
        .register(Box::new(LogTailVerb::new(log_root)))
        // The remote-plane bootstrap + safety verbs (self-gating; the pairing
        // authorizer classifies them bootstrap/e-stop-floor).
        .register(Box::new(ClaimVerb::new(shared.clone(), clock.clone())))
        .register(Box::new(PairVerb::new(shared.clone(), clock.clone())))
        // Establish access from a desk-carried, owner-signed grant.
        .register(Box::new(PresentGrantVerb::new(
            shared.clone(),
            clock.clone(),
        )))
        .register(Box::new(CodePairStartVerb::new(
            shared.clone(),
            sessions.clone(),
            clock.clone(),
        )))
        .register(Box::new(CodePairFinishVerb::new(
            shared.clone(),
            sessions,
            clock.clone(),
        )))
        .register(Box::new(cloud_access));
    match host {
        OpsHost::Daemon {
            lease,
            rcpd,
            shutdown,
        } => {
            // One `EstopLease` for the plane: the e-stop verbs engage and clear
            // through it, the control-lease verbs manage exclusive actuation
            // ownership on it, and the act verbs read both its e-stop count and
            // control lease before each send. With `rcpd`, engage and clear
            // also sync with rcpd.
            let engage = EngageEstopVerb::new(lease.clone());
            let clear = ClearEstopVerb::new(lease.clone());
            let (engage, mut clear) = match rcpd {
                Some(rcpd) => (
                    engage.with_rcpd_estop(rcpd.clone()),
                    clear.with_rcpd_estop(rcpd),
                ),
                None => (engage, clear),
            };
            let mut acquire = AcquireLeaseVerb::new(lease.clone(), shared.clone(), clock.clone());
            let mut renew = RenewLeaseVerb::new(lease.clone(), clock.clone());
            let mut release = ReleaseLeaseVerb::new(lease.clone(), clock.clone());
            if let Some(ref flag) = shutdown {
                clear = clear.with_shutdown_flag(Arc::clone(flag));
                acquire = acquire.with_shutdown_flag(Arc::clone(flag));
                renew = renew.with_shutdown_flag(Arc::clone(flag));
                release = release.with_shutdown_flag(Arc::clone(flag));
            }
            let restart = RestartVerb::new().with_gate(Box::new(EstopRestartGate::new(
                lease.clone(),
                shutdown.clone(),
            )));
            verbs
                .register(Box::new(restart))
                .register(Box::new(engage))
                .register(Box::new(clear))
                .register(Box::new(acquire))
                .register(Box::new(renew))
                .register(Box::new(release))
                .register(Box::new(LeaseStatusVerb::new(lease.clone(), clock.clone())));
            crate::act_verbs::register_with_shutdown(&mut verbs, lease, shutdown);
        }
        OpsHost::Embedded => {
            verbs
                .register(Box::new(DaemonOnlyVerb::RESTART))
                .register(Box::new(DaemonOnlyVerb::ENGAGE_ESTOP))
                .register(Box::new(DaemonOnlyVerb::CLEAR_ESTOP))
                .register(Box::new(DaemonOnlyVerb::ACQUIRE_LEASE))
                .register(Box::new(DaemonOnlyVerb::RENEW_LEASE))
                .register(Box::new(DaemonOnlyVerb::RELEASE_LEASE))
                .register(Box::new(DaemonOnlyVerb::LEASE_STATUS))
                .register(Box::new(DaemonOnlyVerb::TOPIC_PUBLISH))
                .register(Box::new(DaemonOnlyVerb::SERVICE_CALL))
                .register(Box::new(DaemonOnlyVerb::TOPIC_SNAPSHOT))
                .register(Box::new(DaemonOnlyVerb::TOPIC_ECHO_ONCE));
        }
        OpsHost::EmbeddedTeleop {
            lease,
            allowed_publish_topics,
            transport,
            estop_notifier,
            shutdown,
        } => {
            let mut engage = EngageEstopVerb::new(lease.clone());
            let mut clear = ClearEstopVerb::new(lease.clone());
            if let Some(notifier) = estop_notifier {
                engage = engage.with_estop_notifier(notifier.clone());
                clear = clear.with_estop_notifier(notifier);
            }
            let mut topic_publish = crate::act_verbs::TopicPublishVerb::new(lease)
                .with_allowed_topics(allowed_publish_topics)
                .with_single_shot_only();
            if let Some(manager) = transport {
                topic_publish = topic_publish.with_transport(manager);
            }
            if let Some(flag) = shutdown {
                clear = clear.with_shutdown_flag(Arc::clone(&flag));
                topic_publish = topic_publish.with_shutdown_flag(flag);
            }
            verbs
                .register(Box::new(DaemonOnlyVerb::RESTART))
                .register(Box::new(engage))
                .register(Box::new(clear))
                .register(Box::new(DaemonOnlyVerb::ACQUIRE_LEASE))
                .register(Box::new(DaemonOnlyVerb::RENEW_LEASE))
                .register(Box::new(DaemonOnlyVerb::RELEASE_LEASE))
                .register(Box::new(DaemonOnlyVerb::LEASE_STATUS))
                .register(Box::new(topic_publish))
                .register(Box::new(DaemonOnlyVerb::SERVICE_CALL))
                .register(Box::new(DaemonOnlyVerb::TOPIC_SNAPSHOT))
                .register(Box::new(DaemonOnlyVerb::TOPIC_ECHO_ONCE));
        }
    }
    verbs
}

/// The daemon's `restart` gate over the robot's e-stop on its lease and its
/// optional host shutdown flag. Each check reads [`EstopLease::holds`] once,
/// taking the lease's lock at most once, for that read, and [`restart_check`]
/// decides: a refused stop answers the act verbs' refusal for `restart`, and a
/// refused start answers `unavailable: ` followed by
/// [`RESTART_STOPPED_NOT_STARTED`]. When the e-stop does not hold, the gate
/// reads the shutdown flag (lock-free): a refused stop answers
/// `unavailable: the host is shutting down; refusing restart`, and a refused
/// start answers `unavailable: ` followed by [`RESTART_STOPPED_SHUTTING_DOWN`].
struct EstopRestartGate {
    lease: EstopLease,
    shutdown: Option<Arc<crate::host::ShutdownFlag>>,
}

impl EstopRestartGate {
    fn new(lease: EstopLease, shutdown: Option<Arc<crate::host::ShutdownFlag>>) -> Self {
        Self { lease, shutdown }
    }
}

impl RestartGate for EstopRestartGate {
    fn check(&self, step: RestartStep) -> CerudResult<()> {
        match restart_check(step, self.lease.holds()) {
            RestartCheck::Go => {}
            RestartCheck::RefuseStop => {
                return Err(crate::act_verbs::estop_refusal(verbs::RESTART))
            }
            RestartCheck::RefuseStart => {
                return Err(CerudError::Verb(
                    VerbError::Unavailable(RESTART_STOPPED_NOT_STARTED.to_string()).to_classed(),
                ));
            }
        }
        if crate::act_verbs::is_shutting_down(self.shutdown.as_deref()) {
            return match step {
                RestartStep::Stop => Err(crate::act_verbs::shutdown_refusal(verbs::RESTART)),
                RestartStep::Start => Err(CerudError::Verb(
                    VerbError::Unavailable(RESTART_STOPPED_SHUTTING_DOWN.to_string()).to_classed(),
                )),
            };
        }
        Ok(())
    }

    fn recheck_before_spawn(&self, step: RestartStep) -> CerudResult<()> {
        self.check(step)
    }

    fn admit_spawn(&self, step: RestartStep) -> CerudResult<Option<Box<dyn Send>>> {
        match restart_check(step, self.lease.holds()) {
            RestartCheck::Go => {}
            RestartCheck::RefuseStop => {
                return Err(crate::act_verbs::estop_refusal(verbs::RESTART));
            }
            RestartCheck::RefuseStart => {
                return Err(CerudError::Verb(
                    VerbError::Unavailable(RESTART_STOPPED_NOT_STARTED.to_string()).to_classed(),
                ));
            }
        }
        if let Some(shutdown) = &self.shutdown {
            let Some(guard) = shutdown.try_begin_restart_spawn() else {
                return match step {
                    RestartStep::Stop => Err(crate::act_verbs::shutdown_refusal(verbs::RESTART)),
                    RestartStep::Start => Err(CerudError::Verb(
                        VerbError::Unavailable(RESTART_STOPPED_SHUTTING_DOWN.to_string())
                            .to_classed(),
                    )),
                };
            };
            return Ok(Some(Box::new(guard)));
        }
        Ok(None)
    }
}

/// A verb a library host refuses by name: it acts on something only the
/// `cerulion-remoted` daemon has. Registered under the daemon verb's own name, so
/// the authorizer classifies the call exactly as on the daemon (an unpaired caller
/// is still denied) and a permitted caller gets an `unsupported_host` error that
/// says why. It has no side effect, so it is not mutating and writes no intent
/// receipt.
pub(crate) struct DaemonOnlyVerb {
    name: &'static str,
    why: &'static str,
}

impl DaemonOnlyVerb {
    const RESTART: Self = DaemonOnlyVerb {
        name: verbs::RESTART,
        why: "it restarts a graph's systemd unit",
    };
    const ENGAGE_ESTOP: Self = DaemonOnlyVerb {
        name: verbs::ENGAGE_ESTOP,
        why: "it engages the daemon's control lease and asks for an incident capture, so \
              this host would report an e-stop that stops nothing; stop through the host's \
              own stop path",
    };
    const CLEAR_ESTOP: Self = DaemonOnlyVerb {
        name: verbs::CLEAR_ESTOP,
        why: "it clears the daemon's persisted e-stop latch and syncs with rcpd, which \
              this library host does not serve",
    };
    const ACQUIRE_LEASE: Self = DaemonOnlyVerb {
        name: verbs::ACQUIRE_LEASE,
        why: LEASE_WHY,
    };
    const RENEW_LEASE: Self = DaemonOnlyVerb {
        name: verbs::RENEW_LEASE,
        why: LEASE_WHY,
    };
    const RELEASE_LEASE: Self = DaemonOnlyVerb {
        name: verbs::RELEASE_LEASE,
        why: LEASE_WHY,
    };
    const LEASE_STATUS: Self = DaemonOnlyVerb {
        name: verbs::LEASE_STATUS,
        why: LEASE_WHY,
    };
    const TOPIC_PUBLISH: Self = DaemonOnlyVerb {
        name: crate::act_verbs::TOPIC_PUBLISH,
        why: ACT_WRITE_WHY,
    };
    const SERVICE_CALL: Self = DaemonOnlyVerb {
        name: crate::act_verbs::SERVICE_CALL,
        why: ACT_WRITE_WHY,
    };
    const TOPIC_SNAPSHOT: Self = DaemonOnlyVerb {
        name: crate::act_verbs::TOPIC_SNAPSHOT,
        why: ACT_READ_WHY,
    };
    const TOPIC_ECHO_ONCE: Self = DaemonOnlyVerb {
        name: crate::act_verbs::TOPIC_ECHO_ONCE,
        why: ACT_READ_WHY,
    };
}

/// Why a library host refuses `topic-publish` and `service-call`.
const ACT_WRITE_WHY: &str = "it sends through the process's transport singleton only while the \
                             daemon's e-stop is clear, and this host serves no e-stop that \
                             could stop it";
/// Why a library host refuses `topic-snapshot` and `topic-echo-once`.
const ACT_READ_WHY: &str = "it reads through the process's transport singleton and the daemon's \
                            schema directory, not this host's transport and schemas; read the \
                            topic over the wire plane";
/// Why a library host refuses control-lease verbs.
const LEASE_WHY: &str = "it manages the daemon's exclusive actuation control lease, which this \
                         library host does not serve";

impl VerbHandler for DaemonOnlyVerb {
    fn name(&self) -> &'static str {
        self.name
    }
    fn is_mutating(&self) -> bool {
        false
    }
    fn execute(&self, _args: &serde_json::Value) -> CerudResult<serde_json::Value> {
        Err(CerudError::UnsupportedHost(format!(
            "{} is served only by the cerulion-remoted daemon: {}. This host serves the \
             remote plane as a library",
            self.name, self.why
        )))
    }
}

/// Close a QUIC connection with the ops-deadline application code + reason.
/// `0u32.into()` resolves to the connection's `VarInt` error-code type by
/// inference, so this needs no direct `iroh` dependency.
fn close(connection: &Connection) {
    connection.close(0u32.into(), b"ops session deadline");
}

fn close_bootstrap_first_frame(connection: &Connection) {
    connection.close(0u32.into(), b"ops bootstrap first-frame deadline");
}

fn refuse_poisoned_receipt_sink(remote_id: &cerulion_link::EndpointId, connection: &Connection) {
    tracing::error!(
        remote_id = %remote_id,
        "cerulion_remoted ops: REFUSING to serve, the receipt sink mutex is POISONED \
         (a prior session panicked mid hash-chain write); appending now could corrupt \
         the audit log. Fail-closed; restart the daemon to recover the chain tail."
    );
    connection.close(0u32.into(), b"ops receipt sink poisoned");
}

#[cfg(test)]
mod verb_set_tests {
    use super::*;
    use crate::device_index::DeviceAccountIndex;
    use cerulion_pairing::format::{PublicKey, RobotId, RootSet};
    use cerulion_pairing::verify::TrustStore;

    fn registry(host: OpsHost) -> VerbRegistry {
        let root = PublicKey(
            ed25519_dalek::SigningKey::from_bytes(&[1; 32])
                .verifying_key()
                .to_bytes(),
        );
        let store = TrustStore::provision(
            RobotId([5; 32]),
            PublicKey([7; 32]),
            RootSet::new(vec![root], 1).unwrap(),
            b"verb-set-chassis-secret",
            0,
        )
        .unwrap();
        let shared = SharedTrust::new(store, DeviceAccountIndex::new(), Vec::new());
        verb_registry(
            host,
            &shared,
            SharedCodePairSessions::new(),
            RemotedClock::fixed(0),
            PathBuf::from("logs"),
        )
    }

    fn names(host: OpsHost) -> Vec<String> {
        let registry = registry(host);
        let mut names: Vec<String> = registry.names().into_iter().map(str::to_owned).collect();
        names.sort();
        names
    }

    #[test]
    fn an_embedded_host_registers_every_daemon_verb_name() {
        // The authorizer classifies by name before dispatch, so the refusing
        // stand-ins must carry the daemon verbs' exact names.
        let daemon = names(OpsHost::daemon());
        let expected = [
            "acquire-lease",
            "claim",
            "clear-estop",
            "cloud-access",
            "code-pair-finish",
            "code-pair-start",
            "engage-estop",
            "inventory",
            "lease-status",
            "log-tail",
            "pair",
            "present-grant",
            "release-lease",
            "renew-lease",
            "restart",
            "service-call",
            "topic-echo-once",
            "topic-publish",
            "topic-snapshot",
        ];
        assert_eq!(daemon, expected);
        assert_eq!(names(OpsHost::Embedded), expected);
    }

    #[test]
    fn the_act_verbs_read_the_engage_count_the_daemon_lends() {
        use std::time::{Duration, Instant};
        let host = OpsHost::daemon();
        let lent = host.estop_lease().expect("the daemon has an e-stop lease");
        let registry = registry(host);
        let publish = registry.get(crate::act_verbs::TOPIC_PUBLISH).unwrap();
        let args = serde_json::json!({
            "topic": "/ops_unit/latch",
            "type": "nope_msgs/msg/Nope",
            "message": {},
        });
        let (tx, rx) = std::sync::mpsc::channel();
        // An engage through the lent lease, as the rcp plane makes, waits for
        // the lock this test holds; `topic-publish` must see it counted and
        // refuse without taking that lock. Every guard is dropped before an
        // assertion, so a failure never strands the scoped threads.
        let held = lent.lock().unwrap();
        let (counted, refusal) = std::thread::scope(|scope| {
            scope.spawn(|| {
                lent.engage("iroh:ab");
            });
            let until = Instant::now() + Duration::from_secs(10);
            while !lent.engage_pending() && Instant::now() < until {
                std::thread::sleep(Duration::from_millis(1));
            }
            let counted = lent.engage_pending();
            let args = &args;
            scope.spawn(move || {
                let _ = tx.send(publish.execute(args));
            });
            let refusal = rx.recv_timeout(Duration::from_secs(10));
            drop(held);
            (counted, refusal)
        });
        assert!(counted, "the lent lease did not count the engage");
        let err = refusal
            .expect("topic-publish waited for the held lock: it does not read the lent count")
            .unwrap_err();
        assert!(
            err.to_string()
                .contains("the robot's e-stop is engaged, so topic-publish is refused"),
            "{err}"
        );
    }

    /// The text of a verb error; panics on any other error.
    fn verb_message(e: CerudError) -> String {
        match e {
            CerudError::Verb(m) => m,
            other => panic!("not a verb error: {other:?}"),
        }
    }

    #[test]
    fn the_daemon_refuses_restart_under_the_estop_before_it_reads_the_args() {
        let host = OpsHost::daemon();
        let lent = host.estop_lease().expect("the daemon has an e-stop lease");
        let registry = registry(host);
        let restart = registry.get(verbs::RESTART).unwrap();
        // `{}` has no `graph`: an ungated `restart` answers the args error.
        let clear = verb_message(restart.execute(&serde_json::json!({})).unwrap_err());
        assert!(clear.starts_with("invalid restart args"), "clear: {clear}");
        lent.lock().unwrap().engage_estop("test");
        let engaged = verb_message(restart.execute(&serde_json::json!({})).unwrap_err());
        assert_eq!(
            engaged,
            "unavailable: the robot's e-stop is engaged, so restart is refused"
        );
    }

    #[test]
    fn the_daemon_refuses_restart_on_a_counted_engage_without_the_lease_lock() {
        use std::time::{Duration, Instant};
        let host = OpsHost::daemon();
        let lent = host.estop_lease().expect("the daemon has an e-stop lease");
        let registry = registry(host);
        let restart = registry.get(verbs::RESTART).unwrap();
        let args = serde_json::json!({});
        let (tx, rx) = std::sync::mpsc::channel();
        // An engage through the lent lease waits for the lock this test holds;
        // `restart` must see it counted and refuse without taking that lock.
        // Every guard is dropped before an assertion, so a failure never
        // strands the scoped threads.
        let held = lent.lock().unwrap();
        let (counted, refusal) = std::thread::scope(|scope| {
            scope.spawn(|| {
                lent.engage("iroh:ab");
            });
            let until = Instant::now() + Duration::from_secs(10);
            while !lent.engage_pending() && Instant::now() < until {
                std::thread::sleep(Duration::from_millis(1));
            }
            let counted = lent.engage_pending();
            let args = &args;
            scope.spawn(move || {
                let _ = tx.send(restart.execute(args));
            });
            let refusal = rx.recv_timeout(Duration::from_secs(10));
            drop(held);
            (counted, refusal)
        });
        assert!(counted, "the lent lease did not count the engage");
        let err = refusal
            .expect("restart waited for the held lock: it does not read the lent count")
            .unwrap_err();
        assert_eq!(
            verb_message(err),
            "unavailable: the robot's e-stop is engaged, so restart is refused"
        );
    }

    /// The argv list an [`EngagingRunner`] records into.
    type Calls = Arc<std::sync::Mutex<Vec<Vec<String>>>>;

    /// A runner that records each argv and engages `engage_on_stop`, when it
    /// is set, as it is handed the stop command.
    struct EngagingRunner {
        engage_on_stop: Option<EstopLease>,
        calls: Calls,
    }

    impl cerud::verbs::restart::RestartRunner for EngagingRunner {
        fn supported(&self) -> bool {
            true
        }
        fn run(&self, argv: &[String]) -> CerudResult<()> {
            self.calls.lock().unwrap().push(argv.to_vec());
            if let Some(lease) = &self.engage_on_stop {
                if argv.first().map(String::as_str) == Some("systemctl") {
                    lease.engage("iroh:ab");
                }
            }
            Ok(())
        }
    }

    /// A `restart` gated on `lease` over an [`EngagingRunner`], with the list
    /// it records into.
    fn gated_restart(lease: &EstopLease, engage_on_stop: bool) -> (RestartVerb, Calls) {
        let calls = Arc::new(std::sync::Mutex::new(Vec::new()));
        let runner = EngagingRunner {
            engage_on_stop: engage_on_stop.then(|| lease.clone()),
            calls: calls.clone(),
        };
        let verb = RestartVerb::with_runner(Box::new(runner))
            .with_gate(Box::new(EstopRestartGate::new(lease.clone(), None)));
        (verb, calls)
    }

    fn argv(words: &[&str]) -> Vec<String> {
        words.iter().map(|w| w.to_string()).collect()
    }

    #[test]
    fn an_engage_during_the_restart_stop_runs_no_start_command() {
        let stop = argv(&["systemctl", "stop", "cerulion-graph-g1"]);
        let start = argv(&[
            "systemd-run",
            "--unit=cerulion-graph-g1",
            "--collect",
            "cerulion",
            "graph",
            "run",
            "g1",
        ]);
        let args = serde_json::json!({"graph": "g1"});

        // Clear throughout: both steps run.
        let lease = OpsHost::daemon().estop_lease().unwrap();
        let (verb, calls) = gated_restart(&lease, false);
        let result = verb.execute(&args).unwrap();
        assert_eq!(result["restarted"], serde_json::json!(true), "{result}");
        assert_eq!(*calls.lock().unwrap(), vec![stop.clone(), start]);

        // Engaged before the call: nothing runs.
        let lease = OpsHost::daemon().estop_lease().unwrap();
        lease.engage("iroh:ab");
        let (verb, calls) = gated_restart(&lease, false);
        let err = verb_message(verb.execute(&args).unwrap_err());
        assert_eq!(
            err,
            "unavailable: the robot's e-stop is engaged, so restart is refused"
        );
        assert!(calls.lock().unwrap().is_empty(), "a command ran");

        // Engaged while the stop runs: the start is refused.
        let lease = OpsHost::daemon().estop_lease().unwrap();
        let (verb, calls) = gated_restart(&lease, true);
        let err = verb_message(verb.execute(&args).unwrap_err());
        assert_eq!(
            err,
            format!("unavailable: {RESTART_STOPPED_NOT_STARTED}"),
            "{err}"
        );
        assert_eq!(
            err,
            "unavailable: the robot's e-stop was engaged during the restart, so the graph \
             was not started again after its stop"
        );
        assert_eq!(*calls.lock().unwrap(), vec![stop]);
    }

    #[test]
    fn restart_gate_refuses_stop_and_in_flight_start_when_daemon_shutdown_fires() {
        let stop = argv(&["systemctl", "stop", "cerulion-graph-g1"]);
        let start = argv(&[
            "systemd-run",
            "--unit=cerulion-graph-g1",
            "--collect",
            "cerulion",
            "graph",
            "run",
            "g1",
        ]);
        let args = serde_json::json!({"graph": "g1"});

        type PauseOnStop = (
            std::sync::mpsc::Sender<()>,
            std::sync::Mutex<Option<std::sync::mpsc::Receiver<()>>>,
        );

        struct PausingRunner {
            calls: Calls,
            pause_on_stop: Option<PauseOnStop>,
        }

        impl cerud::verbs::restart::RestartRunner for PausingRunner {
            fn supported(&self) -> bool {
                true
            }
            fn run(&self, argv: &[String]) -> CerudResult<()> {
                self.calls.lock().unwrap().push(argv.to_vec());
                if argv.first().map(String::as_str) == Some("systemctl") {
                    if let Some((entered_tx, release_rx)) = &self.pause_on_stop {
                        let _ = entered_tx.send(());
                        if let Some(rx) = release_rx.lock().unwrap().take() {
                            let _ = rx.recv_timeout(Duration::from_secs(5));
                        }
                    }
                }
                Ok(())
            }
        }

        // 1. Pre-shutdown baseline: both commands run.
        let lease = OpsHost::daemon().estop_lease().unwrap();
        let shutdown_gate = crate::act_verbs::DaemonShutdownGate::new(lease.clone());
        let calls_pre = Arc::new(std::sync::Mutex::new(Vec::new()));
        let verb_pre = RestartVerb::with_runner(Box::new(PausingRunner {
            calls: calls_pre.clone(),
            pause_on_stop: None,
        }))
        .with_gate(Box::new(EstopRestartGate::new(
            lease.clone(),
            Some(shutdown_gate.flag()),
        )));
        let res_pre = verb_pre.execute(&args).unwrap();
        assert_eq!(res_pre["restarted"], serde_json::json!(true));
        assert_eq!(*calls_pre.lock().unwrap(), vec![stop.clone(), start]);

        // 2. Post-shutdown: refused at Stop before any command runs.
        assert!(shutdown_gate.signal());
        let calls_post = Arc::new(std::sync::Mutex::new(Vec::new()));
        let verb_post = RestartVerb::with_runner(Box::new(PausingRunner {
            calls: calls_post.clone(),
            pause_on_stop: None,
        }))
        .with_gate(Box::new(EstopRestartGate::new(
            lease.clone(),
            Some(shutdown_gate.flag()),
        )));
        let err_post = verb_message(verb_post.execute(&args).unwrap_err());
        assert_eq!(
            err_post,
            "unavailable: the host is shutting down; refusing restart"
        );
        assert!(
            calls_post.lock().unwrap().is_empty(),
            "no command may run after shutdown"
        );

        // 3. Admitted before shutdown, paused inside systemctl stop, shutdown
        //    signaled before release: Start is refused and systemd-run does not run.
        let lease_mid = OpsHost::daemon().estop_lease().unwrap();
        let gate_mid = crate::act_verbs::DaemonShutdownGate::new(lease_mid.clone());
        let calls_mid = Arc::new(std::sync::Mutex::new(Vec::new()));
        let (entered_tx, entered_rx) = std::sync::mpsc::channel();
        let (release_tx, release_rx) = std::sync::mpsc::channel();
        let verb_mid = Arc::new(
            RestartVerb::with_runner(Box::new(PausingRunner {
                calls: calls_mid.clone(),
                pause_on_stop: Some((entered_tx, std::sync::Mutex::new(Some(release_rx)))),
            }))
            .with_gate(Box::new(EstopRestartGate::new(
                lease_mid,
                Some(gate_mid.flag()),
            ))),
        );
        let verb_bg = Arc::clone(&verb_mid);
        let args_bg = args.clone();
        let handle = std::thread::spawn(move || verb_bg.execute(&args_bg));
        entered_rx
            .recv_timeout(Duration::from_secs(5))
            .expect("restart entered systemctl stop");
        assert!(gate_mid.signal());
        release_tx.send(()).unwrap();
        let err_mid = verb_message(handle.join().unwrap().unwrap_err());
        assert_eq!(
            err_mid,
            format!("unavailable: {RESTART_STOPPED_SHUTTING_DOWN}")
        );
        assert_eq!(
            *calls_mid.lock().unwrap(),
            vec![stop],
            "systemd-run must not execute after shutdown is requested"
        );
    }

    #[test]
    fn restart_recheck_before_spawn_refuses_stop_and_start_when_shutdown_fires_after_initial_check()
    {
        use cerud::verbs::restart::{build_stop_command, RestartRunner, RestartVerb};
        use cerud::verbs::VerbHandler;

        struct RecordingRunner {
            calls: Arc<std::sync::Mutex<Vec<Vec<String>>>>,
            on_supported: Option<Box<dyn Fn() + Send + Sync>>,
        }
        impl RestartRunner for RecordingRunner {
            fn supported(&self) -> bool {
                if let Some(hook) = &self.on_supported {
                    hook();
                }
                true
            }
            fn run(&self, argv: &[String]) -> CerudResult<()> {
                self.calls.lock().unwrap().push(argv.to_vec());
                Ok(())
            }
        }

        let args = serde_json::json!({ "graph": "recheck-demo" });
        let stop = build_stop_command("recheck-demo").unwrap();

        // 1. Shutdown fires after initial `check(Stop)` (inside `runner.supported()`),
        //    before `runner.run(&stop)`: pre-spawn recheck refuses Stop and runs nothing.
        let lease_stop = OpsHost::daemon().estop_lease().unwrap();
        let gate_stop = crate::act_verbs::DaemonShutdownGate::new(lease_stop.clone());
        let gate_stop_for_hook = gate_stop.clone();
        let calls_stop = Arc::new(std::sync::Mutex::new(Vec::new()));
        let verb_stop = RestartVerb::with_runner(Box::new(RecordingRunner {
            calls: calls_stop.clone(),
            on_supported: Some(Box::new(move || {
                gate_stop_for_hook.request();
            })),
        }))
        .with_gate(Box::new(EstopRestartGate::new(
            lease_stop,
            Some(gate_stop.flag()),
        )));
        let err_stop = verb_message(verb_stop.execute(&args).unwrap_err());
        assert_eq!(
            err_stop,
            "unavailable: the host is shutting down; refusing restart"
        );
        assert!(
            calls_stop.lock().unwrap().is_empty(),
            "stop command must not spawn when shutdown arrives before pre-spawn recheck"
        );

        // 2. Shutdown fires after initial `check(Start)` and before `runner.run(&start)`:
        //    pre-spawn recheck refuses Start and only Stop ran.
        struct TriggerAfterStartCheck {
            inner: EstopRestartGate,
            shutdown: crate::act_verbs::DaemonShutdownGate,
        }
        impl RestartGate for TriggerAfterStartCheck {
            fn check(&self, step: RestartStep) -> CerudResult<()> {
                self.inner.check(step)?;
                if step == RestartStep::Start {
                    self.shutdown.request();
                }
                Ok(())
            }
            fn recheck_before_spawn(&self, step: RestartStep) -> CerudResult<()> {
                self.inner.recheck_before_spawn(step)
            }
        }

        let lease_start = OpsHost::daemon().estop_lease().unwrap();
        let gate_start = crate::act_verbs::DaemonShutdownGate::new(lease_start.clone());
        let calls_start = Arc::new(std::sync::Mutex::new(Vec::new()));
        let verb_start = RestartVerb::with_runner(Box::new(RecordingRunner {
            calls: calls_start.clone(),
            on_supported: None,
        }))
        .with_gate(Box::new(TriggerAfterStartCheck {
            inner: EstopRestartGate::new(lease_start, Some(gate_start.flag())),
            shutdown: gate_start,
        }));
        let err_start = verb_message(verb_start.execute(&args).unwrap_err());
        assert_eq!(
            err_start,
            format!("unavailable: {RESTART_STOPPED_SHUTTING_DOWN}")
        );
        assert_eq!(
            *calls_start.lock().unwrap(),
            vec![stop],
            "start command must not spawn when shutdown arrives before Start pre-spawn recheck"
        );
    }

    #[test]
    fn daemon_registry_refuses_mutating_verbs_on_shutdown_and_keeps_engage_estop() {
        let dir = tempfile::tempdir().unwrap();
        let latch_path = dir.path().join("estop.latch");
        let root = PublicKey(
            ed25519_dalek::SigningKey::from_bytes(&[1; 32])
                .verifying_key()
                .to_bytes(),
        );
        let owner_key = [9u8; 32];
        let owner_account = cerulion_pairing::format::AccountId([11u8; 32]);
        let mut store = TrustStore::provision(
            RobotId([5; 32]),
            PublicKey([7; 32]),
            RootSet::new(vec![root], 1).unwrap(),
            b"verb-set-chassis-secret",
            0,
        )
        .unwrap();
        store
            .claim(
                owner_account,
                b"verb-set-chassis-secret",
                cerulion_pairing::format::PrincipalKind::Human,
                1,
            )
            .unwrap();
        let mut index = DeviceAccountIndex::new();
        index.bind(PublicKey(owner_key), owner_account);
        let shared = SharedTrust::new(store, index, Vec::new());

        let host = OpsHost::daemon_with_latch(latch_path.clone(), RemotedClock::fixed(10));
        let lease = host.estop_lease().unwrap();
        let gate = crate::act_verbs::DaemonShutdownGate::new(lease.clone());
        let host = host.with_shutdown_flag(gate.flag());
        let reg = verb_registry(
            host,
            &shared,
            SharedCodePairSessions::new(),
            RemotedClock::fixed(10),
            PathBuf::from("logs"),
        );
        let caller = CallerIdentity::verified(hex::encode(owner_key));

        // Pre-shutdown baseline: acquire lease and engage e-stop.
        let acq = reg
            .get(verbs::ACQUIRE_LEASE)
            .unwrap()
            .execute_with_caller(&caller, &serde_json::json!({}))
            .unwrap();
        assert_eq!(acq["status"], "granted");
        reg.get(verbs::ENGAGE_ESTOP)
            .unwrap()
            .execute_with_caller(&caller, &serde_json::json!({}))
            .unwrap();
        assert!(latch_path.exists());

        // Signal daemon shutdown through the real DaemonShutdownGate.
        assert!(gate.signal());

        // clear-estop refused and latch stays on disk + in memory.
        let clear_err = verb_message(
            reg.get(verbs::CLEAR_ESTOP)
                .unwrap()
                .execute_with_caller(&caller, &serde_json::json!({}))
                .unwrap_err(),
        );
        assert_eq!(
            clear_err,
            "unavailable: the host is shutting down; refusing clear-estop"
        );
        assert!(lease.holds());
        assert!(latch_path.exists());

        // acquire-lease, renew-lease, release-lease refused.
        for verb in [
            verbs::ACQUIRE_LEASE,
            verbs::RENEW_LEASE,
            verbs::RELEASE_LEASE,
        ] {
            let err = verb_message(
                reg.get(verb)
                    .unwrap()
                    .execute_with_caller(&caller, &serde_json::json!({}))
                    .unwrap_err(),
            );
            assert_eq!(
                err,
                format!("unavailable: the host is shutting down; refusing {verb}")
            );
        }

        // cloud-access mutation refused; read-only query still succeeds and shows unchanged default (true).
        let cloud_err = verb_message(
            reg.get(verbs::CLOUD_ACCESS)
                .unwrap()
                .execute_with_caller(&caller, &serde_json::json!({"allow": false}))
                .unwrap_err(),
        );
        assert_eq!(
            cloud_err,
            "unavailable: the host is shutting down; refusing cloud-access"
        );
        let cloud_read = reg
            .get(verbs::CLOUD_ACCESS)
            .unwrap()
            .execute_with_caller(&caller, &serde_json::json!({}))
            .unwrap();
        assert_eq!(cloud_read["allow_cloud"], true);

        // engage-estop still works during shutdown.
        let estop_ok = reg
            .get(verbs::ENGAGE_ESTOP)
            .unwrap()
            .execute_with_caller(&caller, &serde_json::json!({}))
            .unwrap();
        assert_eq!(estop_ok["engaged"], true);
    }

    #[test]
    fn an_embedded_host_refuses_each_act_verb_by_name() {
        let registry = registry(OpsHost::Embedded);
        let args = serde_json::json!({
            "topic": "/chatter",
            "type": "std_msgs/msg/String",
            "message": {"data": "hi"},
            "service": "/add",
        });
        for verb in [
            crate::act_verbs::TOPIC_PUBLISH,
            crate::act_verbs::SERVICE_CALL,
            crate::act_verbs::TOPIC_SNAPSHOT,
            crate::act_verbs::TOPIC_ECHO_ONCE,
        ] {
            let handler = registry.get(verb).unwrap();
            assert!(!handler.is_mutating(), "{verb} writes no intent receipt");
            let err = handler.execute(&args).unwrap_err();
            assert!(
                matches!(err, CerudError::UnsupportedHost(_)),
                "{verb}: {err:?}"
            );
            assert!(
                err.to_string().contains(&format!(
                    "{verb} is served only by the cerulion-remoted daemon"
                )),
                "{verb}: {err}"
            );
        }
    }

    struct DuplexIo {
        read_data: io::Cursor<Vec<u8>>,
        written: Vec<u8>,
        flushes: usize,
    }

    impl Read for DuplexIo {
        fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
            Read::read(&mut self.read_data, buf)
        }
    }

    impl Write for DuplexIo {
        fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
            self.written.extend_from_slice(buf);
            Ok(buf.len())
        }

        fn flush(&mut self) -> io::Result<()> {
            self.flushes += 1;
            Ok(())
        }
    }

    #[test]
    fn preloaded_read_replays_exact_bytes_across_chunk_sizes() {
        let preloaded = b"HELLO-PRELOAD!".to_vec();
        let tail = b"TAIL-STREAM-BYTES".to_vec();
        let expected: Vec<u8> = [preloaded.as_slice(), tail.as_slice()].concat();

        // 1-byte reads, partial reads, boundary reads, and overflow reads must
        // all yield the exact concatenation of preloaded + inner.
        for chunk_size in [1, 3, 7, 14, 15, 64] {
            let mut adapter = PreloadedRead::new(
                preloaded.clone(),
                DuplexIo {
                    read_data: io::Cursor::new(tail.clone()),
                    written: Vec::new(),
                    flushes: 0,
                },
            );
            // Zero-length read must not consume preloaded bytes.
            assert_eq!(adapter.read(&mut []).unwrap(), 0);
            let mut got = Vec::new();
            let mut buf = vec![0u8; chunk_size];
            loop {
                let n = adapter.read(&mut buf).unwrap();
                if n == 0 {
                    break;
                }
                got.extend_from_slice(&buf[..n]);
            }
            assert_eq!(got, expected, "chunk_size={chunk_size}");
            // Preload buffer is released after draining.
            assert!(adapter.preloaded.is_empty(), "chunk_size={chunk_size}");

            // Write and flush pass straight through to inner.
            adapter.write_all(b"reply-bytes").unwrap();
            adapter.flush().unwrap();
            assert_eq!(adapter.inner.written, b"reply-bytes");
            assert_eq!(adapter.inner.flushes, 1);
        }

        // Empty preload delegates directly to inner.
        let mut empty = PreloadedRead::new(
            Vec::new(),
            DuplexIo {
                read_data: io::Cursor::new(b"only-inner".to_vec()),
                written: Vec::new(),
                flushes: 0,
            },
        );
        let mut out = Vec::new();
        empty.read_to_end(&mut out).unwrap();
        assert_eq!(out, b"only-inner");
    }

    struct FailingAsyncRead {
        prefix: Vec<u8>,
        offset: usize,
        error_kind: io::ErrorKind,
    }

    impl AsyncRead for FailingAsyncRead {
        fn poll_read(
            mut self: std::pin::Pin<&mut Self>,
            _cx: &mut std::task::Context<'_>,
            buf: &mut tokio::io::ReadBuf<'_>,
        ) -> std::task::Poll<io::Result<()>> {
            if self.offset < self.prefix.len() {
                let rem = &self.prefix[self.offset..];
                let n = rem.len().min(buf.remaining());
                buf.put_slice(&rem[..n]);
                self.offset += n;
                return std::task::Poll::Ready(Ok(()));
            }
            std::task::Poll::Ready(Err(io::Error::new(self.error_kind, "injected read error")))
        }
    }

    #[tokio::test]
    async fn read_first_frame_error_arms() {
        use tokio::io::AsyncWriteExt;

        // 1. Valid frame across split writes leaves trailing bytes on the stream.
        let payload = br#"{"min_version":1,"max_version":2}"#;
        let len_prefix = (payload.len() as u32).to_be_bytes();
        let expected_frame: Vec<u8> = [len_prefix.as_slice(), payload.as_slice()].concat();
        let (mut writer, mut reader) = tokio::io::duplex(256);
        let write_task = tokio::spawn(async move {
            writer.write_all(&len_prefix[..1]).await.unwrap();
            writer.write_all(&len_prefix[1..]).await.unwrap();
            writer.write_all(&payload[..10]).await.unwrap();
            writer.write_all(&payload[10..]).await.unwrap();
            writer.write_all(b"NEXT").await.unwrap();
            writer.shutdown().await.unwrap();
        });
        let got = read_first_ops_frame(&mut reader).await.unwrap();
        assert_eq!(got, expected_frame);
        let mut trailing = Vec::new();
        reader.read_to_end(&mut trailing).await.unwrap();
        assert_eq!(trailing, b"NEXT");
        write_task.await.unwrap();

        // 2. Zero-length frame returns the 4-byte prefix without consuming tail.
        let mut zero_cursor = io::Cursor::new([0u8, 0, 0, 0, 9, 9]);
        assert_eq!(
            read_first_ops_frame(&mut zero_cursor).await.unwrap(),
            vec![0, 0, 0, 0]
        );
        assert_eq!(zero_cursor.position(), 4);

        // 3. Declared length > MAX_FRAME_BYTES returns ONLY the 4-byte prefix
        //    without allocating len bytes, and cerud::protocol::read_frame
        //    rejects it with FrameTooLarge.
        for huge in [(cerud::protocol::MAX_FRAME_BYTES as u32) + 1, u32::MAX] {
            let prefix = huge.to_be_bytes();
            let mut cursor = io::Cursor::new(prefix);
            let preloaded = read_first_ops_frame(&mut cursor).await.unwrap();
            assert_eq!(preloaded, prefix);
            let mut replay = PreloadedRead::new(preloaded, io::Cursor::new(Vec::<u8>::new()));
            let err = cerud::protocol::read_frame(&mut replay).unwrap_err();
            assert!(
                matches!(err, CerudError::FrameTooLarge { size, max }
                    if size == huge as usize && max == cerud::protocol::MAX_FRAME_BYTES),
                "huge={huge}: got {err:?}"
            );
        }

        // 4. Clean EOF at 0 bytes and mid-prefix (1, 2, 3 bytes) -> UnexpectedEof.
        for truncated in [
            Vec::new(),
            vec![0x00],
            vec![0x00, 0x00],
            vec![0x00, 0x00, 0x00],
        ] {
            let mut cursor = io::Cursor::new(truncated.clone());
            let err = read_first_ops_frame(&mut cursor).await.unwrap_err();
            assert!(
                matches!(err, FirstFrameError::UnexpectedEof),
                "prefix {truncated:?}: got {err:?}"
            );
        }

        // 5. Clean EOF mid-payload -> UnexpectedEof.
        let mut short_payload = io::Cursor::new(vec![0, 0, 0, 10, b'a', b'b', b'c']);
        let err = read_first_ops_frame(&mut short_payload).await.unwrap_err();
        assert!(matches!(err, FirstFrameError::UnexpectedEof), "{err:?}");

        // 6. Underlying I/O error mid-prefix and mid-payload -> FirstFrameError::Io.
        let mut fail_prefix = FailingAsyncRead {
            prefix: vec![0x00],
            offset: 0,
            error_kind: io::ErrorKind::ConnectionReset,
        };
        match read_first_ops_frame(&mut fail_prefix).await.unwrap_err() {
            FirstFrameError::Io(e) => assert_eq!(e.kind(), io::ErrorKind::ConnectionReset),
            other => panic!("expected Io error, got {other:?}"),
        }

        let mut fail_payload = FailingAsyncRead {
            prefix: vec![0, 0, 0, 8, b'x', b'y'],
            offset: 0,
            error_kind: io::ErrorKind::BrokenPipe,
        };
        match read_first_ops_frame(&mut fail_payload).await.unwrap_err() {
            FirstFrameError::Io(e) => assert_eq!(e.kind(), io::ErrorKind::BrokenPipe),
            other => panic!("expected Io error, got {other:?}"),
        }
    }

    #[cfg(unix)]
    #[tokio::test]
    async fn restart_spawn_ordering_with_shutdown_flag_at_production_runner_boundary() {
        use std::sync::Mutex;
        use std::time::Instant;

        let lease = EstopLease::new(Arc::new(Mutex::new(
            cerud::lease::ControlLease::with_default_window(),
        )));
        let shutdown = Arc::new(crate::host::ShutdownFlag::new());
        let gate = EstopRestartGate::new(lease.clone(), Some(Arc::clone(&shutdown)));

        // 1. A slow child spawned through `run_command_gated` releases its
        //    `RestartSpawnGuard` immediately after `Command::spawn()`, so
        //    shutdown does not wait on the running child.
        let dir = tempfile::tempdir().unwrap();
        let started_file = dir.path().join("child_started");
        let cmd = vec![
            "/bin/sh".to_string(),
            "-c".to_string(),
            format!("touch '{}' && sleep 0.4", started_file.to_string_lossy()),
        ];
        let gate_for_thread = EstopRestartGate::new(lease.clone(), Some(Arc::clone(&shutdown)));
        let child_handle = std::thread::spawn(move || {
            cerud::verbs::restart::run_command_gated(&cmd, &mut || {
                gate_for_thread.admit_spawn(RestartStep::Stop)
            })
        });

        let wait_started = Instant::now();
        while !started_file.exists() && wait_started.elapsed() < Duration::from_secs(2) {
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
        assert!(started_file.exists(), "slow child should have spawned");

        let shutdown_at = Instant::now();
        shutdown.request();
        assert!(
            shutdown
                .wait_for_restart_spawns(Duration::from_secs(1))
                .await,
            "shutdown must not wait for a running child process"
        );
        assert!(
            shutdown_at.elapsed() < Duration::from_millis(200),
            "shutdown waited too long on running child: {:?}",
            shutdown_at.elapsed()
        );
        child_handle.join().unwrap().expect("slow child exited 0");

        // 2. Once shutdown is requested, `admit_spawn` refuses both Stop and
        //    Start with the exact existing refusal strings and never spawns.
        let sentinel = dir.path().join("must_not_spawn");
        let start_cmd = vec![
            "/bin/sh".to_string(),
            "-c".to_string(),
            format!("touch '{}'", sentinel.to_string_lossy()),
        ];
        let stop_err = cerud::verbs::restart::run_command_gated(&start_cmd, &mut || {
            gate.admit_spawn(RestartStep::Stop)
        })
        .unwrap_err()
        .to_string();
        assert!(
            stop_err.contains("the host is shutting down; refusing restart"),
            "unexpected Stop refusal: {stop_err}"
        );
        let start_err = cerud::verbs::restart::run_command_gated(&start_cmd, &mut || {
            gate.admit_spawn(RestartStep::Start)
        })
        .unwrap_err()
        .to_string();
        assert!(
            start_err.contains(RESTART_STOPPED_SHUTTING_DOWN),
            "unexpected Start refusal: {start_err}"
        );
        assert!(
            !sentinel.exists(),
            "refused spawn must never launch subprocess"
        );

        // 3. When a spawn guard is actively held inside `Command::spawn()`,
        //    `ShutdownFlag::request()` stays wait-free and
        //    `wait_for_restart_spawns` waits until the guard drops.
        let shutdown2 = Arc::new(crate::host::ShutdownFlag::new());
        let guard = shutdown2
            .try_begin_restart_spawn()
            .expect("admitted before shutdown");
        assert_eq!(shutdown2.active_restart_spawns(), 1);
        shutdown2.request();
        assert!(shutdown2.is_requested());
        assert!(
            shutdown2.try_begin_restart_spawn().is_none(),
            "no new spawn may be admitted after shutdown"
        );
        let shutdown2_bg = Arc::clone(&shutdown2);
        let waiter = tokio::spawn(async move {
            shutdown2_bg
                .wait_for_restart_spawns(Duration::from_secs(2))
                .await
        });
        tokio::time::sleep(Duration::from_millis(20)).await;
        assert!(
            !waiter.is_finished(),
            "wait_for_restart_spawns must wait for an in-progress spawn guard"
        );
        drop(guard);
        assert!(
            waiter.await.unwrap(),
            "wait_for_restart_spawns must settle as soon as spawn guard drops"
        );

        // 4. Spawn error path inside `run_command_gated` releases the
        //    `RestartSpawnGuard` via Drop so the atomic counter returns to 0.
        let shutdown3 = Arc::new(crate::host::ShutdownFlag::new());
        let gate3 = EstopRestartGate::new(lease.clone(), Some(Arc::clone(&shutdown3)));
        let missing_bin = vec!["/nonexistent-cerulion-restart-binary-for-test".to_string()];
        let spawn_err = cerud::verbs::restart::run_command_gated(&missing_bin, &mut || {
            gate3.admit_spawn(RestartStep::Stop)
        });
        assert!(spawn_err.is_err(), "missing binary must fail to spawn");
        assert_eq!(
            shutdown3.active_restart_spawns(),
            0,
            "RestartSpawnGuard must drop on Command::spawn error"
        );
    }

    #[cfg(unix)]
    #[tokio::test]
    async fn daemon_shutdown_gate_waits_for_admitted_spawn_guard_past_old_500ms_bound() {
        use std::sync::Mutex;
        use std::time::Instant;

        let lease = EstopLease::new(Arc::new(Mutex::new(
            cerud::lease::ControlLease::with_default_window(),
        )));
        let gate = crate::act_verbs::DaemonShutdownGate::new(lease);
        let flag = gate.flag();

        // Admit a spawn guard before shutdown and hold it across the old
        // 500 ms bound.
        let guard = flag
            .try_begin_restart_spawn()
            .expect("admitted before shutdown");
        assert_eq!(flag.active_restart_spawns(), 1);

        let gate_bg = gate.clone();
        let signal_task = tokio::spawn(async move { gate_bg.signal_async().await });

        // Wait past the old 500 ms bound and confirm shutdown has NOT
        // continued while the admitted guard is still held.
        tokio::time::sleep(Duration::from_millis(650)).await;
        assert!(
            flag.is_requested(),
            "ShutdownFlag::request must already be visible while waiting"
        );
        assert!(
            !signal_task.is_finished(),
            "shutdown must not continue past spawn settle while an admitted guard is held"
        );
        assert!(
            flag.try_begin_restart_spawn().is_none(),
            "new spawns must be refused once shutdown is requested"
        );

        let released_at = Instant::now();
        drop(guard);
        assert!(
            signal_task.await.unwrap(),
            "signal_async must return true once the admitted guard drops within the 2 s bound"
        );
        assert!(
            released_at.elapsed() < Duration::from_millis(250),
            "shutdown should continue promptly once guard drops, took {:?}",
            released_at.elapsed()
        );
        assert!(
            !gate.spawn_settle_timed_out(),
            "ordered settle must not record a spawn settle timeout"
        );
    }

    #[tokio::test]
    async fn daemon_shutdown_gate_records_spawn_settle_timeout_when_guard_exceeds_bound() {
        use std::sync::Mutex;
        use std::time::Instant;

        let lease = EstopLease::new(Arc::new(Mutex::new(
            cerud::lease::ControlLease::with_default_window(),
        )));
        let gate = crate::act_verbs::DaemonShutdownGate::new(lease);
        let flag = gate.flag();

        let guard = flag
            .try_begin_restart_spawn()
            .expect("admitted before shutdown");
        let short_bound = Duration::from_millis(60);
        let settled = gate
            .signal_async_with_bounds(crate::act_verbs::SHUTDOWN_LOCK_BOUND, short_bound)
            .await;
        assert!(
            !settled,
            "expired spawn settle must return false, not silently claim ordering"
        );
        assert!(
            gate.spawn_settle_timed_out(),
            "expired spawn settle must be recorded in observable gate state"
        );
        assert_eq!(flag.active_restart_spawns(), 1);

        // A second call on the same gate reuses the expired shared deadline
        // rather than waiting another full bound.
        let second_start = Instant::now();
        let settled_again = gate
            .signal_async_with_bounds(
                crate::act_verbs::SHUTDOWN_LOCK_BOUND,
                Duration::from_secs(2),
            )
            .await;
        assert!(!settled_again);
        assert!(
            second_start.elapsed() < Duration::from_millis(50),
            "second signal_async call must reuse the shared spawn deadline, took {:?}",
            second_start.elapsed()
        );

        drop(guard);
        assert_eq!(flag.active_restart_spawns(), 0);
    }
}
