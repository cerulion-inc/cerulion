// SPDX-License-Identifier: AGPL-3.0-only
//! The tool surface: deny by default, a receipt per call, e-stop always.
//!
//! The tools are exactly the manifest's `tools` plus the built-in
//! [`ESTOP_TOOL`] and, under `limits.estop_clear: agent`, the built-in
//! [`ESTOP_CLEAR_TOOL`]. A call runs, in order:
//!
//! 1. Lookup. A name the manifest does not declare is refused and receipted
//!    as `denied`.
//! 2. Argument check against the tool's `input_schema` ([`crate::schema`]),
//!    and a size check of the frame it would publish. A failure is receipted
//!    as `error:invalid_args` or `error:args_too_large`.
//! 3. For a mutating tool: while the e-stop latch is closed the call is
//!    receipted as `denied` and never reaches the graph.
//! 4. For a mutating tool: an `intent` receipt, durable on disk, BEFORE the
//!    call is published. The journal checks the latch again immediately
//!    before publishing.
//! 5. The journaled call and the graph's answer ([`crate::journal`]), then an
//!    `ok` or `error:<class>` receipt.
//!
//! Calls other than `estop` are serialized: one is in flight at a time, in the
//! order they were accepted. `estop` takes no lock a call can hold across an
//! await: it closes the latch first, then writes its receipt and publishes on
//! the journal's urgent queue, ahead of anything waiting.
//!
//! The latch is persisted as a file beside the receipt log
//! (`<receipts>.estop`). A daemon that starts and finds the file starts with
//! the latch closed (so does a file whose presence cannot be read). Under
//! [`Rcp::V1`] with `limits.estop_clear: agent` (the default) `estop_clear`
//! writes an `intent` receipt, deletes the file, opens the latch and journals
//! its own latch-gated frame; deleting the file and restarting the daemon also
//! clears it. Under [`Rcp::V1`] `operator`, `estop_clear` is not listed, a
//! call to it is receipted as `denied`, and deleting the file and restarting
//! the daemon is the only way to clear it. Under [`Rcp::V2`],
//! [`ensure_latch_file`] creates the file at start and `estop_clear` opens
//! only the in-memory latch without deleting the file.
//!
//! `estop` closes the latch first, then takes `latch_io`, closes it again,
//! writes the file and its `intent` receipt, and queues its frame.
//! `estop_clear` writes its `intent`, deletes the file and opens the latch
//! inside `latch_io`. A latch file `estop` could not write, or a receipt
//! either could not write, is logged after the lock is released, by `estop`
//! after its frame is queued. The lock is a std mutex never held across an
//! await, so the receipt log orders engages and clears as they took effect.

use std::fs::File;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex, PoisonError};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use cerud::receipt::{args_digest, Receipt, ReceiptLog, ReceiptOutcome};
use cerud::CerudError;
use rmcp::model::{CallToolResult, ContentBlock, JsonObject, MetaObject, Tool, ToolAnnotations};
use serde_json::{json, Value};

use crate::body::DESCRIBE_ROBOT;
use crate::journal::{Cancel, Journal, JournalError, Stops, MAX_CALL_JSON_BYTES};
use crate::manifest::{EstopClear, SafetyClass, ToolSpec};
use crate::{BodyView, Rcp, RcpdError};

pub(crate) mod arm;

/// The built-in emergency stop tool.
pub const ESTOP_TOOL: &str = "estop";

/// The caller every receipt names.
pub const CALLER: &str = "rcp-agent";

/// The verb a receipt records for a refused name that is not a valid tool
/// name (too long, or outside `[A-Za-z0-9_.-]`).
pub const INVALID_NAME_VERB: &str = "<invalid-tool-name>";

/// The longest `reason` an `estop` call carries into the graph, characters.
pub const ESTOP_REASON_MAX_CHARS: usize = 200;

/// How long `estop` waits for the graph to acknowledge.
const ESTOP_TIMEOUT: Duration = Duration::from_secs(2);

/// Refusal message for a remote or tagged `estop_clear` while a local-clear
/// hold is active after an unreadable `x-cerulion-estop-gen` header.
const ESTOP_HELD_MESSAGE: &str =
    "an estop arrived with a repeated or malformed x-cerulion-estop-gen header; \
     a local estop_clear over stdio or loopback without x-cerulion-estop-gen or \
     x-cerulion-caller is required, or a restart of cerulion-rcpd";

/// The built-in tool that clears the e-stop latch, served under
/// `limits.estop_clear: agent`.
pub const ESTOP_CLEAR_TOOL: &str = "estop_clear";

/// Whether `name` is a valid tool name: 1 to 128 characters from
/// `[A-Za-z0-9_.-]`.
pub fn valid_tool_name(name: &str) -> bool {
    !name.is_empty()
        && name.len() <= 128
        && name
            .bytes()
            .all(|b| b.is_ascii_alphanumeric() || matches!(b, b'_' | b'.' | b'-'))
}

/// The latch file that keeps the e-stop closed across daemon restarts.
pub fn latch_path(receipts: &Path) -> PathBuf {
    let mut name = receipts.as_os_str().to_owned();
    name.push(".estop");
    PathBuf::from(name)
}

/// Ensure `<receipts>.estop` exists on disk, creating and syncing it when
/// absent. An existing file is left untouched. Either way the parent
/// directory is synced before this returns.
///
/// Called under [`Rcp::V2`] after [`ReceiptLock::acquire`] and before
/// [`ToolHost::open`] so every RCP 2 start (and any later RCP 1 start on the
/// same workspace) starts latched.
///
/// # Errors
///
/// [`RcpdError::Receipts`] when the file cannot be checked, created or synced.
pub fn ensure_latch_file(receipts: &Path) -> Result<(), RcpdError> {
    let latch_file = latch_path(receipts);
    let fail = |op: &str, e: std::io::Error| RcpdError::Receipts {
        path: receipts.to_path_buf(),
        reason: format!("cannot {op} latch file {}: {e}", latch_file.display()),
    };
    let exists = latch_file.try_exists().map_err(|e| fail("check", e))?;
    if !exists {
        use std::io::Write;
        let mut file = File::options()
            .create_new(true)
            .write(true)
            .open(&latch_file)
            .map_err(|e| fail("create", e))?;
        file.write_all(b"rcp 2 start\n")
            .and_then(|()| file.sync_all())
            .map_err(|e| fail("sync", e))?;
    }
    // Syncing the file does not persist its directory entry; without the
    // parent's sync a power loss can drop the marker a later RCP 1 start
    // reads to decide whether it starts stopped. An existing marker, such as
    // one an RCP 1 estop wrote without syncing the directory, gets the same
    // directory sync before it is accepted.
    let dir = latch_file
        .parent()
        .filter(|d| !d.as_os_str().is_empty())
        .unwrap_or_else(|| Path::new("."));
    File::open(dir)
        .and_then(|d| d.sync_all())
        .map_err(|e| fail("sync the directory of", e))
}

fn lock_path(receipts: &Path) -> PathBuf {
    let mut name = receipts.as_os_str().to_owned();
    name.push(".lock");
    PathBuf::from(name)
}

/// The exclusive lock on a receipt log, held for a daemon's life. Taken
/// before anything else opens, so a second daemon pointed at the same log
/// stops before it touches the transport or the log.
#[derive(Debug)]
pub struct ReceiptLock {
    /// Never read: the lock lives exactly as long as this open file.
    #[allow(dead_code, reason = "held only to keep the file lock")]
    file: File,
}

impl ReceiptLock {
    /// Create the log's directory and take the lock file beside the log.
    ///
    /// # Errors
    ///
    /// [`RcpdError::Receipts`] when another daemon holds the lock or the lock
    /// file cannot be opened or locked.
    pub fn acquire(receipts: &Path) -> Result<Self, RcpdError> {
        let fail = |reason: String| RcpdError::Receipts {
            path: receipts.to_path_buf(),
            reason,
        };
        if let Some(dir) = receipts.parent().filter(|d| !d.as_os_str().is_empty()) {
            std::fs::create_dir_all(dir).map_err(|e| fail(e.to_string()))?;
        }
        let file = File::options()
            .create(true)
            .truncate(false)
            .write(true)
            .open(lock_path(receipts))
            .map_err(|e| fail(format!("cannot open its lock file: {e}")))?;
        match file.try_lock() {
            Ok(()) => Ok(Self { file }),
            Err(std::fs::TryLockError::WouldBlock) => Err(fail(String::from(
                "another cerulion-rcpd holds this receipt log; give each daemon its own --receipts",
            ))),
            Err(std::fs::TryLockError::Error(e)) => {
                Err(fail(format!("cannot lock its lock file: {e}")))
            }
        }
    }
}

/// A handle that appends to the daemon's one receipt log, so every writer
/// (tool calls and eye answers) extends the same hash chain.
#[derive(Clone)]
pub struct ReceiptSink(Arc<Mutex<ReceiptLog>>);

impl std::fmt::Debug for ReceiptSink {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("ReceiptSink")
    }
}

impl ReceiptSink {
    /// Open the log at `path` on its own, for a writer with no tool host.
    ///
    /// # Errors
    ///
    /// [`RcpdError::Receipts`] when the log cannot be opened.
    pub fn open(path: &Path) -> Result<Self, RcpdError> {
        ReceiptLog::open(path)
            .map(|log| Self(Arc::new(Mutex::new(log))))
            .map_err(|e| RcpdError::Receipts {
                path: path.to_path_buf(),
                reason: e.to_string(),
            })
    }

    /// Arm the next receipt append to fail at its `sync_data`, as a full disk
    /// would.
    #[cfg(feature = "test-helpers")]
    #[doc(hidden)]
    pub fn fail_next_sync_for_test(&self) {
        self.0
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .fail_next_sync_for_test();
    }

    /// Append one receipt, durable before this returns; `None` (logged) when
    /// it could not be written.
    pub fn record(
        &self,
        caller: &str,
        verb: &str,
        digest: &str,
        outcome: ReceiptOutcome,
    ) -> Option<Receipt> {
        self.record_with_fencing_token(caller, verb, digest, outcome, None)
    }

    /// Append one receipt carrying an optional control-lease `fencing_token`,
    /// durable before this returns; `None` (logged) when it could not be written.
    pub fn record_with_fencing_token(
        &self,
        caller: &str,
        verb: &str,
        digest: &str,
        outcome: ReceiptOutcome,
        fencing_token: Option<u64>,
    ) -> Option<Receipt> {
        match self.try_record_with_fencing_token(caller, verb, digest, outcome, fencing_token) {
            Ok(receipt) => Some(receipt),
            Err(e) => {
                log_receipt_not_written(verb, &e);
                None
            }
        }
    }

    /// [`ReceiptSink::record`] without the log line: the error is returned
    /// after the log's lock is released.
    fn try_record(
        &self,
        caller: &str,
        verb: &str,
        digest: &str,
        outcome: ReceiptOutcome,
    ) -> Result<Receipt, CerudError> {
        self.try_record_with_fencing_token(caller, verb, digest, outcome, None)
    }

    /// [`ReceiptSink::record_with_fencing_token`] without the log line.
    fn try_record_with_fencing_token(
        &self,
        caller: &str,
        verb: &str,
        digest: &str,
        outcome: ReceiptOutcome,
        fencing_token: Option<u64>,
    ) -> Result<Receipt, CerudError> {
        self.0
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .record_with_fencing_token(caller, verb, digest, outcome, fencing_token)
    }
}

/// The error line for a receipt that was not written.
fn log_receipt_not_written(verb: &str, error: &CerudError) {
    tracing::error!(verb, error = %error, "receipt not written");
}

/// What `engage_latch` did inside `latch_io`: the `intent` receipt or why it
/// was not written, why the latch file was not written, and the future that
/// waits for the graph's answer to the queued frame.
#[must_use = "its failed writes are logged by `Engaged::log_failures`"]
struct Engaged<F> {
    intent: Result<Receipt, CerudError>,
    /// `None` when the file was written or already existed.
    latch_file_error: Option<std::io::Error>,
    answer: F,
}

impl<F> Engaged<F> {
    /// Log the latch file at `latch_file` if it was not written, then the
    /// `intent` receipt if it was not; return the intent and the answer's
    /// future.
    fn log_failures(self, latch_file: &Path) -> (Option<Receipt>, F) {
        if let Some(e) = &self.latch_file_error {
            tracing::error!(
                error = %e,
                latch = %latch_file.display(),
                "latch file not written; the e-stop will not survive a restart"
            );
        }
        let intent = match self.intent {
            Ok(receipt) => Some(receipt),
            Err(e) => {
                log_receipt_not_written(ESTOP_TOOL, &e);
                None
            }
        };
        (intent, self.answer)
    }
}

/// What `open_latch` did inside `latch_io`: the intent and whether the latch
/// was closed, or the refusal to return, and why a receipt was not written.
#[must_use = "its failed receipt is logged by `Opened::log_failure`"]
struct Opened {
    result: Result<(Receipt, bool), CallToolResult>,
    receipt_error: Option<CerudError>,
}

impl Opened {
    /// The refusal `refuse` builds, given the receipt `written` holds if its
    /// write succeeded; a failed write's error is carried in `receipt_error`.
    fn refused(
        written: Result<Receipt, CerudError>,
        refuse: impl FnOnce(Option<&Receipt>) -> CallToolResult,
    ) -> Self {
        let result = Err(refuse(written.as_ref().ok()));
        Self {
            result,
            receipt_error: written.err(),
        }
    }

    /// The opened latch: the intent and whether the latch was closed.
    fn cleared(intent: Receipt, was_estopped: bool) -> Self {
        Self {
            result: Ok((intent, was_estopped)),
            receipt_error: None,
        }
    }

    /// Log the receipt that was not written, if any; return the result.
    fn log_failure(self) -> Result<(Receipt, bool), CallToolResult> {
        if let Some(e) = &self.receipt_error {
            log_receipt_not_written(ESTOP_CLEAR_TOOL, e);
        }
        self.result
    }
}

/// High-water marks for epoch-scoped remote e-stop generations from
/// `cerulion-remoted`, guarded by `ToolHost::remote_gen` (never held across
/// disk or receipt I/O).
#[derive(Debug, Default, Clone, Copy)]
struct RemoteEstopEpoch {
    epoch: u64,
    max_engage_seq: u64,
    cleared_through_seq: u64,
}

/// High-water marks for control-lease fencing tokens accepted by `ToolHost`.
/// Guarded by `ToolHost::fencing_state` (never held across `.await` or disk I/O).
#[derive(Debug, Default, Clone, Copy)]
struct FencingHighWater {
    /// Highest monotonic fencing token observed on an admitted mutating call
    /// or lease-free clear generation.
    max_fencing_token: u64,
    /// Highest fencing token generation at which lease-free admission ran; any
    /// delayed `Active` call with `fencing_token <= cleared_through_token` is
    /// rejected as stale.
    cleared_through_token: u64,
}

type CallLockWaitHook = Arc<dyn Fn(&str) + Send + Sync>;

/// The tools, the receipt log, the e-stop latch and the journal.
pub struct ToolHost {
    tools: Vec<ToolSpec>,
    journal: Journal,
    latch: Arc<AtomicBool>,
    latch_file: PathBuf,
    receipts: ReceiptSink,
    /// Serializes calls other than `estop`.
    call_lock: tokio::sync::Mutex<()>,
    /// Who clears the latch.
    estop_clear: EstopClear,
    /// Which RCP version this host serves.
    rcp: Rcp,
    body: Option<Arc<BodyView>>,
    /// Held while the latch file, intent receipt, and journal urgent queue
    /// change together. Never blocks a fresh `estop` from closing `latch`.
    latch_io: Mutex<()>,
    /// The stop counters; a clear refuses when `engages` moved between the
    /// clear's request and the clear taking effect.
    stops: Arc<Stops>,
    /// Fast in-memory lock for remote generation ordering and immediate latch
    /// admission. Lock order when both locks are taken is strictly
    /// `latch_io` then `remote_gen`.
    remote_gen: Mutex<RemoteEstopEpoch>,
    /// Nonzero, and changed by each `estop` that carried an unreadable
    /// generation. While nonzero, only a clear with neither a generation nor
    /// a remote caller is admitted; that clear resets it once it has
    /// succeeded. It is bumped without a lock, before `engages`, and a clear
    /// reads it after `engages`. Kept apart from `RemoteEstopEpoch` so an
    /// epoch switch preserves it.
    needs_local_clear: AtomicU64,
    /// Monotonic high-water marks for control-lease fencing tokens and
    /// lease-free clear generations accepted for mutating calls.
    fencing_state: Mutex<FencingHighWater>,
    /// Optional deterministic monotonic nanosecond clock for queue-TTL tests.
    /// Production leaves this `None` and reads `std::time::Instant::now()`.
    lease_clock_ns: Option<Arc<AtomicU64>>,
    /// Optional test hook fired immediately before awaiting `call_lock`.
    on_call_lock_wait: Option<CallLockWaitHook>,
    /// The high bits of every `call_id`: the start time's low 20 bits of
    /// milliseconds, so an answer meant for an earlier daemon does not match a
    /// call of this one unless the two started a multiple of about 17 minutes
    /// apart to the millisecond.
    call_epoch: u64,
    next_call: AtomicU64,
    /// Held for the daemon's life.
    _log_lock: ReceiptLock,
}

impl std::fmt::Debug for ToolHost {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("ToolHost")
            .field("tools", &self.tools.len())
            .field("estopped", &self.latch.load(Ordering::SeqCst))
            .finish_non_exhaustive()
    }
}

fn receipt_json(receipt: &Receipt) -> Value {
    json!({ "seq": receipt.seq, "hash": receipt.entry_hash, "prev": receipt.prev_hash })
}

fn with_receipt(mut result: CallToolResult, receipt: Option<&Receipt>) -> CallToolResult {
    result.meta = Some(MetaObject(JsonObject::from_iter([(
        "receipt".into(),
        json!(receipt.map(receipt_json)),
    )])));
    result
}

fn receipted_read(value: Value, receipt: Option<&Receipt>) -> CallToolResult {
    with_receipt(
        CallToolResult::success(vec![ContentBlock::text(value.to_string())]),
        receipt,
    )
}

fn refusal(code: &str, message: &str, receipt: Option<&Receipt>, extra: Value) -> CallToolResult {
    let mut body = json!({
        "error": { "code": code, "message": message },
        "receipt": receipt.map(receipt_json),
    });
    if let (Some(body), Value::Object(extra)) = (body.as_object_mut(), extra) {
        body.extend(extra);
    }
    CallToolResult::error(vec![ContentBlock::text(body.to_string())])
}

/// Write `text` to `path` and sync it to disk before returning.
fn write_synced(path: &Path, text: &str) -> std::io::Result<()> {
    use std::io::Write;
    let mut file = File::create(path)?;
    file.write_all(text.as_bytes())?;
    file.sync_all()
}

fn journal_class(error: &JournalError) -> &'static str {
    match error {
        JournalError::Timeout { .. } => "timeout",
        JournalError::Publish { .. } => "publish_failed",
        JournalError::Estopped => "estopped",
        JournalError::SourceStale => "source_stale",
        JournalError::Cancelled => "cancelled",
        JournalError::Overtaken => "estop_overtaken",
        JournalError::Stopped => "journal_stopped",
    }
}

fn estop_schema() -> Value {
    json!({
        "type": "object",
        "properties": {
            "reason": {
                "type": "string",
                "maxLength": ESTOP_REASON_MAX_CHARS,
                "description": "Why the robot is being stopped."
            }
        },
        "additionalProperties": false
    })
}

/// The MCP annotations for a safety class: `read` is `readOnlyHint`,
/// `irreversible` is `destructiveHint`, and every class says it acts on the
/// robot alone (`openWorldHint: false`).
pub fn safety_annotations(class: SafetyClass) -> ToolAnnotations {
    ToolAnnotations::new()
        .read_only(class == SafetyClass::Read)
        .destructive(class == SafetyClass::Irreversible)
        .open_world(false)
}

/// `estop` and `estop_clear`: idempotent, closed world, not destructive; the
/// `estop_clear` listing sets `destructiveHint` on top.
fn builtin_annotations() -> ToolAnnotations {
    ToolAnnotations::new()
        .read_only(false)
        .destructive(false)
        .idempotent(true)
        .open_world(false)
}

/// One manifest tool as `tools/list` serves it: the description ends with
/// its safety class, and the annotations carry it.
fn manifest_tool(spec: &ToolSpec) -> Tool {
    let schema = spec.input_schema.as_object().cloned().unwrap_or_default();
    Tool::new(
        spec.name.clone(),
        format!(
            "{} (safety class: {})",
            spec.description.trim_end(),
            spec.safety_class.as_str()
        ),
        Arc::new(schema),
    )
    .annotate(safety_annotations(spec.safety_class))
}

impl ToolHost {
    /// Open the receipt log at `receipts`, whose `lock` the caller holds, read
    /// the persisted e-stop latch, and serve `tools` over `journal`. `latch`
    /// must be the one the journal checks.
    ///
    /// # Errors
    ///
    /// [`RcpdError::Receipts`] when the log cannot be opened.
    pub fn open(
        tools: Vec<ToolSpec>,
        journal: Journal,
        latch: Arc<AtomicBool>,
        receipts: &Path,
        lock: ReceiptLock,
    ) -> Result<Self, RcpdError> {
        let fail = |reason: String| RcpdError::Receipts {
            path: receipts.to_path_buf(),
            reason,
        };
        let log = ReceiptLog::open(receipts).map_err(|e| fail(e.to_string()))?;
        let latch_file = latch_path(receipts);
        // A file whose presence cannot be read counts as present.
        if !matches!(latch_file.try_exists(), Ok(false)) {
            latch.store(true, Ordering::SeqCst);
            tracing::error!(
                latch = %latch_file.display(),
                "the e-stop latch file exists: starting with the e-stop engaged"
            );
        }
        let call_epoch = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map_or(0, |d| (d.as_millis() & 0xF_FFFF) as u64);
        Ok(Self {
            tools,
            journal,
            latch,
            latch_file,
            receipts: ReceiptSink(Arc::new(Mutex::new(log))),
            call_lock: tokio::sync::Mutex::new(()),
            estop_clear: EstopClear::Agent,
            rcp: Rcp::V1,
            body: None,
            latch_io: Mutex::new(()),
            stops: Arc::default(),
            remote_gen: Mutex::new(RemoteEstopEpoch::default()),
            needs_local_clear: AtomicU64::new(0),
            fencing_state: Mutex::new(FencingHighWater::default()),
            lease_clock_ns: None,
            on_call_lock_wait: None,
            call_epoch,
            next_call: AtomicU64::new(1),
            _log_lock: lock,
        })
    }

    /// Inject a deterministic monotonic nanosecond clock for queued-call
    /// lease TTL tests. Production leaves this unset and uses `Instant`.
    #[doc(hidden)]
    #[must_use]
    pub fn with_lease_clock_for_test(mut self, clock_ns: Arc<AtomicU64>) -> Self {
        self.lease_clock_ns = Some(clock_ns);
        self
    }

    /// Register a test callback fired immediately before a tool call awaits
    /// `call_lock`, so tests can synchronize queued calls without sleeping.
    #[doc(hidden)]
    #[must_use]
    pub fn with_on_call_lock_wait_for_test(
        mut self,
        hook: impl Fn(&str) + Send + Sync + 'static,
    ) -> Self {
        self.on_call_lock_wait = Some(Arc::new(hook));
        self
    }

    /// Record the monotonic arrival timestamp for an incoming HTTP tool call.
    pub(crate) fn stamp_arrival(&self) -> crate::caller::ArrivalTime {
        match &self.lease_clock_ns {
            Some(clk) => crate::caller::ArrivalTime::FixedNs(clk.load(Ordering::SeqCst)),
            None => crate::caller::ArrivalTime::Instant(std::time::Instant::now()),
        }
    }

    fn elapsed_since_arrival(&self, arrival: crate::caller::ArrivalTime) -> Duration {
        match arrival {
            crate::caller::ArrivalTime::Instant(at) => at.elapsed(),
            crate::caller::ArrivalTime::FixedNs(start_ns) => {
                let now_ns = self
                    .lease_clock_ns
                    .as_ref()
                    .map_or(start_ns, |clk| clk.load(Ordering::SeqCst));
                Duration::from_nanos(now_ns.saturating_sub(start_ns))
            }
        }
    }

    /// Set who clears the e-stop latch (`limits.estop_clear`). A host built
    /// without this call serves [`EstopClear::Agent`].
    #[must_use]
    pub fn with_estop_clear(mut self, estop_clear: EstopClear) -> Self {
        self.estop_clear = estop_clear;
        self
    }

    /// Set which RCP version this host serves. A host built without this call
    /// serves [`Rcp::V1`]. Under [`Rcp::V2`] the in-memory latch starts closed.
    #[must_use]
    pub fn with_rcp(mut self, rcp: Rcp) -> Self {
        self.rcp = rcp;
        if rcp.is_v2() {
            self.latch.store(true, Ordering::SeqCst);
        }
        self
    }

    /// Which RCP version this host serves.
    pub fn rcp(&self) -> Rcp {
        self.rcp
    }

    /// Attach the Body loaded from the manifest.
    #[must_use]
    pub fn with_body(mut self, body: Option<Arc<BodyView>>) -> Self {
        self.body = body;
        self
    }

    /// The shared Body, exposed only under RCP 2.
    pub fn body(&self) -> Option<&BodyView> {
        self.body.as_deref().filter(|_| self.rcp.is_v2())
    }

    /// The arm Body when the host also has a driver to serve its tools.
    fn arm_body(&self) -> Option<&BodyView> {
        self.body()
            .filter(|body| body.is_arm() && self.journal.has_driver())
    }

    /// The handle for state reads.
    pub fn journal(&self) -> &Journal {
        &self.journal
    }

    /// Whether the e-stop latch is closed.
    pub fn estopped(&self) -> bool {
        self.latch.load(Ordering::SeqCst)
    }

    /// Highest control-lease fencing token accepted by this host for a
    /// mutating call (0 before any fenced mutating call has been admitted).
    pub fn max_fencing_token(&self) -> u64 {
        self.fencing_state
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .max_fencing_token
    }

    /// A fresh `call_id`: the start epoch's 20 bits above a 32-bit counter,
    /// which keeps every id below 2^52, exact as a JSON double.
    fn next_call_id(&self) -> u64 {
        let counter = self.next_call.fetch_add(1, Ordering::Relaxed) & 0xFFFF_FFFF;
        (self.call_epoch << 32) | counter
    }

    fn record(&self, verb: &str, digest: &str, outcome: ReceiptOutcome) -> Option<Receipt> {
        let fencing_token = crate::caller::lease_context().map(|ctx| ctx.fencing_token);
        self.receipts.record_with_fencing_token(
            &crate::caller::current(),
            verb,
            digest,
            outcome,
            fencing_token,
        )
    }

    /// A handle on this host's receipt log for other writers.
    pub fn receipt_sink(&self) -> ReceiptSink {
        self.receipts.clone()
    }

    /// `tools/list`: the manifest's tools, then `estop`, then `estop_clear`
    /// under `limits.estop_clear: agent`, then `describe_robot` if a Body is served.
    pub fn list(&self) -> Vec<Tool> {
        let mut out: Vec<Tool> = self.tools.iter().map(manifest_tool).collect();
        let estop = estop_schema().as_object().cloned().unwrap_or_default();
        out.push(
            Tool::new(
                ESTOP_TOOL,
                match self.estop_clear {
                    EstopClear::Agent => {
                        "Stop the robot now. The latch closes before anything waits, never behind a \
                     call in flight; every later motion call is refused until estop_clear is \
                     called or an operator clears the latch."
                    }
                    EstopClear::Operator => {
                        "Stop the robot now. The latch closes before anything waits, never behind a \
                     call in flight; every later motion call is refused until an operator \
                     clears the latch."
                    }
                },
                Arc::new(estop),
            )
            .annotate(builtin_annotations()),
        );
        if self.estop_clear == EstopClear::Agent {
            out.push(
                Tool::new(
                    ESTOP_CLEAR_TOOL,
                    "Clear the e-stop latch so motion calls run again. Waits behind a call in \
                     flight; the graph is told with its own journaled frame.",
                    Arc::new(estop_schema().as_object().cloned().unwrap_or_default()),
                )
                .annotate(builtin_annotations().destructive(true)),
            );
        }
        if self.body().is_some() {
            let schema = json!({"type":"object","properties":{},"additionalProperties":false});
            out.push(
                Tool::new(
                    DESCRIBE_ROBOT,
                    "Read the declared Robot card and URDF as a Body document.",
                    Arc::new(schema.as_object().cloned().unwrap_or_default()),
                )
                .annotate(safety_annotations(SafetyClass::Read).idempotent(true)),
            );
        }
        if self.arm_body().is_some() {
            out.extend(arm::catalog());
        }
        out
    }

    /// `tools/call` from MCP. An arm command, a driver `estop_clear` or a
    /// driver `estop` runs on its own task. `client_cancelled` (read before
    /// the command is queued and again when the journal takes it) and a
    /// dropped request cancel an arm command or a clear only while it is not
    /// yet dispatched; a driver `estop` never reads them and always publishes.
    pub(crate) async fn call_mcp(
        self: &Arc<Self>,
        name: String,
        args: Option<JsonObject>,
        client_cancelled: impl Fn() -> bool + Send + Sync + 'static,
    ) -> CallToolResult {
        let driver = self.rcp.is_v2() && self.journal.has_driver();
        let urgent_stop = name == ESTOP_TOOL && driver;
        let driver_clear = name == ESTOP_CLEAR_TOOL && driver;
        let arm_motion = name == arm::HOLD && self.arm_body().is_some();
        if !urgent_stop && !driver_clear && !arm_motion {
            return self.call(&name, args).await;
        }
        let scope = crate::caller::ScopeSnapshot::capture();
        let estop_admission = urgent_stop.then(|| {
            let remote_gen = crate::caller::estop_gen();
            let admitted = self.admit_estop(remote_gen);
            (remote_gen, admitted)
        });
        let clear_seen = driver_clear.then(|| self.stops.engages.load(Ordering::SeqCst));
        let cancel_on_drop = arm::CancelOnDrop::new(client_cancelled);
        let cancel = cancel_on_drop.cancel();
        let host = self.clone();
        let worker = async move {
            let call = async {
                let args = args.unwrap_or_default();
                if let Some((remote_gen, admitted)) = estop_admission {
                    host.estop_after_admit(&args, remote_gen, admitted).await
                } else if driver_clear {
                    host.estop_clear_with_seen(&args, Some(cancel), clear_seen)
                        .await
                } else {
                    host.arm_call(&name, args, Some(cancel)).await
                }
            };
            scope.run(call).await
        };
        tokio::spawn(worker).await.unwrap_or_else(|error| {
            refusal("journal_stopped", &error.to_string(), None, Value::Null)
        })
    }

    /// `tools/call`.
    pub async fn call(&self, name: &str, args: Option<JsonObject>) -> CallToolResult {
        let args = args.unwrap_or_default();
        if name == ESTOP_TOOL {
            return self.estop(&args).await;
        }
        if name == ESTOP_CLEAR_TOOL {
            return self.estop_clear(&args, None).await;
        }
        if self.arm_body().is_some() && matches!(name, arm::HOLD | arm::STATE) {
            return self.arm_call(name, args, None).await;
        }
        let args_value = Value::Object(args.clone());
        let digest = args_digest(&args_value);
        if let (DESCRIBE_ROBOT, Some(body)) = (name, self.body()) {
            if !args.is_empty() {
                let receipt =
                    self.record(name, &digest, ReceiptOutcome::Error("invalid_args".into()));
                return refusal(
                    "invalid_args",
                    "describe_robot takes no arguments",
                    receipt.as_ref(),
                    Value::Null,
                );
            }
            let receipt = self.record(name, &digest, ReceiptOutcome::Ok);
            return receipted_read(body.body_json(), receipt.as_ref());
        }
        let Some(spec) = self.tools.iter().find(|t| t.name == name) else {
            let verb = if valid_tool_name(name) {
                name
            } else {
                INVALID_NAME_VERB
            };
            let receipt = self.record(verb, &digest, ReceiptOutcome::Denied);
            return refusal(
                "not_in_manifest",
                match (self.body().is_some(), self.estop_clear) {
                    (true, _) => "no such tool: see tools/list for available tools",
                    (false, EstopClear::Agent) => {
                        "no such tool: only the manifest's tools, estop and estop_clear exist"
                    }
                    (false, EstopClear::Operator) => {
                        "no such tool: only the manifest's tools and estop exist"
                    }
                },
                receipt.as_ref(),
                Value::Null,
            );
        };
        let class = json!({ "safety_class": spec.safety_class.as_str() });
        if self.body().is_some() && spec.safety_class.is_mutating() {
            let receipt = self.record(name, &digest, ReceiptOutcome::Denied);
            return refusal(
                "limits_missing",
                "the manifest tool has no binding to the Body limits",
                receipt.as_ref(),
                class,
            );
        }
        if let Err(reason) = crate::schema::validate(&spec.input_schema, &args) {
            let receipt = self.record(name, &digest, ReceiptOutcome::Error("invalid_args".into()));
            return refusal("invalid_args", &reason, receipt.as_ref(), class);
        }
        let remote_scope = if crate::caller::remote().is_some() {
            match self.journal.remote_scope() {
                Ok(scope) => scope,
                Err(error) => {
                    let receipt = self.record(name, &digest, ReceiptOutcome::Denied);
                    return refusal("local_only", &error.to_string(), receipt.as_ref(), class);
                }
            }
        } else {
            Vec::new()
        };
        if let Some(hook) = &self.on_call_lock_wait {
            hook(name);
        }
        let _serial = self.call_lock.lock().await;
        let call_id = self.next_call_id();
        let frame = Journal::frame(call_id, name, &args_value);
        if frame.len() > MAX_CALL_JSON_BYTES {
            let receipt = self.record(
                name,
                &digest,
                ReceiptOutcome::Error("args_too_large".into()),
            );
            return refusal(
                "args_too_large",
                &format!(
                    "the call serializes to {} bytes; the limit is {MAX_CALL_JSON_BYTES}",
                    frame.len()
                ),
                receipt.as_ref(),
                class,
            );
        }
        let mutating = spec.safety_class.is_mutating();
        if mutating && self.estopped() {
            let receipt = self.record(name, &digest, ReceiptOutcome::Denied);
            let message = match (self.rcp, self.estop_clear) {
                (Rcp::V1, EstopClear::Agent) => {
                    "the e-stop is engaged; call estop_clear, or delete the latch file and \
                     restart cerulion-rcpd"
                }
                (Rcp::V1, EstopClear::Operator) => {
                    "the e-stop is engaged; an operator must delete the latch file and restart \
                     cerulion-rcpd"
                }
                (Rcp::V2, EstopClear::Agent) => "the e-stop is engaged; call estop_clear",
                (Rcp::V2, EstopClear::Operator) => {
                    "the e-stop is engaged; an operator must clear the e-stop"
                }
            };
            return refusal("estopped", message, receipt.as_ref(), class);
        }
        let lease_directive = crate::caller::lease_directive();
        if mutating {
            let state = *self
                .fencing_state
                .lock()
                .unwrap_or_else(PoisonError::into_inner);
            match &lease_directive {
                Some(crate::caller::LeaseDirective::Blocked { reason }) => {
                    let receipt = self.record(name, &digest, ReceiptOutcome::Denied);
                    let code = if reason.starts_with("lease_held") {
                        "lease_held"
                    } else if reason == "lease_required" {
                        "lease_required"
                    } else if reason == "lease_expired" {
                        "lease_expired"
                    } else if reason == "lease_changed" {
                        "stale_fencing_token"
                    } else {
                        "lease_error"
                    };
                    return refusal(
                        code,
                        &format!("control lease refused mutating tool '{name}': {reason}"),
                        receipt.as_ref(),
                        json!({
                            "safety_class": spec.safety_class.as_str(),
                            "reason": reason,
                        }),
                    );
                }
                Some(crate::caller::LeaseDirective::Clear { high_water_token }) => {
                    if *high_water_token < state.max_fencing_token {
                        let receipt = self.record(name, &digest, ReceiptOutcome::Denied);
                        return refusal(
                            "stale_fencing_token",
                            &format!(
                                "lease-free generation {high_water_token} is stale (current \
                                 high-water mark is {})",
                                state.max_fencing_token
                            ),
                            receipt.as_ref(),
                            json!({
                                "safety_class": spec.safety_class.as_str(),
                                "current_fencing_token": state.max_fencing_token,
                            }),
                        );
                    }
                }
                Some(crate::caller::LeaseDirective::Active(ctx)) => {
                    if ctx.fencing_token < state.max_fencing_token
                        || ctx.fencing_token <= state.cleared_through_token
                    {
                        let receipt = self.record(name, &digest, ReceiptOutcome::Denied);
                        return refusal(
                            "stale_fencing_token",
                            &format!(
                                "fencing token {} is stale (current high-water mark is {})",
                                ctx.fencing_token, state.max_fencing_token
                            ),
                            receipt.as_ref(),
                            json!({
                                "safety_class": spec.safety_class.as_str(),
                                "fencing_token": ctx.fencing_token,
                                "current_fencing_token": state.max_fencing_token,
                            }),
                        );
                    }
                    if let (Some(rem_ms), Some(received_at)) = (ctx.remaining_ms, ctx.received_at) {
                        if self.elapsed_since_arrival(received_at) >= Duration::from_millis(rem_ms)
                        {
                            let receipt = self.record(name, &digest, ReceiptOutcome::Denied);
                            return refusal(
                                "lease_expired",
                                &format!(
                                    "control lease '{}' (fencing token {}) expired while queued \
                                     before execution",
                                    ctx.lease_id, ctx.fencing_token
                                ),
                                receipt.as_ref(),
                                json!({
                                    "safety_class": spec.safety_class.as_str(),
                                    "lease_id": ctx.lease_id,
                                    "fencing_token": ctx.fencing_token,
                                }),
                            );
                        }
                    }
                }
                None if state.max_fencing_token > 0 => {
                    let receipt = self.record(name, &digest, ReceiptOutcome::Denied);
                    return refusal(
                        "stale_fencing_token",
                        &format!(
                            "missing control-lease fencing token (current high-water mark is {})",
                            state.max_fencing_token
                        ),
                        receipt.as_ref(),
                        json!({
                            "safety_class": spec.safety_class.as_str(),
                            "current_fencing_token": state.max_fencing_token,
                        }),
                    );
                }
                None => {}
            }
        }
        // A mutating call's intent is on disk before the call is published.
        let intent = if mutating {
            match self.record(name, &digest, ReceiptOutcome::Intent) {
                Some(receipt) => {
                    match &lease_directive {
                        Some(crate::caller::LeaseDirective::Active(ctx)) => {
                            let mut state = self
                                .fencing_state
                                .lock()
                                .unwrap_or_else(PoisonError::into_inner);
                            state.max_fencing_token =
                                state.max_fencing_token.max(ctx.fencing_token);
                        }
                        Some(crate::caller::LeaseDirective::Clear { high_water_token }) => {
                            let mut state = self
                                .fencing_state
                                .lock()
                                .unwrap_or_else(PoisonError::into_inner);
                            state.max_fencing_token =
                                state.max_fencing_token.max(*high_water_token);
                            state.cleared_through_token =
                                state.cleared_through_token.max(*high_water_token);
                        }
                        _ => {}
                    }
                    Some(receipt)
                }
                None => {
                    return refusal(
                        "receipt_failed",
                        "the call was not published: its receipt could not be written",
                        None,
                        class,
                    );
                }
            }
        } else {
            None
        };
        let timeout = Duration::from_millis(spec.timeout_ms);
        let answer = self
            .journal
            .call_with_scope(call_id, frame, timeout, mutating, remote_scope)
            .await;
        let outcome = match &answer {
            Ok(_) => ReceiptOutcome::Ok,
            Err(e) => ReceiptOutcome::Error(journal_class(e).to_string()),
        };
        let closing = self.record(name, &digest, outcome);
        let receipt = intent.or(closing);
        match answer {
            Ok(result) => {
                let body = json!({
                    "call_id": call_id,
                    "receipt": receipt.as_ref().map(receipt_json),
                    "result": result,
                    "safety_class": spec.safety_class.as_str(),
                });
                CallToolResult::success(vec![ContentBlock::text(body.to_string())])
            }
            Err(e) => {
                // A timed-out call was published; the graph may still act on it.
                let extra = match e {
                    JournalError::Timeout { .. } => json!({
                        "may_have_executed": true,
                        "safety_class": spec.safety_class.as_str(),
                    }),
                    _ => class,
                };
                refusal(journal_class(&e), &e.to_string(), receipt.as_ref(), extra)
            }
        }
    }

    /// Fast in-memory e-stop admission that runs before any disk I/O or
    /// `latch_io` contention. Returns `true` after bumping `engages` and
    /// closing `latch`, or `false` when a tagged remote engage was already
    /// superseded by a newer clear in the same epoch.
    fn admit_estop(&self, remote_gen: Option<crate::caller::EstopGeneration>) -> bool {
        if let Some(generation) = remote_gen {
            let mut state = self
                .remote_gen
                .lock()
                .unwrap_or_else(PoisonError::into_inner);
            if state.epoch == generation.epoch && generation.seq <= state.cleared_through_seq {
                return false;
            }
            if state.epoch != generation.epoch {
                *state = RemoteEstopEpoch {
                    epoch: generation.epoch,
                    max_engage_seq: generation.seq,
                    cleared_through_seq: 0,
                };
            } else {
                state.max_engage_seq = state.max_engage_seq.max(generation.seq);
            }
            self.stops.engages.fetch_add(1, Ordering::SeqCst);
            self.latch.store(true, Ordering::SeqCst);
            true
        } else {
            self.require_local_clear_if_unreadable();
            // Count the engage, then close the latch, before anything that can
            // fail or wait.
            self.stops.engages.fetch_add(1, Ordering::SeqCst);
            self.latch.store(true, Ordering::SeqCst);
            true
        }
    }

    /// When the `estop` in scope carried an unreadable generation, require a
    /// local clear.
    fn require_local_clear_if_unreadable(&self) {
        if crate::caller::unreadable_estop_gen() {
            self.needs_local_clear.fetch_add(1, Ordering::SeqCst);
        }
    }

    fn superseded_estop_refusal(&self, digest: &str) -> CallToolResult {
        let receipt = self.receipts.try_record(
            &crate::caller::current(),
            ESTOP_TOOL,
            digest,
            ReceiptOutcome::Error(String::from("estop_superseded")),
        );
        let estopped = self.estopped();
        if let Err(err) = &receipt {
            log_receipt_not_written(ESTOP_TOOL, err);
        }
        refusal(
            "estop_superseded",
            "this e-stop was superseded by a newer clear-estop",
            receipt.as_ref().ok(),
            json!({ "estopped": estopped }),
        )
    }

    async fn estop(&self, args: &JsonObject) -> CallToolResult {
        let remote_gen = crate::caller::estop_gen();
        // Close the latch immediately (before waiting on `latch_io`, receipts,
        // or files) for every untagged or fresh tagged e-stop.
        let admitted = self.admit_estop(remote_gen);
        self.estop_after_admit(args, remote_gen, admitted).await
    }

    async fn estop_after_admit(
        &self,
        args: &JsonObject,
        remote_gen: Option<crate::caller::EstopGeneration>,
        admitted: bool,
    ) -> CallToolResult {
        let reason = reason_arg(args);
        let clean = json!({ "reason": reason });
        let digest = args_digest(&clean);
        if !admitted {
            return self.superseded_estop_refusal(&digest);
        }
        if self.rcp.is_v2() && self.journal.has_driver() {
            return self.driver_estop(reason, remote_gen).await;
        }
        let call_id = self.next_call_id();
        let frame = if self.rcp.is_v2() {
            arm::command_frame(
                call_id,
                cerulion_rcp::Command::Estop {
                    reason: reason.clone(),
                    stop_generation: Some(self.stops.engages.load(Ordering::SeqCst)),
                },
            )
            .expect("an e-stop reason and generation can be serialized")
        } else {
            Journal::frame(call_id, ESTOP_TOOL, &clean)
        };
        // `engage_latch_io` returns with the frame queued and `latch_io`
        // released; its failed writes are logged after that. If a matching
        // clear committed in the gap between `admit_estop` and `latch_io`,
        // `engage_latch_io` avoids re-latching rcpd.
        let engaged = match self.engage_latch_io(&reason, &digest, call_id, frame, remote_gen) {
            Ok(engaged) => engaged,
            Err(superseded) => return superseded,
        };
        let (intent, answer) = engaged.log_failures(&self.latch_file);
        tracing::warn!(reason = %reason, "e-stop engaged");
        let answer = answer.await;
        let (result, graph_error) = match answer {
            Ok(result) => {
                self.record(ESTOP_TOOL, &digest, ReceiptOutcome::Ok);
                (result, None)
            }
            Err(e) => {
                self.record(
                    ESTOP_TOOL,
                    &digest,
                    ReceiptOutcome::Error(String::from("graph_unacknowledged")),
                );
                (Value::Null, Some(e.to_string()))
            }
        };
        // Not an error either way: the latch is closed and every later motion
        // call is refused, whether or not the graph answered.
        let body = json!({
            "call_id": call_id,
            "estopped": true,
            "graph_acknowledged": graph_error.is_none(),
            "graph_error": graph_error,
            "receipt": intent.as_ref().map(receipt_json),
            "result": result,
        });
        CallToolResult::success(vec![ContentBlock::text(body.to_string())])
    }

    #[cfg(test)]
    fn engage_latch(
        &self,
        reason: &str,
        digest: &str,
        call_id: u64,
        frame: String,
    ) -> Engaged<impl std::future::Future<Output = Result<Value, JournalError>> + Send + 'static>
    {
        self.engage_latch_with_gen(reason, digest, call_id, frame, None)
            .expect("untagged engage is never superseded")
    }

    #[cfg(test)]
    fn engage_latch_with_gen(
        &self,
        reason: &str,
        digest: &str,
        call_id: u64,
        frame: String,
        remote_gen: Option<crate::caller::EstopGeneration>,
    ) -> Result<
        Engaged<impl std::future::Future<Output = Result<Value, JournalError>> + Send + 'static>,
        CallToolResult,
    > {
        if !self.admit_estop(remote_gen) {
            return Err(self.superseded_estop_refusal(digest));
        }
        self.engage_latch_io(reason, digest, call_id, frame, remote_gen)
    }

    /// The locked I/O half of `estop`, after `admit_estop` has already closed
    /// `latch` without waiting on slow disk writes: inside `latch_io`, re-check
    /// remote generation supersession (in case a matching clear committed
    /// before `latch_io` was acquired), re-assert `latch = true`, write the
    /// file when absent, write the `intent` receipt, and queue the e-stop frame
    /// on the journal's urgent queue.
    fn engage_latch_io(
        &self,
        reason: &str,
        digest: &str,
        call_id: u64,
        frame: String,
        remote_gen: Option<crate::caller::EstopGeneration>,
    ) -> Result<
        Engaged<impl std::future::Future<Output = Result<Value, JournalError>> + Send + 'static>,
        CallToolResult,
    > {
        let _io = self.latch_io.lock().unwrap_or_else(PoisonError::into_inner);
        if let Some(generation) = remote_gen {
            let state = self
                .remote_gen
                .lock()
                .unwrap_or_else(PoisonError::into_inner);
            if state.epoch == generation.epoch && generation.seq <= state.cleared_through_seq {
                drop(state);
                drop(_io);
                return Err(self.superseded_estop_refusal(digest));
            }
        }
        // Closed again under the lock: a clear that opened the latch after
        // the lock-free close has released the lock by now.
        self.require_local_clear_if_unreadable();
        self.latch.store(true, Ordering::SeqCst);
        let latch_file_error = if matches!(self.latch_file.try_exists(), Ok(true)) {
            None
        } else {
            write_synced(&self.latch_file, &format!("{reason}\n")).err()
        };
        let intent = self.receipts.try_record(
            &crate::caller::current(),
            ESTOP_TOOL,
            digest,
            ReceiptOutcome::Intent,
        );
        Ok(Engaged {
            intent,
            latch_file_error,
            answer: self.journal.urgent(call_id, frame, ESTOP_TIMEOUT),
        })
    }

    /// The locked half of `estop_clear`: inside `latch_io`, refuse when an
    /// `estop` was called since `seen` was read from `engages` or when a newer
    /// remote engage generation in the same epoch already arrived (receipted
    /// `error:estop_overtaken`, nothing changed); otherwise write the `intent`
    /// receipt, delete the file (under [`Rcp::V1`] only), re-check under
    /// `remote_gen` before advancing `cleared_through_seq` and opening `latch`
    /// so a concurrent fresh `estop` that closed `latch` during slow disk I/O
    /// is never opened. Writes no error line itself: why a receipt was not
    /// written is returned in the [`Opened`], with the intent and whether the
    /// latch was closed, or the refusal.
    fn open_latch(&self, digest: &str, seen: u64) -> Opened {
        let _io = self.latch_io.lock().unwrap_or_else(PoisonError::into_inner);
        let caller = crate::caller::current();
        let remote_gen = crate::caller::estop_gen();
        let remote_clear = remote_call_in_scope();
        let held = || remote_clear && self.needs_local_clear.load(Ordering::SeqCst) != 0;
        let overtaken_message = || {
            if held() {
                ESTOP_HELD_MESSAGE
            } else {
                "an estop engaged after the clear was requested; the e-stop is engaged"
            }
        };
        let record = |outcome: ReceiptOutcome| {
            self.receipts
                .try_record(&caller, ESTOP_CLEAR_TOOL, digest, outcome)
        };
        let overtaken_now = || {
            let state = self
                .remote_gen
                .lock()
                .unwrap_or_else(PoisonError::into_inner);
            self.stops.engages.load(Ordering::SeqCst) != seen
                || held()
                || remote_gen.is_some_and(|generation| {
                    state.epoch == generation.epoch && state.max_engage_seq > generation.seq
                })
        };
        if overtaken_now() {
            let overtaken = record(ReceiptOutcome::Error(String::from("estop_overtaken")));
            return Opened::refused(overtaken, |receipt| {
                refusal(
                    "estop_overtaken",
                    overtaken_message(),
                    receipt,
                    json!({ "estopped": self.estopped() }),
                )
            });
        }
        let intent = match record(ReceiptOutcome::Intent) {
            Ok(intent) => intent,
            Err(e) => {
                return Opened::refused(Err(e), |_| {
                    refusal(
                        "receipt_failed",
                        "the e-stop was not cleared: its receipt could not be written",
                        None,
                        Value::Null,
                    )
                });
            }
        };
        // Under RCP 2, `<receipts>.estop` stays on disk so every restart and
        // any later RCP 1 launch starts latched; `estop_clear` opens only memory.
        let remove = if self.rcp.is_v2() {
            Ok(())
        } else {
            std::fs::remove_file(&self.latch_file)
        };
        match remove {
            Ok(()) => {}
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => {}
            Err(e) => {
                let failed = record(ReceiptOutcome::Error(String::from("clear_failed")));
                return Opened::refused(failed, |_| {
                    refusal(
                        "clear_failed",
                        &format!(
                            "the e-stop stays engaged: the latch file {} could not be deleted: {e}",
                            self.latch_file.display()
                        ),
                        Some(&intent),
                        json!({ "estopped": self.estopped() }),
                    )
                });
            }
        }
        let mut state = self
            .remote_gen
            .lock()
            .unwrap_or_else(PoisonError::into_inner);
        let overtaken_during_io = self.stops.engages.load(Ordering::SeqCst) != seen
            || held()
            || remote_gen.is_some_and(|generation| {
                state.epoch == generation.epoch && state.max_engage_seq > generation.seq
            });
        if overtaken_during_io {
            self.latch.store(true, Ordering::SeqCst);
            drop(state);
            // Restore the latch file since an estop arrived while clearing.
            let _ = write_synced(&self.latch_file, "overtaken during clear\n");
            let overtaken = record(ReceiptOutcome::Error(String::from("estop_overtaken")));
            return Opened::refused(overtaken, |receipt| {
                refusal(
                    "estop_overtaken",
                    overtaken_message(),
                    receipt,
                    json!({ "estopped": self.estopped() }),
                )
            });
        }
        if let Some(generation) = remote_gen {
            if state.epoch != generation.epoch {
                *state = RemoteEstopEpoch {
                    epoch: generation.epoch,
                    max_engage_seq: 0,
                    cleared_through_seq: generation.seq,
                };
            } else {
                state.cleared_through_seq = state.cleared_through_seq.max(generation.seq);
            }
        }
        let was_engaged = self.latch.swap(false, Ordering::SeqCst);
        drop(state);
        Opened::cleared(intent, was_engaged)
    }

    /// Journal an `estop_clear` frame, latch-gated: an `estop` that closes the
    /// latch before this frame is published keeps it off the calls topic, so
    /// the graph's last frame is that `estop`.
    async fn journal_clear(&self, call_id: u64, frame: String) -> Result<Value, JournalError> {
        self.journal.call(call_id, frame, ESTOP_TIMEOUT, true).await
    }

    /// `estop_clear`; a driver clear whose MCP request reports `cancel` before
    /// it is published is never published.
    async fn estop_clear(&self, args: &JsonObject, cancel: Option<Cancel>) -> CallToolResult {
        self.estop_clear_with_seen(args, cancel, None).await
    }

    async fn estop_clear_with_seen(
        &self,
        args: &JsonObject,
        cancel: Option<Cancel>,
        seen: Option<u64>,
    ) -> CallToolResult {
        let digest = args_digest(&Value::Object(args.clone()));
        if self.estop_clear == EstopClear::Operator {
            let receipt = self.record(ESTOP_CLEAR_TOOL, &digest, ReceiptOutcome::Denied);
            let message = match self.rcp {
                Rcp::V1 => {
                    "limits.estop_clear is operator: an operator clears the e-stop by deleting \
                     the latch file and restarting cerulion-rcpd"
                }
                Rcp::V2 => "limits.estop_clear is operator: an agent cannot clear the e-stop",
            };
            return refusal(
                "estop_clear_disabled",
                message,
                receipt.as_ref(),
                Value::Null,
            );
        }
        if let Err(reason) = crate::schema::validate(&estop_schema(), args) {
            let receipt = self.record(
                ESTOP_CLEAR_TOOL,
                &digest,
                ReceiptOutcome::Error("invalid_args".into()),
            );
            return refusal("invalid_args", &reason, receipt.as_ref(), Value::Null);
        }
        let reason = reason_arg(args);
        if self.rcp.is_v2() && self.journal.has_driver() {
            return self.driver_clear(reason, digest, cancel, seen).await;
        }
        let clean = json!({ "reason": reason });
        // Read before waiting behind a call in flight: an estop engaged while
        // this clear waits is not cleared by it.
        let seen = seen.unwrap_or_else(|| self.stops.engages.load(Ordering::SeqCst));
        let _serial = self.call_lock.lock().await;
        let answered = if remote_call_in_scope() {
            0
        } else {
            self.needs_local_clear.load(Ordering::SeqCst)
        };
        // `open_latch` returns with `latch_io` released; a receipt it could
        // not write is logged after that.
        let (intent, was_estopped) = match self.open_latch(&digest, seen).log_failure() {
            Ok(opened) => opened,
            Err(refused) => return refused,
        };
        // Settled when this drops, before `call_lock` is released.
        let mut settling = LocalClearSettling {
            required: &self.needs_local_clear,
            engages: &self.stops.engages,
            answered,
            seen,
            outcome: None,
        };
        if !was_estopped {
            settling.outcome = Some(true);
            // Nothing was latched: the graph is not told.
            self.record(ESTOP_CLEAR_TOOL, &digest, ReceiptOutcome::Ok);
            let body = json!({
                "call_id": Value::Null,
                "estopped": self.estopped(),
                "was_estopped": false,
                "graph_acknowledged": Value::Null,
                "graph_error": Value::Null,
                "receipt": receipt_json(&intent),
                "result": Value::Null,
            });
            return CallToolResult::success(vec![ContentBlock::text(body.to_string())]);
        }
        tracing::warn!(reason = %reason, "e-stop cleared");
        let call_id = self.next_call_id();
        let frame = if self.rcp.is_v2() {
            arm::command_frame(
                call_id,
                cerulion_rcp::Command::EstopClear {
                    reason,
                    stop_generation: seen,
                },
            )
            .expect("a clear reason and generation can be serialized")
        } else {
            Journal::frame(call_id, ESTOP_CLEAR_TOOL, &clean)
        };
        let answer = self.journal_clear(call_id, frame).await;
        settling.outcome = Some(!matches!(answer, Err(JournalError::Estopped)));
        let (result, graph_error) = match answer {
            Ok(result) => {
                self.record(ESTOP_CLEAR_TOOL, &digest, ReceiptOutcome::Ok);
                (result, None)
            }
            Err(JournalError::Estopped) => {
                self.record(
                    ESTOP_CLEAR_TOOL,
                    &digest,
                    ReceiptOutcome::Error(String::from("estop_overtaken")),
                );
                return refusal(
                    "estop_overtaken",
                    "an estop engaged before the clear reached the graph; the e-stop is engaged",
                    Some(&intent),
                    json!({ "estopped": self.estopped() }),
                );
            }
            Err(e) => {
                self.record(
                    ESTOP_CLEAR_TOOL,
                    &digest,
                    ReceiptOutcome::Error(String::from("graph_unacknowledged")),
                );
                (Value::Null, Some(e.to_string()))
            }
        };
        let body = json!({
            "call_id": call_id,
            "estopped": self.estopped(),
            "was_estopped": true,
            "graph_acknowledged": graph_error.is_none(),
            "graph_error": graph_error,
            "receipt": receipt_json(&intent),
            "result": result,
        });
        CallToolResult::success(vec![ContentBlock::text(body.to_string())])
    }
}

/// A local clear between opening the latch and learning whether its frame
/// was published. `required` stays nonzero until then and is reset only under
/// `call_lock`. Dropping this resets
/// `required` unless the clear was overtaken or a newer requirement arrived.
/// A cancelled clear settles by whether any `estop` came after it.
struct LocalClearSettling<'a> {
    required: &'a AtomicU64,
    engages: &'a AtomicU64,
    answered: u64,
    seen: u64,
    outcome: Option<bool>,
}

impl Drop for LocalClearSettling<'_> {
    fn drop(&mut self) {
        let cleared = self
            .outcome
            .unwrap_or_else(|| self.engages.load(Ordering::SeqCst) == self.seen);
        if cleared && self.answered != 0 {
            let _ = self.required.compare_exchange(
                self.answered,
                0,
                Ordering::SeqCst,
                Ordering::SeqCst,
            );
        }
    }
}

/// Whether the call in scope carries a generation or a remote caller.
fn remote_call_in_scope() -> bool {
    crate::caller::estop_gen().is_some() || crate::caller::remote().is_some()
}

/// The `reason` argument of `estop` and `estop_clear`, cut to
/// [`ESTOP_REASON_MAX_CHARS`] characters; empty when absent.
fn reason_arg(args: &JsonObject) -> String {
    args.get("reason")
        .and_then(Value::as_str)
        .unwrap_or("")
        .chars()
        .take(ESTOP_REASON_MAX_CHARS)
        .collect()
}

#[cfg(test)]
mod tests {
    use std::path::Path;
    use std::sync::atomic::{AtomicBool, Ordering};
    use std::sync::Arc;

    use cerulion_core::{TransportConfig, TransportManager};

    use std::time::Duration;

    use cerulion_core::message::ShmMessage;
    use native_ros2_messages::std_msgs::String as RosString;

    use super::{latch_path, ReceiptLock, ToolHost, ESTOP_CLEAR_TOOL, ESTOP_TOOL};
    use crate::journal::{Journal, JournalError};
    use crate::manifest::JournalConfig;

    /// A host with no tools on topics private to `tag`, with no graph
    /// answering, and its latch.
    fn host(tag: &str, receipts: &Path) -> (ToolHost, Arc<AtomicBool>) {
        let (host, latch, _, _) = host_and_transport(tag, receipts);
        (host, latch)
    }

    /// [`host`], with its transport and calls topic.
    fn host_and_transport(
        tag: &str,
        receipts: &Path,
    ) -> (ToolHost, Arc<AtomicBool>, Arc<TransportManager>, String) {
        let tag = format!("rcpd_latch_unit_{tag}_{}", std::process::id());
        let mgr = TransportManager::init_for_test(
            TransportConfig {
                node_name: tag.clone(),
                ..Default::default()
            },
            cerulion_core::testing::iceoryx_test_config(),
        )
        .expect("transport");
        let journal_config = JournalConfig {
            calls_topic: format!("/{tag}/calls"),
            results_topic: format!("/{tag}/results"),
        };
        let latch = Arc::new(AtomicBool::new(false));
        let lock = ReceiptLock::acquire(receipts).expect("lock");
        let calls = journal_config.calls_topic.clone();
        let journal = Journal::spawn(mgr.clone(), journal_config, Vec::new(), latch.clone())
            .expect("journal");
        let host =
            ToolHost::open(Vec::new(), journal, latch.clone(), receipts, lock).expect("host");
        (host, latch, mgr, calls)
    }

    /// The `tool` of every frame published on `topic` until `stop` is set.
    fn tap(
        mgr: Arc<TransportManager>,
        topic: String,
        stop: Arc<AtomicBool>,
    ) -> std::thread::JoinHandle<Vec<String>> {
        let (ready_tx, ready_rx) = std::sync::mpsc::channel();
        let handle = std::thread::spawn(move || {
            let calls = mgr.create_subscriber(&topic).expect("tap");
            ready_tx.send(()).expect("ready");
            let mut seen = Vec::new();
            while !stop.load(Ordering::Relaxed) {
                calls
                    .try_receive(|m| {
                        let text = RosString::build_reader(m.payload())
                            .data()
                            .expect("utf-8")
                            .to_owned();
                        let call: serde_json::Value = serde_json::from_str(&text).expect("JSON");
                        seen.push(call["tool"].as_str().unwrap_or("").to_owned());
                    })
                    .expect("receive");
                std::thread::sleep(Duration::from_millis(1));
            }
            seen
        });
        ready_rx.recv().expect("tap ready");
        handle
    }

    /// An RCP 2 host over the arm Body fixture with a driver whose
    /// observation stream is private to `tag`, its latch open, with its
    /// transport and command topic.
    fn arm_host(tag: &str, dir: &Path) -> (Arc<ToolHost>, Arc<TransportManager>, String) {
        let tag = format!("rcpd_arm_unit_{tag}_{}", std::process::id());
        let fixtures = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures");
        for (from, to) in [
            ("body-arm-card.yaml", "card.yaml"),
            ("body-arm.urdf", "arm.urdf"),
        ] {
            std::fs::copy(fixtures.join(from), dir.join(to)).expect("fixture");
        }
        let body = crate::BodyView::load(dir, "card.yaml", "arm.urdf").expect("arm Body");
        let mgr = TransportManager::init_for_test(
            TransportConfig {
                node_name: tag.clone(),
                ..Default::default()
            },
            cerulion_core::testing::iceoryx_test_config(),
        )
        .expect("transport");
        let config = JournalConfig {
            calls_topic: format!("/{tag}/commands"),
            results_topic: format!("/{tag}/outcomes"),
        };
        let commands = config.calls_topic.clone();
        let observation = crate::manifest::StateResource {
            name: crate::journal::DRIVER_OBSERVATION.into(),
            topic: format!("/{tag}/observations"),
        };
        let latch = Arc::new(AtomicBool::new(false));
        let receipts = dir.join("log.jsonl");
        let lock = ReceiptLock::acquire(&receipts).expect("lock");
        let journal =
            Journal::spawn(mgr.clone(), config, vec![observation], latch.clone()).expect("journal");
        let host = ToolHost::open(Vec::new(), journal, latch.clone(), &receipts, lock)
            .expect("host")
            .with_rcp(crate::Rcp::V2)
            .with_body(Some(Arc::new(body)));
        latch.store(false, Ordering::SeqCst);
        (Arc::new(host), mgr, commands)
    }

    #[tokio::test(flavor = "current_thread")]
    async fn an_arm_command_whose_request_is_already_cancelled_is_receipted_denied_unpublished() {
        // docs/rcp.md, Arm driver tools: a `hold` or `estop_clear` whose MCP
        // request is cancelled before it is published is never published and
        // is receipted `denied`; `estop` always publishes. The request reads
        // cancelled before the handler starts, and no watcher task runs first.
        let dir = tempfile::tempdir().expect("tempdir");
        let (host, mgr, commands) = arm_host("cancelled", dir.path());
        let stop = Arc::new(AtomicBool::new(false));
        let tap = tap(mgr, commands, stop.clone());
        let cancelled = serde_json::json!({
            "code": "cancelled",
            "message": "the request was cancelled before its command was published",
        });
        let hold = host.call_mcp("hold".into(), None, || true).await;
        let body: serde_json::Value =
            serde_json::from_str(&hold.content[0].as_text().expect("text").text).expect("JSON");
        assert_eq!(body["error"], cancelled);
        host.latch.store(true, Ordering::SeqCst);
        let clear = host.call_mcp(ESTOP_CLEAR_TOOL.into(), None, || true).await;
        let body: serde_json::Value =
            serde_json::from_str(&clear.content[0].as_text().expect("text").text).expect("JSON");
        assert_eq!(body["error"], cancelled);
        assert!(host.estopped(), "a cancelled clear leaves the latch closed");
        let estop = host.call_mcp(ESTOP_TOOL.into(), None, || true).await;
        let body: serde_json::Value =
            serde_json::from_str(&estop.content[0].as_text().expect("text").text).expect("JSON");
        assert_eq!(body["estopped"], true);
        stop.store(true, Ordering::Relaxed);
        assert_eq!(tap.join().expect("tap"), [ESTOP_TOOL]);
        let stages: Vec<String> = cerud::receipt::read_all(&dir.path().join("log.jsonl"))
            .expect("receipts")
            .iter()
            .map(|r| format!("{}:{:?}", r.verb, r.outcome))
            .collect();
        assert_eq!(
            stages[..2],
            ["hold:Denied", "estop_clear:Denied"],
            "{stages:?}"
        );
    }

    #[tokio::test(flavor = "multi_thread")]
    async fn an_arm_command_cancelled_after_it_was_queued_is_receipted_denied_unpublished() {
        // docs/rcp.md, Arm driver tools: a `hold` or `estop_clear` whose MCP
        // request is cancelled before it is published is never published and
        // is receipted `denied`. The request reads open when the host checks
        // it and cancelled when the journal takes the command.
        let dir = tempfile::tempdir().expect("tempdir");
        let (host, mgr, commands) = arm_host("queued_cancel", dir.path());
        let stop = Arc::new(AtomicBool::new(false));
        let tap = tap(mgr.clone(), commands.clone(), stop.clone());
        let open_once = || {
            let reads = std::sync::atomic::AtomicU32::new(0);
            move || reads.fetch_add(1, Ordering::SeqCst) >= 1
        };
        let cancelled = serde_json::json!({
            "code": "cancelled",
            "message": "the request was cancelled before its command was published",
        });
        let hold = host.call_mcp("hold".into(), None, open_once()).await;
        let body: serde_json::Value =
            serde_json::from_str(&hold.content[0].as_text().expect("text").text).expect("JSON");
        assert_eq!(body["error"], cancelled);
        // A clear is queued only on a fresh, latched driver observation.
        let observations = commands.replace("/commands", "/observations");
        let mut publisher = mgr
            .create_publisher_simple(
                &observations,
                cerulion_core::wire::MaxSliceLen::const_new(4096),
            )
            .expect("observation publisher");
        let observation = r#"{"seq":1,"observed_at_ns":1,"motion":"stopped","operation":null,
            "stop":{"latched":true,"generation":1},
            "joints":{"shoulder":{"position":0.25,"velocity":0,"effort":0}}}"#;
        tokio::time::timeout(Duration::from_secs(15), async {
            while !matches!(host.driver_observation(false), Ok(Some(_))) {
                let mut proxy = publisher.loan_proxy::<RosString>().expect("loan");
                proxy.set_data(observation).expect("set");
                drop(proxy);
                tokio::time::sleep(Duration::from_millis(5)).await;
            }
        })
        .await
        .expect("the journal saw the observation");
        host.latch.store(true, Ordering::SeqCst);
        let clear = host
            .call_mcp(ESTOP_CLEAR_TOOL.into(), None, open_once())
            .await;
        let body: serde_json::Value =
            serde_json::from_str(&clear.content[0].as_text().expect("text").text).expect("JSON");
        assert_eq!(body["error"], cancelled);
        assert!(host.estopped());
        tokio::time::sleep(Duration::from_millis(50)).await;
        stop.store(true, Ordering::Relaxed);
        assert!(tap.join().expect("tap").is_empty(), "nothing was published");
        let stages: Vec<String> = cerud::receipt::read_all(&dir.path().join("log.jsonl"))
            .expect("receipts")
            .iter()
            .map(|r| format!("{}:{:?}", r.verb, r.outcome))
            .collect();
        // The clear wrote its intent before it was queued.
        assert_eq!(
            stages,
            ["hold:Denied", "estop_clear:Intent", "estop_clear:Denied"]
        );
    }

    #[test]
    fn a_clear_refuses_when_an_estop_was_called_after_it_was_requested() {
        let dir = tempfile::tempdir().expect("tempdir");
        let receipts = dir.path().join("log.jsonl");
        let (host, latch) = host("overtaken", &receipts);
        let seen = host.stops.engages.load(Ordering::SeqCst);
        // The estop's lock-free half lands while the clear waits.
        host.stops.engages.fetch_add(1, Ordering::SeqCst);
        latch.store(true, Ordering::SeqCst);
        std::fs::write(latch_path(&receipts), "stop\n").expect("latch file");
        let opened = host.open_latch("d", seen);
        assert!(opened.receipt_error.is_none(), "its receipt was written");
        let Err(refused) = opened.result else {
            panic!("the clear must be refused");
        };
        let text = refused.content[0].as_text().expect("text").text.clone();
        let body: serde_json::Value = serde_json::from_str(&text).expect("JSON");
        assert_eq!(body["error"]["code"], "estop_overtaken");
        assert!(host.estopped(), "the latch stays closed");
        assert!(latch_path(&receipts).exists(), "the file is untouched");
        let outcomes: Vec<String> = cerud::receipt::read_all(&receipts)
            .expect("receipts")
            .iter()
            .map(|r| format!("{}:{:?}", r.verb, r.outcome))
            .collect();
        assert_eq!(outcomes.len(), 1, "one receipt, no intent: {outcomes:?}");
        assert!(outcomes[0].contains("estop_overtaken"), "{outcomes:?}");
    }

    #[test]
    fn an_overtaken_clear_whose_receipt_fails_returns_the_error_in_its_result() {
        let dir = tempfile::tempdir().expect("tempdir");
        let receipts = dir.path().join("log.jsonl");
        let (host, latch) = host("overtaken_unwritten", &receipts);
        let seen = host.stops.engages.load(Ordering::SeqCst);
        host.stops.engages.fetch_add(1, Ordering::SeqCst);
        latch.store(true, Ordering::SeqCst);
        host.receipt_sink().fail_next_sync_for_test();
        let opened = host.open_latch("d", seen);
        assert!(
            opened.receipt_error.is_some(),
            "the failed write is returned"
        );
        let Err(refused) = opened.result else {
            panic!("the clear must be refused");
        };
        let text = refused.content[0].as_text().expect("text").text.clone();
        let body: serde_json::Value = serde_json::from_str(&text).expect("JSON");
        assert_eq!(body["error"]["code"], "estop_overtaken");
        assert_eq!(body["receipt"], serde_json::Value::Null);
        let written = cerud::receipt::read_all(&receipts).expect("receipts");
        assert!(written.is_empty(), "no receipt was written: {written:?}");
    }

    #[tokio::test(flavor = "multi_thread")]
    async fn an_estop_frame_is_queued_before_a_clear_that_follows_it_can_publish() {
        let dir = tempfile::tempdir().expect("tempdir");
        let (host, latch, mgr, calls) = host_and_transport("order", &dir.path().join("log.jsonl"));
        let stop = Arc::new(AtomicBool::new(false));
        let tap = tap(mgr, calls, stop.clone());
        // `estop` runs its lock-free close and its locked half, then pauses
        // before awaiting the graph.
        host.stops.engages.fetch_add(1, Ordering::SeqCst);
        latch.store(true, Ordering::SeqCst);
        let frame = Journal::frame(1, ESTOP_TOOL, &serde_json::json!({}));
        let estop_answer = host.engage_latch("stop", "d", 1, frame).answer;
        // A clear requested after that estop opens the latch and publishes.
        let seen = host.stops.engages.load(Ordering::SeqCst);
        let (_, was) = host.open_latch("d", seen).result.expect("clear");
        assert!(was);
        let frame = Journal::frame(2, ESTOP_CLEAR_TOOL, &serde_json::json!({}));
        let cleared = host.journal_clear(2, frame).await;
        assert!(
            matches!(cleared, Err(JournalError::Timeout { .. })),
            "{cleared:?}"
        );
        // Only now does the paused estop await its answer.
        let _ = estop_answer.await;
        tokio::time::sleep(Duration::from_millis(200)).await;
        stop.store(true, Ordering::Relaxed);
        let tools = tap.join().expect("tap");
        assert_eq!(
            tools,
            [ESTOP_TOOL, ESTOP_CLEAR_TOOL],
            "the graph's last frame matches the open latch"
        );
        assert!(!host.estopped());
    }

    #[test]
    fn a_clear_between_the_lock_free_close_and_the_lock_does_not_open_an_engage() {
        let dir = tempfile::tempdir().expect("tempdir");
        let receipts = dir.path().join("log.jsonl");
        let (host, latch) = host("reclose", &receipts);
        // `estop` has done its lock-free close; a clear takes the lock first.
        latch.store(true, Ordering::SeqCst);
        let seen = host.stops.engages.load(Ordering::SeqCst);
        let (_, was) = host.open_latch("d", seen).result.expect("clear");
        assert!(was);
        assert!(!host.estopped());
        // Then `estop` takes the lock.
        let frame = Journal::frame(1, ESTOP_TOOL, &serde_json::json!({}));
        let engaged = host.engage_latch("late", "d", 1, frame);
        engaged.intent.expect("intent");
        assert!(engaged.latch_file_error.is_none());
        assert!(
            host.estopped(),
            "the engage closes the latch again under the lock"
        );
        assert!(latch_path(&receipts).exists(), "and writes its file");
    }

    #[tokio::test(flavor = "multi_thread")]
    async fn a_clear_frame_is_not_published_once_an_estop_closed_the_latch() {
        let dir = tempfile::tempdir().expect("tempdir");
        let (host, latch) = host("gated", &dir.path().join("log.jsonl"));
        latch.store(true, Ordering::SeqCst);
        let frame = Journal::frame(1, ESTOP_CLEAR_TOOL, &serde_json::json!({}));
        assert_eq!(
            host.journal_clear(1, frame).await,
            Err(JournalError::Estopped)
        );
    }

    #[test]
    fn ensure_latch_file_creates_preserves_and_refuses_bad_paths() {
        let dir = tempfile::tempdir().expect("tempdir");
        let r = dir.path().join("log.jsonl");
        let latch = latch_path(&r);
        super::ensure_latch_file(&r).expect("create absent");
        assert_eq!(std::fs::read_to_string(&latch).unwrap(), "rcp 2 start\n");
        std::fs::write(&latch, "operator stop\n").unwrap();
        super::ensure_latch_file(&r).expect("preserve existing");
        assert_eq!(std::fs::read_to_string(&latch).unwrap(), "operator stop\n");

        let missing = dir.path().join("missing/log.jsonl");
        assert!(matches!(
            super::ensure_latch_file(&missing),
            Err(crate::RcpdError::Receipts { .. })
        ));
        assert!(!latch_path(&missing).exists());

        #[cfg(unix)]
        {
            let sym = dir.path().join("sym.jsonl");
            std::os::unix::fs::symlink(dir.path().join("missing/t"), latch_path(&sym)).unwrap();
            assert!(matches!(
                super::ensure_latch_file(&sym),
                Err(crate::RcpdError::Receipts { .. })
            ));
        }
    }

    #[test]
    fn rcp2_open_latch_opens_memory_without_deleting_the_latch_file() {
        let dir = tempfile::tempdir().expect("tempdir");
        let r = dir.path().join("log.jsonl");
        super::ensure_latch_file(&r).unwrap();
        let h = host("rcp2_keep", &r).0.with_rcp(crate::Rcp::V2);
        assert!(h.rcp() == crate::Rcp::V2 && h.estopped());
        let seen = h.stops.engages.load(Ordering::SeqCst);
        let (_, was) = h.open_latch("d", seen).result.expect("clear");
        assert!(was && !h.estopped() && latch_path(&r).exists());
    }

    /// Hold a mutex on a dedicated OS thread so the tokio runtime never blocks
    /// on it; dropping the guard always releases the lock and joins the thread.
    struct HoldMutex {
        release: Option<std::sync::mpsc::Sender<()>>,
        thread: Option<std::thread::JoinHandle<()>>,
    }

    impl HoldMutex {
        fn lock<T: Send + 'static>(mutex: Arc<std::sync::Mutex<T>>) -> Self {
            let (locked_tx, locked_rx) = std::sync::mpsc::channel();
            let (release_tx, release_rx) = std::sync::mpsc::channel();
            let thread = std::thread::spawn(move || {
                let _guard = mutex.lock().expect("lock");
                let _ = locked_tx.send(());
                let _ = release_rx.recv();
            });
            locked_rx.recv().expect("helper acquired lock");
            Self {
                release: Some(release_tx),
                thread: Some(thread),
            }
        }
    }

    impl Drop for HoldMutex {
        fn drop(&mut self) {
            drop(self.release.take());
            if let Some(thread) = self.thread.take() {
                let _ = thread.join();
            }
        }
    }

    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn hold_and_estop_publish_before_writing_their_intent_receipt() {
        // docs/rcp.md, Arm driver tools: `hold` and `estop` publish first and
        // write their intent receipt right after. Holding the receipt log
        // mutex from a helper thread proves the command reaches the transport
        // before the receipt write runs.
        let dir = tempfile::tempdir().expect("tempdir");
        let (host, mgr, commands) = arm_host("publish_before_intent", dir.path());
        let outcomes = commands.replace("/commands", "/outcomes");
        let commands_sub = mgr.create_subscriber(&commands).expect("commands sub");
        let mut outcomes_pub = mgr
            .create_publisher_simple(&outcomes, cerulion_core::wire::MaxSliceLen::const_new(4096))
            .expect("outcomes pub");
        let log_path = dir.path().join("log.jsonl");

        for (tool, latched, generation) in [("hold", false, 0u64), (ESTOP_TOOL, true, 1u64)] {
            let before_count = cerud::receipt::read_all(&log_path)
                .unwrap_or_default()
                .len();
            let held = HoldMutex::lock(host.receipts.0.clone());
            let h = host.clone();
            let name = tool.to_owned();
            let call_task = tokio::spawn(async move { h.call_mcp(name, None, || false).await });

            let frame = tokio::time::timeout(Duration::from_secs(5), async {
                loop {
                    let mut got = None;
                    commands_sub
                        .try_receive(|m| {
                            let text = RosString::build_reader(m.payload())
                                .data()
                                .expect("utf-8")
                                .to_owned();
                            got = Some(serde_json::from_str::<serde_json::Value>(&text).unwrap());
                        })
                        .expect("receive");
                    if let Some(frame) = got {
                        return frame;
                    }
                    tokio::time::sleep(Duration::from_millis(5)).await;
                }
            })
            .await
            .expect("command must publish while the receipt log mutex is held");
            assert_eq!(frame["tool"], tool);
            assert_eq!(
                cerud::receipt::read_all(&log_path)
                    .unwrap_or_default()
                    .len(),
                before_count,
                "{tool}: intent receipt must not exist while the log mutex is held"
            );

            drop(held);
            tokio::time::timeout(Duration::from_secs(5), async {
                loop {
                    let entries = cerud::receipt::read_all(&log_path).unwrap_or_default();
                    if entries.len() > before_count {
                        let newest = &entries[before_count];
                        assert_eq!(newest.verb, tool);
                        assert_eq!(newest.outcome, cerud::receipt::ReceiptOutcome::Intent);
                        return;
                    }
                    tokio::time::sleep(Duration::from_millis(5)).await;
                }
            })
            .await
            .expect("intent receipt must be written after releasing the receipt log mutex");

            let outcome = serde_json::json!({
                "call_id": frame["call_id"],
                "outcome": "completed",
                "observation_seq": 1,
                "stop": {"latched": latched, "generation": generation, "motion": "stopped"},
            })
            .to_string();
            let mut proxy = outcomes_pub.loan_proxy::<RosString>().expect("loan");
            proxy.set_data(&outcome).expect("set");
            drop(proxy);

            let reply = tokio::time::timeout(Duration::from_secs(5), call_task)
                .await
                .expect("call completed")
                .expect("task joined");
            assert_ne!(reply.is_error, Some(true), "{tool}");
            let stages: Vec<String> = cerud::receipt::read_all(&log_path)
                .expect("receipts")
                .into_iter()
                .skip(before_count)
                .map(|r| format!("{}:{:?}", r.verb, r.outcome))
                .collect();
            assert_eq!(stages, [format!("{tool}:Intent"), format!("{tool}:Ok")]);
        }
    }

    #[tokio::test(flavor = "multi_thread")]
    async fn remote_estop_generations_reject_stale_clears_and_stale_engages_and_accept_new_epochs()
    {
        use crate::caller::{estop_gen_scope, EstopGeneration};

        let dir = tempfile::tempdir().expect("tempdir");
        let receipts = dir.path().join("log.jsonl");
        let (host, _latch) = host("remote_gen", &receipts);
        let epoch1 = 0x1122_3344_5566_7788u64;
        let epoch2 = 0x8877_6655_4433_2211u64;

        // Newer engage (seq 2) arrives at rcpd BEFORE an older clear (seq 1).
        let frame = Journal::frame(1, ESTOP_TOOL, &serde_json::json!({}));
        let _ = host
            .engage_latch_with_gen(
                "newer",
                "d",
                1,
                frame,
                Some(EstopGeneration {
                    epoch: epoch1,
                    seq: 2,
                }),
            )
            .expect("engage seq 2 succeeds");
        assert!(host.estopped());
        assert!(latch_path(&receipts).exists());

        // Stale clear for seq 1 is refused with estop_overtaken and leaves latch closed.
        let seen = host.stops.engages.load(Ordering::SeqCst);
        let stale_clear = estop_gen_scope(
            EstopGeneration {
                epoch: epoch1,
                seq: 1,
            },
            async { host.open_latch("d", seen) },
        )
        .await;
        let err = stale_clear.result.expect_err("stale clear must be refused");
        let body: serde_json::Value =
            serde_json::from_str(err.content[0].as_text().unwrap().text.as_str()).unwrap();
        assert_eq!(body["error"]["code"], "estop_overtaken");
        assert!(host.estopped(), "latch must stay closed");
        assert!(latch_path(&receipts).exists(), "latch file must stay");

        // Matching clear for seq 2 succeeds.
        let seen = host.stops.engages.load(Ordering::SeqCst);
        let ok_clear = estop_gen_scope(
            EstopGeneration {
                epoch: epoch1,
                seq: 2,
            },
            async { host.open_latch("d", seen) },
        )
        .await;
        ok_clear.result.expect("matching clear succeeds");
        assert!(!host.estopped());
        assert!(!latch_path(&receipts).exists());

        // Stale engage (seq 1 <= cleared_through 2) in the same epoch is rejected.
        let frame = Journal::frame(2, ESTOP_TOOL, &serde_json::json!({}));
        let stale_engage = host
            .engage_latch_with_gen(
                "stale",
                "d",
                2,
                frame,
                Some(EstopGeneration {
                    epoch: epoch1,
                    seq: 1,
                }),
            )
            .err()
            .expect("stale engage must be refused");
        let body: serde_json::Value =
            serde_json::from_str(stale_engage.content[0].as_text().unwrap().text.as_str()).unwrap();
        assert_eq!(body["error"]["code"], "estop_superseded");
        assert!(!host.estopped(), "stale engage must not re-latch rcpd");
        assert!(!latch_path(&receipts).exists());

        // New daemon epoch (restart) with seq 1 engages cleanly.
        let frame = Journal::frame(3, ESTOP_TOOL, &serde_json::json!({}));
        let _ = host
            .engage_latch_with_gen(
                "restarted",
                "d",
                3,
                frame,
                Some(EstopGeneration {
                    epoch: epoch2,
                    seq: 1,
                }),
            )
            .expect("new epoch seq 1 succeeds");
        assert!(host.estopped());
        assert!(latch_path(&receipts).exists());
    }

    #[tokio::test(flavor = "multi_thread")]
    async fn fresh_tagged_estop_closes_latch_immediately_while_latch_io_is_held() {
        use crate::caller::{estop_gen_scope, EstopGeneration};

        let dir = tempfile::tempdir().expect("tempdir");
        let receipts = dir.path().join("log.jsonl");
        let (host, _latch) = host("fast_tagged_close", &receipts);
        let host = Arc::new(host);
        let epoch = 0xaaaa_bbbb_cccc_dddd_u64;

        // First clear generation 1 so seq 1 is superseded while seq 2 is fresh.
        let seen = host.stops.engages.load(Ordering::SeqCst);
        let cleared = estop_gen_scope(EstopGeneration { epoch, seq: 1 }, async {
            host.open_latch("d", seen)
        })
        .await;
        cleared.result.expect("clear seq 1 succeeds");
        assert!(!host.estopped());

        // Hold `latch_io` on a background OS thread to simulate a slow disk/receipt write.
        let (locked_tx, locked_rx) = std::sync::mpsc::channel();
        let (release_tx, release_rx) = std::sync::mpsc::channel();
        let host_holder = Arc::clone(&host);
        let holder_thread = std::thread::spawn(move || {
            let _io_guard = host_holder.latch_io.lock().expect("lock latch_io");
            let _ = locked_tx.send(());
            let _ = release_rx.recv();
        });
        locked_rx.recv().expect("holder acquired latch_io");

        // A superseded tagged stop (seq 1 <= cleared_through 1) returns without
        // waiting on `latch_io` and leaves the latch open.
        let host_superseded = Arc::clone(&host);
        // The limit only stops a stop that waits on `latch_io`, which is held
        // until the test lets it go; a stop that does not returns at once.
        let superseded_res = tokio::time::timeout(
            Duration::from_secs(5),
            tokio::spawn(async move {
                estop_gen_scope(EstopGeneration { epoch, seq: 1 }, async {
                    host_superseded.estop(&serde_json::Map::new()).await
                })
                .await
            }),
        )
        .await
        .expect("superseded stop must not block on latch_io")
        .expect("task joined");
        assert_eq!(superseded_res.is_error, Some(true));
        assert!(!host.estopped(), "superseded stop must not close latch");

        // A fresh tagged stop (seq 2 > 1) MUST close the in-memory latch
        // IMMEDIATELY, even while `latch_io` is still held!
        let host_fresh = Arc::clone(&host);
        let fresh_task = tokio::spawn(async move {
            estop_gen_scope(EstopGeneration { epoch, seq: 2 }, async {
                host_fresh.estop(&serde_json::Map::new()).await
            })
            .await
        });

        let deadline = tokio::time::Instant::now() + Duration::from_secs(5);
        while !host.estopped() {
            assert!(
                tokio::time::Instant::now() < deadline,
                "fresh tagged estop did not close the latch while latch_io was held"
            );
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
        assert!(host.estopped());
        let _ = release_tx.send(());
        holder_thread.join().expect("holder thread joined");

        let fresh_res = tokio::time::timeout(Duration::from_secs(5), fresh_task)
            .await
            .expect("fresh estop finishes once latch_io releases")
            .expect("task joined");
        assert_ne!(fresh_res.is_error, Some(true));
        assert!(host.estopped());
        assert!(latch_path(&receipts).exists());
    }

    #[tokio::test]
    async fn mutating_tools_enforce_monotonic_fencing_token_and_receipt_it() {
        use crate::caller::{lease_scope, LeaseContext};
        use crate::manifest::{SafetyClass, ToolSpec};
        use cerud::receipt::{read_all, ReceiptOutcome};

        let dir = tempfile::tempdir().expect("tempdir");
        let receipts = dir.path().join("fencing_receipts.log");
        let tag = format!("rcpd_fencing_{}", std::process::id());
        let mgr = TransportManager::init_for_test(
            TransportConfig {
                node_name: tag.clone(),
                ..Default::default()
            },
            cerulion_core::testing::iceoryx_test_config(),
        )
        .expect("transport");
        let journal_config = JournalConfig {
            calls_topic: format!("/{tag}/calls"),
            results_topic: format!("/{tag}/results"),
        };
        let latch = Arc::new(AtomicBool::new(false));
        let lock = ReceiptLock::acquire(&receipts).expect("lock");
        let journal =
            Journal::spawn(mgr, journal_config, Vec::new(), latch.clone()).expect("journal");
        let tools = vec![
            ToolSpec {
                name: "move_arm".to_string(),
                description: "Move arm".to_string(),
                safety_class: SafetyClass::Reversible,
                timeout_ms: 50,
                input_schema: serde_json::json!({
                    "type": "object",
                    "properties": {},
                    "additionalProperties": false
                }),
            },
            ToolSpec {
                name: "read_pose".to_string(),
                description: "Read pose".to_string(),
                safety_class: SafetyClass::Read,
                timeout_ms: 50,
                input_schema: serde_json::json!({
                    "type": "object",
                    "properties": {},
                    "additionalProperties": false
                }),
            },
        ];
        let host = ToolHost::open(tools, journal, latch, &receipts, lock).expect("host");
        assert_eq!(host.max_fencing_token(), 0);

        // 1. Mutating call with fencing_token = 1 advances high-water mark to 1
        //    (journal times out because no graph answers, which is after Intent).
        let res1 = lease_scope(
            LeaseContext {
                lease_id: "lease-1".to_string(),
                fencing_token: 1,
                remaining_ms: Some(5_000),
                received_at: Some(crate::caller::ArrivalTime::Instant(
                    std::time::Instant::now(),
                )),
            },
            host.call("move_arm", None),
        )
        .await;
        assert_eq!(host.max_fencing_token(), 1);
        let text1 = format!("{res1:?}");
        assert!(
            text1.contains("timeout"),
            "expected timeout after admission: {text1}"
        );

        // 2. Advance high-water mark to 2.
        let _ = lease_scope(
            LeaseContext {
                lease_id: "lease-2".to_string(),
                fencing_token: 2,
                remaining_ms: Some(5_000),
                received_at: Some(crate::caller::ArrivalTime::Instant(
                    std::time::Instant::now(),
                )),
            },
            host.call("move_arm", None),
        )
        .await;
        assert_eq!(host.max_fencing_token(), 2);

        // 3. Stale fencing_token = 1 is refused BEFORE Intent with stale_fencing_token.
        let stale = lease_scope(
            LeaseContext {
                lease_id: "lease-1".to_string(),
                fencing_token: 1,
                remaining_ms: Some(5_000),
                received_at: Some(crate::caller::ArrivalTime::Instant(
                    std::time::Instant::now(),
                )),
            },
            host.call("move_arm", None),
        )
        .await;
        assert_eq!(stale.is_error, Some(true));
        let stale_text = format!("{stale:?}");
        assert!(
            stale_text.contains("stale_fencing_token"),
            "expected stale_fencing_token: {stale_text}"
        );

        // 4. Missing lease headers once high-water mark > 0 is refused for mutating tools.
        let missing = host.call("move_arm", None).await;
        assert_eq!(missing.is_error, Some(true));
        let missing_text = format!("{missing:?}");
        assert!(
            missing_text.contains("stale_fencing_token"),
            "expected stale_fencing_token on missing header: {missing_text}"
        );

        // 4b. Queued/delayed active call whose remaining_ms has elapsed is refused with
        //     lease_expired BEFORE Intent.
        let expired_ctx = LeaseContext {
            lease_id: "lease-2".to_string(),
            fencing_token: 2,
            remaining_ms: Some(10),
            received_at: std::time::Instant::now()
                .checked_sub(Duration::from_millis(25))
                .map(crate::caller::ArrivalTime::Instant),
        };
        let expired = lease_scope(expired_ctx, host.call("move_arm", None)).await;
        assert_eq!(expired.is_error, Some(true));
        let expired_text = format!("{expired:?}");
        assert!(
            expired_text.contains("lease_expired"),
            "expected lease_expired for queued call past TTL: {expired_text}"
        );

        // 4c. Blocked directive refuses mutating tools with lease_held, but allows read-only
        //     manifest tools.
        let blocked_mut = crate::caller::lease_directive_scope(
            crate::caller::LeaseDirective::Blocked {
                reason: "lease_held:deadbeef".to_string(),
            },
            host.call("move_arm", None),
        )
        .await;
        assert_eq!(blocked_mut.is_error, Some(true));
        let blocked_mut_text = format!("{blocked_mut:?}");
        assert!(
            blocked_mut_text.contains("lease_held") && blocked_mut_text.contains("deadbeef"),
            "expected lease_held refusal: {blocked_mut_text}"
        );

        let blocked_read = crate::caller::lease_directive_scope(
            crate::caller::LeaseDirective::Blocked {
                reason: "lease_held:deadbeef".to_string(),
            },
            host.call("read_pose", None),
        )
        .await;
        let blocked_read_text = format!("{blocked_read:?}");
        assert!(
            !blocked_read_text.contains("lease_held"),
            "read-only manifest tool must succeed even when Blocked: {blocked_read_text}"
        );

        // 4d. Lease-free Clear directive at current high-water (2) succeeds for mutating tools,
        //     rejects stale Clear (1), and fences delayed Active calls for token 2.
        let stale_clear = crate::caller::lease_directive_scope(
            crate::caller::LeaseDirective::Clear {
                high_water_token: 1,
            },
            host.call("move_arm", None),
        )
        .await;
        assert!(
            format!("{stale_clear:?}").contains("stale_fencing_token"),
            "stale clear generation must be rejected"
        );

        let current_clear = crate::caller::lease_directive_scope(
            crate::caller::LeaseDirective::Clear {
                high_water_token: 2,
            },
            host.call("move_arm", None),
        )
        .await;
        assert!(
            format!("{current_clear:?}").contains("timeout"),
            "current clear generation must be admitted after release: {current_clear:?}"
        );

        let delayed_tok2 = lease_scope(
            LeaseContext {
                lease_id: "lease-2".to_string(),
                fencing_token: 2,
                remaining_ms: Some(5_000),
                received_at: Some(crate::caller::ArrivalTime::Instant(
                    std::time::Instant::now(),
                )),
            },
            host.call("move_arm", None),
        )
        .await;
        assert!(
            format!("{delayed_tok2:?}").contains("stale_fencing_token"),
            "delayed token 2 call after Clear(2) must be rejected: {delayed_tok2:?}"
        );

        // 5. Read-only tool is NOT blocked by stale or missing lease headers.
        let read_res = lease_scope(
            LeaseContext {
                lease_id: "lease-1".to_string(),
                fencing_token: 1,
                remaining_ms: Some(5_000),
                received_at: Some(crate::caller::ArrivalTime::Instant(
                    std::time::Instant::now(),
                )),
            },
            host.call("read_pose", None),
        )
        .await;
        let read_text = format!("{read_res:?}");
        assert!(
            !read_text.contains("stale_fencing_token"),
            "read-only tool must bypass fencing token check: {read_text}"
        );

        // 6. E-stop takes priority over stale fencing token.
        let _ = host.call(ESTOP_TOOL, None).await;
        let estopped = lease_scope(
            LeaseContext {
                lease_id: "lease-1".to_string(),
                fencing_token: 1,
                remaining_ms: Some(5_000),
                received_at: Some(crate::caller::ArrivalTime::Instant(
                    std::time::Instant::now(),
                )),
            },
            host.call("move_arm", None),
        )
        .await;
        let estopped_json: serde_json::Value = serde_json::from_str(
            estopped
                .content
                .first()
                .and_then(|c| c.as_text())
                .map(|t| t.text.as_str())
                .expect("text content"),
        )
        .expect("json refusal");
        assert_eq!(
            estopped_json["error"]["code"], "estopped",
            "e-stop must win over stale_fencing_token: {estopped_json}"
        );

        // 7. Audit log verifies cleanly and recorded fencing_token values.
        let entries = read_all(&receipts).expect("read receipts");
        assert!(entries.iter().any(|r| {
            r.verb == "move_arm"
                && r.outcome == ReceiptOutcome::Intent
                && r.fencing_token == Some(1)
        }));
        assert!(entries.iter().any(|r| {
            r.verb == "move_arm"
                && r.outcome == ReceiptOutcome::Intent
                && r.fencing_token == Some(2)
        }));
        assert!(entries.iter().any(|r| {
            r.verb == "move_arm"
                && r.outcome == ReceiptOutcome::Denied
                && r.fencing_token == Some(1)
        }));
        crate::audit::verify_log(&receipts).expect("receipt hash chain must verify");
    }

    #[test]
    fn unreadable_estop_closes_the_latch_without_waiting_for_the_generation_lock() {
        let dir = tempfile::tempdir().expect("tempdir");
        let (host, latch) = host("unreadable_nowait", &dir.path().join("log.jsonl"));
        let held = host.remote_gen.lock().expect("lock remote_gen");
        let (done_tx, done_rx) = std::sync::mpsc::channel();
        let closed = std::thread::scope(|scope| {
            scope.spawn(|| {
                let runtime = tokio::runtime::Builder::new_current_thread()
                    .build()
                    .expect("runtime");
                runtime.block_on(crate::caller::unreadable_estop_gen_scope(async {
                    host.admit_estop(None)
                }));
                let _ = done_tx.send(());
            });
            // The bound only ends a wait on the lock held here.
            let admitted = done_rx.recv_timeout(Duration::from_secs(5)).is_ok();
            let closed = latch.load(Ordering::SeqCst);
            drop(held);
            admitted && closed
        });
        assert!(closed, "the estop must close the latch at once");

        let seen = host.stops.engages.load(Ordering::SeqCst);
        let generation = crate::caller::EstopGeneration { epoch: 1, seq: 1 };
        let runtime = tokio::runtime::Builder::new_current_thread()
            .build()
            .expect("runtime");
        let opened = runtime.block_on(crate::caller::estop_gen_scope(generation, async {
            host.open_latch("d", seen)
        }));
        assert!(opened.result.is_err(), "a tagged clear is refused");
        assert!(host.estopped());
    }

    #[tokio::test]
    async fn cancelled_local_clear_keeps_the_hold_only_if_an_estop_overtook_it() {
        let dir = tempfile::tempdir().expect("tempdir");
        let (host, _latch) = host("cancelled_local_clear", &dir.path().join("log.jsonl"));
        let generation = crate::caller::EstopGeneration { epoch: 1, seq: 1 };
        let tagged_refused = || async {
            let result =
                crate::caller::estop_gen_scope(generation, host.call(ESTOP_CLEAR_TOOL, None)).await;
            result.is_error == Some(true)
        };
        for overtake in [true, false] {
            crate::caller::unreadable_estop_gen_scope(async { host.admit_estop(None) }).await;
            // No graph answers, so the first poll stops while waiting for it.
            let mut clear = Box::pin(host.call(ESTOP_CLEAR_TOOL, None));
            tokio::select! {
                biased;
                _ = &mut clear => panic!("the clear must wait for the graph"),
                () = std::future::ready(()) => {}
            }
            assert!(!host.estopped(), "the clear opened the latch");
            if overtake {
                host.admit_estop(None);
            }
            drop(clear);
            assert_eq!(tagged_refused().await, overtake);
        }
    }

    #[tokio::test(flavor = "current_thread")]
    async fn driver_clear_snapshots_engages_before_spawn_in_call_mcp() {
        use std::future::Future as _;
        let dir = tempfile::tempdir().expect("tempdir");
        let (host, _, _) = arm_host("pre_spawn_seen", dir.path());
        // Drive `call_mcp` past its synchronous pre-spawn prefix (which
        // snapshots `seen` and spawns the worker) without letting the worker
        // run yet on this current-thread runtime.
        let mut clear = Box::pin(host.call_mcp(ESTOP_CLEAR_TOOL.into(), None, || false));
        let waker = std::task::Waker::noop();
        let mut cx = std::task::Context::from_waker(waker);
        assert!(clear.as_mut().poll(&mut cx).is_pending());

        // An estop admitted after `call_mcp` accepted the clear request and
        // before the spawned worker starts must overtake the clear.
        assert!(host.admit_estop(None));
        host.stops
            .driver_stops_queued
            .fetch_add(1, Ordering::SeqCst);

        let reply = clear.await;
        assert_eq!(reply.is_error, Some(true));
        let body: serde_json::Value =
            serde_json::from_str(&reply.content[0].as_text().expect("text").text).expect("JSON");
        assert_eq!(body["error"]["code"], "estop_overtaken");
    }

    #[tokio::test(flavor = "current_thread")]
    async fn driver_estop_superseded_under_latch_io_keeps_stops_counters_balanced() {
        let dir = tempfile::tempdir().expect("tempdir");
        let (host, _, _) = arm_host("superseded_balance", dir.path());
        let gen1 = crate::caller::EstopGeneration {
            epoch: 0x0123_4567_89ab_cdef,
            seq: 1,
        };
        assert!(host.admit_estop(Some(gen1)));
        assert_eq!(host.stops.engages.load(Ordering::SeqCst), 1);
        assert_eq!(host.stops.driver_stops_queued.load(Ordering::SeqCst), 0);

        // Simulate a newer clear committing in the gap between `admit_estop`
        // and `driver_estop` acquiring `latch_io`.
        {
            let mut state = host
                .remote_gen
                .lock()
                .unwrap_or_else(std::sync::PoisonError::into_inner);
            state.cleared_through_seq = 1;
            host.latch.store(false, Ordering::SeqCst);
        }

        let reply =
            crate::caller::estop_gen_scope(gen1, host.driver_estop("late".into(), Some(gen1)))
                .await;
        assert_eq!(reply.is_error, Some(true));
        let body: serde_json::Value =
            serde_json::from_str(&reply.content[0].as_text().expect("text").text).expect("JSON");
        assert_eq!(body["error"]["code"], "estop_superseded");
        assert!(!host.estopped());
        assert_eq!(
            host.stops.driver_stops_queued.load(Ordering::SeqCst),
            host.stops.engages.load(Ordering::SeqCst),
            "superseded driver estop must not wedge Stops::overtake"
        );
        assert!(!host.stops.overtake(1, 0));
    }
    /// Run an already-open driver clear and call `interfere` after its first
    /// receipt, while the clear waits for `latch_io`. Returns the error code,
    /// if any, and the clear's receipt stages.
    async fn interfere_with_open_clear<F, Fut>(
        host: &Arc<ToolHost>,
        dir: &Path,
        generation: Option<crate::caller::EstopGeneration>,
        cancel: Option<crate::journal::Cancel>,
        interfere: F,
    ) -> (Option<String>, Vec<String>)
    where
        F: FnOnce() -> Fut,
        Fut: std::future::Future<Output = ()>,
    {
        let log = dir.join("log.jsonl");
        let stages = || -> Vec<String> {
            cerud::receipt::read_all(&log)
                .unwrap_or_default()
                .iter()
                .filter(|r| r.verb == ESTOP_CLEAR_TOOL)
                .map(|r| format!("{:?}", r.outcome))
                .collect()
        };
        let (locked_tx, locked_rx) = std::sync::mpsc::channel();
        let (release_tx, release_rx) = std::sync::mpsc::channel::<()>();
        let holder = Arc::clone(host);
        let holder = std::thread::spawn(move || {
            let _io = holder.latch_io.lock().expect("latch_io");
            let _ = locked_tx.send(());
            let _ = release_rx.recv();
        });
        locked_rx.recv().expect("holder acquired latch_io");
        let h = Arc::clone(host);
        let clear = tokio::spawn(async move {
            let call = h.driver_clear(String::new(), "d".into(), cancel, None);
            match generation {
                Some(generation) => crate::caller::estop_gen_scope(generation, call).await,
                None => call.await,
            }
        });
        tokio::time::timeout(Duration::from_secs(10), async {
            while stages().is_empty() {
                tokio::time::sleep(Duration::from_millis(5)).await;
            }
        })
        .await
        .expect("the clear writes a receipt before it commits");
        interfere().await;
        drop(release_tx);
        holder.join().expect("holder");
        let reply = clear.await.expect("clear task");
        let body: serde_json::Value =
            serde_json::from_str(&reply.content[0].as_text().expect("text").text).expect("JSON");
        let code = body["error"]["code"].as_str().map(str::to_owned);
        assert_eq!(reply.is_error == Some(true), code.is_some(), "{body}");
        (code, stages())
    }

    fn open_clear_observation(seq: u64, latched: bool, generation: u64) -> String {
        format!(
            r#"{{"seq":{seq},"observed_at_ns":1,"motion":"stopped","operation":null,"stop":{{"latched":{latched},"generation":{generation}}},"joints":{{"shoulder":{{"position":0.25,"velocity":0,"effort":0}}}}}}"#
        )
    }

    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn an_overtaken_already_open_clear_is_never_receipted_ok() {
        let dir = tempfile::tempdir().expect("tempdir");
        let (host, mgr, commands) = arm_host("open_clear_overtaken", dir.path());
        let mut publisher = mgr
            .create_publisher_simple(
                &commands.replace("/commands", "/observations"),
                cerulion_core::wire::MaxSliceLen::const_new(4096),
            )
            .expect("observation publisher");
        tokio::time::timeout(Duration::from_secs(15), async {
            while !matches!(host.driver_observation(false), Ok(Some(_))) {
                let mut proxy = publisher.loan_proxy::<RosString>().expect("loan");
                proxy
                    .set_data(&open_clear_observation(1, false, 0))
                    .expect("set");
                drop(proxy);
                tokio::time::sleep(Duration::from_millis(5)).await;
            }
        })
        .await
        .expect("the journal saw the observation");
        let generation = crate::caller::EstopGeneration { epoch: 7, seq: 3 };
        let (code, stages) =
            interfere_with_open_clear(&host, dir.path(), Some(generation), None, || {
                let host = Arc::clone(&host);
                async move {
                    assert!(host.admit_estop(None));
                }
            })
            .await;
        assert_eq!(code.as_deref(), Some("estop_overtaken"));
        assert_eq!(stages, ["Intent", "Denied"]);
        assert_eq!(host.remote_gen.lock().unwrap().cleared_through_seq, 0);
    }

    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn an_already_open_clear_rereads_the_observation_before_committing() {
        // (later stop state, or None to let the observation expire; refusal)
        let cases = [
            (Some((true, 0)), Some("estop_overtaken")),
            (Some((false, 1)), Some("estop_overtaken")),
            (None, Some("source_stale")),
            (Some((false, 0)), None),
        ];
        for (case, (later, expected)) in cases.into_iter().enumerate() {
            let dir = tempfile::tempdir().expect("tempdir");
            let (host, mgr, commands) = arm_host(&format!("open_clear_reread{case}"), dir.path());
            host.needs_local_clear.store(1, Ordering::SeqCst);
            let mut publisher = mgr
                .create_publisher_simple(
                    &commands.replace("/commands", "/observations"),
                    cerulion_core::wire::MaxSliceLen::const_new(4096),
                )
                .expect("observation publisher");
            let mut observe = async |seq: u64, latched: bool, generation: u64| {
                tokio::time::timeout(Duration::from_secs(15), async {
                    while !matches!(
                        host.driver_observation(false),
                        Ok(Some((seen, _))) if seen.seq == seq
                    ) {
                        let mut proxy = publisher.loan_proxy::<RosString>().expect("loan");
                        proxy
                            .set_data(&open_clear_observation(seq, latched, generation))
                            .expect("set");
                        drop(proxy);
                        tokio::time::sleep(Duration::from_millis(5)).await;
                    }
                })
                .await
                .expect("the journal saw the observation");
            };
            observe(1, false, 0).await;
            let (code, stages) =
                interfere_with_open_clear(&host, dir.path(), None, None, || async {
                    match later {
                        Some((latched, generation)) => observe(2, latched, generation).await,
                        None => tokio::time::sleep(crate::journal::DRIVER_FRESHNESS).await,
                    }
                })
                .await;
            assert_eq!(code.as_deref(), expected, "case {case}");
            let held = host.needs_local_clear.load(Ordering::SeqCst);
            if expected.is_some() {
                assert_eq!(stages, ["Intent", "Denied"], "case {case}");
                assert_eq!(held, 1, "case {case}");
            } else {
                assert_eq!(stages, ["Intent", "Ok"], "case {case}");
                assert_eq!(held, 0, "case {case}");
            }
        }
    }
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn stop_decisions_under_the_lock_use_the_decoded_stop_state() {
        // Overwriting the cached text shows whether a decision made under
        // `latch_io` decodes the observation there.
        let dir = tempfile::tempdir().expect("tempdir");
        let (host, mgr, commands) = arm_host("decoded_stop_state", dir.path());
        let mut publisher = mgr
            .create_publisher_simple(
                &commands.replace("/commands", "/observations"),
                cerulion_core::wire::MaxSliceLen::const_new(4096),
            )
            .expect("observation publisher");
        {
            let mut proxy = publisher.loan_proxy::<RosString>().expect("loan");
            proxy
                .set_data(&open_clear_observation(1, false, 5))
                .expect("set");
        }
        tokio::time::timeout(Duration::from_secs(15), async {
            while !matches!(host.driver_observation(false), Ok(Some(_))) {
                tokio::time::sleep(Duration::from_millis(5)).await;
            }
        })
        .await
        .expect("the journal saw the observation");
        let (code, stages) = interfere_with_open_clear(&host, dir.path(), None, None, || async {
            host.journal.overwrite_driver_text("not an observation");
        })
        .await;
        assert_eq!(code, None);
        assert_eq!(stages, ["Intent", "Ok"]);

        assert!(host.admit_estop(None));
        let h = Arc::clone(&host);
        let stop = tokio::spawn(async move { h.driver_estop("d".into(), None).await });
        tokio::time::timeout(Duration::from_secs(10), async {
            while host.stops.driver_stops_queued.load(Ordering::SeqCst) == 0 {
                tokio::time::sleep(Duration::from_millis(5)).await;
            }
        })
        .await
        .expect("the stop was queued");
        stop.abort();
        assert_eq!(host.stops.stop_generation.load(Ordering::SeqCst), 6);
    }
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn an_already_open_clear_cancelled_before_it_commits_changes_nothing() {
        let dir = tempfile::tempdir().expect("tempdir");
        let (host, mgr, commands) = arm_host("open_clear_cancelled", dir.path());
        host.needs_local_clear.store(1, Ordering::SeqCst);
        let mut publisher = mgr
            .create_publisher_simple(
                &commands.replace("/commands", "/observations"),
                cerulion_core::wire::MaxSliceLen::const_new(4096),
            )
            .expect("observation publisher");
        tokio::time::timeout(Duration::from_secs(15), async {
            while !matches!(host.driver_observation(false), Ok(Some(_))) {
                let mut proxy = publisher.loan_proxy::<RosString>().expect("loan");
                proxy
                    .set_data(&open_clear_observation(1, false, 0))
                    .expect("set");
                drop(proxy);
                tokio::time::sleep(Duration::from_millis(5)).await;
            }
        })
        .await
        .expect("the journal saw the observation");
        let cancelled = Arc::new(AtomicBool::new(false));
        let flag = Arc::clone(&cancelled);
        let cancel = crate::journal::Cancel::new(move || flag.load(Ordering::SeqCst));
        let (code, stages) =
            interfere_with_open_clear(&host, dir.path(), None, Some(cancel), || async {
                cancelled.store(true, Ordering::SeqCst);
            })
            .await;
        assert_eq!(code.as_deref(), Some("cancelled"));
        assert_eq!(stages, ["Intent", "Denied"]);
        assert_eq!(host.needs_local_clear.load(Ordering::SeqCst), 1);
    }
    /// Wait until `done` holds.
    async fn until(what: &str, mut done: impl FnMut() -> bool) {
        tokio::time::timeout(Duration::from_secs(15), async {
            while !done() {
                tokio::time::sleep(Duration::from_millis(5)).await;
            }
        })
        .await
        .unwrap_or_else(|_| panic!("timed out waiting until {what}"));
    }

    fn send_text(publisher: &mut cerulion_core::CerulionPublisher, text: &str) {
        let mut proxy = publisher.loan_proxy::<RosString>().expect("loan");
        proxy.set_data(text).expect("set");
    }

    /// An observation publisher for `commands` whose first frame, open at
    /// `generation`, is decoded. The decoder is then stalled and `newer`
    /// waits for it.
    async fn stall_decoder_with(
        host: &ToolHost,
        mgr: &TransportManager,
        commands: &str,
        generation: u64,
        newer: &str,
    ) -> cerulion_core::CerulionPublisher {
        let mut publisher = mgr
            .create_publisher_simple(
                &commands.replace("/commands", "/observations"),
                cerulion_core::wire::MaxSliceLen::const_new(4096),
            )
            .expect("observation publisher");
        send_text(
            &mut publisher,
            &open_clear_observation(1, false, generation),
        );
        until("the first observation is decoded", || {
            matches!(host.driver_observation(false), Ok(Some(_)))
        })
        .await;
        host.journal.stall_decoder(true);
        send_text(&mut publisher, newer);
        until("the newer frame waits for the decoder", || {
            host.journal.decoder_has_waiting()
        })
        .await;
        publisher
    }

    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn an_estop_is_published_while_an_observation_is_being_decoded() {
        let dir = tempfile::tempdir().expect("tempdir");
        let (host, mgr, commands) = arm_host("stalled_decoder", dir.path());
        let tap = mgr.create_subscriber(&commands).expect("tap");
        let newer = open_clear_observation(2, true, 9);
        let _publisher = stall_decoder_with(&host, &mgr, &commands, 5, &newer).await;

        let h = Arc::clone(&host);
        let stop = tokio::spawn(async move { h.call_mcp(ESTOP_TOOL.into(), None, || false).await });
        let mut seen = Vec::new();
        until("the stop is published", || {
            seen.extend(crate::journal::drain_strings(&tap, &commands));
            !seen.is_empty()
        })
        .await;
        let frame: serde_json::Value = serde_json::from_str(&seen[0]).expect("JSON");
        assert_eq!(frame["tool"], ESTOP_TOOL);
        // The newest decoded generation, plus one.
        assert_eq!(frame["args"]["stop_generation"], 6);
        assert!(host.estopped());
        assert!(host.journal.decoder_has_waiting());
        stop.abort();

        // Once decoded, the newer frame is what readers see.
        host.journal.stall_decoder(false);
        until("the decoder catches up", || {
            matches!(
                host.journal.driver_stop(false),
                Ok(Some((stop, _))) if stop.latched && stop.generation == 9
            )
        })
        .await;
    }

    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn an_already_open_clear_waits_for_an_observation_being_decoded() {
        for (release, expected) in [(true, "estop_overtaken"), (false, "source_stale")] {
            let dir = tempfile::tempdir().expect("tempdir");
            let (host, mgr, commands) = arm_host(&format!("clear_waits_{release}"), dir.path());
            host.needs_local_clear.store(1, Ordering::SeqCst);
            let newer = open_clear_observation(2, true, 1);
            let _publisher = stall_decoder_with(&host, &mgr, &commands, 0, &newer).await;
            let log = dir.path().join("log.jsonl");
            let stages = || -> Vec<String> {
                cerud::receipt::read_all(&log)
                    .unwrap_or_default()
                    .iter()
                    .map(|r| format!("{:?}", r.outcome))
                    .collect()
            };
            let h = Arc::clone(&host);
            let clear =
                tokio::spawn(
                    async move { h.driver_clear(String::new(), "d".into(), None, None).await },
                );
            until("the clear wrote its intent", || !stages().is_empty()).await;
            if release {
                assert!(!clear.is_finished(), "the clear waits for the decoder");
                host.journal.stall_decoder(false);
            }
            let reply = tokio::time::timeout(Duration::from_secs(10), clear)
                .await
                .expect("the wait is bounded")
                .expect("clear task");
            let body: serde_json::Value =
                serde_json::from_str(&reply.content[0].as_text().expect("text").text)
                    .expect("JSON");
            assert_eq!(body["error"]["code"], expected, "{body}");
            assert_eq!(stages(), ["Intent", "Denied"]);
            assert_eq!(host.needs_local_clear.load(Ordering::SeqCst), 1);
        }
    }
}
