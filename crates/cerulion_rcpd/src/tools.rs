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
use crate::camera::CameraFeed;
use crate::journal::{Cancel, Journal, JournalError, Stops, MAX_CALL_JSON_BYTES};
use crate::manifest::{DiscoveryConfig, EstopClear, SafetyClass, ToolSpec};
use crate::{BodyView, Rcp, RcpdError};

pub(crate) mod arm;
pub(crate) mod discover;
pub(crate) mod locate;
pub(crate) mod look;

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
/// absent. An existing file is left untouched.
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
    if latch_file.try_exists().map_err(|e| fail("check", e))? {
        return Ok(());
    }
    use std::io::Write;
    let mut file = File::options()
        .create_new(true)
        .write(true)
        .open(&latch_file)
        .map_err(|e| fail("create", e))?;
    file.write_all(b"rcp 2 start\n")
        .and_then(|()| file.sync_all())
        .map_err(|e| fail("sync", e))?;
    // Syncing the file does not persist its new directory entry; without the
    // parent's sync a power loss can drop the marker a later RCP 1 start
    // reads to decide whether it starts stopped.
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
        match self.try_record(caller, verb, digest, outcome) {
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
        self.0
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .record(caller, verb, digest, outcome)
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

/// The tools, the receipt log, the e-stop latch and the journal.
pub struct ToolHost {
    pub(crate) grips: arm::GripSession,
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
    discovery: Option<discover::DiscoveryHost>,
    camera_feed: CameraFeed,
    /// Held while the latch and its file change together.
    latch_io: Mutex<()>,
    /// The stop counters; a clear refuses when `engages` moved between the
    /// clear's request and the clear taking effect.
    stops: Arc<Stops>,
    /// Each move queued and not yet answered, by `call_id`. Whoever removes
    /// an entry writes its terminal receipt: the move's own task, or
    /// [`ToolHost::end_session`].
    moves: Mutex<std::collections::BTreeMap<u64, arm::InFlight>>,
    shutting_down: AtomicBool,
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
        JournalError::Fenced => "preempted",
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
            grips: arm::GripSession::default(),
            journal,
            latch,
            latch_file,
            receipts: ReceiptSink(Arc::new(Mutex::new(log))),
            call_lock: tokio::sync::Mutex::new(()),
            estop_clear: EstopClear::Agent,
            rcp: Rcp::V1,
            body: None,
            discovery: None,
            camera_feed: CameraFeed::default(),
            latch_io: Mutex::new(()),
            stops: Arc::default(),
            moves: Mutex::default(),
            shutting_down: AtomicBool::new(false),
            call_epoch,
            next_call: AtomicU64::new(1),
            _log_lock: lock,
        })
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

    /// Enable the configured discovery tools.
    #[must_use]
    pub fn with_discovery(mut self, config: Option<DiscoveryConfig>) -> Self {
        self.discovery = config.map(discover::DiscoveryHost::new);
        self
    }

    /// The shared Body, exposed only under RCP 2.
    pub fn body(&self) -> Option<&BodyView> {
        self.shared_body().map(Arc::as_ref)
    }

    fn shared_body(&self) -> Option<&Arc<BodyView>> {
        self.body.as_ref().filter(|_| self.rcp.is_v2())
    }

    fn arm_body(&self) -> Option<&Arc<BodyView>> {
        self.shared_body().filter(|body| body.is_arm())
    }

    /// Attach the read handle for the configured camera store.
    #[must_use]
    pub fn with_camera_feed(mut self, feed: CameraFeed) -> Self {
        self.camera_feed = feed;
        self
    }

    /// The handle for state reads.
    pub fn journal(&self) -> &Journal {
        &self.journal
    }

    /// Whether the e-stop latch is closed.
    pub fn estopped(&self) -> bool {
        self.latch.load(Ordering::SeqCst)
    }

    /// A fresh `call_id`: the start epoch's 20 bits above a 32-bit counter,
    /// which keeps every id below 2^52, exact as a JSON double.
    fn next_call_id(&self) -> u64 {
        let counter = self.next_call.fetch_add(1, Ordering::Relaxed) & 0xFFFF_FFFF;
        (self.call_epoch << 32) | counter
    }

    fn record(&self, verb: &str, digest: &str, outcome: ReceiptOutcome) -> Option<Receipt> {
        self.receipts
            .record(&crate::caller::current(), verb, digest, outcome)
    }

    /// A handle on this host's receipt log for other writers.
    pub fn receipt_sink(&self) -> ReceiptSink {
        self.receipts.clone()
    }

    /// `tools/list`: the manifest's tools, stop tools, and any configured Body,
    /// arm, or discovery tools.
    pub fn list(&self) -> Vec<Tool> {
        let driver = self.rcp.is_v2() && self.journal.has_driver();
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
                    if driver {
                        "Every daemon session starts with the e-stop engaged. This robot lets the \
                         agent clear it when the workspace is safe. Waits behind a call in flight."
                    } else {
                        "Clear the e-stop latch so motion calls run again. Waits behind a call in \
                         flight; the graph is told with its own journaled frame."
                    },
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
        if let Some(body) = self.arm_body() {
            out.extend(arm::catalog(body, driver));
            out.push(look::tool());
            out.push(locate::tool());
        }
        if let Some(discovery) = &self.discovery {
            if self.body().is_none() {
                out.push(discover::state_tool());
            }
            out.push(discover::report_tool());
            if discovery.probing_enabled() {
                out.push(discover::probe_tool());
            }
        }
        out
    }

    /// `tools/call` from MCP. An arm command, a probe, a driver `estop_clear` or a
    /// driver `estop` runs on its own task. `client_cancelled` (read before
    /// the command is queued and again when the journal takes it) and a
    /// dropped request cancel an arm command or a clear only while it is not
    /// yet dispatched; a driver `estop` never reads them and always publishes.
    pub(crate) async fn call_mcp(
        self: &Arc<Self>,
        grips: &arm::GripSession,
        name: String,
        args: Option<JsonObject>,
        client_cancelled: impl Fn() -> bool + Send + Sync + 'static,
    ) -> CallToolResult {
        let driver = self.rcp.is_v2() && self.journal.has_driver();
        let urgent_stop = name == ESTOP_TOOL && driver;
        let driver_clear = name == ESTOP_CLEAR_TOOL && driver;
        let arm_motion = self.arm_body().is_some_and(|b| arm::motion(b, &name));
        let probe = name == discover::PROBE_JOINT
            && self
                .discovery
                .as_ref()
                .is_some_and(discover::DiscoveryHost::probing_enabled);
        if let Some(body) = self.arm_body().filter(|_| name == arm::STATE) {
            return self
                .arm_call(body, grips, &name, args.unwrap_or_default(), None)
                .await;
        }
        if !urgent_stop && !driver_clear && !arm_motion && !probe {
            return self.call(&name, args).await;
        }
        if urgent_stop {
            self.begin_estop();
        }
        let cancel_on_drop = arm::CancelOnDrop::new(client_cancelled);
        let cancel = cancel_on_drop.cancel();
        let host = self.clone();
        let grips = grips.clone();
        let caller = crate::caller::remote();
        let worker = async move {
            let call = async {
                let args = args.unwrap_or_default();
                if urgent_stop {
                    host.estop_after_engage(&args).await
                } else if driver_clear {
                    host.estop_clear(&args, Some(cancel)).await
                } else if probe {
                    host.probe_joint(args, &grips, Some(cancel)).await
                } else {
                    host.arm_call(
                        host.arm_body().expect("arm Body"),
                        &grips,
                        &name,
                        args,
                        Some(cancel),
                    )
                    .await
                }
            };
            match caller {
                Some(caller) => crate::caller::scope(caller, call).await,
                None => call.await,
            }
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
        if let Some(discovery) = &self.discovery {
            match name {
                discover::DISCOVER_BODY => return self.discover_body(discovery, args).await,
                discover::PROBE_JOINT if discovery.probing_enabled() => {
                    return self.probe_joint(args, &self.grips, None).await;
                }
                arm::STATE if self.body().is_none() => return self.discovery_state(args),
                arm::MOVE | arm::MOVE_TIP | arm::GRASP | arm::RELEASE | arm::HOLD
                    if self.body().is_none() =>
                {
                    let digest = args_digest(&Value::Object(args));
                    let receipt = self.record(name, &digest, ReceiptOutcome::Denied);
                    return refusal(
                        "body_unconfirmed",
                        "motion requires a declared arm Body",
                        receipt.as_ref(),
                        Value::Null,
                    );
                }
                _ => {}
            }
        }
        if let Some(body) = self.arm_body().filter(|_| name == locate::LOCATE) {
            return self.locate(body, args).await;
        }
        if name == look::LOOK && self.arm_body().is_some() {
            return self.look(args);
        }
        if let Some(body) = self
            .arm_body()
            .filter(|b| name == arm::STATE || arm::motion(b, name))
        {
            return self.arm_call(body, &self.grips, name, args, None).await;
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
                match (
                    self.body().is_some() || self.discovery.is_some(),
                    self.estop_clear,
                ) {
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
        // A mutating call's intent is on disk before the call is published.
        let intent = if mutating {
            match self.record(name, &digest, ReceiptOutcome::Intent) {
                Some(receipt) => Some(receipt),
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

    fn begin_estop(&self) {
        // Count the engage, then close the latch, before anything that can
        // fail or wait.
        self.stops.engages.fetch_add(1, Ordering::SeqCst);
        self.latch.store(true, Ordering::SeqCst);
    }

    async fn estop(&self, args: &JsonObject) -> CallToolResult {
        self.begin_estop();
        self.estop_after_engage(args).await
    }

    async fn estop_after_engage(&self, args: &JsonObject) -> CallToolResult {
        let reason = reason_arg(args);
        if self.rcp.is_v2() && self.journal.has_driver() {
            return self.driver_estop(reason, ESTOP_TIMEOUT).await;
        }
        let clean = json!({ "reason": reason });
        let digest = args_digest(&clean);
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
        // `engage_latch` returns with the frame queued and `latch_io`
        // released; its failed writes are logged after that.
        let (intent, answer) = self
            .engage_latch(&reason, &digest, call_id, frame)
            .log_failures(&self.latch_file);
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

    /// The locked half of `estop`, after its lock-free close: inside
    /// `latch_io`, close the latch again, write the file when it is absent,
    /// write the `intent` receipt, and queue the e-stop frame on the journal's
    /// urgent queue. A clear that takes the lock next queues its own frame
    /// after this one. Writes neither error line itself: a failed file or
    /// receipt write is returned in the [`Engaged`], with the future that
    /// waits for the graph's answer.
    fn engage_latch(
        &self,
        reason: &str,
        digest: &str,
        call_id: u64,
        frame: String,
    ) -> Engaged<impl std::future::Future<Output = Result<Value, JournalError>> + Send + 'static>
    {
        let _io = self.latch_io.lock().unwrap_or_else(PoisonError::into_inner);
        // Closed again under the lock: a clear that opened the latch after
        // the lock-free close has released the lock by now.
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
        Engaged {
            intent,
            latch_file_error,
            answer: self.journal.urgent(call_id, frame, ESTOP_TIMEOUT),
        }
    }

    /// The locked half of `estop_clear`: inside `latch_io`, refuse when an
    /// `estop` was called since `seen` was read from `engages` (receipted
    /// `error:estop_overtaken`, nothing changed); otherwise write the `intent`
    /// receipt, delete the file (under [`Rcp::V1`] only) and open the latch.
    /// Writes no error line itself: why a receipt was not written is returned
    /// in the [`Opened`], with the intent and whether the latch was closed, or
    /// the refusal.
    fn open_latch(&self, digest: &str, seen: u64) -> Opened {
        let _io = self.latch_io.lock().unwrap_or_else(PoisonError::into_inner);
        let caller = crate::caller::current();
        let record = |outcome: ReceiptOutcome| {
            self.receipts
                .try_record(&caller, ESTOP_CLEAR_TOOL, digest, outcome)
        };
        if self.stops.engages.load(Ordering::SeqCst) != seen {
            let overtaken = record(ReceiptOutcome::Error(String::from("estop_overtaken")));
            return Opened::refused(overtaken, |receipt| {
                refusal(
                    "estop_overtaken",
                    "an estop engaged after the clear was requested; the e-stop is engaged",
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
        Opened::cleared(intent, self.latch.swap(false, Ordering::SeqCst))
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
            return self.driver_clear(reason, digest, cancel).await;
        }
        let clean = json!({ "reason": reason });
        // Read before waiting behind a call in flight: an estop engaged while
        // this clear waits is not cleared by it.
        let seen = self.stops.engages.load(Ordering::SeqCst);
        let _serial = self.call_lock.lock().await;
        // `open_latch` returns with `latch_io` released; a receipt it could
        // not write is logged after that.
        let (intent, was_estopped) = match self.open_latch(&digest, seen).log_failure() {
            Ok(opened) => opened,
            Err(refused) => return refused,
        };
        if !was_estopped {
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

    /// An RCP 2 host over the arm Body fixture, confirmed for motion, with a
    /// driver whose topics are private to `tag` and its latch open, with its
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
        let mut body = crate::BodyView::load(dir, "card.yaml", "arm.urdf").expect("arm Body");
        body.confirm_for_test();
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

    /// Publish a driver observation of the shoulder at 0.25 on the arm host's
    /// observation topic until the journal holds it.
    async fn observe(host: &ToolHost, mgr: &TransportManager, commands: &str, latched: bool) {
        let topic = commands.replace("/commands", "/observations");
        let mut publisher = mgr
            .create_publisher_simple(&topic, cerulion_core::wire::MaxSliceLen::const_new(4096))
            .expect("observation publisher");
        let observation = serde_json::json!({
            "seq": 1, "observed_at_ns": 1, "motion": "idle", "operation": null,
            "stop": {"latched": latched, "generation": 0},
            "joints": {"shoulder": {"position": 0.25, "velocity": 0, "effort": 0}},
        })
        .to_string();
        tokio::time::timeout(Duration::from_secs(15), async {
            while !matches!(host.driver_observation(false), Ok(Some(_))) {
                let mut proxy = publisher.loan_proxy::<RosString>().expect("loan");
                proxy.set_data(&observation).expect("set");
                drop(proxy);
                tokio::time::sleep(Duration::from_millis(5)).await;
            }
        })
        .await
        .expect("the journal saw the observation");
    }

    /// The `verb:outcome` of every receipt in `dir`'s log.
    fn stages(dir: &Path) -> Vec<String> {
        cerud::receipt::read_all(&dir.join("log.jsonl"))
            .expect("receipts")
            .iter()
            .map(|r| format!("{}:{:?}", r.verb, r.outcome))
            .collect()
    }

    /// The JSON of a tool result's first text block.
    fn body_of(result: &rmcp::model::CallToolResult) -> serde_json::Value {
        serde_json::from_str(&result.content[0].as_text().expect("text").text).expect("JSON")
    }

    #[tokio::test(flavor = "multi_thread")]
    async fn a_move_a_hold_fenced_or_a_cancel_dropped_before_dispatch_is_never_published() {
        // docs/rcp.md, Arm driver tools: "A `hold` fences every move queued
        // before it: that move is not published and returns `preempted` with
        // reason `hold`, receipted `error:preempted`", and a move whose MCP
        // request is cancelled before it is published is never published.
        // Each event lands as the journal takes the queued move.
        let dir = tempfile::tempdir().expect("tempdir");
        let (host, mgr, commands) = arm_host("fenced_move", dir.path());
        let stop = Arc::new(AtomicBool::new(false));
        let tap = tap(mgr.clone(), commands.clone(), stop.clone());
        observe(&host, &mgr, &commands, false).await;
        let args = || {
            serde_json::json!({"targets":{"shoulder":{"position":1.0,"speed":0.5}}})
                .as_object()
                .cloned()
        };
        let journal_read = |on_journal: Arc<dyn Fn() + Send + Sync>| {
            let reads = std::sync::atomic::AtomicU32::new(0);
            move || {
                let journal = reads.fetch_add(1, Ordering::SeqCst) >= 1;
                if journal {
                    on_journal();
                }
                false
            }
        };
        let stops = host.stops.clone();
        let hold_queued = journal_read(Arc::new(move || stops.queue_hold()));
        let fenced = body_of(
            &host
                .call_mcp(&host.grips, "move_joints".into(), args(), hold_queued)
                .await,
        );
        assert_eq!(fenced["outcome"], "preempted");
        assert_eq!(fenced["reason"], "hold");
        assert!(fenced.get("may_have_executed").is_none());
        let open_once = || {
            let reads = std::sync::atomic::AtomicU32::new(0);
            move || reads.fetch_add(1, Ordering::SeqCst) >= 1
        };
        let cancelled = body_of(
            &host
                .call_mcp(&host.grips, "move_joints".into(), args(), open_once())
                .await,
        );
        assert_eq!(cancelled["error"]["code"], "cancelled");
        let early = body_of(
            &host
                .call_mcp(&host.grips, "move_joints".into(), args(), || true)
                .await,
        );
        assert_eq!(early["error"]["code"], "cancelled");
        assert!(!host.estopped(), "nothing moved, so no stop is owed");
        tokio::time::sleep(Duration::from_millis(50)).await;
        stop.store(true, Ordering::Relaxed);
        assert!(tap.join().expect("tap").is_empty(), "nothing was published");
        assert_eq!(
            stages(dir.path()),
            [
                "move_joints:Intent",
                "move_joints:Error(\"preempted\")",
                "move_joints:Intent",
                "move_joints:Denied",
                // Cancelled before the move was queued: no intent.
                "move_joints:Denied",
            ]
        );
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
        let hold = host
            .call_mcp(&host.grips, "hold".into(), None, || true)
            .await;
        let body: serde_json::Value =
            serde_json::from_str(&hold.content[0].as_text().expect("text").text).expect("JSON");
        assert_eq!(body["error"], cancelled);
        host.latch.store(true, Ordering::SeqCst);
        let clear = host
            .call_mcp(&host.grips, ESTOP_CLEAR_TOOL.into(), None, || true)
            .await;
        let body: serde_json::Value =
            serde_json::from_str(&clear.content[0].as_text().expect("text").text).expect("JSON");
        assert_eq!(body["error"], cancelled);
        assert!(host.estopped(), "a cancelled clear leaves the latch closed");
        let estop = host
            .call_mcp(&host.grips, ESTOP_TOOL.into(), None, || true)
            .await;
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
        let hold = host
            .call_mcp(&host.grips, "hold".into(), None, open_once())
            .await;
        let body: serde_json::Value =
            serde_json::from_str(&hold.content[0].as_text().expect("text").text).expect("JSON");
        assert_eq!(body["error"], cancelled);
        // A clear is queued only on a fresh, latched driver observation.
        observe(&host, &mgr, &commands, true).await;
        host.latch.store(true, Ordering::SeqCst);
        let clear = host
            .call_mcp(&host.grips, ESTOP_CLEAR_TOOL.into(), None, open_once())
            .await;
        let body: serde_json::Value =
            serde_json::from_str(&clear.content[0].as_text().expect("text").text).expect("JSON");
        assert_eq!(body["error"], cancelled);
        assert!(host.estopped());
        tokio::time::sleep(Duration::from_millis(50)).await;
        stop.store(true, Ordering::Relaxed);
        assert!(tap.join().expect("tap").is_empty(), "nothing was published");
        // The clear wrote its intent before it was queued.
        assert_eq!(
            stages(dir.path()),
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
}
