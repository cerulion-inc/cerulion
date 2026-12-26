// SPDX-License-Identifier: AGPL-3.0-only
//! Exact replay of one ROS 2 process: the delivery log and the replay gate.
//!
//! `CERULION_RMW_DELIVERY_LOG=<dir>` RECORDS what this process consumed, in
//! the order it consumed it, into `<dir>/<exe>-<pid>.rdl.mcap`: every take
//! (plain, loaned, sequence and adopted subscription takes, service requests
//! and client responses, with the payload body), every `rmw_wait` return (the
//! ready entities, the return code, the timeout rcl passed), every graph-query
//! answer, and a 64-bit FNV-1a hash of every output.
//!
//! `CERULION_RMW_REPLAY=<file>` REPLAYS one recorded process against its log:
//! `runtime::runtime()` initializes the transport on a private
//! `cer_resim_<slot:08x>_` shared-memory namespace (via
//! `cerulion_core::resim_slots::init_process_resim_transport`), each `rmw_wait`
//! reports the recorded readiness (see [`gate`]) without probing the transport
//! or waiting for wall time, each take is served from the log and decoded by
//! the same bridge, and each output's hash is compared segment by segment with
//! the recording (see [`oracle`]). The result is written to
//! `<file>.verdict.json`.
//!
//! Setting both variables is refused. Processes that serialize `rmw_wait` on a
//! shared wait set (`rclcpp::MultiThreadedExecutor`) are recorded and replayed
//! by lane; thread-pool workers that take without waiting (`rclpy`'s
//! `MultiThreadedExecutor`) are refused by name ([`detect`]). With neither
//! variable set every hook costs one `OnceLock` load: [`mode`] is initialized
//! at the first rmw call and every hook site branches on [`Mode::Off`] before
//! doing anything else.
//!
//! The user page is `docs/ros2_replay.md`; the internals are the "Delivery
//! log and replay gate" section of `docs/internals/rmw.md`.

pub(crate) mod detect;
mod edit;
pub(crate) mod flashback;
pub(crate) mod gate;
pub(crate) mod log;
pub(crate) mod node_name;
pub(crate) mod oracle;

use std::cell::{Cell, RefCell};
use std::collections::{HashMap, HashSet};
use std::ffi::OsString;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::{Mutex, Once, OnceLock};
use std::time::{Duration, Instant};

use crate::ffi::{self, rmw_ret_t, RMW_RET_ERROR, RMW_RET_TIMEOUT};
use crate::runtime::GuardConditionState;

use crate::api::{services, state_hooks};
use detect::{Detector, WaitSetRole};
use edit::{EditRequest, EditSession, GuardRole, RpcFrame, StagedFrame};
use flashback::{ResumePlan, ResumeRefusal, ResumeRequest, WarmupGrade};
use gate::{Gate, GraphAnswers, Schedule, TakeQueues, Turn};
use log::{
    EntityId, EntityKind, EntityRec, GraphQuery, GraphRec, LaneMap, LoadedLog, LogEnding,
    LogWriter, OutputKind, OutputRec, ProcessHeader, Record, TakeKind, TakeRec, WaitRec,
    LOG_SUFFIX, RECORD_VERSION,
};
use node_name::{is_tf2_listener_fqn, is_tf2_listener_leaf, join_node, NodeNormalizer};
use oracle::{EntityNames, Oracle, Out, Verdict, WatchdogReport, UNKNOWN_ENTITY};

/// Record this process's deliveries into a log in this directory.
pub const DELIVERY_LOG_ENV: &str = "CERULION_RMW_DELIVERY_LOG";
/// Replay this process against this delivery log.
pub const REPLAY_ENV: &str = "CERULION_RMW_REPLAY";
const REPLAY_MODE_ENV: &str = "CERULION_RMW_REPLAY_MODE";
const REPLAY_INPUT_BAG_ENV: &str = "CERULION_RMW_REPLAY_INPUT_BAG";
const REPLAY_RECORD_OUT_ENV: &str = "CERULION_RMW_REPLAY_RECORD_OUT";
/// The verdict file's suffix, appended to the log path.
pub const VERDICT_SUFFIX: &str = ".verdict.json";

/// How long a replayed `rmw_wait` with nothing left to serve sleeps before it
/// returns `RMW_RET_TIMEOUT`, so a spinning executor does not burn a core.
const IDLE_AFTER_LOG: Duration = Duration::from_millis(20);
/// How long a served window waits for the entities the recording created
/// before it (see `Player::creation_fence`). Below the watchdog's 5 s, so a
/// fence never reads as a stalled token.
const CREATION_FENCE: Duration = Duration::from_secs(2);
/// How long a recording thread waits for the clock section (see
/// `Recorder::clock_section`) before it goes on without it.
const CLOCK_SECTION_WAIT: Duration = Duration::from_millis(5);

/// What this process does with its deliveries.
pub(crate) enum Mode {
    /// Neither variable set: every hook is one branch.
    Off,
    Record(Box<Recorder>),
    Replay(Box<ReplayMode>),
    /// A requested record or replay that cannot run: `rmw_init` refuses with
    /// this message.
    Refused(String),
}

pub(crate) enum ReplayMode {
    Verify(Box<Player>),
    Edit(Box<EditSession>),
}

impl ReplayMode {
    /// # Safety
    /// Follows the `rmw_wait` ABI contract for `arrays`, `events`, and `timeout`.
    unsafe fn wait(
        &self,
        arrays: WaitArrays,
        events: *mut ffi::rmw_events_t,
        owner: &AtomicU32,
        timeout: *const ffi::rmw_time_t,
    ) -> rmw_ret_t {
        match self {
            Self::Verify(p) => p.wait(
                arrays,
                events,
                owner,
                timeout.as_ref().is_some_and(|t| t.sec == 0 && t.nsec == 0),
            ),
            Self::Edit(edit) => edit.wait(arrays, events, owner, timeout),
        }
    }
}

static MODE: OnceLock<Mode> = OnceLock::new();

/// Set once, when the mode resolves to record or replay. The capture points
/// inside the live take and send paths read this relaxed atomic before they
/// touch any thread-local, so with recording and replay off they cost one
/// plain load.
static HOOKS_ON: AtomicBool = AtomicBool::new(false);

/// The process's mode, resolved from the environment on first use.
#[inline]
pub(crate) fn mode() -> &'static Mode {
    MODE.get_or_init(Mode::from_env)
}

/// Whether any hook has work to do.
#[inline]
pub(crate) fn active() -> bool {
    !matches!(mode(), Mode::Off)
}

#[inline]
pub(crate) fn is_replay() -> bool {
    matches!(mode(), Mode::Replay(_))
}

/// What the two variables ask for. Pure, so the refusal is testable.
#[derive(Debug, PartialEq, Eq)]
pub(crate) enum Requested {
    Off,
    Record(PathBuf),
    Replay(PathBuf),
    Edit(EditRequest),
}

/// Resolve the two variables (an empty value counts as unset).
pub(crate) fn requested(
    record: Option<OsString>,
    replay: Option<OsString>,
) -> Result<Requested, String> {
    let record = record.filter(|v| !v.is_empty());
    let replay = replay.filter(|v| !v.is_empty());
    match (record, replay) {
        (None, None) => Ok(Requested::Off),
        (Some(dir), None) => Ok(Requested::Record(PathBuf::from(dir))),
        (None, Some(file)) => Ok(Requested::Replay(PathBuf::from(file))),
        (Some(_), Some(_)) => Err(format!(
            "rmw_cerulion: {DELIVERY_LOG_ENV} and {REPLAY_ENV} are both set; a process either \
             records its deliveries or replays a log, never both. Unset one."
        )),
    }
}

fn requested_mode(
    request: Requested,
    replay_mode: Option<OsString>,
    input_bag: Option<OsString>,
    record_out: Option<OsString>,
) -> Result<Requested, String> {
    let input_bag = input_bag.filter(|v| !v.is_empty()).map(PathBuf::from);
    let record_out = record_out.filter(|v| !v.is_empty()).map(PathBuf::from);
    let replay_mode = replay_mode.filter(|v| !v.is_empty());
    if replay_mode
        .as_deref()
        .is_some_and(|v| v != "verify" && v != "edit")
    {
        return Err(format!("{REPLAY_MODE_ENV} must be edit or verify"));
    }
    if replay_mode.as_deref().is_some_and(|v| v == "edit") {
        let resume_at = std::env::var_os("CERULION_RMW_RESUME_AT").filter(|v| !v.is_empty());
        let resume_preroll =
            std::env::var_os("CERULION_RMW_RESUME_PREROLL").filter(|v| !v.is_empty());
        if resume_at.is_some() || resume_preroll.is_some() {
            return Err(format!(
                "{REPLAY_MODE_ENV}=edit cannot be combined with CERULION_RMW_RESUME_AT or CERULION_RMW_RESUME_PREROLL"
            ));
        }
        return match request {
            Requested::Replay(log) => Ok(Requested::Edit(EditRequest {
                log,
                input_bag,
                record_out,
            })),
            _ => Err(format!("{REPLAY_MODE_ENV} requires {REPLAY_ENV}")),
        };
    }
    if input_bag.is_some() || record_out.is_some() {
        return Err(format!(
            "{REPLAY_INPUT_BAG_ENV} and {REPLAY_RECORD_OUT_ENV} require {REPLAY_MODE_ENV}=edit"
        ));
    }
    if replay_mode.is_some() && !matches!(request, Requested::Replay(_)) {
        return Err(format!("{REPLAY_MODE_ENV} requires {REPLAY_ENV}"));
    }
    Ok(request)
}

impl Mode {
    fn from_env() -> Mode {
        let req = requested(
            std::env::var_os(DELIVERY_LOG_ENV),
            std::env::var_os(REPLAY_ENV),
        )
        .and_then(|request| {
            requested_mode(
                request,
                std::env::var_os(REPLAY_MODE_ENV),
                std::env::var_os(REPLAY_INPUT_BAG_ENV),
                std::env::var_os(REPLAY_RECORD_OUT_ENV),
            )
        });
        let req = match req {
            Ok(Requested::Off) => return Mode::Off,
            Ok(r) => r,
            Err(e) => {
                crate::runtime::install_tracing();
                return Mode::Refused(e);
            }
        };
        // Errors from here on must reach a foreign host's stderr.
        crate::runtime::install_tracing();
        HOOKS_ON.store(true, Ordering::Release);
        match req {
            Requested::Off => Mode::Off,
            Requested::Record(dir) => match Recorder::start(&dir) {
                Ok(r) => Mode::Record(Box::new(r)),
                Err(e) => Mode::Refused(e),
            },
            Requested::Replay(file) => match Player::load(&file) {
                Ok(p) => Mode::Replay(Box::new(ReplayMode::Verify(Box::new(p)))),
                Err(e) => {
                    let _ = write_verdict_file(&file, &refused_verdict(&file, &e));
                    Mode::Refused(e)
                }
            },
            Requested::Edit(request) => match EditSession::start(request) {
                Ok(edit) => Mode::Replay(Box::new(ReplayMode::Edit(Box::new(edit)))),
                Err(e) => Mode::Refused(e),
            },
        }
    }
}

// ===========================================================================
// Threads
// ===========================================================================

static NEXT_THREAD: AtomicU32 = AtomicU32::new(0);

thread_local! {
    static THREAD: Cell<u32> = const { Cell::new(u32::MAX) };
    static WAITED: Cell<bool> = const { Cell::new(false) };
    static TAKE_ARMED: Cell<bool> = const { Cell::new(false) };
    static TAKE_CAPTURE: RefCell<TakeCapture> = const {
        RefCell::new(TakeCapture { have: false, seq: 0, source_ts: 0, body: Vec::new() })
    };
    static OUTPUT_ARMED: Cell<bool> = const { Cell::new(false) };
    static OUTPUT_CAPTURE: Cell<Option<(u64, u32)>> = const { Cell::new(None) };
    static FRAME_ARMED: Cell<bool> = const { Cell::new(false) };
    static FRAME_CAPTURE: RefCell<Option<StagedFrame>> = const { RefCell::new(None) };
    /// Recording: this thread took `/clock` and has not re-entered `rmw_wait`.
    static CLOCK_HELD: Cell<bool> = const { Cell::new(false) };
    /// Recording: this thread's `rmw_wait` returned and it has made no rmw
    /// call since (rcl checks its timers in that span).
    static POST_WAIT: Cell<bool> = const { Cell::new(false) };
}

/// Whether this thread holds the Python GIL (`PyGILState_Check`, looked up
/// once in the process; `false` in a process without Python).
#[cfg(any(target_os = "linux", target_os = "android"))]
fn holds_python_gil() -> bool {
    static CHECK: OnceLock<Option<unsafe extern "C" fn() -> libc::c_int>> = OnceLock::new();
    let f = CHECK.get_or_init(|| {
        // SAFETY: dlsym with a NUL-terminated name; a non-null result is the
        // C function `int PyGILState_Check(void)`.
        let p = unsafe { libc::dlsym(libc::RTLD_DEFAULT, c"PyGILState_Check".as_ptr()) };
        (!p.is_null()).then(|| unsafe {
            std::mem::transmute::<*mut libc::c_void, unsafe extern "C" fn() -> libc::c_int>(p)
        })
    });
    // SAFETY: PyGILState_Check may be called from any thread at any time.
    f.is_some_and(|f| unsafe { f() } == 1)
}

/// No `libc` here (a Linux-only dependency); replay runs on Linux only.
#[cfg(not(any(target_os = "linux", target_os = "android")))]
fn holds_python_gil() -> bool {
    false
}

/// This thread's index: the order in which threads first reached a hook.
fn thread_ix() -> u32 {
    THREAD.with(|t| {
        let v = t.get();
        if v != u32::MAX {
            return v;
        }
        let n = NEXT_THREAD.fetch_add(1, Ordering::Relaxed);
        t.set(n);
        n
    })
}

/// Arms one capture flag for the life of the guard, so a live call that
/// unwinds (into its entry point's `ffi_guard`) never leaves it armed.
struct Armed(&'static std::thread::LocalKey<Cell<bool>>);

impl Armed {
    fn new(flag: &'static std::thread::LocalKey<Cell<bool>>) -> Armed {
        flag.with(|a| a.set(true));
        Armed(flag)
    }
}

impl Drop for Armed {
    fn drop(&mut self) {
        self.0.with(|a| a.set(false));
    }
}

struct TakeCapture {
    have: bool,
    seq: i64,
    source_ts: i64,
    body: Vec<u8>,
}

/// Called by every take path at the point it has decoded a payload body:
/// copies the body for the delivery log while a recorded take is in flight on
/// this thread. One thread-local flag read otherwise.
#[inline]
pub(crate) fn capture_take_body(body: &[u8], seq: i64, source_ts: i64) {
    if !HOOKS_ON.load(Ordering::Relaxed) || !TAKE_ARMED.with(Cell::get) {
        return;
    }
    TAKE_CAPTURE.with(|c| {
        let mut c = c.borrow_mut();
        c.have = true;
        c.seq = seq;
        c.source_ts = source_ts;
        c.body.clear();
        c.body.extend_from_slice(body);
    });
}

/// Whether an output's body hash is wanted on this thread right now (a
/// recorded or replayed output is in flight). One thread-local flag read.
#[inline]
pub(crate) fn output_capture_armed() -> bool {
    HOOKS_ON.load(Ordering::Relaxed) && OUTPUT_ARMED.with(Cell::get)
}

/// Called by every output path with the payload body it is about to send:
/// hashes it while a recorded or replayed output is in flight on this thread.
/// One thread-local flag read otherwise.
#[inline]
pub(crate) fn capture_output_body(body: &[u8]) {
    if !output_capture_armed() {
        return;
    }
    OUTPUT_CAPTURE.with(|c| c.set(Some((log::fnv1a(body), body.len() as u32))));
}

#[inline]
pub(crate) fn capture_output_frame(frame: &[u8]) {
    if FRAME_ARMED.with(Cell::get) {
        FRAME_CAPTURE.with(|slot| {
            slot.replace(Some(StagedFrame::Publish(frame.to_vec())));
        });
    }
}

#[inline]
pub(crate) fn capture_service_output(
    bridge: &crate::bridge::AnyBridge,
    envelope: cerulion_core::transport::service::ServiceEnvelope,
    payload: &[u8],
) {
    if !output_capture_armed() {
        return;
    }
    OUTPUT_CAPTURE.with(|slot| slot.set(Some((log::fnv1a(payload), payload.len() as u32))));
    capture_service_frame(bridge, envelope, payload);
}

#[inline]
pub(crate) fn capture_service_frame(
    bridge: &crate::bridge::AnyBridge,
    envelope: cerulion_core::transport::service::ServiceEnvelope,
    payload: &[u8],
) {
    if FRAME_ARMED.with(Cell::get) {
        FRAME_CAPTURE.with(|slot| {
            slot.replace(RpcFrame::stage(bridge, envelope, payload).map(StagedFrame::Rpc))
        });
    }
}

/// Test seam: run `f` with this thread's output capture armed, as an output
/// under recording or replay is, and return the hash and length of the body
/// the output path captured (`None` when it captured none).
#[cfg(feature = "test-seams")]
pub(crate) fn capture_output_for_test<R>(f: impl FnOnce() -> R) -> (R, Option<(u64, u32)>) {
    struct Restore(bool);
    impl Drop for Restore {
        fn drop(&mut self) {
            HOOKS_ON.store(self.0, Ordering::Release);
        }
    }
    let _restore = Restore(HOOKS_ON.swap(true, Ordering::AcqRel));
    OUTPUT_CAPTURE.with(|c| c.set(None));
    let r = {
        let _armed = Armed::new(&OUTPUT_ARMED);
        f()
    };
    (r, OUTPUT_CAPTURE.with(Cell::take))
}

// ===========================================================================
// Entities
// ===========================================================================

#[derive(Clone, Debug)]
struct Ent {
    kind: EntityKind,
    id: EntityId,
    /// Replay: the recorded entity of the same stable name.
    rec: Option<EntityId>,
    name: String,
    topic: String,
    node: String,
}

#[derive(Default)]
struct Registry {
    by_key: HashMap<usize, Ent>,
    /// The next number per (kind and topic, owning node).
    per_name: HashMap<(String, String), u32>,
    next_id: EntityId,
    guards: u32,
    normalizer: NodeNormalizer,
    nodes: Vec<String>,
    /// Fully qualified names of currently live nodes (with duplicates if two live
    /// nodes share a name), maintained by create/destroy hooks for anchor rosters.
    live_nodes: Vec<String>,
    /// Replay: every recorded entity a live entity has been bound to (kept
    /// after the live entity is destroyed).
    bound: HashSet<EntityId>,
}

impl Registry {
    /// Name and register a new entity; returns it.
    fn add(&mut self, kind: EntityKind, key: usize, topic: &str, node: &str) -> Ent {
        let name = if kind == EntityKind::Guard {
            let n = self.guards;
            self.guards += 1;
            format!("gc#{n}")
        } else {
            // Numbered per owning node: two nodes' entities on one topic
            // keep their numbers whichever node creates its entity first.
            let base = format!("{}:{}", kind.prefix(), topic);
            let c = self
                .per_name
                .entry((base.clone(), node.to_string()))
                .or_insert(0);
            let full = format!("{base}#{c}");
            *c += 1;
            full
        };
        let ent = Ent {
            kind,
            id: self.next_id,
            rec: None,
            name,
            topic: topic.to_string(),
            node: node.to_string(),
        };
        self.next_id += 1;
        self.by_key.insert(key, ent.clone());
        ent
    }
}

/// The four entity arrays of one `rmw_wait` call.
#[derive(Clone, Copy)]
pub(crate) struct WaitArrays {
    pub subscriptions: *mut ffi::rmw_subscriptions_t,
    pub guard_conditions: *mut ffi::rmw_guard_conditions_t,
    pub services: *mut ffi::rmw_services_t,
    pub clients: *mut ffi::rmw_clients_t,
}

impl WaitArrays {
    /// Visit every slot (subscriptions, guards, services, clients, in array
    /// order) with its current handle.
    ///
    /// # Safety
    /// The rmw_wait contract: each array is valid for its count.
    unsafe fn for_each_slot(&self, mut f: impl FnMut(EntityKind, *mut *mut std::ffi::c_void)) {
        if !self.subscriptions.is_null() {
            let a = &*self.subscriptions;
            for i in 0..a.subscriber_count {
                f(EntityKind::Subscription, a.subscribers.add(i));
            }
        }
        if !self.guard_conditions.is_null() {
            let a = &*self.guard_conditions;
            for i in 0..a.guard_condition_count {
                f(EntityKind::Guard, a.guard_conditions.add(i));
            }
        }
        if !self.services.is_null() {
            let a = &*self.services;
            for i in 0..a.service_count {
                f(EntityKind::Service, a.services.add(i));
            }
        }
        if !self.clients.is_null() {
            let a = &*self.clients;
            for i in 0..a.client_count {
                f(EntityKind::Client, a.clients.add(i));
            }
        }
    }

    /// The registered entities in the arrays' non-null slots.
    unsafe fn entities(&self, reg: &Registry) -> Vec<Ent> {
        let mut v = Vec::new();
        self.for_each_slot(|_, slot| {
            let h = *slot;
            if !h.is_null() {
                if let Some(e) = reg.by_key.get(&(h as usize)) {
                    v.push(e.clone());
                }
            }
        });
        v
    }

    unsafe fn null_all(&self) {
        self.for_each_slot(|_, slot| *slot = std::ptr::null_mut());
    }
}

/// Null every event slot (this implementation produces no events).
unsafe fn null_events(events: *mut ffi::rmw_events_t) {
    if !events.is_null() {
        let evs = &mut *events;
        for i in 0..evs.event_count {
            *evs.events.add(i) = std::ptr::null_mut();
        }
    }
}

// ===========================================================================
// Process identity
// ===========================================================================

fn live_cmdline() -> Vec<String> {
    #[cfg(target_os = "linux")]
    if let Ok(b) = std::fs::read("/proc/self/cmdline") {
        return b
            .split(|&c| c == 0)
            .filter(|s| !s.is_empty())
            .map(|s| String::from_utf8_lossy(s).into_owned())
            .collect();
    }
    std::env::args_os()
        .map(|a| a.to_string_lossy().into_owned())
        .collect()
}

/// FNV-1a 64 of the file this code was loaded from, hex.
fn library_digest() -> String {
    #[repr(C)]
    struct DlInfo {
        dli_fname: *const std::os::raw::c_char,
        dli_fbase: *mut std::ffi::c_void,
        dli_sname: *const std::os::raw::c_char,
        dli_saddr: *mut std::ffi::c_void,
    }
    extern "C" {
        fn dladdr(addr: *const std::ffi::c_void, info: *mut DlInfo) -> std::os::raw::c_int;
    }
    let mut info = DlInfo {
        dli_fname: std::ptr::null(),
        dli_fbase: std::ptr::null_mut(),
        dli_sname: std::ptr::null(),
        dli_saddr: std::ptr::null_mut(),
    };
    // SAFETY: dladdr fills `info` for an address inside a mapped object; the
    // address is this function's own.
    let ok = unsafe { dladdr(library_digest as *const std::ffi::c_void, &mut info) };
    if ok == 0 || info.dli_fname.is_null() {
        return "unknown".to_string();
    }
    // SAFETY: dladdr returned a NUL-terminated path owned by the loader.
    let path = unsafe { std::ffi::CStr::from_ptr(info.dli_fname) };
    let Ok(path) = path.to_str() else {
        return "unknown".to_string();
    };
    match std::fs::read(path) {
        Ok(bytes) => format!("{:016x}", log::fnv1a(&bytes)),
        Err(_) => "unknown".to_string(),
    }
}

fn live_header() -> ProcessHeader {
    ProcessHeader {
        format: RECORD_VERSION,
        cmdline: live_cmdline(),
        ros_distro: std::env::var("ROS_DISTRO").unwrap_or_default(),
        built_for: crate::era::built_for().to_string(),
        library_digest: library_digest(),
        executable_digest: std::env::current_exe()
            .ok()
            .and_then(|p| std::fs::read(p).ok())
            .map(|b| format!("{:016x}", log::fnv1a(&b)))
            .unwrap_or_default(),
        era: crate::era::CAPABILITY_FINGERPRINT.to_owned(),
        codec: "packed-le-v1".to_owned(),
        pid: std::process::id(),
    }
}

/// Refuse a replay whose recorded process is not this one. Pure.
pub(crate) fn check_identity(recorded: &ProcessHeader, live: &ProcessHeader) -> Result<(), String> {
    let mut diffs = Vec::new();
    if recorded.cmdline != live.cmdline {
        diffs.push(format!(
            "command line: recorded `{}`, this process `{}`",
            recorded.cmdline.join(" "),
            live.cmdline.join(" ")
        ));
    }
    if recorded.ros_distro != live.ros_distro {
        diffs.push(format!(
            "ROS_DISTRO: recorded '{}', this process '{}'",
            recorded.ros_distro, live.ros_distro
        ));
    }
    if recorded.built_for != live.built_for {
        diffs.push(format!(
            "rmw_cerulion built for: recorded '{}', this library '{}'",
            recorded.built_for, live.built_for
        ));
    }
    if recorded.library_digest != live.library_digest {
        diffs.push(format!(
            "rmw_cerulion library digest: recorded {}, this library {}",
            recorded.library_digest, live.library_digest
        ));
    }
    if diffs.is_empty() {
        Ok(())
    } else {
        Err(format!(
            "rmw_cerulion replay refused: the log was recorded by a different process ({})",
            diffs.join("; ")
        ))
    }
}

fn check_resume_identity(recorded: &ProcessHeader, live: &ProcessHeader) -> Result<(), String> {
    fn logical(cmd: &[String]) -> Vec<&str> {
        let mut args: Vec<_> = cmd.iter().map(String::as_str).collect();
        if let Some(exe) = args.first_mut() {
            *exe = exe.rsplit('/').next().unwrap_or(exe);
            if exe.starts_with("python") {
                if let Some(script) = args.get_mut(1).filter(|s| !s.starts_with('-')) {
                    *script = script.rsplit('/').next().unwrap_or(script);
                }
            }
        }
        args
    }
    for (field, matches) in [
        (
            "logical process",
            !recorded.cmdline.is_empty() && logical(&recorded.cmdline) == logical(&live.cmdline),
        ),
        ("ROS_DISTRO", recorded.ros_distro == live.ros_distro),
        ("build distro", recorded.built_for == live.built_for),
        ("bindings era", recorded.era == live.era),
        ("payload codec", recorded.codec == live.codec),
    ] {
        if !matches {
            return Err(format!("rmw_cerulion resume refused: {field} differs"));
        }
    }
    Ok(())
}

/// A short label for a process in messages: its command line.
fn process_label(cmdline: &[String]) -> String {
    let mut s = cmdline.join(" ");
    if s.len() > 200 {
        let mut cut = 200;
        while !s.is_char_boundary(cut) {
            cut -= 1;
        }
        s.truncate(cut);
        s.push('…');
    }
    s
}

/// Why a process is not replayable, as the refusal names it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum NotReplayable {
    /// A multi-threaded executor (see [`detect`]).
    MultiThreaded,
    /// A serialized take, which bypasses the bridge the log records at.
    SerializedTake,
    /// A thread that never calls `rmw_wait` publishes after the process's
    /// first wait (see `oracle.rs`).
    UnorderedThread,
}

impl NotReplayable {
    fn cause(self) -> &'static str {
        match self {
            NotReplayable::MultiThreaded => "MultiThreadedExecutor",
            NotReplayable::SerializedTake => "serialized take",
            NotReplayable::UnorderedThread => "publishing thread outside every executor",
        }
    }
}

/// The refusal message of a process that is not replayable, naming the
/// cause, the process and its nodes.
fn refusal_message(
    cause: NotReplayable,
    cmdline: &[String],
    nodes: &[String],
    detail: &str,
) -> String {
    format!(
        "ros2 process {} (nodes {}): {}, not replayable ({detail})",
        process_label(cmdline),
        if nodes.is_empty() {
            "none".to_string()
        } else {
            nodes.join(", ")
        },
        cause.cause()
    )
}

/// The log file stem: the executable's name, or the script's for an
/// interpreter (`python3 mixer.py` logs as `mixer`).
fn log_stem(cmdline: &[String]) -> String {
    let base = |s: &str| {
        Path::new(s)
            .file_name()
            .map(|n| n.to_string_lossy().into_owned())
            .unwrap_or_default()
    };
    let mut stem = cmdline.first().map(|s| base(s)).unwrap_or_default();
    if stem.starts_with("python") {
        if let Some(script) = cmdline.get(1).filter(|a| !a.starts_with('-')) {
            stem = base(script);
            if let Some(s) = stem.strip_suffix(".py") {
                stem = s.to_string();
            }
        }
    }
    let clean: String = stem
        .chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || c == '_' || c == '-' || c == '.' {
                c
            } else {
                '_'
            }
        })
        .collect();
    if clean.is_empty() {
        "process".to_string()
    } else {
        clean
    }
}

// ===========================================================================
// atexit
// ===========================================================================

static AT_EXIT: Once = Once::new();
/// Set when the atexit handler runs: thread-locals, the tracing dispatcher's
/// among them, may already be destroyed, so [`note`] writes to fd 2 itself.
static EXITING: AtomicBool = AtomicBool::new(false);

/// Log one line: through `tracing`, or straight to stderr at process exit
/// (a `tracing` call there panics on its destroyed thread-local).
fn note(level: tracing::Level, line: &str) {
    if !EXITING.load(Ordering::Relaxed) {
        match level {
            tracing::Level::ERROR => tracing::error!("{line}"),
            tracing::Level::WARN => tracing::warn!("{line}"),
            _ => tracing::info!("{line}"),
        }
        return;
    }
    #[cfg(unix)]
    {
        use std::io::Write;
        use std::os::fd::FromRawFd;
        // SAFETY: fd 2 is the process's stderr; ManuallyDrop never closes it.
        let mut err = std::mem::ManuallyDrop::new(unsafe { std::fs::File::from_raw_fd(2) });
        let _ = err.write_all(format!("{level} {line}\n").as_bytes());
    }
}

extern "C" fn at_exit() {
    EXITING.store(true, Ordering::Relaxed);
    let _ = std::panic::catch_unwind(|| {
        if let Some(m) = MODE.get() {
            match m {
                Mode::Record(r) => r.finish(),
                Mode::Replay(p) => match p.as_ref() {
                    ReplayMode::Verify(p) => p.finish(),
                    ReplayMode::Edit(edit) => edit.finish(),
                },
                _ => {}
            }
        }
    });
}

fn register_at_exit() {
    extern "C" {
        fn atexit(cb: extern "C" fn()) -> std::os::raw::c_int;
    }
    AT_EXIT.call_once(|| {
        // SAFETY: registers a plain `extern "C"` function with libc.
        if unsafe { atexit(at_exit) } != 0 {
            tracing::error!(
                "rmw_cerulion delivery log: atexit registration failed; the log is closed only \
                 at rmw_shutdown flushes and reads as incomplete"
            );
        }
    });
}

// ===========================================================================
// Hooks called by the rmw entry points
// ===========================================================================

/// `rmw_init`: refuse a requested record or replay that cannot run.
pub(crate) fn on_init() -> Result<(), String> {
    match mode() {
        Mode::Off => Ok(()),
        Mode::Refused(e) => Err(e.clone()),
        Mode::Record(_) | Mode::Replay(_) => {
            register_at_exit();
            Ok(())
        }
    }
}

pub(crate) fn refuse_at_start(why: &str) {
    if let Mode::Replay(p) = mode() {
        match p.as_ref() {
            ReplayMode::Verify(p) => {
                let mut st = p.lock();
                p.refuse(&mut st, why.to_string(), "start");
            }
            ReplayMode::Edit(edit) => edit.fail(why),
        }
    }
}

/// `rmw_shutdown`: flush what is recorded; write the replay verdict so far.
pub(crate) fn on_shutdown() {
    match mode() {
        Mode::Record(r) => r.flush(),
        Mode::Replay(p) => match p.as_ref() {
            ReplayMode::Verify(p) => p.write_verdict_if_unwritten(),
            ReplayMode::Edit(edit) => edit.finish(),
        },
        _ => {}
    }
}

/// `rmw_create_node`: record the node; on replay, refuse a node the recording
/// did not create at this point.
pub(crate) fn on_node(name: &str, namespace: &str) -> Result<(), String> {
    match mode() {
        Mode::Record(r) => {
            r.node(name, namespace);
            Ok(())
        }
        Mode::Replay(p) => match p.as_ref() {
            ReplayMode::Verify(p) => p.node(name, namespace),
            ReplayMode::Edit(edit) => edit.node(name, namespace),
        },
        _ => Ok(()),
    }
}

pub(crate) fn on_node_registered(name: &str, namespace: &str) {
    if let Mode::Record(r) = mode() {
        let mut reg = r.registry.lock().unwrap_or_else(|e| e.into_inner());
        let fqn = reg.normalizer.resolve_fqn(&join_node(namespace, name));
        reg.live_nodes.push(fqn);
    }
}

pub(crate) fn on_node_destroyed(name: &str, namespace: &str) {
    if let Mode::Record(r) = mode() {
        let mut reg = r.registry.lock().unwrap_or_else(|e| e.into_inner());
        let fqn = reg.normalizer.resolve_fqn(&join_node(namespace, name));
        if let Some(pos) = reg.live_nodes.iter().position(|n| n == &fqn) {
            reg.live_nodes.remove(pos);
        }
    }
}

pub(crate) fn on_guard(key: usize, owner: Option<(&str, &str)>) {
    match mode() {
        Mode::Record(r) => {
            let topic = owner.map(|(name, ns)| {
                let raw = join_node(ns, name);
                r.registry
                    .lock()
                    .unwrap_or_else(|e| e.into_inner())
                    .normalizer
                    .resolve_fqn(&raw)
            });
            r.entity(EntityKind::Guard, key, topic.as_deref().unwrap_or(""), "");
        }
        Mode::Replay(p) => match p.as_ref() {
            ReplayMode::Verify(p) => p.entity(EntityKind::Guard, key, "", "", ""),
            ReplayMode::Edit(edit) => {
                let role = match owner {
                    Some((name, ns)) => GuardRole::NodeGraph(join_node(ns, name)),
                    None => GuardRole::OpaqueLive,
                };
                edit.guard(key, role);
            }
        },
        _ => {}
    }
}

pub(crate) fn on_endpoint(
    kind: EntityKind,
    key: usize,
    topic: &str,
    node: &crate::runtime::NodeData,
) -> bool {
    on_endpoint_schema(kind, key, topic, node, None)
}

pub(crate) fn on_endpoint_schema(
    kind: EntityKind,
    key: usize,
    topic: &str,
    node: &crate::runtime::NodeData,
    schema: Option<(&crate::bridge::AnyBridge, bool)>,
) -> bool {
    let owner = join_node(&node.namespace, &node.name);
    match mode() {
        Mode::Record(r) => r.entity(kind, key, topic, &owner),
        Mode::Replay(p) => match p.as_ref() {
            ReplayMode::Verify(p) => p.entity(kind, key, topic, &node.name, &owner),
            ReplayMode::Edit(edit) => return edit.endpoint(kind, key, topic, owner, schema),
        },
        _ => {}
    }
    true
}

fn edit_session() -> Option<&'static EditSession> {
    let Mode::Replay(mode) = MODE.get()? else {
        return None;
    };
    match mode.as_ref() {
        ReplayMode::Verify(_) => None,
        ReplayMode::Edit(edit) => Some(edit),
    }
}

#[inline]
pub(crate) fn on_guard_trigger() {
    if HOOKS_ON.load(Ordering::Relaxed) {
        if let Some(edit) = edit_session() {
            edit.wake();
        }
    }
}

pub(crate) fn on_entity_meta(
    key: usize,
    durability: u32,
    depth: usize,
    schema_hash: u64,
    aux_schema_hash: u64,
) {
    match mode() {
        Mode::Record(r) => {
            r.append(Record::EntityMeta {
                k: 0,
                id: r.entity_id(key),
                thread: thread_ix(),
                durability,
                depth: depth as u64,
                schema_hash,
                aux_schema_hash,
            });
        }
        Mode::Replay(p) => {
            if let ReplayMode::Verify(p) = p.as_ref() {
                p.check_entity_schema(key, schema_hash, aux_schema_hash);
            }
        }
        _ => {}
    }
}

pub(crate) fn on_client_guid(key: usize, guid: [u8; 16]) {
    if let Mode::Record(r) = mode() {
        r.append(Record::ClientGuid {
            k: 0,
            id: r.entity_id(key),
            guid,
        });
    }
}

/// An entity is being destroyed.
pub(crate) fn on_entity_destroyed(key: usize) {
    let reg = match mode() {
        Mode::Record(r) => &r.registry,
        Mode::Replay(p) => match p.as_ref() {
            ReplayMode::Verify(p) => &p.registry,
            ReplayMode::Edit(edit) => return edit.destroyed(key),
        },
        _ => return,
    };
    reg.lock()
        .unwrap_or_else(|e| e.into_inner())
        .by_key
        .remove(&key);
}

/// `rmw_wait` with recording or replay on.
///
/// # Safety
/// The rmw_wait contract (see `rmw_wait`).
pub(crate) unsafe fn wait(
    arrays: WaitArrays,
    events: *mut ffi::rmw_events_t,
    owner: &AtomicU32,
    timeout: *const ffi::rmw_time_t,
    live: impl FnOnce() -> rmw_ret_t,
) -> rmw_ret_t {
    match mode() {
        Mode::Record(r) => r.wait(arrays, owner, timeout, live),
        Mode::Replay(p) => p.wait(arrays, events, owner, timeout),
        _ => live(),
    }
}

/// What a take does under recording or replay.
pub(crate) enum TakeAction<'a> {
    /// Take live.
    Live,
    /// Take live and record it.
    Record(&'a Recorder),
    /// Serve this recorded take (`None`: nothing to serve, report not taken).
    Serve(Option<TakeRec>),
    /// Refused (a multi-threaded executor detected during replay).
    Refuse,
}

/// Decide a take of `kind` on the entity `key`.
pub(crate) fn take_action(key: usize, kind: TakeKind) -> TakeAction<'static> {
    match mode() {
        Mode::Record(r) => TakeAction::Record(r),
        Mode::Replay(p) => match match p.as_ref() {
            ReplayMode::Verify(p) => p.serve_take(key, kind),
            ReplayMode::Edit(edit) => edit.take(key, kind),
        } {
            Ok(rec) => TakeAction::Serve(rec),
            Err(()) => TakeAction::Refuse,
        },
        _ => TakeAction::Live,
    }
}

/// The metadata of a take the live path produced.
pub(crate) struct TakeMeta {
    pub taken: bool,
    pub received_ts: i64,
    /// Requests and responses: the request id the live take reported.
    pub request: Option<(i64, [u8; 16], i64)>,
}

impl Recorder {
    /// Run the live take with body capture armed, then record it.
    pub(crate) fn take(
        &self,
        key: usize,
        kind: TakeKind,
        live: impl FnOnce() -> rmw_ret_t,
        meta: impl FnOnce(rmw_ret_t) -> TakeMeta,
    ) -> rmw_ret_t {
        TAKE_CAPTURE.with(|c| c.borrow_mut().have = false);
        let is_clock = self.is_clock_sub(key);
        if is_clock {
            self.clock_leave(false);
            if !CLOCK_HELD.with(Cell::get) {
                self.clock_section(true);
            }
        }
        let ret = {
            let _armed = Armed::new(&TAKE_ARMED);
            live()
        };
        let m = meta(ret);
        let thread = thread_ix();
        if let Some(d) = self.detector.on_take(thread, WAITED.with(Cell::get)) {
            if holds_python_gil() {
                self.mark_not_replayable(NotReplayable::MultiThreaded, &d);
            } else {
                *self
                    .unwaited_takers
                    .lock()
                    .unwrap_or_else(|e| e.into_inner())
                    .entry(thread)
                    .or_default() += 1;
            }
        }
        let entity = self.entity_id(key);
        let (seq, source_ts, body) = TAKE_CAPTURE.with(|c| {
            let mut c = c.borrow_mut();
            if m.taken && c.have {
                (c.seq, c.source_ts, std::mem::take(&mut c.body))
            } else {
                (0, 0, Vec::new())
            }
        });
        let (seq, guid, source_ts) = match m.request {
            Some((s, g, ts)) => (s, g, ts),
            None => (seq, [0u8; 16], source_ts),
        };
        let rec = TakeRec {
            k: 0,
            thread,
            entity,
            kind,
            ret,
            taken: m.taken,
            seq,
            source_ts,
            received_ts: m.received_ts,
            guid,
            body,
        };
        if m.taken && is_clock {
            self.barrier
                .lock()
                .unwrap_or_else(|e| e.into_inner())
                .ros_ns = flashback::clock_ns(&rec.body).ok();
        }
        self.append(Record::Take(rec));
        if !is_clock {
            // Release POST_WAIT after appending Record::Take so a waiting
            // /clock take cannot slip between this thread's Wait and Take
            // keys and force take_turn_for to advance ROS time mid-callback.
            self.clock_leave(false);
        }
        ret
    }
}

/// An output under recording or replay: `live` runs the real send with the
/// body hash captured.
pub(crate) fn output(key: usize, kind: OutputKind, live: impl FnOnce() -> rmw_ret_t) -> rmw_ret_t {
    output_impl(key, kind, live, || None)
}

pub(crate) fn output_request(
    key: usize,
    live: impl FnOnce() -> rmw_ret_t,
    sequence: impl FnOnce() -> i64,
) -> rmw_ret_t {
    output_impl(key, OutputKind::Request, live, || Some(sequence()))
}

fn output_impl(
    key: usize,
    kind: OutputKind,
    live: impl FnOnce() -> rmw_ret_t,
    sequence: impl FnOnce() -> Option<i64>,
) -> rmw_ret_t {
    let m = mode();
    if let Mode::Replay(p) = m {
        if let ReplayMode::Verify(p) = p.as_ref() {
            if p.refuse_if_resume_output_blocked() {
                return RMW_RET_ERROR;
            }
        }
    }
    if matches!(m, Mode::Off | Mode::Refused(_)) {
        return live();
    }
    let capture_frame = matches!(m, Mode::Replay(p) if matches!(p.as_ref(), ReplayMode::Edit(edit) if edit.capture_enabled()));
    if capture_frame {
        FRAME_CAPTURE.with(|slot| slot.replace(None));
    }
    OUTPUT_CAPTURE.with(|c| c.set(None));
    if let Mode::Record(r) = m {
        r.clock_leave(false);
    }
    let ret = {
        let _frame = capture_frame.then(|| Armed::new(&FRAME_ARMED));
        let _armed = Armed::new(&OUTPUT_ARMED);
        live()
    };
    let captured = OUTPUT_CAPTURE.with(Cell::take);
    let (has_payload, hash, len) = match captured {
        Some((h, l)) => (true, h, l),
        None => (false, 0, 0),
    };
    match m {
        Mode::Record(r) => {
            let entity = r.entity_id(key);
            let rec = OutputRec {
                k: 0,
                thread: thread_ix(),
                entity,
                kind,
                ret,
                has_payload,
                len,
                hash,
            };
            r.append(Record::Output(rec));
            if kind == OutputKind::Request && ret == ffi::RMW_RET_OK {
                if let Some(seq) = sequence() {
                    r.append(Record::RequestSeq {
                        k: 0,
                        entity,
                        seq,
                        has_payload,
                        len,
                        hash,
                    });
                }
            }
        }
        Mode::Replay(p) => {
            let out = Out {
                entity: UNKNOWN_ENTITY,
                hash,
                len,
                has_payload,
                ret,
            };
            match p.as_ref() {
                ReplayMode::Verify(p) => p.output(key, out),
                ReplayMode::Edit(edit) => {
                    let staged = if capture_frame {
                        FRAME_CAPTURE.with(|slot| slot.take())
                    } else {
                        None
                    };
                    let sequence = if ret == ffi::RMW_RET_OK {
                        sequence()
                    } else {
                        None
                    };
                    edit.output(key, kind, out, sequence, staged);
                }
            }
        }
        _ => {}
    }
    ret
}

/// A graph query under recording or replay: `live` computes the live answer.
pub(crate) fn graph(
    query: GraphQuery,
    name: &str,
    live: impl FnOnce() -> (rmw_ret_t, u64),
) -> (rmw_ret_t, u64) {
    match mode() {
        Mode::Record(r) => {
            let (ret, answer) = live();
            r.append(Record::Graph(GraphRec {
                k: 0,
                thread: thread_ix(),
                query,
                name: name.to_string(),
                ret,
                answer,
            }));
            (ret, answer)
        }
        Mode::Replay(p) => match p.as_ref() {
            ReplayMode::Verify(p) => p.graph(query, name, live),
            ReplayMode::Edit(edit) => edit.graph(query, name, live),
        },
        _ => live(),
    }
}

/// Whether a subscription created now may offer loaned takes. Replay serves
/// takes from the log by copy, so it turns loans off (rclcpp then uses the
/// copying take, with the same message delivered).
pub(crate) fn subscription_loans_allowed() -> bool {
    !matches!(mode(), Mode::Replay(_))
}

/// Whether this process lists its endpoints on the host-wide rmw topic graph
/// registry and reads the other processes' endpoints back from it. A replay
/// does neither: its topic list comes from its own endpoints, as in the
/// recorded run's process, so unrelated processes on the host never enter it.
/// Recording keeps the live cross-process answer.
pub(crate) fn cross_process_graph_allowed() -> bool {
    cross_process_graph_allowed_in(mode())
}

fn cross_process_graph_allowed_in(mode: &Mode) -> bool {
    !matches!(mode, Mode::Replay(_))
}

pub(crate) fn refuse_edit_serialized_take() -> bool {
    if let Some(edit) = edit_session() {
        edit.fail("serialized takes are not supported in edit replay");
        true
    } else {
        false
    }
}

/// A serialized take bypasses the bridge, so the delivery log cannot record
/// what it delivered: recording marks the log not replayable.
pub(crate) fn report_serialized_take(topic: &str) {
    if let Mode::Record(r) = mode() {
        r.mark_not_replayable(
            NotReplayable::SerializedTake,
            &format!("on {topic}; the delivery log records decoded takes only"),
        );
    }
}

// ===========================================================================
// Recorder
// ===========================================================================

#[derive(Default)]
struct CaptureBarrier {
    in_wait: usize,
    completed_wait: HashMap<u32, bool>,
    capturing: bool,
    ros_ns: Option<i64>,
    last: Option<(Option<i64>, Instant)>,
}

/// The record side.
pub(crate) struct Recorder {
    header: ProcessHeader,
    writer: Mutex<LogWriter>,
    barrier: Mutex<CaptureBarrier>,
    barrier_cv: std::sync::Condvar,
    anchor_interval: Duration,
    anchor_capture_failures:
        Mutex<cerulion_core::transport::failure_regime_latch::FailureRegimeLatch>,
    registry: Mutex<Registry>,
    detector: Detector,
    /// `(lane, thread)` pairs already emitted as `Record::SharedWaitSet`.
    shared_wait_sets: Mutex<HashSet<(u32, u32)>>,
    /// Set once any wait set has been shared across two threads.
    has_shared_wait_set: AtomicBool,
    /// Ensures the shared wait-set anchor-capture skip warning is logged once.
    shared_anchor_warned: AtomicBool,
    /// Threads that took without holding the Python GIL and before calling
    /// `rmw_wait` (cleared if the thread later calls `rmw_wait`).
    unwaited_takers: Mutex<HashMap<u32, usize>>,
    not_replayable: AtomicBool,
    /// The clock section: (threads holding a `/clock` take, threads inside a
    /// post-wait span). See [`Recorder::clock_section`].
    clock: Mutex<(u32, u32)>,
    clock_cv: std::sync::Condvar,
    clock_waits_timed_out: std::sync::atomic::AtomicU64,
    /// Clock-section entries that found the other side busy and waited, and
    /// the nanoseconds they waited in all (logged when the log closes).
    clock_waits: std::sync::atomic::AtomicU64,
    clock_wait_ns: std::sync::atomic::AtomicU64,
}

impl Recorder {
    fn start(dir: &Path) -> Result<Recorder, String> {
        let interval = std::env::var_os("CERULION_RMW_ANCHOR_EVERY")
            .filter(|s| !s.is_empty())
            .map_or(Some(10_000_000_000), |s| {
                s.to_str().and_then(flashback::seconds_ns)
            })
            .filter(|n| *n > 0)
            .ok_or("CERULION_RMW_ANCHOR_EVERY requires positive seconds")?;
        std::fs::create_dir_all(dir).map_err(|e| {
            format!(
                "rmw_cerulion: {DELIVERY_LOG_ENV}={}: cannot create the directory: {e}",
                dir.display()
            )
        })?;
        let header = live_header();
        let stem = format!("{}-{}", log_stem(&header.cmdline), header.pid);
        // Process ids repeat (every container starts its own at 1), so an
        // existing log is never overwritten: the next free `.<n>` is taken.
        let mut claimed = None;
        for n in 0..1000u32 {
            let path = if n == 0 {
                dir.join(format!("{stem}{LOG_SUFFIX}"))
            } else {
                dir.join(format!("{stem}.{n}{LOG_SUFFIX}"))
            };
            let mut open = std::fs::OpenOptions::new();
            open.write(true).create_new(true);
            #[cfg(unix)]
            {
                use std::os::unix::fs::OpenOptionsExt;
                open.mode(0o600);
            }
            match open.open(&path) {
                Ok(file) => {
                    claimed = Some((path, file));
                    break;
                }
                Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => continue,
                Err(e) => {
                    return Err(format!(
                        "rmw_cerulion: {DELIVERY_LOG_ENV}: cannot create {}: {e}",
                        path.display()
                    ))
                }
            }
        }
        let (path, file) = claimed.ok_or_else(|| {
            format!(
                "rmw_cerulion: {DELIVERY_LOG_ENV}: {stem}{LOG_SUFFIX} and 999 numbered \
                siblings already exist in {}",
                dir.display()
            )
        })?;
        let writer = LogWriter::with_file(&path, file, &header)
            .map_err(|e| format!("rmw_cerulion: {DELIVERY_LOG_ENV}: {e}"))?;
        tracing::info!(log = %path.display(), "rmw_cerulion: recording deliveries");
        Ok(Recorder {
            header,
            writer: Mutex::new(writer),
            barrier: Mutex::default(),
            barrier_cv: std::sync::Condvar::new(),
            anchor_interval: Duration::from_nanos(interval as u64),
            anchor_capture_failures: Mutex::new(
                cerulion_core::transport::failure_regime_latch::FailureRegimeLatch::new(),
            ),
            registry: Mutex::new(Registry::default()),
            detector: Detector::default(),
            shared_wait_sets: Mutex::new(HashSet::new()),
            has_shared_wait_set: AtomicBool::new(false),
            shared_anchor_warned: AtomicBool::new(false),
            unwaited_takers: Mutex::new(HashMap::new()),
            not_replayable: AtomicBool::new(false),
            clock: Mutex::new((0, 0)),
            clock_cv: std::sync::Condvar::new(),
            clock_waits_timed_out: std::sync::atomic::AtomicU64::new(0),
            clock_waits: std::sync::atomic::AtomicU64::new(0),
            clock_wait_ns: std::sync::atomic::AtomicU64::new(0),
        })
    }

    /// The clock section keeps two things the rmw cannot see apart in the
    /// recording. rcl checks a thread's timers right after its `rmw_wait`
    /// returns, against the ROS time a `/clock` callback (on rclcpp's clock
    /// thread) sets after its take. Live, those two race; replayed, the token
    /// serves them one at a time in the recorded order. So while recording:
    /// a `rmw_wait` return waits until no `/clock` take is between its take
    /// and its thread's next `rmw_wait` (its callback has set the time), and
    /// a `/clock` take waits until no thread is between its `rmw_wait` return
    /// and its next rmw call (its timer check is done). Each side waits at
    /// most [`CLOCK_SECTION_WAIT`], then goes on, counted and reported when
    /// the log closes.
    fn clock_section(&self, enter_clock: bool) {
        let mut g = self.clock.lock().unwrap_or_else(|e| e.into_inner());
        let start = std::time::Instant::now();
        let deadline = start + CLOCK_SECTION_WAIT;
        let mut waited = false;
        loop {
            let busy = if enter_clock { g.1 > 0 } else { g.0 > 0 };
            if !busy {
                break;
            }
            waited = true;
            let now = std::time::Instant::now();
            if now >= deadline {
                self.clock_waits_timed_out.fetch_add(1, Ordering::Relaxed);
                break;
            }
            g = self
                .clock_cv
                .wait_timeout(g, deadline - now)
                .unwrap_or_else(|e| e.into_inner())
                .0;
        }
        if waited {
            self.clock_waits.fetch_add(1, Ordering::Relaxed);
            self.clock_wait_ns
                .fetch_add(start.elapsed().as_nanos() as u64, Ordering::Relaxed);
        }
        if enter_clock {
            g.0 += 1;
            CLOCK_HELD.with(|c| c.set(true));
        } else {
            g.1 += 1;
            POST_WAIT.with(|c| c.set(true));
        }
    }

    /// This thread made an rmw call: its post-wait span (if any) ends; on
    /// `rmw_wait` entry its `/clock` take (if any) ends too.
    fn clock_leave(&self, wait_entry: bool) {
        let post = POST_WAIT.with(|c| c.replace(false));
        let clock = wait_entry && CLOCK_HELD.with(|c| c.replace(false));
        if post || clock {
            let mut g = self.clock.lock().unwrap_or_else(|e| e.into_inner());
            if post {
                g.1 = g.1.saturating_sub(1);
            }
            if clock {
                g.0 = g.0.saturating_sub(1);
            }
            self.clock_cv.notify_all();
        }
    }

    fn is_clock_sub(&self, key: usize) -> bool {
        self.registry
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .by_key
            .get(&key)
            .is_some_and(|e| e.topic == "/clock" && e.name.starts_with("sub:"))
    }

    fn append(&self, rec: Record) -> u64 {
        self.writer
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .append(rec)
    }

    fn check_unwaited_takers(&self) {
        let has_shared = !self
            .shared_wait_sets
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .is_empty();
        // On a process with a shared wait set, a newly spawned rclcpp worker
        // can legitimately take one leftover ready entity before its first
        // `rmw_wait` (at which point `on_wait` removes it from this map). Any
        // thread taking >= 2 times without ever waiting, or taking even once
        // without a shared wait set, is an unwaited thread-pool worker.
        let offending = {
            let takers = self
                .unwaited_takers
                .lock()
                .unwrap_or_else(|e| e.into_inner());
            takers
                .iter()
                .filter(|&(_, &count)| !has_shared || count >= 2)
                .map(|(&thread, _)| thread)
                .min()
        };
        if let Some(thread) = offending {
            let detail = format!(
                "thread {thread} takes deliveries but never waits, while another thread waits \
                 (an rclpy MultiThreadedExecutor runs its callbacks on a thread pool)"
            );
            self.mark_not_replayable(NotReplayable::MultiThreaded, &detail);
        }
    }

    fn flush(&self) {
        self.check_unwaited_takers();
        self.writer
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .flush();
    }

    fn finish(&self) {
        self.check_unwaited_takers();
        let mut w = self.writer.lock().unwrap_or_else(|e| e.into_inner());
        let trailer = w.finish();
        let timed_out = self.clock_waits_timed_out.load(Ordering::Relaxed);
        let waits = self.clock_waits.load(Ordering::Relaxed);
        let log = w.path().display().to_string();
        if waits > 0 {
            let ns = self.clock_wait_ns.load(Ordering::Relaxed);
            note(
                tracing::Level::INFO,
                &format!(
                    "rmw_cerulion delivery log: the clock section waited {waits} times, {} us \
                     in all ({log})",
                    ns / 1000
                ),
            );
        }
        if timed_out > 0 {
            note(
                tracing::Level::WARN,
                &format!(
                    "rmw_cerulion delivery log: {timed_out} clock-section waits gave up after {} \
                     ms; a replay may diverge at a timer that fired next to a /clock update \
                     ({log})",
                    CLOCK_SECTION_WAIT.as_millis()
                ),
            );
        }
        if !trailer.complete || trailer.dropped > 0 {
            note(
                tracing::Level::ERROR,
                &format!(
                    "rmw_cerulion delivery log closed INCOMPLETE: {log}, {} records dropped, \
                     error: {}",
                    trailer.dropped,
                    w.failed().unwrap_or("unknown")
                ),
            );
        }
    }

    fn node(&self, name: &str, namespace: &str) {
        let canon_name = {
            let mut reg = self.registry.lock().unwrap_or_else(|e| e.into_inner());
            let (canon_name, _) = reg.normalizer.register_node(name, namespace);
            reg.nodes.push(canon_name.clone());
            canon_name
        };
        self.append(Record::Node {
            k: 0,
            name: canon_name,
            namespace: namespace.to_string(),
        });
    }

    fn entity(&self, kind: EntityKind, key: usize, topic: &str, node: &str) {
        let ent = {
            let mut reg = self.registry.lock().unwrap_or_else(|e| e.into_inner());
            let owner = if kind == EntityKind::Guard {
                String::new()
            } else {
                reg.normalizer.resolve_fqn(node)
            };
            reg.add(kind, key, topic, &owner)
        };
        self.append(Record::Entity(EntityRec {
            k: 0,
            id: ent.id,
            kind,
            name: ent.name,
            topic: ent.topic,
            node: ent.node,
        }));
        if kind == EntityKind::Guard {
            self.append(Record::EntityMeta {
                k: 0,
                id: ent.id,
                thread: thread_ix(),
                durability: 0,
                depth: 0,
                schema_hash: 0,
                aux_schema_hash: 0,
            });
        }
    }

    fn entity_id(&self, key: usize) -> EntityId {
        self.registry
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .by_key
            .get(&key)
            .map(|e| e.id)
            .unwrap_or(UNKNOWN_ENTITY)
    }

    fn mark_not_replayable(&self, cause: NotReplayable, detail: &str) {
        if self.not_replayable.swap(true, Ordering::AcqRel) {
            return;
        }
        let nodes = self
            .registry
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .nodes
            .clone();
        let reason = refusal_message(cause, &self.header.cmdline, &nodes, detail);
        let mut w = self.writer.lock().unwrap_or_else(|e| e.into_inner());
        w.append(Record::NotReplayable {
            k: 0,
            reason: reason.clone(),
        });
        w.flush();
        tracing::warn!(
            log = %w.path().display(),
            reason = %reason,
            "rmw_cerulion delivery log marked NOT REPLAYABLE"
        );
    }

    fn enter_wait(&self, thread: u32, timeout_ns: i64) {
        THREAD_EXIT_CLEANUP.with(|slot| {
            let mut slot = slot.borrow_mut();
            if slot.is_none() {
                *slot = Some(ThreadExitCleanup(thread));
            }
        });
        let mut b = self.barrier.lock().unwrap_or_else(|e| e.into_inner());
        b = self
            .barrier_cv
            .wait_while(b, |b| b.capturing)
            .unwrap_or_else(|e| e.into_inner());
        b.completed_wait.entry(thread).or_default();
        b.in_wait += 1;
        if !state_hooks::registered() {
            return;
        }
        // rclcpp::MultiThreadedExecutor serializes `rmw_wait` behind its private
        // `wait_mutex_`, so at most one worker of a shared wait set can be inside
        // `rmw_wait` while sibling workers may still be mutating state inside
        // callbacks. Skip state-hook anchor capture explicitly rather than
        // capturing a racy state; Flashback resumes shared-lane logs via preroll.
        if self.has_shared_wait_set.load(Ordering::Acquire) {
            if !self.shared_anchor_warned.swap(true, Ordering::AcqRel) {
                tracing::warn!(
                    "state hook anchor capture skipped on shared wait-set executor: sibling \
                     workers serialize rmw_wait behind wait_mutex_, so callback quiescence \
                     cannot be observed at the rmw boundary (Flashback resume will use preroll)"
                );
            }
            return;
        }
        if timeout_ns == 0
            || b.in_wait != b.completed_wait.len()
            || !self
                .unwaited_takers
                .lock()
                .unwrap_or_else(|e| e.into_inner())
                .is_empty()
        {
            return;
        }
        let clock = b.ros_ns;
        let now = Instant::now();
        let due = b
            .last
            .is_none_or(|(previous, instant)| match (previous, clock) {
                (Some(prev), Some(ns)) => {
                    ns.saturating_sub(prev) >= self.anchor_interval.as_nanos() as i64 || ns < prev
                }
                (None, Some(_)) => true,
                _ => now.duration_since(instant) >= self.anchor_interval,
            });
        if !due {
            return;
        }
        b.last = Some((clock, now));
        b.capturing = true;
        let mut waiters: Vec<u32> = b.completed_wait.keys().copied().collect();
        waiters.sort_unstable();
        drop(b);
        let capture = CaptureRelease(self);
        let mut live_nodes = self
            .registry
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .live_nodes
            .clone();
        live_nodes.sort();
        if let Some(mut states) = state_hooks::capture() {
            {
                let reg = self.registry.lock().unwrap_or_else(|e| e.into_inner());
                for state in &mut states {
                    state.node = reg.normalizer.resolve_fqn(&state.node);
                }
            }
            states.sort_by(|a, b| a.node.cmp(&b.node));
            let mut latch = cerulion_core::transport::failure_regime_latch::lock_regime_latch(
                &self.anchor_capture_failures,
            );
            if let Some(suppressed) = latch.on_success() {
                tracing::info!(
                    suppressed_count = suppressed,
                    total_failures = latch.total_failures(),
                    "state hook anchor capture recovered"
                );
            }
            drop(latch);
            self.append(Record::Anchor(log::AnchorRec {
                k: 0,
                thread,
                waiters,
                live_nodes,
                ros_clock_ns: clock,
                in_flight_requests: services::in_flight_requests(),
                states,
            }));
        } else {
            let mut latch = cerulion_core::transport::failure_regime_latch::lock_regime_latch(
                &self.anchor_capture_failures,
            );
            let decision = latch.on_failure();
            let total_failures = latch.total_failures();
            match decision {
                cerulion_core::transport::failure_regime_latch::RegimeDecision::Loud => {
                    tracing::warn!(
                        total_failures,
                        "state hook could not capture an anchor; further failures are flood-suppressed"
                    );
                }
                cerulion_core::transport::failure_regime_latch::RegimeDecision::StillFailing {
                    total,
                    suppressed,
                } => {
                    tracing::warn!(
                        suppressed,
                        total_failures = total,
                        "state hook anchor capture is still failing"
                    );
                }
                cerulion_core::transport::failure_regime_latch::RegimeDecision::Suppressed {
                    suppressed,
                } => {
                    tracing::debug!(
                        suppressed,
                        total_failures,
                        "state hook anchor capture failure suppressed"
                    );
                }
            }
        }
        drop(capture);
    }

    fn leave_wait(&self, thread: u32) {
        let b = self.barrier.lock().unwrap_or_else(|e| e.into_inner());
        let mut b = self
            .barrier_cv
            .wait_while(b, |b| b.capturing)
            .unwrap_or_else(|e| e.into_inner());
        b.in_wait = b.in_wait.saturating_sub(1);
        b.completed_wait.insert(thread, true);
    }

    fn forget_thread(&self, thread: u32) {
        let b = self.barrier.lock().unwrap_or_else(|e| e.into_inner());
        let mut b = self
            .barrier_cv
            .wait_while(b, |b| b.capturing)
            .unwrap_or_else(|e| e.into_inner());
        b.completed_wait.remove(&thread);
    }

    unsafe fn wait(
        &self,
        arrays: WaitArrays,
        owner: &AtomicU32,
        timeout: *const ffi::rmw_time_t,
        live: impl FnOnce() -> rmw_ret_t,
    ) -> rmw_ret_t {
        let thread = thread_ix();
        WAITED.with(|w| w.set(true));
        self.unwaited_takers
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .remove(&thread);
        self.clock_leave(true);
        if let WaitSetRole::Shared { lane } = self.detector.on_wait(owner, thread) {
            self.has_shared_wait_set.store(true, Ordering::Release);
            let first = self
                .shared_wait_sets
                .lock()
                .unwrap_or_else(|e| e.into_inner())
                .insert((lane, thread));
            if first {
                self.append(Record::SharedWaitSet { k: 0, lane, thread });
            }
        }
        let attached: Vec<EntityId> = {
            let reg = self.registry.lock().unwrap_or_else(|e| e.into_inner());
            arrays.entities(&reg).iter().map(|e| e.id).collect()
        };
        let timeout_ns = if timeout.is_null() {
            -1
        } else {
            let t = &*timeout;
            (t.sec as i128 * 1_000_000_000 + t.nsec as i128).min(i64::MAX as i128) as i64
        };
        self.enter_wait(thread, timeout_ns);
        struct WaitLeave<'a>(&'a Recorder, u32);
        impl Drop for WaitLeave<'_> {
            fn drop(&mut self) {
                self.0.leave_wait(self.1);
            }
        }
        let ret = {
            let _leave = WaitLeave(self, thread);
            live()
        };
        let ready: Vec<EntityId> = {
            let reg = self.registry.lock().unwrap_or_else(|e| e.into_inner());
            arrays.entities(&reg).iter().map(|e| e.id).collect()
        };
        // After the live wait, before the record's order key is minted.
        self.clock_section(false);
        self.append(Record::Wait(WaitRec {
            k: 0,
            thread,
            ret,
            timeout_ns,
            attached,
            ready,
        }));
        ret
    }
}

struct CaptureRelease<'a>(&'a Recorder);
impl Drop for CaptureRelease<'_> {
    fn drop(&mut self) {
        self.0
            .barrier
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .capturing = false;
        self.0.barrier_cv.notify_all();
    }
}

struct ThreadExitCleanup(u32);
impl Drop for ThreadExitCleanup {
    fn drop(&mut self) {
        if let Some(Mode::Record(r)) = MODE.get() {
            r.forget_thread(self.0);
        }
    }
}

thread_local! {
    static THREAD_EXIT_CLEANUP: std::cell::RefCell<Option<ThreadExitCleanup>> =
        const { std::cell::RefCell::new(None) };
}

// ===========================================================================
// Player
// ===========================================================================

struct PlayState {
    current_k: u64,
    restored: bool,
    restoring: bool,
    clients_seeded: bool,
    parked: HashSet<u32>,
    drain_polls: HashMap<u32, u8>,
    takes: TakeQueues,
    construction_graph: GraphAnswers,
    pre_open_graph_cursor: HashMap<(GraphQuery, String), usize>,
    graph: GraphAnswers,
    oracle: Oracle,
    /// Live thread → recorded thread.
    thread_map: HashMap<u32, u32>,
    claimed: HashSet<u32>,
    node_cursor: usize,
    guards_not_triggered: usize,
    refused: Option<String>,
    /// See [`Verdict::refused_at`].
    refused_at: Option<&'static str>,
    watchdog: Option<WatchdogReport>,
    verdict_written: bool,
    exhausted: bool,
    /// Each recorded thread's last served take: the callback a stalled token
    /// holder is in.
    last_take: HashMap<u32, EntityId>,
    /// Served takes not ordered across threads (made holding the Python GIL).
    takes_unordered: usize,
    /// Torn log: takes and graph queries past the recording (see `oracle.rs`).
    inputs_past_log_end: usize,
    /// Outputs made after exhaustion closed every segment.
    outputs_after_exhaustion: usize,
    /// The end-of-replay checks ran (see `Player::final_checks`).
    final_checked: bool,
}

/// The replay side.
pub(crate) struct Player {
    path: PathBuf,
    header: ProcessHeader,
    ending: LogEnding,
    resume: Option<ResumePlan>,
    live_build: oracle::BuildIdentity,
    original_windows: HashMap<u64, usize>,
    schedule: Schedule,
    lanes: LaneMap,
    gate: Gate,
    prefix: Option<flashback::PrefixGate>,
    restore_cv: std::sync::Condvar,
    registry: Mutex<Registry>,
    detector: Detector,
    /// The recorded entities by (stable name, canonical owning node).
    rec_by_name: HashMap<(String, String), EntityRec>,
    /// Whether non-tf2 recorded entities carry fully qualified owner names (`/ns/name`).
    fqn_owners: bool,
    /// Recorded bridge schema hashes from format-2 `EntityMeta`, keyed by entity id.
    rec_schemas: HashMap<EntityId, (u64, u64)>,
    /// Recorded nodes as `(canonical_name, namespace, raw_name)`.
    rec_nodes: Vec<(String, String, String)>,
    /// Each recorded lane's first attached set (maps a replaying wait set to
    /// its recorded lane at its first wait).
    first_attached: HashMap<u32, Vec<EntityId>>,
    /// Every recorded entity as (creation order key, id), by key.
    created: Vec<(u64, EntityId)>,
    /// The creation fence's position in `created` (`usize::MAX` once lifted).
    fence_cursor: Mutex<usize>,
    /// The unit a stale wait gave back, and since when (see `stale_wait`).
    stale_since: Mutex<Option<(usize, Instant)>>,
    state: Mutex<PlayState>,
}

fn refused_verdict(log: &Path, why: &str) -> Verdict {
    Verdict {
        verdict: "refused".to_string(),
        resume: None,
        process: process_label(&live_cmdline()),
        log: log.display().to_string(),
        log_complete: false,
        windows_recorded: 0,
        units_recorded: 0,
        units_served: 0,
        windows_served_as_sets: 0,
        windows_split: 0,
        takes_unordered: 0,
        segments_compared: 0,
        segments_divergent: 0,
        segments_inherited: 0,
        outputs_compared: 0,
        outputs_excluded: 0,
        outputs_before_first_event: 0,
        outputs_off_window: 0,
        outputs_unordered: 0,
        outputs_past_log_end: 0,
        outputs_after_exhaustion: 0,
        inputs_past_log_end: 0,
        takes_not_replayed: 0,
        guards_not_triggered_live: 0,
        culprit: None,
        input_mismatch: None,
        watchdog: None,
        refused: Some(why.to_string()),
        refused_at: Some("start".to_string()),
    }
}

/// The verdict file of a log.
pub(crate) fn verdict_path(log: &Path) -> PathBuf {
    let mut s = log.as_os_str().to_os_string();
    s.push(VERDICT_SUFFIX);
    PathBuf::from(s)
}

fn write_verdict_file(log: &Path, v: &Verdict) -> std::io::Result<()> {
    let path = verdict_path(log);
    let tmp = {
        let mut s = path.as_os_str().to_os_string();
        s.push(".tmp");
        PathBuf::from(s)
    };
    let mut bytes = serde_json::to_vec_pretty(v).unwrap_or_default();
    bytes.push(b'\n');
    let res = std::fs::write(&tmp, &bytes).and_then(|()| std::fs::rename(&tmp, &path));
    if let Err(e) = &res {
        tracing::error!(
            verdict = %path.display(),
            error = %e,
            "rmw_cerulion replay: cannot write the verdict file"
        );
    }
    res
}

/// Before a replay starts: replace any earlier verdict with `v` (the
/// `running` one). If that cannot be written, the earlier verdict is removed
/// where possible and the replay is refused, so a later crash can never
/// leave a previous run's verdict in place.
fn start_verdict(log: &Path, v: &Verdict) -> Result<(), String> {
    write_verdict_file(log, v).map_err(|e| {
        let path = verdict_path(log);
        let _ = std::fs::remove_file(&path);
        format!(
            "rmw_cerulion replay refused: cannot write the verdict file {}: {e}",
            path.display()
        )
    })
}

impl Player {
    fn load(path: &Path) -> Result<Player, String> {
        let log = LoadedLog::read(path).map_err(|e| format!("rmw_cerulion replay refused: {e}"))?;
        let live = live_header();
        let resume_at = std::env::var_os("CERULION_RMW_RESUME_AT").filter(|s| !s.is_empty());
        let resume_preroll =
            std::env::var_os("CERULION_RMW_RESUME_PREROLL").filter(|s| !s.is_empty());
        if resume_at.is_none() && resume_preroll.is_some() {
            return Err(
                "rmw_cerulion resume refused: CERULION_RMW_RESUME_PREROLL requires CERULION_RMW_RESUME_AT"
                    .into(),
            );
        }
        let mut resume = if let Some(at) = resume_at {
            let preroll = resume_preroll.unwrap_or_else(|| "15".into());
            let req =
                ResumeRequest::parse(at.to_str().unwrap_or(""), preroll.to_str().unwrap_or(""))
                    .map_err(|r| r.to_string())?;
            let plan = flashback::plan(&log, req)
                .map_err(|r| format!("rmw_cerulion resume refused: {r}"))?;
            check_resume_identity(&log.header, &live)?;
            Some(plan)
        } else {
            check_identity(&log.header, &live)?;
            None
        };
        let lanes = LaneMap::from_records(&log.records);
        let mut rec_normalizer = NodeNormalizer::default();
        let mut waits = Vec::new();
        let mut takes = Vec::new();
        let mut graphs = Vec::new();
        let mut rec_by_name = HashMap::new();
        let mut rec_schemas = HashMap::new();
        let mut rec_nodes = Vec::new();
        let mut first_attached = HashMap::new();
        let mut original_windows = HashMap::new();
        let mut names = EntityNames::default();
        // Track which recorded WaitRec.k values had at least one output before
        // that thread's next Wait or Take, along with the latest output order
        // key `o.k` on that wait (so Schedule::build_with_lanes never elides or
        // reorders a wait whose timer callback emitted outputs, and knows which
        // sibling omissions occurred strictly during the timer callback).
        let mut current_wait_k: HashMap<u32, Option<u64>> = HashMap::new();
        let mut wait_outputs: HashMap<u64, u64> = HashMap::new();
        for r in &log.records {
            match r {
                Record::Wait(w) => {
                    original_windows.insert(w.k, original_windows.len());
                    current_wait_k.insert(w.thread, Some(w.k));
                    let lane = lanes.lane_of(w.thread);
                    first_attached
                        .entry(lane)
                        .or_insert_with(|| w.attached.clone());
                    if resume.is_none() {
                        waits.push(w.clone());
                    }
                }
                Record::Take(t) => {
                    current_wait_k.insert(t.thread, None);
                    if resume.is_none() {
                        takes.push(t.clone());
                    }
                }
                Record::Output(o) => {
                    if let Some(Some(wk)) = current_wait_k.get(&o.thread) {
                        wait_outputs
                            .entry(*wk)
                            .and_modify(|max_k| *max_k = (*max_k).max(o.k))
                            .or_insert(o.k);
                    }
                }
                Record::Graph(g) if resume.as_ref().is_none_or(|p| g.k >= p.open_k) => {
                    graphs.push(g.clone())
                }
                Record::Entity(e) => {
                    let mut normalized = e.clone();
                    if normalized.kind != EntityKind::Guard {
                        normalized.node = rec_normalizer.resolve_recorded_owner(&normalized.node);
                    }
                    names.name.insert(normalized.id, normalized.name.clone());
                    names.topic.insert(normalized.id, normalized.topic.clone());
                    names.node.insert(normalized.id, normalized.node.clone());
                    rec_by_name.insert(
                        (normalized.name.clone(), normalized.node.clone()),
                        normalized,
                    );
                }
                Record::EntityMeta {
                    id,
                    schema_hash,
                    aux_schema_hash,
                    ..
                } => {
                    rec_schemas.insert(*id, (*schema_hash, *aux_schema_hash));
                }
                Record::Node {
                    name, namespace, ..
                } => {
                    let (canon_name, _) = rec_normalizer.register_node(name, namespace);
                    rec_nodes.push((canon_name, namespace.clone(), name.clone()));
                }
                Record::NotReplayable { reason, .. } => {
                    return Err(format!(
                        "rmw_cerulion replay refused: {reason} (the log {} is marked not \
                         replayable)",
                        path.display()
                    ));
                }
                _ => {}
            }
        }
        let clock_subs: HashSet<EntityId> = rec_by_name
            .values()
            .filter(|e| e.kind == EntityKind::Subscription && e.topic == "/clock")
            .map(|e| e.id)
            .collect();
        let guards: HashSet<EntityId> = rec_by_name
            .values()
            .filter(|e| e.kind == EntityKind::Guard)
            .map(|e| e.id)
            .collect();
        if let Some(plan) = &mut resume {
            waits = std::mem::take(&mut plan.waits);
            takes = std::mem::take(&mut plan.takes);
        }
        let mut schedule =
            Schedule::build_with_lanes(&waits, &takes, &clock_subs, &guards, &lanes, &wait_outputs);
        let (prefix, gate) = if let Some(anchor) = resume.as_ref().and_then(|p| p.anchor.as_ref()) {
            let (prefix, suffix) = flashback::PrefixGate::split(&mut schedule, anchor.k);
            (Some(prefix), suffix)
        } else {
            (None, Gate::new(&schedule))
        };
        let torn = log.ending != LogEnding::Complete;
        let mut created: Vec<(u64, EntityId)> = rec_by_name.values().map(|e| (e.k, e.id)).collect();
        created.sort_unstable();
        let mut oracle = Oracle::new_with_lanes(&log.records, names, torn, &lanes);
        if let Some(plan) = &resume {
            oracle.resume_open_k = Some(plan.open_k);
            oracle.verify_from_k = plan.verify_from_k;
        }
        tracing::info!(
            log = %path.display(),
            windows = schedule.windows.len(),
            units = schedule.units.len(),
            "rmw_cerulion: replaying deliveries"
        );
        let fqn_owners = rec_by_name.values().any(|e| {
            e.kind != EntityKind::Guard && !is_tf2_listener_fqn(&e.node) && e.node.starts_with('/')
        });
        let construction_graph = resume
            .as_ref()
            .map(ResumePlan::construction_graph)
            .unwrap_or_default();
        let takes_queue = TakeQueues::new_with_lanes(&takes, torn, &lanes);
        let player = Player {
            path: path.to_path_buf(),
            header: log.header,
            resume,
            live_build: (&live).into(),
            original_windows,
            ending: log.ending,
            lanes,
            gate,
            prefix,
            restore_cv: std::sync::Condvar::new(),
            registry: Mutex::new(Registry::default()),
            detector: Detector::default(),
            rec_by_name,
            fqn_owners,
            rec_schemas,
            rec_nodes,
            first_attached,
            created,
            fence_cursor: Mutex::new(0),
            stale_since: Mutex::new(None),
            state: Mutex::new(PlayState {
                current_k: 0,
                restored: false,
                restoring: false,
                clients_seeded: false,
                parked: HashSet::new(),
                drain_polls: HashMap::new(),
                takes: takes_queue,
                construction_graph,
                pre_open_graph_cursor: HashMap::new(),
                graph: GraphAnswers::new(&graphs),
                oracle,
                thread_map: HashMap::new(),
                claimed: HashSet::new(),
                node_cursor: 0,
                guards_not_triggered: 0,
                refused: None,
                refused_at: None,
                watchdog: None,
                verdict_written: false,
                exhausted: false,
                last_take: HashMap::new(),
                takes_unordered: 0,
                inputs_past_log_end: 0,
                outputs_after_exhaustion: 0,
                final_checked: false,
            }),
            schedule,
        };
        player.write_running()?;
        Ok(player)
    }

    /// Before the replay starts: a `running` verdict replaces any earlier
    /// one, so a replay that dies before it writes its own (a crash, an
    /// abort, SIGKILL) never leaves a previous run's verdict in place.
    fn write_running(&self) -> Result<(), String> {
        let st = self.lock();
        let mut v = self.verdict(&st);
        v.verdict = "running".to_string();
        start_verdict(&self.path, &v)
    }

    fn lock(&self) -> std::sync::MutexGuard<'_, PlayState> {
        self.state.lock().unwrap_or_else(|e| e.into_inner())
    }

    fn node(&self, name: &str, namespace: &str) -> Result<(), String> {
        let canon_name = {
            let mut reg = self.registry.lock().unwrap_or_else(|e| e.into_inner());
            let (canon_name, _) = reg.normalizer.register_node(name, namespace);
            reg.nodes.push(canon_name.clone());
            canon_name
        };
        let mut st = self.lock();
        let i = st.node_cursor;
        st.node_cursor += 1;
        let ok = self
            .rec_nodes
            .get(i)
            .is_some_and(|(rec_canon, ns, _)| rec_canon == &canon_name && ns == namespace);
        if ok {
            return Ok(());
        }
        let why = match self.rec_nodes.get(i) {
            Some((_, ns, raw)) => format!(
                "rmw_cerulion replay refused: node {} is node {i} of this process, the recording's \
                 node {i} is {}",
                join_node(namespace, name),
                join_node(ns, raw)
            ),
            None => format!(
                "rmw_cerulion replay refused: node {} is node {i} of this process; the recording \
                 created only {} nodes",
                join_node(namespace, name),
                self.rec_nodes.len()
            ),
        };
        self.refuse(&mut st, why.clone(), "start");
        Err(why)
    }

    fn entity(&self, kind: EntityKind, key: usize, topic: &str, short_node: &str, fqn_node: &str) {
        let mut reg = self.registry.lock().unwrap_or_else(|e| e.into_inner());
        let owner = if kind == EntityKind::Guard {
            String::new()
        } else if self.fqn_owners || is_tf2_listener_leaf(short_node) {
            reg.normalizer.resolve_fqn(fqn_node)
        } else {
            short_node.to_string()
        };
        let ent = reg.add(kind, key, topic, &owner);
        let rec = self
            .rec_by_name
            .get(&(ent.name.clone(), ent.node.clone()))
            .map(|r| r.id);
        if let Some(e) = reg.by_key.get_mut(&key) {
            e.rec = rec;
        }
        if let Some(r) = rec {
            reg.bound.insert(r);
        }
    }

    fn check_entity_schema(&self, key: usize, schema_hash: u64, aux_schema_hash: u64) {
        if self.resume.is_none() {
            return;
        }
        let Some((rec_id, name)) = self.rec_of(key) else {
            return;
        };
        let Some(&(rec_schema, rec_aux)) = self.rec_schemas.get(&rec_id) else {
            return;
        };
        let mismatch = (rec_schema != 0 && rec_schema != schema_hash)
            || (rec_aux != 0 && rec_aux != aux_schema_hash);
        if mismatch {
            let mut st = self.lock();
            self.refuse(
                &mut st,
                ResumeRefusal::ShapeDrift(name).to_string(),
                "start",
            );
        }
    }

    /// The creation fence: before window `k` is served, every entity the
    /// recording created before `k` must exist live. Entity creation is not a
    /// served event, so without the fence a thread can be served a window
    /// (an rclcpp clock thread's "entities changed" guard) before another
    /// thread creates the entity the recorded wake-up collected, and that
    /// thread's next wait then lacks it. Waits at most [`CREATION_FENCE`];
    /// an entity still missing then is reported as an input mismatch and the
    /// fence is lifted for the rest of the replay.
    fn creation_fence(&self, k: u64, rec_thread: u32) {
        let deadline = Instant::now() + CREATION_FENCE;
        loop {
            let missing = {
                let mut cur = self.fence_cursor.lock().unwrap_or_else(|e| e.into_inner());
                if *cur == usize::MAX {
                    return;
                }
                let reg = self.registry.lock().unwrap_or_else(|e| e.into_inner());
                while *cur < self.created.len()
                    && self.created[*cur].0 < k
                    && reg.bound.contains(&self.created[*cur].1)
                {
                    *cur += 1;
                }
                if *cur >= self.created.len() || self.created[*cur].0 >= k {
                    return;
                }
                if Instant::now() >= deadline {
                    let id = self.created[*cur].1;
                    *cur = usize::MAX;
                    Some(id)
                } else {
                    None
                }
            };
            if let Some(id) = missing {
                let mut st = self.lock();
                let (name, _) = st.oracle.describe(id);
                st.oracle.input_mismatch(
                    format!(
                        "the recording created {name} before window order key {k}, and this \
                         process had not created it {}s later",
                        CREATION_FENCE.as_secs()
                    ),
                    Some(rec_thread),
                );
                return;
            }
            std::thread::sleep(Duration::from_millis(1));
        }
    }

    /// Whether this wait cannot take unit `i` yet: the unit reports ready an
    /// entity this process has created (bound) that the wait does not
    /// attach. rclcpp's clock thread can enter `rmw_wait` before the main
    /// thread creates `/clock` in its callback group; the recording's wait
    /// that reports `/clock` ready came after a collection that held it.
    /// Answered `true` for at most [`CREATION_FENCE`] per unit; after that
    /// the unit is served and the missing entity is an input mismatch.
    unsafe fn stale_wait(
        &self,
        arrays: WaitArrays,
        unit: &gate::Unit,
        i: usize,
        retired: Option<EntityId>,
    ) -> bool {
        let reg = self.registry.lock().unwrap_or_else(|e| e.into_inner());
        let mut attached: HashSet<EntityId> = HashSet::new();
        arrays.for_each_slot(|_, slot| {
            let h = *slot;
            if let Some(r) = (!h.is_null())
                .then(|| reg.by_key.get(&(h as usize)).and_then(|e| e.rec))
                .flatten()
            {
                attached.insert(r);
            }
        });
        let stale = unit
            .ready
            .iter()
            .any(|r| retired != Some(*r) && !attached.contains(r) && reg.bound.contains(r));
        drop(reg);
        let mut since = self.stale_since.lock().unwrap_or_else(|e| e.into_inner());
        if !stale {
            if since.is_some_and(|(u, _)| u == i) {
                *since = None;
            }
            return false;
        }
        match *since {
            Some((u, at)) if u == i => at.elapsed() < CREATION_FENCE,
            _ => {
                *since = Some((i, Instant::now()));
                true
            }
        }
    }

    fn rec_of(&self, key: usize) -> Option<(EntityId, String)> {
        let reg = self.registry.lock().unwrap_or_else(|e| e.into_inner());
        reg.by_key
            .get(&key)
            .map(|e| (e.rec.unwrap_or(UNKNOWN_ENTITY), e.name.clone()))
    }

    /// Refuse the rest of the replay: logged once, verdict written.
    fn refuse(&self, st: &mut PlayState, why: String, at: &'static str) {
        if st.refused.is_some() {
            return;
        }
        tracing::error!("{why}");
        let _ = ffi::rcutils_set_error_state_best_effort(&why);
        st.refused = Some(why);
        self.restore_cv.notify_all();
        st.refused_at = Some(at);
        self.write_verdict(st);
    }

    /// Map a live thread to a recorded one (at its first wait, by the set of
    /// entities it waits on; before any wait, by thread index).
    fn map_thread(
        &self,
        st: &mut PlayState,
        live: u32,
        attached: Option<&[EntityId]>,
    ) -> Option<u32> {
        if let Some(r) = st.thread_map.get(&live) {
            return Some(*r);
        }
        let pick = match attached {
            Some(att) => {
                let att: HashSet<EntityId> = att.iter().copied().collect();
                let mut best: Option<(usize, u32)> = None;
                let mut threads: Vec<&u32> = self.first_attached.keys().collect();
                threads.sort();
                for t in threads {
                    if st.claimed.contains(t) {
                        continue;
                    }
                    let rec: HashSet<EntityId> = self.first_attached[t].iter().copied().collect();
                    let overlap = rec.intersection(&att).count();
                    if rec == att {
                        best = Some((usize::MAX, *t));
                        break;
                    }
                    if overlap > 0 && best.is_none_or(|(b, _)| overlap > b) {
                        best = Some((overlap, *t));
                    }
                }
                best.map(|(_, t)| t)
            }
            None => Some(live).filter(|t| !st.claimed.contains(t)),
        };
        if let Some(rec) = pick {
            st.claimed.insert(rec);
            st.thread_map.insert(live, rec);
            st.oracle.map_thread(live, rec);
        }
        pick
    }

    unsafe fn wait(
        &self,
        arrays: WaitArrays,
        events: *mut ffi::rmw_events_t,
        owner: &AtomicU32,
        zero_timeout: bool,
    ) -> rmw_ret_t {
        null_events(events);
        let live = thread_ix();
        WAITED.with(|w| w.set(true));
        self.detector.note_waiter();
        let ents = {
            let reg = self.registry.lock().unwrap_or_else(|e| e.into_inner());
            arrays.entities(&reg)
        };
        let attached_non_guards: Vec<EntityId> = ents
            .iter()
            .filter(|e| e.kind != EntityKind::Guard)
            .filter_map(|e| e.rec)
            .collect();
        let rec_thread = {
            let mut st = self.lock();
            if st.refused.is_some() {
                drop(st);
                arrays.null_all();
                return RMW_RET_ERROR;
            }
            st.oracle.waited(live);
            // Map by live wait set first: multiple rclcpp MultiThreadedExecutor
            // workers sharing one `rmw_wait_set_t` resolve to the same recorded
            // wait-set lane.
            let ws_lane = owner.load(Ordering::Acquire);
            let mapped = if ws_lane != 0 {
                let lane = ws_lane - 1;
                st.thread_map.insert(live, lane);
                st.oracle.map_thread(live, lane);
                Some(lane)
            } else {
                let attached: Vec<EntityId> = ents.iter().filter_map(|e| e.rec).collect();
                let picked = self.map_thread(&mut st, live, Some(&attached));
                if let Some(lane) = picked {
                    owner.store(lane.saturating_add(1), Ordering::Release);
                }
                picked
            };
            if mapped.is_none() {
                st.oracle.input_mismatch(
                    format!("thread {live} waits, and the recording has no thread that waits on its entities"),
                    None,
                );
            }
            mapped
        };
        let Some(rec_thread) = rec_thread else {
            arrays.null_all();
            std::thread::sleep(IDLE_AFTER_LOG);
            return RMW_RET_TIMEOUT;
        };
        let (gate, offset, turn) =
            match self.next_wait(live, rec_thread, &attached_non_guards, zero_timeout) {
                Ok(v) => v,
                Err(ret) => {
                    arrays.null_all();
                    return ret;
                }
            };
        match turn {
            Turn::Serve(local) => {
                let i = offset + local;
                let unit = &self.schedule.units[i];
                let retired = gate.retired_entity(local);
                let window = &self.schedule.windows[unit.window];
                if unit.first {
                    self.creation_fence(window.k, rec_thread);
                }
                if self.stale_wait(arrays, unit, i, retired) {
                    // This wait's arrays were collected before an entity the
                    // unit reports ready was created (the creation fence ran
                    // inside it): give the unit back and return nothing
                    // ready, so the executor collects again and waits with it.
                    gate.give_back_for(live, rec_thread, local);
                    arrays.null_all();
                    std::thread::sleep(IDLE_AFTER_LOG);
                    return RMW_RET_TIMEOUT;
                }
                let mut st = self.lock();
                if let Some(plan) = &self.resume {
                    if plan.anchor.is_none() && !st.clients_seeded && window.k >= plan.pre_k {
                        st.clients_seeded = true;
                        drop(st);
                        let seeded = self.seed_clients(plan);
                        st = self.lock();
                        if let Err(e) = seeded {
                            self.refuse(&mut st, e.to_string(), "run");
                            arrays.null_all();
                            return RMW_RET_ERROR;
                        }
                    }
                }
                st.current_k = st.current_k.max(unit.key);
                if unit.first {
                    st.oracle.event(live, window.k);
                }
                // Apply the recorded readiness by entity, never probing live.
                let mut attached_rec: HashSet<EntityId> = HashSet::new();
                let reg = self.registry.lock().unwrap_or_else(|e| e.into_inner());
                let mut not_triggered = 0usize;
                arrays.for_each_slot(|kind, slot| {
                    let h = *slot;
                    if h.is_null() {
                        return;
                    }
                    let rec = reg.by_key.get(&(h as usize)).and_then(|e| e.rec);
                    let keep = rec.is_some_and(|r| retired != Some(r) && unit.ready.contains(&r));
                    if let Some(r) = rec {
                        attached_rec.insert(r);
                    }
                    if !keep {
                        *slot = std::ptr::null_mut();
                    } else if kind == EntityKind::Guard {
                        let state = &*(h as *const GuardConditionState);
                        if !state.triggered.swap(false, Ordering::AcqRel) {
                            not_triggered += 1;
                        }
                        if let Some(d) = &state.doorbell {
                            d.drain();
                        }
                    }
                });
                drop(reg);
                st.guards_not_triggered += not_triggered;
                if let Some(missing) = unit
                    .ready
                    .iter()
                    .find(|&&r| retired != Some(r) && !attached_rec.contains(&r))
                {
                    let (name, _) = st.oracle.describe(*missing);
                    st.oracle.input_mismatch(
                        format!(
                            "window {} reports {name} ready, and this wait does not attach it",
                            self.original_windows[&window.k]
                        ),
                        Some(rec_thread),
                    );
                }
                unit.ret
            }
            Turn::YieldSibling => {
                // Another worker thread on this same shared wait set currently
                // holds the replay token or awaits a take turn. Return
                // RMW_RET_TIMEOUT immediately (never sleeping while rclcpp
                // holds `wait_mutex_`, which would starve the token holder)
                // without bumping progress so the 5 s watchdog still trips if
                // the sibling genuinely stalls.
                arrays.null_all();
                RMW_RET_TIMEOUT
            }
            Turn::NoMore | Turn::Exhausted => {
                if turn == Turn::Exhausted {
                    let mut st = self.lock();
                    if !st.exhausted {
                        st.exhausted = true;
                        st.oracle.close_all();
                        self.final_checks(&mut st);
                        self.write_verdict(&mut st);
                    }
                }
                arrays.null_all();
                std::thread::sleep(IDLE_AFTER_LOG);
                RMW_RET_TIMEOUT
            }
        }
    }

    fn served_count(&self) -> usize {
        self.gate.served() + self.prefix.as_ref().map_or(0, |p| p.gate.served())
    }

    fn note_work(&self) {
        self.gate.note_work();
        if let Some(p) = &self.prefix {
            p.gate.note_work();
        }
    }

    fn refuse_if_resume_output_blocked(&self) -> bool {
        if self.resume.is_none() {
            return false;
        }
        let mut st = self.lock();
        if st.refused.is_some() {
            return true;
        }
        if !st.restored && (!st.parked.is_empty() || !st.drain_polls.is_empty()) {
            self.refuse(
                &mut st,
                "rmw_cerulion resume refused: output attempted during the pre-restore drain barrier"
                    .to_string(),
                "run",
            );
            return true;
        }
        false
    }

    fn next_wait(
        &self,
        live: u32,
        thread: u32,
        attached: &[EntityId],
        zero: bool,
    ) -> Result<(&Gate, usize, Turn), rmw_ret_t> {
        let mut offset = 0;
        if let (Some(p), Some(plan)) = (&self.prefix, &self.resume) {
            offset = p.units;
            if !self.lock().restored {
                let turn = p
                    .gate
                    .wait_turn_for_attached(live, thread, attached, |s| self.on_stall(s, 0));
                if turn != Turn::Exhausted {
                    return Ok((&p.gate, 0, turn));
                }
                self.restore_at_barrier(plan, thread, zero)?;
            }
        }
        let turn = self
            .gate
            .wait_turn_for_attached(live, thread, attached, |s| self.on_stall(s, offset));
        Ok((&self.gate, offset, turn))
    }

    fn restore_at_barrier(
        &self,
        plan: &ResumePlan,
        thread: u32,
        zero: bool,
    ) -> Result<(), rmw_ret_t> {
        let Some(anchor) = &plan.anchor else {
            return Ok(());
        };
        let mut st = self.lock();
        if st.refused.is_some() {
            return Err(RMW_RET_ERROR);
        }
        if st.restored {
            return Ok(());
        }
        if zero && !st.restoring && plan.waiters.contains(&thread) {
            let n = st.drain_polls.entry(thread).or_default();
            if *n < 8 {
                *n += 1;
                return Err(RMW_RET_TIMEOUT);
            }
            self.refuse(&mut st, ResumeRefusal::DrainDidNotSettle.to_string(), "run");
            return Err(RMW_RET_ERROR);
        }
        st.parked.insert(thread);
        self.restore_cv.notify_all();
        let deadline = Instant::now() + gate::WATCHDOG;
        loop {
            if st.refused.is_some() {
                return Err(RMW_RET_ERROR);
            }
            if st.restored {
                return Ok(());
            }
            if !st.restoring
                && thread == self.lanes.lane_of(anchor.thread)
                && plan.waiters.iter().all(|t| st.parked.contains(t))
            {
                st.restoring = true;
                drop(st);
                struct RestoreReset<'a>(&'a Player);
                impl Drop for RestoreReset<'_> {
                    fn drop(&mut self) {
                        let mut st = self.0.lock();
                        st.restoring = false;
                        self.0.restore_cv.notify_all();
                    }
                }
                let result = {
                    let _reset = RestoreReset(self);
                    state_hooks::restore_with(&anchor.states, |raw| {
                        self.registry
                            .lock()
                            .unwrap_or_else(|e| e.into_inner())
                            .normalizer
                            .resolve_fqn(raw)
                    })
                    .and_then(|()| self.seed_clients(plan))
                };
                st = self.lock();
                if let Err(e) = result {
                    self.refuse(&mut st, e.to_string(), "run");
                    return Err(RMW_RET_ERROR);
                }
                st.restored = true;
                st.clients_seeded = true;
                self.restore_cv.notify_all();
                return Ok(());
            }
            if st.restoring {
                st = self.restore_cv.wait(st).unwrap_or_else(|e| e.into_inner());
            } else {
                let left = deadline.saturating_duration_since(Instant::now());
                if left.is_zero() {
                    self.refuse(&mut st, ResumeRefusal::DrainDidNotSettle.to_string(), "run");
                    return Err(RMW_RET_ERROR);
                }
                st = self
                    .restore_cv
                    .wait_timeout(st, left)
                    .unwrap_or_else(|e| e.into_inner())
                    .0;
            }
        }
    }

    fn seed_clients(&self, plan: &ResumePlan) -> Result<(), ResumeRefusal> {
        let reg = self.registry.lock().unwrap_or_else(|e| e.into_inner());
        for (key, ent) in reg
            .by_key
            .iter()
            .filter(|(_, e)| e.kind == EntityKind::Client)
        {
            let id = ent
                .rec
                .ok_or_else(|| ResumeRefusal::RestoreFailed(ent.name.clone()))?;
            let first = plan.client_next.get(&id).copied().unwrap_or(1);
            // SAFETY: holding `self.registry` guarantees `*key` has not yet
            // passed `rmw_destroy_client`'s `on_entity_destroyed` removal, so
            // it points to a live, aligned `ClientData` allocation.
            if !unsafe { services::start_sequence_at(*key, first) } {
                return Err(ResumeRefusal::RestoreFailed(ent.name.clone()));
            }
        }
        Ok(())
    }

    fn live_nodes(&self) -> Vec<String> {
        self.registry
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .nodes
            .clone()
    }

    fn on_stall(&self, stall: gate::Stall, offset: usize) {
        let unit = &self.schedule.units[offset + stall.unit];
        let mut st = self.lock();
        // The holder is inside the callback of its last served take; with no
        // take yet, inside whatever its unit released.
        let (entity, node) = st
            .last_take
            .get(&stall.holder_thread)
            .or(unit.ready.first())
            .map(|e| st.oracle.describe(*e))
            .unwrap_or_else(|| ("<no entity>".to_string(), String::new()));
        let window = self.original_windows[&self.schedule.windows[unit.window].k];
        let report = WatchdogReport {
            holder_thread: stall.holder_thread,
            entity: entity.clone(),
            node: node.clone(),
            window,
            waiting_thread: stall.waiting_thread,
        };
        tracing::error!(
            holder_thread = stall.holder_thread,
            waiting_thread = stall.waiting_thread,
            window,
            entity = %entity,
            node = %node,
            stalled_s = gate::WATCHDOG.as_secs(),
            "rmw_cerulion replay WATCHDOG: the holder thread has held the replay token with no \
             rmw progress since it was served the window; a callback is blocked on something \
             the replay cannot serve (another executor's thread waits for this one). The \
             replay cannot continue."
        );
        if st.watchdog.is_none() {
            st.watchdog = Some(report);
            self.write_verdict(&mut st);
        }
    }

    fn serve_take(&self, key: usize, kind: TakeKind) -> Result<Option<TakeRec>, ()> {
        let live = thread_ix();
        self.note_work();
        let mut st = self.lock();
        if let Some(d) = self.detector.on_take(live, WAITED.with(Cell::get)) {
            if holds_python_gil() || !self.lanes.has_shared() {
                let nodes = self.live_nodes();
                let why = refusal_message(
                    NotReplayable::MultiThreaded,
                    &self.header.cmdline,
                    &nodes,
                    &d,
                );
                self.refuse(
                    &mut st,
                    format!("rmw_cerulion replay refused: {why}"),
                    "run",
                );
            }
        }
        if st.refused.is_some() {
            return Err(());
        }
        let Some((entity, name)) = self.rec_of(key) else {
            let rec_thread = self.map_thread(&mut st, live, None);
            st.oracle
                .input_mismatch("a take from an unregistered entity".to_string(), rec_thread);
            return Ok(None);
        };
        let rec_thread = if let Some(&mapped) = st.thread_map.get(&live) {
            Some(mapped)
        } else if let Some(lane) = st.takes.shared_lane_for_entity(entity, kind) {
            st.thread_map.insert(live, lane);
            st.oracle.map_thread(live, lane);
            Some(lane)
        } else {
            self.map_thread(&mut st, live, None)
        };
        if entity == UNKNOWN_ENTITY {
            st.oracle.input_mismatch(
                format!("a take from {name}, which the recording does not have"),
                rec_thread,
            );
            return Ok(None);
        }
        let served = st.takes.serve(rec_thread, entity, kind, &name);
        if served.past_end {
            if st.oracle.at_tail(live) {
                // A torn log: the recording may have made this take after its
                // last surviving record. Served as not taken.
                st.inputs_past_log_end += 1;
            } else {
                st.oracle.input_mismatch(
                    format!("took from {name} after this thread's last recorded take"),
                    rec_thread,
                );
            }
        }
        if let Some(m) = served.mismatch {
            st.oracle.input_mismatch(m, rec_thread);
        }
        if let (Some(r), Some(t)) = (&served.rec, rec_thread) {
            if !st.restored
                && self
                    .resume
                    .as_ref()
                    .and_then(|p| p.anchor.as_ref())
                    .is_some_and(|a| r.k >= a.k)
            {
                self.refuse(&mut st, ResumeRefusal::DrainDidNotSettle.to_string(), "run");
                return Err(());
            }
            // The take's turn across threads (gate.rs, "Takes in order across
            // threads"), with the state unlocked: other threads' waits and
            // takes run meanwhile. Not while this thread holds the Python GIL
            // (rclpy takes with it held): the thread whose turn comes first
            // may need the GIL to reach its rmw call, so the take runs at
            // once. rclpy keeps each node's clock on that node's executor
            // thread, so its timer checks do not race another thread.
            if holds_python_gil() {
                st.takes_unordered += 1;
                return self.finish_take(st, live, rec_thread, entity, served.rec);
            }
            drop(st);
            let (gate, offset) = match (&self.prefix, &self.resume) {
                (Some(p), Some(plan)) if r.k < plan.pre_k => (&p.gate, 0),
                (Some(p), _) => (&self.gate, p.units),
                _ => (&self.gate, 0),
            };
            gate.take_turn_for(live, t, r.k, entity, |stall| self.on_stall(stall, offset));
            st = self.lock();
        }
        self.finish_take(st, live, rec_thread, entity, served.rec)
    }

    fn finish_take(
        &self,
        mut st: std::sync::MutexGuard<'_, PlayState>,
        live: u32,
        rec_thread: Option<u32>,
        entity: EntityId,
        rec: Option<TakeRec>,
    ) -> Result<Option<TakeRec>, ()> {
        if let Some(r) = &rec {
            st.current_k = st.current_k.max(r.k);
            st.oracle.event(live, r.k);
            if let Some(t) = rec_thread {
                st.last_take.insert(t, entity);
            }
        }
        Ok(rec)
    }

    /// A served take could not be decoded into the caller's message.
    pub(crate) fn decode_failed(&self, what: &str) {
        let mut st = self.lock();
        st.oracle
            .input_mismatch(format!("a recorded payload failed to decode: {what}"), None);
    }

    fn output(&self, key: usize, mut out: Out) {
        let live = thread_ix();
        self.note_work();
        if let Some((rec, _)) = self.rec_of(key) {
            out.entity = rec;
        }
        let mut st = self.lock();
        if st.exhausted {
            // Every segment is closed: nothing recorded is left to compare
            // this with. An output of a thread that never waits still counts
            // as unordered (the verdict is rewritten when the process ends).
            st.outputs_after_exhaustion += 1;
            st.oracle.output_after_close(live, out.entity);
            return;
        }
        st.oracle.output(live, out);
    }

    fn graph(
        &self,
        query: GraphQuery,
        name: &str,
        live: impl FnOnce() -> (rmw_ret_t, u64),
    ) -> (rmw_ret_t, u64) {
        self.note_work();
        let mut st = self.lock();
        if let Some(plan) = &self.resume {
            if st.current_k < plan.open_k {
                if st.current_k < plan.ctor_k {
                    if let Some(r) = st.construction_graph.next(query, name) {
                        st.current_k = st.current_k.max(r.k);
                        let cursor = st
                            .pre_open_graph_cursor
                            .entry((query, name.to_string()))
                            .or_default();
                        *cursor = (*cursor).max(plan.graph_cursor_after(r.k));
                        return (r.ret, r.answer);
                    }
                }
                let current_k = st.current_k;
                let cursor = st
                    .pre_open_graph_cursor
                    .entry((query, name.to_string()))
                    .or_default();
                if let Some(answer) = plan.next_graph_before_open(current_k, query, name, cursor) {
                    return answer;
                }
                st.oracle.input_mismatch(
                    format!("no earlier recorded {query:?} answer for {name}"),
                    None,
                );
                return (RMW_RET_ERROR, 0);
            }
        }
        match st.graph.next(query, name) {
            Some(r) => (r.ret, r.answer),
            None if self.ending != LogEnding::Complete => {
                // A torn log: the answer may be past its last surviving record.
                st.inputs_past_log_end += 1;
                drop(st);
                live()
            }
            None => {
                st.oracle.input_mismatch(
                    format!("a {query:?} query on {name} beyond the recording"),
                    None,
                );
                drop(st);
                live()
            }
        }
    }

    /// The checks that need the whole replay: a recorded take the replay
    /// never made is named (once every unit is served). Runs once.
    fn final_checks(&self, st: &mut PlayState) {
        if st.final_checked {
            return;
        }
        st.final_checked = true;
        if self.served_count() < self.schedule.units.len() {
            return;
        }
        // A torn log's last take on a thread may be one the recording made
        // just before it stopped: not named (`takes_not_replayed` counts it).
        let first = st
            .takes
            .first_unserved_where(|thread, k| !st.oracle.is_tail(thread, k));
        if let Some((thread, entity, k)) = first {
            st.oracle.untaken(thread, entity, k);
        }
    }

    /// Why the process is refused at the end: a thread outside every executor
    /// published after the first wait (see `oracle.rs`).
    fn unordered_refusal(&self, st: &PlayState) -> Option<String> {
        let (n, entity) = st.oracle.unordered();
        if n == 0 {
            return None;
        }
        let topic = entity
            .map(|e| st.oracle.describe(e).0)
            .unwrap_or_else(|| "<an entity the recording does not have>".to_string());
        Some(format!(
            "rmw_cerulion replay refused: {}",
            refusal_message(
                NotReplayable::UnorderedThread,
                &self.header.cmdline,
                &self.live_nodes(),
                &format!(
                    "{n} outputs, the first on {topic}, came from a thread that never calls \
                     rmw_wait; the replay orders executor threads only, so these outputs \
                     were not compared"
                ),
            )
        ))
    }

    fn verdict(&self, st: &PlayState) -> Verdict {
        let o = &st.oracle;
        let served = self.served_count();
        let total = self.schedule.units.len();
        let complete = self.ending == LogEnding::Complete;
        let (refused, refused_at) = match &st.refused {
            Some(why) => (Some(why.clone()), st.refused_at),
            None => match self.unordered_refusal(st) {
                Some(why) => (Some(why), Some("end")),
                None => (None, None),
            },
        };
        let warmup = o.warmup();
        let verdict = if refused.is_some() {
            "refused"
        } else if st.watchdog.is_some() {
            "watchdog"
        } else if served == total && matches!(warmup, Some(WarmupGrade::Unconverged { .. })) {
            "warmup_unconverged"
        } else if served == total && matches!(warmup, Some(WarmupGrade::Unobserved)) {
            "warmup_unobserved"
        } else if o.culprit.is_some() {
            "diverged"
        } else if o.input_mismatch.is_some() {
            "input_mismatch"
        } else if served < total {
            "replay_stopped_early"
        } else if !complete {
            "log_exhausted_early"
        } else {
            "identical"
        };
        Verdict {
            verdict: verdict.to_string(),
            resume: self.resume.as_ref().map(|plan| oracle::ResumeVerdict {
                mode: plan.mode,
                open_k: plan.open_k,
                pre_k: plan.pre_k,
                verify_from_k: plan.verify_from_k,
                anchor_k: plan.anchor.as_ref().map(|a| a.k),
                recorded_build: (&self.header).into(),
                replay_build: self.live_build.clone(),
                warmup,
            }),
            process: process_label(&self.header.cmdline),
            log: self.path.display().to_string(),
            log_complete: complete,
            windows_recorded: self.original_windows.len(),
            units_recorded: total,
            units_served: served,
            windows_served_as_sets: self.schedule.set_served_windows,
            windows_split: self.schedule.split_windows,
            takes_unordered: st.takes_unordered,
            segments_compared: o.segments_compared,
            segments_divergent: o.segments_divergent,
            segments_inherited: o.segments_inherited,
            outputs_compared: o.outputs_compared,
            outputs_excluded: o.outputs_excluded,
            outputs_before_first_event: o.outputs_before_first_event,
            outputs_off_window: o.outputs_off_window,
            outputs_unordered: o.unordered().0,
            outputs_past_log_end: o.outputs_past_log_end,
            outputs_after_exhaustion: st.outputs_after_exhaustion,
            inputs_past_log_end: st.inputs_past_log_end,
            takes_not_replayed: st.takes.unserved(),
            guards_not_triggered_live: st.guards_not_triggered,
            culprit: o.culprit.clone(),
            input_mismatch: o.input_mismatch.clone(),
            watchdog: st.watchdog.clone(),
            refused,
            refused_at: refused_at.map(str::to_string),
        }
    }

    fn write_verdict(&self, st: &mut PlayState) {
        let v = self.verdict(st);
        // The file first: at process exit a log line may not get out.
        let _ = write_verdict_file(&self.path, &v);
        st.verdict_written = true;
        let file = verdict_path(&self.path).display().to_string();
        match (
            v.verdict.as_str(),
            &v.culprit,
            &v.input_mismatch,
            &v.refused,
        ) {
            ("diverged", Some(c), _, _) => note(
                tracing::Level::ERROR,
                &format!(
                    "rmw_cerulion replay DIVERGED: process `{}`, node '{}', topic {}: window {} \
                     (after delivery index {}) inputs matched, {} (output {} of {} recorded, {} \
                     replayed). Verdict: {file}",
                    v.process,
                    c.node,
                    c.topic,
                    c.window,
                    c.delivery,
                    c.what,
                    c.output_index,
                    c.recorded_outputs,
                    c.replayed_outputs,
                ),
            ),
            ("input_mismatch", _, Some(m), _) => note(
                tracing::Level::ERROR,
                &format!(
                    "rmw_cerulion replay INPUT MISMATCH: process `{}`: {}. Verdict: {file}",
                    v.process, m.what
                ),
            ),
            ("refused", _, _, Some(why)) => {
                note(tracing::Level::ERROR, &format!("{why}. Verdict: {file}"))
            }
            (other, ..) => note(
                tracing::Level::INFO,
                &format!("rmw_cerulion replay verdict written: {other}, {file}"),
            ),
        }
    }

    fn write_verdict_if_unwritten(&self) {
        let mut st = self.lock();
        if !st.verdict_written {
            st.oracle.close_all();
            self.final_checks(&mut st);
            self.write_verdict(&mut st);
        }
    }

    /// At process exit: the verdict if none was written, else rewritten once
    /// the schedule was used up, so the outputs made after exhaustion are
    /// counted in it.
    fn finish(&self) {
        let mut st = self.lock();
        if !st.verdict_written {
            st.oracle.close_all();
            self.final_checks(&mut st);
            self.write_verdict(&mut st);
        } else if st.exhausted {
            self.write_verdict(&mut st);
        }
    }
}

/// A take served from the log could not be decoded into the caller's
/// message: an input mismatch (the caller then returns `RMW_RET_ERROR`).
pub(crate) fn served_decode_failed(what: &str) {
    if let Mode::Replay(p) = mode() {
        match p.as_ref() {
            ReplayMode::Verify(p) => p.decode_failed(what),
            ReplayMode::Edit(edit) => edit.decode_failed(what),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn neither_variable_is_off_and_both_are_refused_by_name() {
        assert_eq!(requested(None, None), Ok(Requested::Off));
        assert_eq!(
            requested(Some("".into()), Some("".into())),
            Ok(Requested::Off),
            "an empty value counts as unset"
        );
        assert_eq!(
            requested(Some("/tmp/d".into()), None),
            Ok(Requested::Record("/tmp/d".into()))
        );
        assert_eq!(
            requested(None, Some("/tmp/f".into())),
            Ok(Requested::Replay("/tmp/f".into()))
        );
        let e = requested(Some("/tmp/d".into()), Some("/tmp/f".into())).unwrap_err();
        assert!(
            e.contains(DELIVERY_LOG_ENV) && e.contains(REPLAY_ENV),
            "{e}"
        );
    }

    fn header() -> ProcessHeader {
        ProcessHeader {
            format: RECORD_VERSION,
            cmdline: vec!["python3".into(), "mixer.py".into()],
            ros_distro: "humble".into(),
            built_for: "humble".into(),
            library_digest: "abc".into(),
            executable_digest: "01".into(),
            era: "humble".into(),
            codec: "packed-le-v1".into(),
            pid: 1,
        }
    }

    #[test]
    fn only_a_replay_turns_the_cross_process_graph_off() {
        let dir = std::env::temp_dir().join(format!("rdl-graph-test-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let recorder = Recorder::start(&dir).expect("a recorder starts in a fresh directory");
        recorder.finish();
        let log = std::fs::read_dir(&dir)
            .expect("the recorder wrote its directory")
            .map(|e| e.expect("a directory entry").path())
            .find(|p| p.to_string_lossy().ends_with(LOG_SUFFIX))
            .expect("the recorder wrote one log");
        let player = Player::load(&log).expect("the log of this process replays");
        let rows = [
            ("off", Mode::Off, true),
            ("record", Mode::Record(Box::new(recorder)), true),
            (
                "replay",
                Mode::Replay(Box::new(ReplayMode::Verify(Box::new(player)))),
                false,
            ),
            ("refused", Mode::Refused("refused".into()), true),
        ];
        for (name, mode, allowed) in &rows {
            assert_eq!(cross_process_graph_allowed_in(mode), *allowed, "{name}");
        }
        drop(rows);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn identity_matches_on_everything_but_the_pid() {
        let mut live = header();
        live.pid = 999;
        assert_eq!(check_identity(&header(), &live), Ok(()));
    }

    #[test]
    fn explicit_resume_accepts_rebuilt_binaries_but_requires_the_same_logical_process_and_abi() {
        let rec = header();
        let mut rebuilt = rec.clone();
        rebuilt.cmdline = vec!["/opt/bin/python3".into(), "/prefix/lib/mixer.py".into()];
        rebuilt.executable_digest = "02".into();
        rebuilt.library_digest = "def".into();
        assert_eq!(check_resume_identity(&rec, &rebuilt), Ok(()));
        assert!(check_identity(&rec, &rebuilt).is_err());
        for field in [
            "logical process",
            "ROS_DISTRO",
            "build distro",
            "bindings era",
            "payload codec",
        ] {
            let mut changed = rebuilt.clone();
            match field {
                "logical process" => changed.cmdline.push("--changed".into()),
                "ROS_DISTRO" => changed.ros_distro = "jazzy".into(),
                "build distro" => changed.built_for = "jazzy".into(),
                "bindings era" => changed.era.clear(),
                "payload codec" => changed.codec.clear(),
                _ => unreachable!(),
            }
            assert!(check_resume_identity(&rec, &changed)
                .unwrap_err()
                .contains(field));
        }
    }

    #[test]
    fn identity_mismatches_are_refused_and_named() {
        let mut live = header();
        live.cmdline.push("--wallclock".into());
        live.ros_distro = "jazzy".into();
        live.library_digest = "def".into();
        let e = check_identity(&header(), &live).unwrap_err();
        assert!(e.contains("command line"), "{e}");
        assert!(
            e.contains("ROS_DISTRO: recorded 'humble', this process 'jazzy'"),
            "{e}"
        );
        assert!(e.contains("library digest"), "{e}");
        assert!(!e.contains("built for"), "{e}");
    }

    #[test]
    fn the_log_stem_names_the_script_for_an_interpreter() {
        let s = |v: &[&str]| log_stem(&v.iter().map(|x| x.to_string()).collect::<Vec<_>>());
        assert_eq!(
            s(&["/usr/bin/python3", "/x/mixer.py", "--ros-args"]),
            "mixer"
        );
        assert_eq!(s(&["/opt/ros/humble/lib/demo_nodes_cpp/talker"]), "talker");
        assert_eq!(s(&["python3", "-c", "x"]), "python3");
        assert_eq!(s(&[]), "process");
        assert_eq!(s(&["a b"]), "a_b");
    }

    #[test]
    fn each_refusal_names_its_own_cause_the_process_and_its_nodes() {
        let cmd = ["python3".to_string(), "mixer.py".to_string()];
        let m = refusal_message(
            NotReplayable::MultiThreaded,
            &cmd,
            &["mixer".into()],
            "detail",
        );
        assert_eq!(
            m,
            "ros2 process python3 mixer.py (nodes mixer): MultiThreadedExecutor, not replayable \
             (detail)"
        );
        let m = refusal_message(
            NotReplayable::SerializedTake,
            &cmd,
            &["mixer".into()],
            "on /a",
        );
        assert_eq!(
            m,
            "ros2 process python3 mixer.py (nodes mixer): serialized take, not replayable (on /a)"
        );
        assert!(!m.contains("MultiThreadedExecutor"), "{m}");
        let m = refusal_message(NotReplayable::UnorderedThread, &cmd, &[], "x");
        assert!(
            m.contains("(nodes none): publishing thread outside every executor, not replayable"),
            "{m}"
        );
    }

    #[test]
    fn entities_are_named_stably_per_kind_and_topic() {
        let mut r = Registry::default();
        assert_eq!(
            r.add(EntityKind::Subscription, 1, "/a", "n").name,
            "sub:/a#0"
        );
        assert_eq!(
            r.add(EntityKind::Subscription, 2, "/a", "n").name,
            "sub:/a#1"
        );
        assert_eq!(r.add(EntityKind::Publisher, 3, "/a", "n").name, "pub:/a#0");
        assert_eq!(r.add(EntityKind::Guard, 4, "", "").name, "gc#0");
        assert_eq!(r.add(EntityKind::Guard, 5, "", "").name, "gc#1");
        assert_eq!(r.by_key[&3].id, 2);
    }

    #[test]
    fn two_nodes_keep_their_entity_numbers_whichever_creates_first() {
        // The recording: /left subscribes /a first, then /right.
        let mut rec = Registry::default();
        let left = rec.add(EntityKind::Subscription, 1, "/a", "/left").name;
        let right = rec.add(EntityKind::Subscription, 2, "/a", "/right").name;
        // The replay creates them the other way round (two executor threads).
        let mut rep = Registry::default();
        let right2 = rep.add(EntityKind::Subscription, 3, "/a", "/right").name;
        let left2 = rep.add(EntityKind::Subscription, 4, "/a", "/left").name;
        assert_eq!((&left, &right), (&left2, &right2));
        // Within one node, creation order still numbers them.
        assert_eq!(
            rep.add(EntityKind::Subscription, 5, "/a", "/left").name,
            "sub:/a#1"
        );
    }

    #[test]
    fn a_verdict_that_cannot_be_written_refuses_the_replay_and_leaves_no_old_one() {
        let dir = std::env::temp_dir().join(format!("rdl-verdict-test-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).expect("test dir");
        let log = dir.join("mixer-1.rdl.mcap");
        let verdict = verdict_path(&log);
        std::fs::write(&verdict, b"{\"verdict\": \"identical\"}\n").expect("old verdict");
        // The temp file the write goes through is a directory: it fails.
        let tmp = PathBuf::from(format!("{}.tmp", verdict.display()));
        std::fs::create_dir_all(&tmp).expect("obstacle");
        let mut v = refused_verdict(&log, "unused");
        v.verdict = "running".to_string();
        let err = start_verdict(&log, &v).expect_err("an unwritable verdict refuses");
        assert!(err.contains("cannot write the verdict file"), "{err}");
        assert!(!verdict.exists(), "the earlier `identical` verdict is gone");
        // Control: once the file can be written, it says `running`.
        std::fs::remove_dir_all(&tmp).expect("remove obstacle");
        start_verdict(&log, &v).expect("a writable verdict starts");
        let text = std::fs::read_to_string(&verdict).expect("verdict");
        assert!(text.contains("\"running\""), "{text}");
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn the_verdict_path_appends_to_the_log_path() {
        assert_eq!(
            verdict_path(Path::new("/d/mixer-1.rdl.mcap")),
            PathBuf::from("/d/mixer-1.rdl.mcap.verdict.json")
        );
    }

    #[test]
    fn captures_are_inert_unless_armed() {
        capture_take_body(b"abc", 1, 2);
        TAKE_CAPTURE.with(|c| assert!(!c.borrow().have));
        capture_output_body(b"abc");
        OUTPUT_CAPTURE.with(|c| assert!(c.get().is_none()));
        {
            // Armed but with the hooks off (this test binary's mode is Off):
            // still inert.
            let _armed = Armed::new(&OUTPUT_ARMED);
            capture_output_body(b"abc");
            OUTPUT_CAPTURE.with(|c| assert!(c.get().is_none()));
            HOOKS_ON.store(true, Ordering::Relaxed);
            capture_output_body(b"abc");
            HOOKS_ON.store(false, Ordering::Relaxed);
        }
        assert!(!OUTPUT_ARMED.with(Cell::get), "the guard disarms on drop");
        assert_eq!(
            OUTPUT_CAPTURE.with(Cell::take),
            Some((log::fnv1a(b"abc"), 3))
        );
    }

    #[test]
    fn legacy_recordings_with_raw_tf2_listener_hex_names_replay_and_disambiguate() {
        let dir = std::env::temp_dir().join(format!(
            "rdl-legacy-tf2-test-{}-{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join(format!("nav2{LOG_SUFFIX}"));
        let hdr = live_header();
        let mut w = LogWriter::create(&path, &hdr).unwrap();
        // Simulate a legacy format-2 log recorded with raw hex pointers:
        // - /planner_server
        // - two root-namespace listeners
        // - one namespaced listener
        // - one custom non-hex node
        w.append(Record::Node {
            k: 0,
            name: "planner_server".into(),
            namespace: "/".into(),
        });
        w.append(Record::Node {
            k: 0,
            name: "transform_listener_impl_555556a4a180".into(),
            namespace: "/".into(),
        });
        w.append(Record::Entity(EntityRec {
            k: 0,
            id: 0,
            kind: EntityKind::Subscription,
            name: "sub:/tf#0".into(),
            topic: "/tf".into(),
            node: "/transform_listener_impl_555556a4a180".into(),
        }));
        w.append(Record::Node {
            k: 0,
            name: "transform_listener_impl_555556a4b290".into(),
            namespace: "/".into(),
        });
        w.append(Record::Entity(EntityRec {
            k: 0,
            id: 1,
            kind: EntityKind::Subscription,
            name: "sub:/tf#0".into(),
            topic: "/tf".into(),
            node: "/transform_listener_impl_555556a4b290".into(),
        }));
        w.append(Record::Node {
            k: 0,
            name: "transform_listener_impl_555556a4c3a0".into(),
            namespace: "/global_costmap".into(),
        });
        w.append(Record::Entity(EntityRec {
            k: 0,
            id: 2,
            kind: EntityKind::Subscription,
            name: "sub:/tf#0".into(),
            topic: "/tf".into(),
            node: "/global_costmap/transform_listener_impl_555556a4c3a0".into(),
        }));
        w.append(Record::Node {
            k: 0,
            name: "transform_listener_impl_custom".into(),
            namespace: "/".into(),
        });
        w.finish();

        // Replay with completely different ASLR hex pointers.
        let player = Player::load(&path).expect("legacy log loads");
        assert_eq!(player.node("planner_server", "/"), Ok(()));
        assert_eq!(
            player.node("transform_listener_impl_5555559e19e0", "/"),
            Ok(())
        );
        player.entity(
            EntityKind::Subscription,
            100,
            "/tf",
            "transform_listener_impl_5555559e19e0",
            "/transform_listener_impl_5555559e19e0",
        );
        assert_eq!(
            player.node("transform_listener_impl_5555559e20f0", "/"),
            Ok(())
        );
        player.entity(
            EntityKind::Subscription,
            101,
            "/tf",
            "transform_listener_impl_5555559e20f0",
            "/transform_listener_impl_5555559e20f0",
        );
        assert_eq!(
            player.node("transform_listener_impl_7f00deadbeef", "/global_costmap"),
            Ok(())
        );
        player.entity(
            EntityKind::Subscription,
            102,
            "/tf",
            "transform_listener_impl_7f00deadbeef",
            "/global_costmap/transform_listener_impl_7f00deadbeef",
        );
        // Each live listener bound to its own distinct recorded entity id.
        assert_eq!(player.rec_of(100).map(|(id, _)| id), Some(0));
        assert_eq!(player.rec_of(101).map(|(id, _)| id), Some(1));
        assert_eq!(player.rec_of(102).map(|(id, _)| id), Some(2));
        // Non-hex suffix node does NOT match a hex listener name.
        let err = player
            .node("transform_listener_impl_5555559e3000", "/")
            .unwrap_err();
        assert!(
            err.contains("/transform_listener_impl_5555559e3000"),
            "{err}"
        );
        assert!(err.contains("/transform_listener_impl_custom"), "{err}");

        // Edit replay Timeline::from_log also loads the same legacy raw log
        // with zero ambiguity across multiple listeners.
        let loaded = LoadedLog::read(&path).unwrap();
        let tl_nodes =
            edit::timeline_nodes_for_test(loaded).expect("legacy log loads in edit timeline");
        assert!(tl_nodes.contains("/transform_listener_impl.0"));
        assert!(tl_nodes.contains("/transform_listener_impl.1"));
        assert!(tl_nodes.contains("/global_costmap/transform_listener_impl.0"));
        assert!(tl_nodes.contains("/transform_listener_impl_custom"));

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    #[serial_test::serial(state_hooks)]
    fn shared_wait_set_recorder_skips_state_hook_anchors_loudly_and_normalizes_listener_hooks() {
        use std::ffi::{c_void, CString};

        unsafe extern "C" fn capture_one(_: *mut c_void, out: *mut u8, cap: usize) -> isize {
            if !out.is_null() && cap >= 1 {
                *out = 42;
            }
            1
        }
        unsafe extern "C" fn restore_ok(
            ctx: *mut c_void,
            data: *const u8,
            len: usize,
            _: *const log::TimerPhase,
            _: usize,
        ) -> bool {
            if !ctx.is_null() && !data.is_null() && len == 1 {
                *(ctx as *mut u8) = *data;
            }
            true
        }

        let dir = std::env::temp_dir().join(format!(
            "rmw-anchor-tf2-{}-{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        std::fs::create_dir_all(&dir).unwrap();
        let rec_name = CString::new("/transform_listener_impl_55550000aaaa").unwrap();
        let mut restored_val = 0u8;
        let hooks = state_hooks::StateHooks {
            version: 1,
            shape: 0x1234,
            context: (&mut restored_val as *mut u8).cast(),
            capture: Some(capture_one),
            restore: Some(restore_ok),
            timers: None,
        };
        // SAFETY: valid C string and live hooks table, unregistered before return.
        assert!(unsafe {
            state_hooks::cerulion_rmw_register_state_hooks(rec_name.as_ptr(), &hooks)
        });
        let recorder = Recorder::start(&dir).expect("start recorder");
        recorder.node("transform_listener_impl_55550000aaaa", "/");
        recorder
            .registry
            .lock()
            .unwrap()
            .live_nodes
            .push("/transform_listener_impl.0".into());

        // Single-threaded phase: captures an anchor with canonical node name.
        recorder.enter_wait(0, 1_000_000);
        recorder.leave_wait(0);
        assert!(!recorder.shared_anchor_warned.load(Ordering::Acquire));

        // Once a wait set is shared, anchor capture is explicitly skipped and warned once.
        recorder.has_shared_wait_set.store(true, Ordering::Release);
        recorder.enter_wait(0, 1_000_000);
        recorder.leave_wait(0);
        assert!(
            recorder.shared_anchor_warned.load(Ordering::Acquire),
            "shared wait-set anchor skip must log its warning once"
        );
        let log_path = recorder.writer.lock().unwrap().path().to_path_buf();
        recorder.finish();
        // SAFETY: matches registration above.
        assert!(unsafe { state_hooks::cerulion_rmw_unregister_state_hooks(rec_name.as_ptr()) });

        let loaded = LoadedLog::read(&log_path).expect("read log");
        let anchors: Vec<&log::AnchorRec> = loaded
            .records
            .iter()
            .filter_map(|r| match r {
                Record::Anchor(a) => Some(a),
                _ => None,
            })
            .collect();
        assert_eq!(anchors.len(), 1, "only the pre-shared anchor is captured");
        assert_eq!(anchors[0].states[0].node, "/transform_listener_impl.0");

        // Restore against a live process with a DIFFERENT ASLR hex pointer!
        let live_name = CString::new("/transform_listener_impl_7fff9999bbbb").unwrap();
        let mut live_norm = NodeNormalizer::default();
        live_norm.register_node("transform_listener_impl_7fff9999bbbb", "/");
        // SAFETY: valid C string and hooks table, unregistered immediately after.
        assert!(unsafe {
            state_hooks::cerulion_rmw_register_state_hooks(live_name.as_ptr(), &hooks)
        });
        state_hooks::restore_with(&anchors[0].states, |raw| live_norm.resolve_fqn(raw))
            .expect("restore matches canonical anchor against different live hex pointer");
        assert_eq!(restored_val, 42);
        // SAFETY: matches registration above.
        assert!(unsafe { state_hooks::cerulion_rmw_unregister_state_hooks(live_name.as_ptr()) });

        let _ = std::fs::remove_dir_all(&dir);
    }
}
