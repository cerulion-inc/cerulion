//! Embedded CPython hosts for standalone Cerulion node cdylibs.
//!
//! A process may host one interpreter at a time. The host assumes GIL
//! serialization, no Python-created threads or fork. During initialization,
//! the host installs no Python signal handlers and never changes the process's
//! SIGINT disposition. Build one node cdylib per CPython minor:
//! the resulting library has a `libpython` `NEEDED` entry and is not an abi3
//! extension. This host is intended for deterministic graph ticks, not kHz
//! Python loops. The stable table uses host-owned snapshot, trigger drain
//! and Sync services, so the scheduler serves Python inputs exactly as Rust
//! inputs. Declared `cerulion.state` fields are encoded into a Rust-owned
//! checkpoint image when each callback returns, so a Flashback capture copies
//! that image (and the host accumulators) without entering CPython. A leaked
//! memoryview of a discarded loan pins one publisher pool slot until Python
//! releases it. Declared params are resolved against the node info before
//! `node.py` runs; `@on_event` handlers run after a committed tick.
#![deny(unsafe_op_in_unsafe_fn)]

use backend::{
    Context as NodeContext, ContextServices, Event, EventKind, Loan as RawShmLoan, Publishers,
};
use cerulion_core::codegen::{parse_rosmsg, MessageSchema};
use cerulion_core::dynamic::{FrameEncoder, SchemaSet};
use cerulion_core::error::{NodeErrorKind, TransportError};
use cerulion_core::graph::node::{
    BackpressurePolicy, DylibNodeEntry, NodeContext as NativeContext,
};
use cerulion_core::graph::params::{
    params_from_json, resolve_params, ParamSpec, ParamType, ParamValue, ParamValues,
};
use cerulion_core::node_abi::{external, ExternalSourceV1};
use cerulion_core::scheduler::{LivelinessCause, LivelinessState};
use cerulion_core::state::StateError;
use cerulion_core::transport::subscriber::RawInputView;
use cerulion_core::wire::WireHeader;
use pyo3::exceptions::{PyBufferError, PyRuntimeError, PyValueError};
use pyo3::ffi;
use pyo3::prelude::*;
use pyo3::types::{PyDict, PyList};
use std::cell::{Cell, RefCell};
use std::collections::HashMap;
#[cfg(all(not(Py_LIMITED_API), not(cerulion_pynode_limited)))]
use std::ffi::CString;
use std::ffi::OsString;
use std::path::PathBuf;
use std::rc::Rc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
#[cfg(all(not(Py_LIMITED_API), not(cerulion_pynode_limited)))]
use std::sync::{Once, OnceLock};

pub use cerulion_core;

mod backend;
mod raw_ingress;
pub mod stable;
mod state;

#[doc(hidden)]
pub use state::HostSpec;

use raw_ingress::{HostRawIngress, HostRawPublisher, RawPorts};

fn builtin_schemas() -> Vec<MessageSchema> {
    native_ros2_messages::BUILTIN_MSGS
        .iter()
        .filter_map(|&(package, name, text)| {
            parse_rosmsg(text, name, Some(package))
                .map_err(|error| {
                    tracing::warn!(
                        package,
                        name,
                        error = %error,
                        "failed to parse built-in ROS 2 schema for Python node host"
                    );
                })
                .ok()
        })
        .collect()
}

/// The workspace whose `schemas/` a node resolves against: `CERULION_WORKSPACE`
/// when set, else the workspace that owns the node's baked source directory
/// (`<workspace>/nodes/<type>`, the first `sys_path` entry), else the cwd.
fn node_workspace(ctx: &NodeContext, sys_path: &[&str]) -> Result<std::path::PathBuf, String> {
    let explicit = ctx.env_str("CERULION_WORKSPACE", "");
    resolve_node_workspace(Some(std::path::Path::new(&explicit)), sys_path)
}

fn workspace_choice<'a>(
    explicit: Option<&'a std::path::Path>,
    inferred: Option<&'a std::path::Path>,
) -> Option<&'a std::path::Path> {
    explicit
        .filter(|path| !path.as_os_str().is_empty())
        .or(inferred)
}

fn resolve_node_workspace(
    explicit: Option<&std::path::Path>,
    sys_path: &[&str],
) -> Result<std::path::PathBuf, String> {
    let inferred = sys_path
        .first()
        .map(std::path::Path::new)
        .and_then(std::path::Path::parent)
        .and_then(std::path::Path::parent)
        .filter(|root| root.join("nodes").is_dir());
    match workspace_choice(explicit, inferred) {
        Some(root) => Ok(root.to_path_buf()),
        None => std::env::current_dir().map_err(|error| error.to_string()),
    }
}

/// The node's schema set: the built-ins under the workspace's own schemas,
/// by the core's override rule (`SchemaSet::from_workspace_with_builtins`),
/// the same set the `cerulion` Python package resolves declarations against.
fn node_schemas(workspace: &std::path::Path) -> Result<SchemaSet, String> {
    SchemaSet::from_workspace_with_builtins(workspace, builtin_schemas())
        .map(|(schemas, _warnings)| schemas)
        .map_err(|error| error.to_string())
}

fn python_error(error: PyErr) -> String {
    Python::attach(|py| {
        let traceback = py.import("traceback").and_then(|module| {
            module.call_method1(
                "format_exception",
                (error.get_type(py), error.value(py), error.traceback(py)),
            )
        });
        match traceback {
            Ok(value) => value
                .extract::<Vec<String>>()
                .map(|parts| parts.concat())
                .unwrap_or_else(|_| error.to_string()),
            Err(_) => error.to_string(),
        }
    })
}

/// A failed node callback: the text the host reports (a Python traceback, or
/// the host's own diagnostic) and the kind a `cerulion.NodeError` declared.
/// Any other failure has no kind, and the runtime reports it as an untyped
/// node error.
#[derive(Debug)]
pub struct HostError {
    pub(crate) kind: Option<NodeErrorKind>,
    pub(crate) reason: String,
}

impl HostError {
    /// The error the runtime acts on: [`TransportError::NodeFailed`] for a
    /// typed failure (a fatal one stops the node), else the untyped
    /// [`TransportError::NodeError`], with the reason text unchanged.
    pub fn into_transport(self, node_id: &str) -> TransportError {
        match self.kind {
            Some(kind) => TransportError::NodeFailed {
                node_id: node_id.into(),
                kind,
                reason: self.reason,
            },
            None => TransportError::NodeError {
                node_id: node_id.into(),
                reason: self.reason,
            },
        }
    }
}

impl From<String> for HostError {
    fn from(reason: String) -> Self {
        Self { kind: None, reason }
    }
}

impl std::fmt::Display for HostError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.reason)
    }
}

fn python_failure(error: PyErr) -> HostError {
    let kind = Python::attach(|py| {
        py.import("cerulion._errors")
            .and_then(|errors| errors.call_method1("_error_kind", (error.value(py),)))
            .and_then(|code| code.extract::<Option<u32>>())
            .ok()
            .flatten()
            .and_then(NodeErrorKind::from_code)
    });
    HostError {
        kind,
        reason: python_error(error),
    }
}

#[pyclass]
struct HostCtx {
    active: Arc<AtomicBool>,
    services: ContextServices,
    raw_ports: raw_ingress::PortAccess,
}

impl HostCtx {
    fn with_services<T>(&self, read: impl FnOnce(&ContextServices) -> T) -> PyResult<T> {
        if !self.active.load(Ordering::Acquire) {
            return Err(PyRuntimeError::new_err("node context is no longer alive"));
        }
        Ok(read(&self.services))
    }
}

#[pymethods]
impl HostCtx {
    fn now_ns(&self) -> PyResult<u64> {
        self.with_services(|services| services.clock().now_ns())
    }

    fn virt_ns(&self) -> PyResult<Option<u64>> {
        self.with_services(|services| services.clock().virt_ns())
    }

    fn ext_ns(&self) -> PyResult<Option<u64>> {
        self.with_services(|services| services.clock().ext_ns())
    }

    fn real_ns(&self) -> PyResult<u64> {
        self.with_services(ContextServices::real_ns)
    }

    #[pyo3(signature = (name, default=None))]
    fn env(&self, name: &str, default: Option<String>) -> PyResult<Option<String>> {
        self.with_services(|services| services.env_opt(name).or(default))
    }

    fn request_shutdown(&self) -> PyResult<()> {
        self.with_services(ContextServices::request_shutdown)
    }

    fn raw_ingress(&self) -> PyResult<HostRawIngress> {
        if !self.active.load(Ordering::Acquire) {
            return Err(PyRuntimeError::new_err("node context is no longer alive"));
        }
        raw_ingress::open_ingress(&self.raw_ports)
    }
}

/// Owns the inbound sample for a frame. A held view (the subscriber re-serving
/// its last sample on a tick with no new data) cannot detach from its
/// subscriber, so it is copied once per distinct held frame and the copy is
/// shared by every later tick that re-serves the same frame.
enum FrameBacking {
    Sample(RawInputView<'static>),
    Copied(Rc<[u8]>),
    Plugin(cerulion_core::graph::node_plugin_abi::RawFrameRead),
}

#[pyclass(unsendable)]
struct HostFrame {
    backing: FrameBacking,
    schema_hash: u64,
    released: Cell<bool>,
    exports: Cell<usize>,
}

impl HostFrame {
    fn bytes(&self) -> &[u8] {
        match &self.backing {
            FrameBacking::Sample(view) => view,
            FrameBacking::Copied(bytes) => bytes,
            FrameBacking::Plugin(frame) => frame.bytes(),
        }
    }
}

#[pymethods]
impl HostFrame {
    unsafe fn __getbuffer__(
        slf: Bound<'_, Self>,
        view: *mut ffi::Py_buffer,
        flags: std::ffi::c_int,
    ) -> PyResult<()> {
        let this = slf.borrow();
        if this.released.get() {
            return Err(PyValueError::new_err("input frame was released"));
        }
        let rc = unsafe {
            // SAFETY: `view` is supplied by CPython; the pointer and length
            // come from `bytes()`, backing owned by this HostFrame, which is
            // kept alive by the exporter until `__releasebuffer__`.
            ffi::PyBuffer_FillInfo(
                view,
                slf.as_ptr(),
                this.bytes().as_ptr() as *mut std::ffi::c_void,
                this.bytes().len() as ffi::Py_ssize_t,
                1,
                flags,
            )
        };
        if rc != 0 {
            return Err(PyErr::take(slf.py())
                .unwrap_or_else(|| PyBufferError::new_err("frame buffer export failed")));
        }
        this.exports.set(this.exports.get() + 1);
        Ok(())
    }

    unsafe fn __releasebuffer__(slf: Bound<'_, Self>, _view: *mut ffi::Py_buffer) {
        let this = slf.borrow();
        this.exports.set(this.exports.get().saturating_sub(1));
    }

    #[getter]
    fn schema_hash(&self) -> PyResult<u64> {
        if self.released.get() {
            return Err(PyValueError::new_err("input frame was released"));
        }
        Ok(self.schema_hash)
    }

    #[getter]
    fn released(&self) -> bool {
        self.released.get()
    }

    fn _wire_header(&self) -> PyResult<(u64, u32, u32, u64, u64)> {
        if self.released.get() {
            return Err(PyValueError::new_err("input frame was released"));
        }
        let header = WireHeader::read_from_buf(self.bytes())
            .ok_or_else(|| PyValueError::new_err("input frame has no valid wire header"))?;
        Ok((
            header.schema_hash,
            header.total_size,
            header.sequence,
            header.timestamp_ns,
            header.step_tag.raw(),
        ))
    }

    fn _check_alive(&self, py: Python<'_>) -> PyResult<()> {
        if !self.released.get() {
            return Ok(());
        }
        let exception = py
            .import("cerulion._native")?
            .getattr("ReleasedFrame")?
            .call1(("loan is closed",))?;
        Err(PyErr::from_value(exception))
    }
}

#[derive(Clone)]
struct LoanMeta {
    schema_name: String,
    schema_hash: u64,
    max_slice_len: Option<u32>,
    wire_fixed_size: Option<u32>,
}

struct NodeMetadata {
    input_names: Vec<String>,
    input_hashes: HashMap<String, u64>,
    outputs: HashMap<String, LoanMeta>,
}

struct NodeParams {
    specs: Vec<ParamSpec>,
    values: ParamValues,
}

impl NodeParams {
    fn resolve(info: &[u8], supplied: &[u8]) -> Result<Self, String> {
        let text = std::str::from_utf8(info.strip_suffix(&[0]).unwrap_or(info))
            .map_err(|error| format!("node metadata is not UTF-8: {error}"))?;
        let specs = DylibNodeEntry::parse_info_json_labeled(text, "Python node")?
            .params()
            .to_vec();
        let supplied = if supplied.is_empty() {
            ParamValues::new()
        } else {
            let text = std::str::from_utf8(supplied)
                .map_err(|error| format!("node params are not UTF-8: {error}"))?;
            params_from_json(text).map_err(|error| format!("invalid node params: {error}"))?
        };
        let values = resolve_params("Python node", &specs, &supplied)
            .map_err(|problem| problem.to_string())?;
        Ok(Self { specs, values })
    }

    /// The values as the Python node reads them. An `f32` param is narrowed
    /// to the `f32` a Rust node's field holds.
    fn to_python<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let values = PyDict::new(py);
        for (name, value) in &self.values {
            let narrow = self
                .specs
                .iter()
                .any(|spec| spec.name == *name && spec.ty == ParamType::F32);
            match value {
                ParamValue::Bool(flag) => values.set_item(name, *flag)?,
                ParamValue::Int(integer) => values.set_item(name, *integer)?,
                ParamValue::UInt(integer) => values.set_item(name, *integer)?,
                ParamValue::Float(float) if narrow => {
                    values.set_item(name, f64::from(*float as f32))?
                }
                ParamValue::Float(float) => values.set_item(name, *float)?,
                ParamValue::Str(text) => values.set_item(name, text)?,
            }
        }
        Ok(values)
    }
}

struct EventHandler {
    kind: EventKind,
    port: String,
    method: String,
}

impl EventHandler {
    fn declared(class: &Bound<'_, PyAny>) -> Result<Vec<Self>, String> {
        class
            .getattr("__cerulion_event_handlers__")
            .and_then(|handlers| handlers.extract::<Vec<(String, String, String)>>())
            .map_err(python_error)?
            .into_iter()
            .map(|(kind, port, method)| {
                let kind = EventKind::from_name(&kind)
                    .ok_or_else(|| format!("unknown event kind {kind:?} on handler {method:?}"))?;
                Ok(Self { kind, port, method })
            })
            .collect()
    }
}

/// The handler's keyword fields for `cerulion._events`' class of `event`.
fn event_fields<'py>(py: Python<'py>, event: &Event) -> PyResult<Bound<'py, PyDict>> {
    let fields = PyDict::new(py);
    match event {
        Event::Backpressure(event) => {
            match event.policy {
                BackpressurePolicy::DropOldest => fields.set_item("policy", "drop_oldest")?,
                BackpressurePolicy::Block => fields.set_item("policy", "block")?,
                BackpressurePolicy::Sample(every) => {
                    let sample = PyDict::new(py);
                    sample.set_item("sample", every)?;
                    fields.set_item("policy", sample)?;
                }
            }
            fields.set_item("input_name", &*event.input_name)?;
            fields.set_item("count_total", event.count_total)?;
            fields.set_item("count_in_regime", event.count_in_regime)?;
            fields.set_item("dropped", event.dropped)?;
            fields.set_item("regime_started_at_ns", event.regime_started_at_ns)?;
            fields.set_item("buffer_capacity", event.buffer_capacity)?;
        }
        Event::ExpectWithin(event) => {
            fields.set_item("input_name", &*event.input_name)?;
            fields.set_item("expect_within_ms", event.expect_within_ms)?;
            fields.set_item("elapsed_ms", event.elapsed_ms)?;
            fields.set_item("count_total", event.count_total)?;
            fields.set_item("missed_at_ns", event.missed_at_ns)?;
        }
        Event::PromiseWithin(event) => {
            fields.set_item("output_name", &*event.output_name)?;
            fields.set_item("promise_within_ms", event.promise_within_ms)?;
            fields.set_item("elapsed_ms", event.elapsed_ms)?;
            fields.set_item("count_total", event.count_total)?;
            fields.set_item("missed_at_ns", event.missed_at_ns)?;
        }
        Event::Liveliness(event) => {
            fields.set_item("input_name", &*event.input_name)?;
            fields.set_item(
                "state",
                match event.state {
                    LivelinessState::Alive => "alive",
                    LivelinessState::Lost => "lost",
                    _ => "unknown",
                },
            )?;
            fields.set_item(
                "cause",
                match event.cause {
                    LivelinessCause::PublisherConnected => "publisher_connected",
                    LivelinessCause::PublisherDisconnected => "publisher_disconnected",
                    _ => "unknown",
                },
            )?;
            fields.set_item("count_total", event.count_total)?;
            fields.set_item("changed_at_ns", event.changed_at_ns)?;
            fields.set_item("publisher_count", event.publisher_count)?;
        }
    }
    Ok(fields)
}

#[pyclass(unsendable)]
struct HostLoan {
    loan: Option<RawShmLoan>,
    variable_entries: Option<Vec<(String, usize, usize)>>,
    exports: Cell<usize>,
    closed: Cell<bool>,
}

#[pymethods]
impl HostLoan {
    unsafe fn __getbuffer__(
        slf: Bound<'_, Self>,
        view: *mut ffi::Py_buffer,
        flags: std::ffi::c_int,
    ) -> PyResult<()> {
        let mut this = slf.borrow_mut();
        if this.closed.get() {
            return Err(PyValueError::new_err("loan already discarded"));
        }
        let Some(loan) = this.loan.as_mut() else {
            return Err(PyValueError::new_err("loan already discarded"));
        };
        let body = &mut loan.bytes_mut()[WireHeader::SIZE..];
        let rc = unsafe {
            // SAFETY: `view` is supplied by CPython; the loan remains retained
            // until the last export is released, even after discard marks it
            // closed.
            ffi::PyBuffer_FillInfo(
                view,
                slf.as_ptr(),
                body.as_mut_ptr().cast(),
                body.len() as ffi::Py_ssize_t,
                0,
                flags,
            )
        };
        if rc != 0 {
            return Err(PyErr::take(slf.py())
                .unwrap_or_else(|| PyBufferError::new_err("loan buffer export failed")));
        }
        this.exports.set(this.exports.get() + 1);
        Ok(())
    }

    unsafe fn __releasebuffer__(slf: Bound<'_, Self>, _view: *mut ffi::Py_buffer) {
        let mut this = slf.borrow_mut();
        let exports = this.exports.get().saturating_sub(1);
        this.exports.set(exports);
        if exports == 0 && this.closed.get() {
            this.loan = None;
        }
    }

    fn variable_entries(&self) -> Option<Vec<(String, usize, usize)>> {
        self.variable_entries.clone()
    }

    #[getter]
    fn exports(&self) -> usize {
        self.exports.get()
    }

    fn discard(&mut self) {
        self.closed.set(true);
        if self.exports.get() == 0 {
            self.loan = None;
        }
    }

    fn _check_alive(&self, py: Python<'_>) -> PyResult<()> {
        if !self.closed.get() && self.loan.is_some() {
            return Ok(());
        }
        let exception = py
            .import("cerulion._native")?
            .getattr("ReleasedFrame")?
            .call1(("loan is closed",))?;
        Err(PyErr::from_value(exception))
    }
}

/// The state one tick shares with the `HostTick` handle Python holds.
///
/// `outputs` and `schemas` are the host's own, shared by reference: a tick
/// looks layouts up, it never changes them, and cloning the schema set (every
/// built-in message plus the workspace's) per tick would put thousands of
/// allocations on the loan path.
struct HostTickShared {
    publishers: Cell<*mut ()>,
    outputs: Rc<HashMap<String, LoanMeta>>,
    schemas: Rc<SchemaSet>,
    active: Cell<bool>,
    loans: RefCell<Vec<Py<HostLoan>>>,
}

#[pyclass(unsendable)]
struct HostTick {
    state: Rc<HostTickShared>,
}

// Invalidate a retained Python tick handle even if Rust unwinds before normal
// cleanup; its pointer must never outlive the local publisher borrow.
struct TickAccessGuard(Rc<HostTickShared>);
impl Drop for TickAccessGuard {
    fn drop(&mut self) {
        self.0.active.set(false);
        self.0.publishers.set(std::ptr::null_mut());
    }
}

#[pymethods]
impl HostTick {
    fn loan(&self, py: Python<'_>, name: &str, var_lens: Vec<usize>) -> PyResult<Py<HostLoan>> {
        let state = self.state.as_ref();
        if !state.active.get() {
            return Err(PyRuntimeError::new_err("tick is no longer active"));
        }
        let publishers_ptr = state.publishers.get();
        if publishers_ptr.is_null() {
            return Err(PyRuntimeError::new_err("tick is no longer active"));
        }
        let meta = state
            .outputs
            .get(name)
            .ok_or_else(|| PyValueError::new_err(format!("unknown output '{name}'")))?;
        // SAFETY: The active flag and null check above are set before the
        // Host releases its mutable publisher borrow. The unsendable pyclass
        // prevents concurrent Python access while this pointer is used.
        let publishers = unsafe { &mut *publishers_ptr.cast::<Publishers<'_>>() };
        let layout = state.schemas.layout(&meta.schema_name).ok_or_else(|| {
            PyValueError::new_err(format!("schema {:?} is not available", meta.schema_name))
        })?;
        let encoder =
            FrameEncoder::new(layout).map_err(|error| PyValueError::new_err(error.to_string()))?;
        let total = encoder
            .required_len(&var_lens)
            .map_err(|error| PyValueError::new_err(error.to_string()))?;
        if let Some(max) = meta.max_slice_len {
            if total > max as usize {
                return Err(PyValueError::new_err(format!(
                    "output '{name}' frame of {total} bytes exceeds max_slice_len_default {max}"
                )));
            }
        }
        let request =
            stable::loan_request(layout, meta.schema_hash).map_err(PyValueError::new_err)?;
        let mut loan = publishers
            .loan(name, total, request)
            .map_err(PyRuntimeError::new_err)?;
        let entries = {
            let bytes = loan.bytes_mut();
            encoder
                .begin(bytes, &var_lens, 0)
                .map_err(|error| PyValueError::new_err(error.to_string()))?;
            layout
                .variable_fields
                .iter()
                .enumerate()
                .map(|(index, field)| -> Result<_, PyErr> {
                    let offset = WireHeader::SIZE + layout.fixed_size + index * 8;
                    let payload = &bytes[WireHeader::SIZE..];
                    let start = offset - WireHeader::SIZE;
                    let entry = payload.get(start..start + 8).ok_or_else(|| {
                        PyValueError::new_err("encoder produced a truncated variable entry")
                    })?;
                    let off = u32::from_le_bytes(entry[..4].try_into().map_err(|_| {
                        PyValueError::new_err("encoder produced an invalid offset entry")
                    })?);
                    let len = u32::from_le_bytes(entry[4..].try_into().map_err(|_| {
                        PyValueError::new_err("encoder produced an invalid length entry")
                    })?);
                    Ok((field.name.clone(), off as usize, len as usize))
                })
                .collect::<PyResult<Vec<_>>>()?
        };
        let result = Py::new(
            py,
            HostLoan {
                loan: Some(loan),
                variable_entries: Some(entries),
                exports: Cell::new(0),
                closed: Cell::new(false),
            },
        )?;
        state.loans.borrow_mut().push(result.clone_ref(py));
        Ok(result)
    }
}

fn install_host_module(py: Python<'_>) -> PyResult<()> {
    let module = PyModule::new(py, "cerulion_pynode._host")?;
    module.add_class::<HostCtx>()?;
    module.add_class::<HostTick>()?;
    module.add_class::<HostFrame>()?;
    module.add_class::<HostRawIngress>()?;
    module.add_class::<HostRawPublisher>()?;
    py.import("sys")?
        .getattr("modules")?
        .set_item("cerulion_pynode._host", module)?;
    Ok(())
}

#[cfg(all(not(Py_LIMITED_API), not(cerulion_pynode_limited)))]
unsafe extern "C" {
    fn PyConfig_InitIsolatedConfig(config: *mut ffi::PyConfig);
    fn Py_InitializeFromConfig(config: *const ffi::PyConfig) -> ffi::PyStatus;
    fn PyConfig_Clear(config: *mut ffi::PyConfig);
    fn PyStatus_Exception(status: ffi::PyStatus) -> std::ffi::c_int;
}

#[cfg(all(not(Py_LIMITED_API), not(cerulion_pynode_limited)))]
fn initialize_python() -> Result<(), String> {
    static LIB: Once = Once::new();
    static LIB_ERROR: OnceLock<Option<String>> = OnceLock::new();
    LIB.call_once(|| {
        // In order: the interpreter's own libdir, the macOS framework binary
        // (a framework install may ship no `lib<name>.dylib` link), then the
        // bare soname for the dynamic linker's own search. `build.rs` leaves
        // a candidate it has nothing for empty.
        let candidates = [
            env!("CERULION_LIBPYTHON_SONAME"),
            env!("CERULION_LIBPYTHON_FRAMEWORK"),
            env!("CERULION_LIBPYTHON_FALLBACK"),
        ];
        let mut handle = std::ptr::null_mut();
        for candidate in candidates.iter().filter(|candidate| !candidate.is_empty()) {
            let Ok(path) = CString::new(*candidate) else {
                continue;
            };
            // SAFETY: Loading the process's configured libpython globally is
            // required before PyO3 calls into the embedded interpreter.
            handle = unsafe { libc::dlopen(path.as_ptr(), libc::RTLD_NOW | libc::RTLD_GLOBAL) };
            if !handle.is_null() {
                break;
            }
        }
        if handle.is_null() {
            let tried: Vec<&str> = candidates
                .iter()
                .copied()
                .filter(|candidate| !candidate.is_empty())
                .collect();
            let _ = LIB_ERROR.set(Some(format!("unable to load {}", tried.join(" or "))));
        } else {
            let _ = LIB_ERROR.set(None);
        }
    });
    if let Some(error) = LIB_ERROR.get().and_then(Clone::clone) {
        return Err(error);
    }
    // SAFETY: Py_IsInitialized is a process-global CPython query and requires
    // no borrowed pointers.
    if unsafe { pyo3::ffi::Py_IsInitialized() } == 0 {
        unsafe {
            let mut config = std::mem::zeroed();
            // SAFETY: config is a fresh PyConfig allocated on this stack.
            PyConfig_InitIsolatedConfig(&mut config);
            config.install_signal_handlers = 0;
            config.use_hash_seed = 1;
            config.hash_seed = 0;
            config.parse_argv = 0;
            config.site_import = 0;
            let status = Py_InitializeFromConfig(&config);
            PyConfig_Clear(&mut config);
            if PyStatus_Exception(status) != 0 {
                return Err("Py_InitializeFromConfig failed".to_string());
            }
            // Initialization leaves this thread holding the GIL; release it so
            // any scheduler thread can attach for later ticks.
            pyo3::ffi::PyEval_SaveThread();
        }
    }
    static INIT_LOG: Once = Once::new();
    Python::attach(|py| -> Result<(), String> {
        INIT_LOG.call_once(|| {
            if let Ok(sys) = py.import("sys") {
                if let Ok(prefix) = sys
                    .getattr("prefix")
                    .and_then(|value| value.extract::<String>())
                {
                    tracing::info!(prefix = %prefix, "embedded CPython initialised");
                }
            }
        });
        Ok(())
    })?;
    Ok(())
}

/// This cfg is emitted by `build.rs` when workspace-wide feature unification
/// causes PyO3 to target abi3. Standalone node workspaces use the full API.
#[cfg(any(Py_LIMITED_API, cerulion_pynode_limited))]
fn initialize_python() -> Result<(), String> {
    Err(
        "cerulion_pynode built against the limited API; build the node crate from its own workspace"
            .to_string(),
    )
}

pub struct Host {
    ctx: Box<NodeContext>,
    ctx_active: Arc<AtomicBool>,
    raw_ports: RawPorts,
    external: Option<Result<ExternalSourceV1, String>>,
    runtime: Py<PyAny>,
    schemas: Rc<SchemaSet>,
    input_names: Vec<String>,
    input_hashes: HashMap<String, u64>,
    outputs: Rc<HashMap<String, LoanMeta>>,
    next_sequences: HashMap<String, u32>,
    held_copies: HashMap<String, Rc<[u8]>>,
    /// The frame objects of the tick in progress, in input declaration order
    /// (`None` for an input with no frame). Emptied at the end of every tick
    /// and reused, so the steady-state tick pushes without allocating.
    frame_scratch: Vec<Option<Py<HostFrame>>>,
    /// The `@on_event` handlers, polled in this order after each committed tick.
    handlers: Vec<EventHandler>,
    warned_threads: bool,
    /// The state schema the library was built with.
    spec: HostSpec,
    /// The captured user state as of the last callback.
    image: state::CheckpointImage,
    /// Whether the Python runtime checkpoints its state; a `cerulion`
    /// package that predates state does not, and every capture is refused.
    checkpoints: bool,
    /// The host-owned buffers of the `input(accumulate=True)` inputs.
    accumulators: cerulion_core::graph::node_plugin_abi::AccumulatorSet,
    /// One cap per input in declaration order, `None` for a plain input.
    accumulate_caps: Vec<Option<usize>>,
    /// The accumulated frame objects of the tick in progress, with their
    /// input index. Emptied at the end of every tick, capacity kept.
    batch_scratch: Vec<(usize, Py<HostFrame>)>,
}

/// Clears the shared context liveness flag unless disarmed: `Host::init` hands
/// Python a `HostCtx` before every later check has passed, and a node that
/// keeps that handle through a failed `init` must get "no longer alive".
struct CtxActiveGuard<'a> {
    active: &'a AtomicBool,
    armed: bool,
}

impl Drop for CtxActiveGuard<'_> {
    fn drop(&mut self) {
        if self.armed {
            self.active.store(false, Ordering::Release);
        }
    }
}

// SAFETY: Hosts are entered under CPython's process-wide GIL for all Python
// callbacks and interpreter state, while `raw_ports` is internally synchronized
// by a `Mutex` so `Host::drop` can close raw publishers without holding the
// GIL. The ABI map may move a Host between callers, and no unsynchronized Host
// state is accessed concurrently.
unsafe impl Send for Host {}

impl Drop for Host {
    fn drop(&mut self) {
        self.ctx_active.store(false, Ordering::Release);
        self.raw_ports.close();
        Python::attach(|py| {
            let _ = self.runtime.call_method0(py, "_release_handles");
        });
    }
}

impl Host {
    fn metadata(info: &[u8], value: &Bound<'_, PyAny>) -> Result<NodeMetadata, String> {
        let info = info.strip_suffix(&[0]).unwrap_or(info);
        let document: serde_json::Value = serde_json::from_slice(info)
            .map_err(|error| format!("invalid node metadata: {error}"))?;
        let inputs = document
            .get("inputs")
            .and_then(serde_json::Value::as_array)
            .ok_or_else(|| "node metadata is missing inputs".to_string())?;
        let outputs = document
            .get("outputs")
            .and_then(serde_json::Value::as_array)
            .ok_or_else(|| "node metadata is missing outputs".to_string())?;
        let mut input_names = Vec::with_capacity(inputs.len());
        let mut input_hashes = HashMap::with_capacity(inputs.len());
        for input in inputs {
            let name = input
                .get("name")
                .and_then(serde_json::Value::as_str)
                .ok_or_else(|| "input metadata is missing name".to_string())?;
            let hash = input
                .get("schema_hash")
                .and_then(serde_json::Value::as_u64)
                .ok_or_else(|| format!("input metadata {name:?} is missing schema_hash"))?;
            input_names.push(name.to_string());
            input_hashes.insert(name.to_string(), hash);
        }
        let mut output_meta = HashMap::with_capacity(outputs.len());
        for output in outputs {
            let name = output
                .get("name")
                .and_then(serde_json::Value::as_str)
                .ok_or_else(|| "output metadata is missing name".to_string())?;
            let schema_hash = output
                .get("schema_hash")
                .and_then(serde_json::Value::as_u64)
                .ok_or_else(|| format!("output metadata {name:?} is missing schema_hash"))?;
            let max_slice_len = match output.get("max_slice_len_default") {
                Some(value) if !value.is_null() => {
                    let value = value.as_u64().ok_or_else(|| {
                        format!("output metadata {name:?} has invalid max_slice_len_default")
                    })?;
                    Some(u32::try_from(value).map_err(|_| {
                        format!("output metadata {name:?} has oversized max_slice_len_default")
                    })?)
                }
                _ => None,
            };
            let wire_fixed_size = match output.get("wire_fixed_size") {
                Some(value) if !value.is_null() => {
                    let value = value.as_u64().ok_or_else(|| {
                        format!("output metadata {name:?} has invalid wire_fixed_size")
                    })?;
                    Some(u32::try_from(value).map_err(|_| {
                        format!("output metadata {name:?} has oversized wire_fixed_size")
                    })?)
                }
                _ => None,
            };
            output_meta.insert(
                name.to_string(),
                LoanMeta {
                    schema_name: String::new(),
                    schema_hash,
                    max_slice_len,
                    wire_fixed_size,
                },
            );
        }
        let ports = value.getattr("__cerulion_ports__").map_err(python_error)?;
        let class_inputs = Self::class_port_names(&ports, "inputs")?;
        let class_outputs = Self::class_port_names(&ports, "outputs")?;
        let info_inputs = input_names.clone();
        let info_outputs = outputs
            .iter()
            .filter_map(|output| output.get("name").and_then(serde_json::Value::as_str))
            .map(str::to_owned)
            .collect::<Vec<_>>();
        if info_inputs != class_inputs || info_outputs != class_outputs {
            return Err(format!(
                "node metadata does not match the Python declaration: info inputs {:?} outputs {:?}, class inputs {:?} outputs {:?}",
                info_inputs, info_outputs, class_inputs, class_outputs
            ));
        }
        let output_ports = ports
            .get_item("outputs")
            .map_err(python_error)?
            .extract::<Vec<Bound<'_, PyAny>>>()
            .map_err(python_error)?;
        for port_name in class_outputs {
            let mut matching = None;
            for port in &output_ports {
                let name = port
                    .getattr("name")
                    .and_then(|name| name.extract::<String>())
                    .map_err(python_error)?;
                if name == port_name {
                    matching = Some(port.clone());
                    break;
                }
            }
            let port = matching
                .ok_or_else(|| format!("Python declaration is missing output {port_name:?}"))?;
            let schema_name = port
                .getattr("schema")
                .and_then(|name| name.extract::<String>())
                .map_err(python_error)?;
            if let Some(meta) = output_meta.get_mut(&port_name) {
                meta.schema_name = schema_name;
            }
        }
        Ok(NodeMetadata {
            input_names,
            input_hashes,
            outputs: output_meta,
        })
    }

    /// The compiled INFO is the declaration with each port's `schema` name
    /// removed; any other difference (policy, depth, timing, backpressure,
    /// sizes) means the scheduler would run a stale compiled shape. A
    /// declaration that carries `publisher_for_every_output` is refused: only
    /// the `#[cerulion_node]` macro sets it.
    fn validate_declaration_matches_info(info: &[u8], declaration: &str) -> Result<(), String> {
        let info = info.strip_suffix(&[0]).unwrap_or(info);
        let compiled: serde_json::Value = serde_json::from_slice(info)
            .map_err(|error| format!("invalid node metadata: {error}"))?;
        let mut current: serde_json::Value = serde_json::from_str(declaration)
            .map_err(|error| format!("invalid Python declaration metadata: {error}"))?;
        if current.get("publisher_for_every_output").is_some() {
            return Err(
                "`publisher_for_every_output` is set by the `#[cerulion_node]` macro and \
                 cannot appear in a Python node declaration"
                    .to_string(),
            );
        }
        for section in ["inputs", "outputs"] {
            if let Some(ports) = current
                .get_mut(section)
                .and_then(serde_json::Value::as_array_mut)
            {
                for port in ports
                    .iter_mut()
                    .filter_map(serde_json::Value::as_object_mut)
                {
                    port.remove("schema");
                }
            }
        }
        if compiled == current {
            return Ok(());
        }
        let empty = serde_json::Map::new();
        let compiled_keys = compiled.as_object().unwrap_or(&empty);
        let current_keys = current.as_object().unwrap_or(&empty);
        let key = compiled_keys
            .keys()
            .chain(current_keys.keys())
            .find(|key| compiled_keys.get(*key) != current_keys.get(*key))
            .map_or("<document>", String::as_str);
        let show = |value: Option<&serde_json::Value>| {
            value.map_or_else(|| "absent".to_string(), serde_json::Value::to_string)
        };
        Err(format!(
            "node metadata is stale: compiled {key} {}, declaration {}; run `cerulion node build`",
            show(compiled_keys.get(key)),
            show(current_keys.get(key)),
        ))
    }

    fn validate_declaration_metadata(
        metadata: &NodeMetadata,
        declaration: &str,
    ) -> Result<(), String> {
        let document: serde_json::Value = serde_json::from_str(declaration)
            .map_err(|error| format!("invalid Python declaration metadata: {error}"))?;
        let inputs = document
            .get("inputs")
            .and_then(serde_json::Value::as_array)
            .ok_or_else(|| "Python declaration metadata is missing inputs".to_string())?;
        let outputs = document
            .get("outputs")
            .and_then(serde_json::Value::as_array)
            .ok_or_else(|| "Python declaration metadata is missing outputs".to_string())?;

        for input in inputs {
            let name = input
                .get("name")
                .and_then(serde_json::Value::as_str)
                .ok_or_else(|| "Python declaration input is missing name".to_string())?;
            let declaration_hash = input
                .get("schema_hash")
                .and_then(serde_json::Value::as_u64)
                .ok_or_else(|| {
                    format!("Python declaration input {name:?} is missing schema_hash")
                })?;
            let info_hash = metadata
                .input_hashes
                .get(name)
                .ok_or_else(|| format!("Python declaration is missing input {name:?} in INFO"))?;
            if *info_hash != declaration_hash {
                return Err(format!(
                    "node metadata is stale for input '{name}': INFO schema_hash {info_hash}, declaration {declaration_hash}; run `cerulion node build`"
                ));
            }
        }

        for output in outputs {
            let name = output
                .get("name")
                .and_then(serde_json::Value::as_str)
                .ok_or_else(|| "Python declaration output is missing name".to_string())?;
            let meta = metadata
                .outputs
                .get(name)
                .ok_or_else(|| format!("Python declaration is missing output {name:?} in INFO"))?;
            let declaration_hash = output
                .get("schema_hash")
                .and_then(serde_json::Value::as_u64)
                .ok_or_else(|| {
                    format!("Python declaration output {name:?} is missing schema_hash")
                })?;
            if meta.schema_hash != declaration_hash {
                return Err(format!(
                    "node metadata is stale for output '{name}': INFO schema_hash {}, declaration {declaration_hash}; run `cerulion node build`",
                    meta.schema_hash
                ));
            }
            let declaration_max_slice = match output.get("max_slice_len_default") {
                Some(value) if !value.is_null() => {
                    let value = value.as_u64().ok_or_else(|| {
                        format!(
                            "Python declaration output {name:?} has invalid max_slice_len_default"
                        )
                    })?;
                    Some(u32::try_from(value).map_err(|_| {
                        format!(
                            "Python declaration output {name:?} has oversized max_slice_len_default"
                        )
                    })?)
                }
                _ => None,
            };
            if meta.max_slice_len != declaration_max_slice {
                return Err(format!(
                    "node metadata is stale for output '{name}': INFO max_slice_len_default {:?}, declaration {:?}; run `cerulion node build`",
                    meta.max_slice_len, declaration_max_slice
                ));
            }
            let declaration_wire_fixed = match output.get("wire_fixed_size") {
                Some(value) if !value.is_null() => {
                    let value = value.as_u64().ok_or_else(|| {
                        format!("Python declaration output {name:?} has invalid wire_fixed_size")
                    })?;
                    Some(u32::try_from(value).map_err(|_| {
                        format!("Python declaration output {name:?} has oversized wire_fixed_size")
                    })?)
                }
                _ => None,
            };
            if meta.wire_fixed_size != declaration_wire_fixed {
                return Err(format!(
                    "node metadata is stale for output '{name}': INFO wire_fixed_size {:?}, declaration {:?}; run `cerulion node build`",
                    meta.wire_fixed_size, declaration_wire_fixed
                ));
            }
        }
        Ok(())
    }

    fn class_port_names(ports: &Bound<'_, PyAny>, key: &str) -> Result<Vec<String>, String> {
        ports
            .get_item(key)
            .map_err(python_error)?
            .extract::<Vec<Bound<'_, PyAny>>>()
            .map_err(python_error)?
            .into_iter()
            .map(|port| {
                port.getattr("name")
                    .and_then(|name| name.extract::<String>())
                    .map_err(python_error)
            })
            .collect()
    }

    fn warn_extra_threads(py: Python<'_>, warned: &mut bool) {
        if *warned {
            return;
        }
        let count = py
            .import("threading")
            .and_then(|module| module.call_method0("active_count"))
            .and_then(|value| value.extract::<usize>());
        if let Ok(count) = count {
            if count <= 1 {
                return;
            }
            tracing::warn!(
                threads = count,
                "embedded Python node created additional threads"
            );
            *warned = true;
        }
    }

    /// Make the node's import search path: `CERULION_PY_PATH` entries and the
    /// node directory (the first `sys_path` entry) are prepended, so they win
    /// over every other source; the baked site directories go through
    /// `site.addsitedir`, which appends them and processes their `.pth` files
    /// (editable installs, namespace-package shims) exactly as the interpreter
    /// that built the node did.
    fn install_search_path(py: Python<'_>, sys_path: &[&str]) -> Result<(), String> {
        let path = py
            .import("sys")
            .map_err(python_error)?
            .getattr("path")
            .map_err(python_error)?;
        let (node_dir, site_dirs) = match sys_path.split_first() {
            Some((node_dir, site_dirs)) => (Some(*node_dir), site_dirs),
            None => (None, sys_path),
        };
        // `CERULION_PY_PATH` is a path list in the platform's own separator,
        // the one `os.pathsep` joins and `node build` splits. Entries stay OS
        // strings all the way into `sys.path`: PyO3 hands an `OsString` to
        // Python through the filesystem decoder, so a path that is not UTF-8
        // arrives as the `str` Python itself would spell it, never a replaced
        // one, and `sys.path` holds the `str` entries the import system reads.
        let prefixes = std::env::var_os("CERULION_PY_PATH")
            .into_iter()
            .flat_map(|value| std::env::split_paths(&value).collect::<Vec<_>>())
            .map(PathBuf::into_os_string)
            .chain(node_dir.map(OsString::from));
        for entry in prefixes.rev() {
            if entry.is_empty() {
                continue;
            }
            if path.call_method1("insert", (0, entry)).is_err() {
                return Err("failed to update Python sys.path".to_string());
            }
        }
        let site = py.import("site").map_err(python_error)?;
        for entry in site_dirs.iter().filter(|entry| !entry.is_empty()) {
            site.call_method1("addsitedir", (*entry,))
                .map_err(python_error)?;
        }
        Ok(())
    }

    /// Make `node_dir` the active node type for the imports that follow: from
    /// here through every tick, a sibling import resolves in this directory
    /// and never to another node type's cached module. For the `first_instance`
    /// of the type in this cdylib its earlier modules are forgotten first (a
    /// rebuilt node loads afresh); a further instance of a running type keeps
    /// the modules the running one uses, so both import the same `helpers`.
    /// The registry is `cerulion._node`'s: one per interpreter, shared by
    /// every node cdylib in the process, where a static in this crate would be
    /// one per cdylib.
    fn activate_node_dir(
        py: Python<'_>,
        node_dir: Option<&str>,
        first_instance: bool,
    ) -> Result<(), String> {
        py.import("cerulion._node")
            .and_then(|module| {
                module.call_method1("_activate_node_dir", (node_dir, first_instance))
            })
            .map(|_| ())
            .map_err(python_error)
    }

    /// Load the node module and build its instance. `first_instance` is false
    /// when another instance of this node type (another `Host` of the same
    /// cdylib) is alive in the process; node-directory activation uses the
    /// process-wide Python registry. This entry carries no params, so every
    /// declared param runs with its default. `host_spec` is the library's
    /// baked host spec (empty for a library built without one).
    pub fn init(
        ctx: Box<NativeContext>,
        module_name: &str,
        sys_path: &[&str],
        info: &[u8],
        host_spec: &[u8],
        first_instance: bool,
    ) -> Result<Self, HostError> {
        let spec = HostSpec::parse(host_spec, module_name)?;
        Self::init_backend(
            Box::new(NodeContext::Native(ctx)),
            module_name,
            sys_path,
            info,
            &[],
            first_instance,
            spec,
        )
    }

    /// Refuse a Python declaration whose state, custom hooks or accumulate
    /// caps differ from the baked host spec, then register each accumulate
    /// input before any user code runs, as a Rust node does.
    fn bind_host_spec(
        class: &Bound<'_, PyAny>,
        spec: &HostSpec,
        info: &[u8],
        module_name: &str,
        inputs: &[String],
        ctx: &mut NodeContext,
        accumulators: &mut cerulion_core::graph::node_plugin_abi::AccumulatorSet,
    ) -> Result<Vec<Option<usize>>, String> {
        let declared = match class.getattr("__cerulion_host_spec__") {
            Ok(method) => method
                .call0()
                .and_then(|document| document.extract::<String>())
                .map_err(python_error)?,
            // A `cerulion` package that predates state declares none.
            Err(_) => String::new(),
        };
        let declared = HostSpec::parse(declared.as_bytes(), module_name)
            .map_err(|error| format!("invalid Python host spec: {error}"))?;
        spec.check_declaration(&declared, inputs.len())?;
        if spec.external() != crate::stable::is_external(info) {
            return Err(
                "node metadata is stale: baked host spec external flag disagrees with baked info; \
                 rebuild the node with `cerulion node build`"
                    .into(),
            );
        }
        let caps = spec.accumulate_caps(inputs.len());
        for (name, cap) in inputs.iter().zip(&caps) {
            if let Some(cap) = cap {
                ctx.register_accumulate(accumulators, name, *cap)?;
            }
        }
        Ok(caps)
    }

    fn init_backend(
        mut ctx: Box<NodeContext>,
        module_name: &str,
        sys_path: &[&str],
        info: &[u8],
        params: &[u8],
        first_instance: bool,
        spec: HostSpec,
    ) -> Result<Self, HostError> {
        let params = NodeParams::resolve(info, params)?;
        initialize_python()?;
        Python::attach(|py| -> Result<Self, HostError> {
            install_host_module(py).map_err(python_error)?;
            Self::install_search_path(py, sys_path)?;
            Self::activate_node_dir(py, sys_path.first().copied(), first_instance)?;
            // `cerulion.msgs` resolves the node's class imports against the
            // node's own workspace, so it is bound before `node.py` runs; the
            // first instance of the type reads a changed workspace afresh,
            // a further one keeps the set its running sibling uses.
            let workspace = node_workspace(&ctx, sys_path)?;
            py.import("cerulion.msgs")
                .and_then(|module| {
                    module.call_method1(
                        "_bind_workspace",
                        (workspace.to_string_lossy().into_owned(), first_instance),
                    )
                })
                .map_err(python_error)?;
            py.import("sys")
                .and_then(|sys| sys.getattr("modules"))
                .and_then(|modules| modules.call_method1("pop", (module_name, py.None())))
                .map_err(python_error)?;
            let module = py.import(module_name).map_err(python_failure)?;
            let mut classes = Vec::new();
            for (name, value) in module.dict().iter() {
                if value.hasattr("__cerulion_ports__").map_err(python_error)? {
                    classes.push((name, value));
                }
            }
            if classes.len() != 1 {
                return Err(format!(
                    "module {module_name:?} must contain exactly one class with __cerulion_ports__"
                )
                .into());
            }
            let metadata = Self::metadata(info, &classes[0].1)?;
            let handlers = EventHandler::declared(&classes[0].1)?;
            let mut accumulators = cerulion_core::graph::node_plugin_abi::AccumulatorSet::new();
            let accumulate_caps = Self::bind_host_spec(
                &classes[0].1,
                &spec,
                info,
                module_name,
                &metadata.input_names,
                &mut ctx,
                &mut accumulators,
            )?;
            let schemas = node_schemas(&workspace)?;
            let ctx_active = Arc::new(AtomicBool::new(true));
            // Armed from here: Python can retain the HostCtx handed out below,
            // and every `?` until the Host exists marks it dead on the way out.
            let mut guard = CtxActiveGuard {
                active: &ctx_active,
                armed: true,
            };
            let raw_ports = RawPorts::new(ctx.raw_ingress());
            let host_ctx = Py::new(
                py,
                HostCtx {
                    active: Arc::clone(&ctx_active),
                    services: ctx.services(),
                    raw_ports: raw_ports.access(),
                },
            )
            .map_err(python_error)?;
            let runtime_cls = py
                .import("cerulion._node")
                .and_then(|m| m.getattr("_Runtime"))
                .map_err(python_error)?;
            let param_values = params.to_python(py).map_err(python_error)?;
            let runtime = runtime_cls
                .call1((
                    classes[0].1.clone(),
                    host_ctx,
                    py.None(),
                    workspace.to_string_lossy().into_owned(),
                    sys_path.first().copied(),
                    param_values,
                ))
                .map_err(python_failure)?;
            let declaration = classes[0]
                .1
                .getattr("__cerulion_info__")
                .and_then(|info| info.call1((runtime.getattr("schemas")?,)))
                .and_then(|info| info.extract::<String>())
                .map_err(python_error)?;
            Self::validate_declaration_metadata(&metadata, &declaration)?;
            Self::validate_declaration_matches_info(info, &declaration)?;
            let checkpoints = runtime.hasattr("checkpoint").map_err(python_error)?;
            let runtime = runtime.unbind();
            let mut host = Self {
                ctx,
                ctx_active: Arc::clone(&ctx_active),
                raw_ports,
                external: None,
                runtime,
                schemas: Rc::new(schemas),
                input_names: metadata.input_names,
                input_hashes: metadata.input_hashes,
                outputs: Rc::new(metadata.outputs),
                next_sequences: HashMap::new(),
                held_copies: HashMap::new(),
                frame_scratch: Vec::new(),
                handlers,
                warned_threads: false,
                spec,
                image: state::CheckpointImage::default(),
                checkpoints,
                accumulators,
                accumulate_caps,
                batch_scratch: Vec::new(),
            };
            // The state `init` leaves is the first capture; a value that cannot
            // be captured fails the node here, not at its first anchor.
            host.refresh_checkpoint().map_err(|error| HostError {
                kind: error.kind,
                reason: format!("state checkpoint after init failed: {}", error.reason),
            })?;
            guard.armed = false;
            drop(guard);
            Self::warn_extra_threads(py, &mut host.warned_threads);
            Ok(host)
        })
    }

    /// Re-encode the declared state into the checkpoint image. Runs under
    /// the GIL when a callback returns; a failure keeps the previous image
    /// and refuses every capture until a later refresh succeeds.
    fn refresh_checkpoint(&mut self) -> Result<(), HostError> {
        if !self.checkpoints {
            self.image.refuse(
                "the installed cerulion package predates Python node state, so this node \
                 has no capture; install the cerulion that matches this node library",
            );
            return Ok(());
        }
        let image = &mut self.image;
        let schema = self.spec.schema();
        let runtime = &self.runtime;
        Python::attach(|py| {
            let read = (|| -> Result<_, HostError> {
                let state = runtime
                    .call_method0(py, "checkpoint")
                    .map_err(python_failure)?;
                // hot-path-alloc-ok: the declared state crosses as Python values.
                let (values, custom, refusal): (
                    Bound<'_, PyList>,
                    Option<Bound<'_, PyAny>>,
                    Option<String>,
                ) = state.bind(py).extract().map_err(python_error)?;
                Ok((values, custom, refusal))
            })();
            match read {
                Ok((values, custom, refusal)) => image
                    .refresh(schema, &values, custom.as_ref(), refusal)
                    .map_err(HostError::from),
                Err(error) => {
                    image.invalidate(&error.reason);
                    Err(error)
                }
            }
        })
    }

    pub(crate) fn capture_refusal(&self) -> Option<&str> {
        self.image.refusal()
    }

    pub(crate) fn capture(
        &self,
        sink: &mut dyn cerulion_core::state::StateSink,
    ) -> Result<(), TransportError> {
        let bytes = self.image.bytes();
        if !bytes.is_empty() && sink.write(bytes).is_err() {
            sink.refuse();
            return Err(TransportError::GraphError {
                reason: StateError::SinkFull.to_string(),
            });
        }
        self.accumulators.capture(sink)
    }

    // hot-path-alloc-ok-fn: state restore is a cold lifecycle operation.
    pub(crate) fn restore(&mut self, bytes: &[u8]) -> Result<(), TransportError> {
        let codec = |error: StateError| TransportError::GraphError {
            reason: error.to_string(),
        };
        let mut cursor = cerulion_core::state::StateCursor::new(bytes);
        let staged =
            state::StagedRestore::decode(self.spec.schema(), &mut cursor).map_err(codec)?;
        let mut scan = cursor.clone();
        self.accumulators.validate_only(&mut scan)?;
        scan.finish().map_err(codec)?;
        let canonical = staged.encode_canonical(self.spec.schema()).map_err(codec)?;

        let mut backup = Vec::new();
        if !self.accumulators.is_empty() {
            let mut backup_sink = state::BufferSink(&mut backup);
            self.accumulators.capture(&mut backup_sink)?;
            if let Err(error) = self.accumulators.restore(&mut cursor) {
                let mut rollback = cerulion_core::state::StateCursor::new(&backup);
                let _ = self.accumulators.restore(&mut rollback);
                return Err(error);
            }
            if let Some(failure) = self.ctx.take_failure() {
                let mut rollback = cerulion_core::state::StateCursor::new(&backup);
                let _ = self.accumulators.restore(&mut rollback);
                return Err(failure);
            }
        }

        let schema = self.spec.schema();
        let runtime = &self.runtime;
        let applied = Python::attach(|py| -> Result<(), HostError> {
            let (values, custom) = staged.to_python(py, schema).map_err(python_error)?;
            if values.is_empty() && custom.is_none() {
                return Ok(());
            }
            runtime
                .call_method1(py, "restore", (values, custom))
                .map_err(python_failure)?;
            Ok(())
        });
        if let Err(error) = applied {
            if !backup.is_empty() {
                let mut rollback = cerulion_core::state::StateCursor::new(&backup);
                let _ = self.accumulators.restore(&mut rollback);
            }
            let _ = self.refresh_checkpoint();
            return Err(TransportError::GraphError {
                reason: format!(
                    "the Python node refused the restored state: {}",
                    error.reason
                ),
            });
        }
        self.image.adopt(&canonical);
        cursor.finish().map_err(codec)
    }

    /// Run one Python tick and commit its touched outputs.
    ///
    /// # Output commit contract
    ///
    /// Declaration, loan-shape, and frame-size validation happens before any
    /// output is published. Transport failures are not transactional: already
    /// committed outputs remain published, unsent loans are discarded, and
    /// the error reports the exact commit count. An output is committed when
    /// `send_raw_loan` sends it to SHM; a notification failure after send
    /// still counts that output as committed.
    ///
    /// # Allocation
    ///
    /// The host side allocates nothing per tick in steady state: the frame
    /// list lives in `frame_scratch` (capacity kept across ticks), inputs are
    /// walked by index, and a held frame is copied once per distinct frame.
    /// What remains is the Python side of the boundary, marked where it
    /// happens: the frame, tick and loan objects Python code receives are
    /// CPython heap objects by nature, each wrapping the SHM bytes without a
    /// copy, and the touched-output list crosses back as Python values.
    ///
    /// # Events
    ///
    /// Only after the tick succeeded and its outputs are committed, with the
    /// tick handle, input views and loans closed, is each `@on_event`
    /// handler's event polled, once, in declaration order. A failed tick
    /// polls none; a failing handler ends the round with its error.
    ///
    /// # State
    ///
    /// The declared state is checkpointed after every tick, committed or
    /// failed, and after its event handlers: a capture then holds exactly the
    /// state the next callback starts from.
    pub fn tick(&mut self) -> Result<(), HostError> {
        let result = self.commit_tick().and_then(|()| self.dispatch_events());
        let checkpoint = self.refresh_checkpoint();
        match (result, checkpoint) {
            (Err(mut error), Err(checkpoint)) => {
                error.reason.push_str(&format!(
                    "\nstate checkpoint also failed: {}",
                    checkpoint.reason
                ));
                Err(error)
            }
            (Err(error), Ok(())) => Err(error),
            (Ok(()), Err(checkpoint)) => Err(HostError {
                kind: checkpoint.kind,
                reason: format!("state checkpoint after tick failed: {}", checkpoint.reason),
            }),
            (Ok(()), Ok(())) => Ok(()),
        }
    }

    fn dispatch_events(&mut self) -> Result<(), HostError> {
        if self.handlers.is_empty() {
            return Ok(());
        }
        let ctx = &mut self.ctx;
        let runtime = &self.runtime;
        Python::attach(|py| {
            for handler in &self.handlers {
                let Some(event) = ctx.take_event(handler.kind, &handler.port) else {
                    continue;
                };
                // hot-path-alloc-ok: only a pending event crosses, as the
                // dataclass the handler takes.
                let fields = event_fields(py, &event).map_err(python_error)?;
                runtime
                    .call_method1(
                        py,
                        "on_event",
                        (handler.method.as_str(), handler.kind.name(), fields),
                    )
                    .map_err(python_failure)?;
            }
            Ok(())
        })
    }

    fn commit_tick(&mut self) -> Result<(), HostError> {
        let clock = self.ctx.clock().clone();
        let (mut publishers, mut subscribers) = self.ctx.split();
        let publishers_ptr = (&mut publishers as *mut Publishers<'_>).cast::<()>();
        if !self.accumulators.is_empty() {
            // Offer each accumulated batch once for this fire, as the Rust
            // tick adapter does before the user body.
            self.accumulators.mark_all_served();
        }
        Python::attach(|py| {
            let frames = &mut self.frame_scratch;
            frames.clear();
            let batches = &mut self.batch_scratch;
            batches.clear();
            let result = (|| -> Result<(), HostError> {
                for (index, name) in self.input_names.iter().enumerate() {
                    if self.accumulate_caps.get(index).copied().flatten().is_some() {
                        frames.push(None);
                        let hash = self.input_hashes[name];
                        let served = self.accumulators.serving_info(name).unwrap_or_default();
                        for frame_index in 0..served.count as usize {
                            let read = self
                                .accumulators
                                .raw_frame(name, frame_index, hash)
                                .map_err(|error| {
                                    HostError::from(format!(
                                        "accumulated input '{name}' frame {frame_index}: {}",
                                        cerulion_core::graph::node_plugin_abi::diagnostic_reason(
                                            &error
                                        )
                                    ))
                                })?;
                            // hot-path-alloc-ok: one CPython object per accumulated
                            // frame, wrapping the host-held bytes without a copy.
                            let frame = Py::new(
                                py,
                                HostFrame {
                                    backing: FrameBacking::Plugin(read),
                                    schema_hash: hash,
                                    released: Cell::new(false),
                                    exports: Cell::new(0),
                                },
                            )
                            .map_err(python_error)?;
                            batches.push((index, frame));
                        }
                        continue;
                    }
                    let backing = match self.input_hashes.get(name) {
                        Some(&hash) => subscribers.read(name, hash, &mut self.held_copies)?,
                        None => None,
                    };
                    let Some(backing) = backing else {
                        frames.push(None);
                        continue;
                    };
                    let schema_hash = self.input_hashes[name];
                    // hot-path-alloc-ok: the frame Python reads is a CPython
                    // object, one per input frame per tick; it wraps the SHM
                    // sample (or the one held copy above) and copies no bytes.
                    let frame = Py::new(
                        py,
                        HostFrame {
                            backing,
                            schema_hash,
                            released: Cell::new(false),
                            exports: Cell::new(0),
                        },
                    )
                    .map_err(python_error)?;
                    frames.push(Some(frame));
                }
                // hot-path-alloc-ok: the tick handle Python holds, one Rc and one
                // CPython object per tick; its loan list starts empty.
                let state = Rc::new(HostTickShared {
                    publishers: Cell::new(publishers_ptr),
                    outputs: Rc::clone(&self.outputs),
                    schemas: Rc::clone(&self.schemas),
                    active: Cell::new(true),
                    loans: RefCell::new(Vec::new()),
                });
                let _access = TickAccessGuard(Rc::clone(&state));
                let tick = Py::new(
                    py,
                    HostTick {
                        state: state.clone(),
                    },
                )
                .map_err(python_error)?;
                // hot-path-alloc-ok: the argument list `begin_tick` receives is a
                // CPython list of the frame objects above (borrowed references).
                let frame_list = PyList::new(
                    py,
                    frames
                        .iter()
                        .map(|frame| frame.as_ref().map(|frame| frame.clone_ref(py))),
                )
                .map_err(python_error)?;
                // hot-path-alloc-ok: an accumulate node's batches cross as one
                // CPython list per tick, `(frames, dropped, dropped_total)` per
                // accumulate input and `None` per plain input.
                let batch_list = if self.accumulators.is_empty() {
                    None
                } else {
                    let list = PyList::empty(py);
                    for (index, name) in self.input_names.iter().enumerate() {
                        if self.accumulate_caps.get(index).copied().flatten().is_none() {
                            list.append(py.None()).map_err(python_error)?;
                            continue;
                        }
                        let served = self.accumulators.serving_info(name).unwrap_or_default();
                        let served_frames = PyList::new(
                            py,
                            batches
                                .iter()
                                .filter(|(input, _)| *input == index)
                                .map(|(_, frame)| frame.clone_ref(py)),
                        )
                        .map_err(python_error)?;
                        list.append((served_frames, served.dropped, served.dropped_total))
                            .map_err(python_error)?;
                    }
                    Some(list)
                };
                // hot-path-alloc-ok: the touched outputs cross back from Python as
                // `(name, loan)` pairs, one small Vec per tick.
                let call_result = (|| -> Result<Vec<(String, Py<HostLoan>)>, HostError> {
                    match &batch_list {
                        Some(batch_list) => self.runtime.call_method1(
                            py,
                            "begin_tick",
                            (tick.clone_ref(py), frame_list, batch_list),
                        ),
                        None => self.runtime.call_method1(
                            py,
                            "begin_tick",
                            (tick.clone_ref(py), frame_list),
                        ),
                    }
                    .map_err(python_failure)?;
                    self.runtime
                        .call_method0(py, "run_tick")
                        .map_err(python_failure)?;
                    self.runtime
                        .call_method0(py, "end_tick")
                        .and_then(|value| value.extract(py))
                        .map_err(python_failure)
                })();
                state.active.set(false);
                state.publishers.set(std::ptr::null_mut());
                let (touched, tick_error) = match call_result {
                    Ok(touched) if publishers.pending_failure() => (
                        touched,
                        Some(HostError::from(
                            "host service failed during Python tick".to_string(),
                        )),
                    ),
                    Ok(touched) => (touched, None),
                    Err(mut failure) => {
                        if let Err(cleanup_error) = self
                            .runtime
                            .call_method0(py, "abort_tick")
                            .map(|_| ())
                            .map_err(python_error)
                        {
                            failure.reason.push_str(&format!(
                                "\nfailed tick cleanup failed: {cleanup_error}"
                            ));
                        }
                        (Vec::new(), Some(failure))
                    }
                };
                // Every frame is released at tick end; one still exported (a NumPy
                // array or memoryview kept past `tick()`) names the input.
                let mut retained_input: Option<&str> = None;
                for (frame, name) in frames.iter().zip(&self.input_names) {
                    let Some(frame) = frame else { continue };
                    let frame_ref = frame.bind(py).borrow();
                    frame_ref.released.set(true);
                    if retained_input.is_none() && frame_ref.exports.get() > 0 {
                        retained_input = Some(name.as_str());
                    }
                }
                for (index, frame) in batches.iter() {
                    let frame_ref = frame.bind(py).borrow();
                    frame_ref.released.set(true);
                    if retained_input.is_none() && frame_ref.exports.get() > 0 {
                        retained_input = Some(self.input_names[*index].as_str());
                    }
                }
                if tick_error.is_some() || retained_input.is_some() {
                    for loan in state.loans.borrow().iter() {
                        loan.bind(py).borrow_mut().discard();
                    }
                    let had_tick_error = tick_error.is_some();
                    let mut failure = tick_error.unwrap_or_else(|| {
                        HostError::from(format!(
                            "retained view of input '{}' escaped tick(); NumPy/memoryview views of inputs are tick-scoped",
                            retained_input.unwrap_or("<unknown>")
                        ))
                    });
                    if had_tick_error && retained_input.is_some() {
                        failure
                            .reason
                            .push_str("\ninput view retained across a failed tick");
                    }
                    return Err(failure);
                }
                let preflight = (|| -> Result<(), String> {
                    for (index, (name, loan_object)) in touched.iter().enumerate() {
                        // A node has a handful of outputs: the earlier entries are
                        // scanned in place rather than through a per-tick set.
                        if touched[..index].iter().any(|(earlier, _)| earlier == name) {
                            return Err(format!("output '{name}' was touched more than once"));
                        }
                        let mut loan = loan_object.bind(py).borrow_mut();
                        if loan.exports.get() != 0 {
                            return Err(format!(
                                "output loan '{name}' retained a buffer export at tick end"
                            ));
                        }
                        let HostLoan {
                            loan: raw,
                            variable_entries,
                            ..
                        } = &mut *loan;
                        let raw = raw
                            .as_mut()
                            .ok_or_else(|| format!("output loan '{name}' was already discarded"))?;
                        let body_len = raw.bytes_mut().len().saturating_sub(WireHeader::SIZE);
                        if let Some(entries) = variable_entries {
                            for (field, offset, length) in entries.iter() {
                                let end = offset.checked_add(*length).ok_or_else(|| {
                                    format!(
                                        "output loan '{name}' variable entry '{field}' overflows"
                                    )
                                })?;
                                if end > body_len {
                                    return Err(format!(
                                    "output loan '{name}' variable entry '{field}' exceeds loan body"
                                ));
                                }
                            }
                        }
                        WireHeader::read_from_buf(raw.bytes_mut()).ok_or_else(|| {
                            format!("output loan '{name}' has an invalid wire header")
                        })?;
                        if !self.outputs.contains_key(name.as_str()) {
                            return Err(format!("unknown output '{name}'"));
                        }
                        if !publishers.contains(name.as_str()) {
                            return Err(format!("unknown output publisher '{name}'"));
                        }
                    }
                    Ok(())
                })();
                if let Err(error) = preflight {
                    for remaining in state.loans.borrow().iter() {
                        remaining.bind(py).borrow_mut().discard();
                    }
                    return Err(error.into());
                }
                let total_outputs = touched.len();
                let mut committed = 0usize;
                for (name, loan_object) in touched {
                    let result = (|| -> Result<(), String> {
                        let mut loan = loan_object.bind(py).borrow_mut();
                        let mut raw_loan = loan
                            .loan
                            .take()
                            .ok_or_else(|| format!("output loan '{name}' was already discarded"))?;
                        loan.closed.set(true);
                        let meta = self
                            .outputs
                            .get(&name)
                            .ok_or_else(|| format!("unknown output '{name}'"))?;
                        let host_stamps = raw_loan.host_stamps();
                        let sequence = if host_stamps {
                            None
                        } else {
                            let initial = publishers.initial_sequence(&name);
                            if !self.next_sequences.contains_key(name.as_str()) {
                                // hot-path-alloc-ok: each native output keys its sequence only on its first publish.
                                self.next_sequences.insert(name.clone(), initial);
                            }
                            Some(self.next_sequences.get_mut(name.as_str()).ok_or_else(|| {
                                format!("output '{name}' has no sequence counter")
                            })?)
                        };
                        let bytes = raw_loan.bytes_mut();
                        let mut header = WireHeader::read_from_buf(bytes).ok_or_else(|| {
                            format!("output loan '{name}' has an invalid wire header")
                        })?;
                        header.schema_hash = meta.schema_hash;
                        if let Some(sequence) = sequence.as_deref() {
                            header.sequence = *sequence;
                            header.timestamp_ns = clock.now_ns();
                        }
                        header.write_to_buf(bytes);
                        let before = committed;
                        let result = publishers.commit(&name, raw_loan, &mut committed);
                        if committed > before {
                            if let Some(sequence) = sequence {
                                *sequence = sequence.wrapping_add(1);
                            }
                        }
                        result?;
                        Ok(())
                    })();
                    if let Err(error) = result {
                        for remaining in state.loans.borrow().iter() {
                            remaining.bind(py).borrow_mut().discard();
                        }
                        return Err(format!(
                        "output '{name}' publish failed after {committed} of {total_outputs} outputs were committed: {error}"
                    )
                        .into());
                    }
                }
                Self::warn_extra_threads(py, &mut self.warned_threads);
                Ok(())
            })();
            // The frame objects go with the tick, under the GIL, so each SHM
            // sample is released now and not on some later attach; the Vecs
            // keep their capacity for the next tick.
            frames.clear();
            batches.clear();
            result
        })
    }

    /// Query and cache the node's source once. A doorbell fd is handed off
    /// exactly once by the Python callback, even if the ABI is queried again.
    pub fn external_source(&mut self) -> Result<ExternalSourceV1, String> {
        if !self.ctx_active.load(Ordering::Acquire) {
            return Err("node context is no longer alive".into());
        }
        self.external
            .get_or_insert_with(|| {
                let (kind, fd) = Python::attach(|py| {
                    self.runtime
                        .call_method0(py, "external_source")
                        .and_then(|source| source.extract::<(String, i32)>(py))
                        .map_err(python_error)
                })?;
                let (kind, flags) = match kind.as_str() {
                    "device_fd" if fd >= 0 => (external::DEVICE_FD, 0),
                    "doorbell_fd" if fd >= 0 => (
                        external::DOORBELL_FD,
                        external::HOST_CLOSES | external::RETAIN_PROCESS,
                    ),
                    "host_driven" if fd == -1 => (external::HOST_DRIVEN, 0),
                    _ => return Err("invalid external source kind or fd".into()),
                };
                Ok(ExternalSourceV1 {
                    kind,
                    flags,
                    fd: i64::from(fd),
                })
            })
            .clone()
    }

    pub fn shutdown(&mut self) -> Result<(), HostError> {
        if !self.ctx_active.load(Ordering::Acquire) {
            return Ok(());
        }
        let result = Python::attach(|py| {
            self.runtime
                .call_method0(py, "shutdown")
                .map_err(python_failure)?;
            Ok(())
        });
        self.ctx_active.store(false, Ordering::Release);
        self.raw_ports.close();
        result
    }
}

/// Export one Python node type from its cdylib: the stable node table and
/// the legacy native entry points. `info` is the node's `NodeInfo` JSON;
/// `host_spec` is the `__cerulion_host_spec__()` JSON the library was built
/// with (its declared state, custom hooks and accumulate caps). Without
/// `host_spec` the library hosts a stateless node with no accumulate input.
#[macro_export]
macro_rules! export_node {
    (module: $module:literal, sys_path: [$($path:expr),* $(,)?], info: $info:ident $(,)?) => {
        $crate::export_node! { module: $module, sys_path: [$($path),*], info: $info, host_spec: b"" }
    };
    (module: $module:literal, sys_path: [$($path:expr),* $(,)?], info: $info:ident, host_spec: $spec:expr $(,)?) => {
        $crate::export_stable_node! { module: $module, sys_path: [$($path),*], info: $info, host_spec: $spec }
        static NODES: ::std::sync::Mutex<
            ::std::option::Option<::std::collections::HashMap<u64, $crate::Host>>,
        > = ::std::sync::Mutex::new(::std::option::Option::None);
        static NEXT_HANDLE: ::std::sync::atomic::AtomicU64 =
            ::std::sync::atomic::AtomicU64::new(1);
        ::std::thread_local! {
            static LAST_ERROR: ::std::cell::RefCell<::std::option::Option<::std::ffi::CString>> =
                const { ::std::cell::RefCell::new(::std::option::Option::None) };
        }
        fn __set_error(message: ::std::string::String) {
            LAST_ERROR.with(|slot| {
                *slot.borrow_mut() = ::std::ffi::CString::new(message.replace('\0', "\\0")).ok();
            });
        }
        #[no_mangle]
        pub extern "C" fn cerulion_abi_version() -> u32 {
            $crate::cerulion_core::transport::TRANSPORT_KIND.cdylib_abi_version()
        }
        #[no_mangle]
        pub extern "C" fn cerulion_rustc_fingerprint() -> *const ::std::ffi::c_char {
            $crate::cerulion_core::rustc_fingerprint_cstr()
        }
        #[no_mangle]
        pub extern "C" fn cerulion_node_info() -> *const ::std::ffi::c_char {
            $info.as_ptr() as *const ::std::ffi::c_char
        }
        #[no_mangle]
        pub extern "C" fn cerulion_take_last_error() -> *mut ::std::ffi::c_char {
            LAST_ERROR.with(|slot| slot.borrow_mut().take().map_or(::std::ptr::null_mut(), |v| v.into_raw()))
        }
        #[no_mangle]
        pub unsafe extern "C" fn cerulion_free_error(ptr: *mut ::std::ffi::c_char) {
            if !ptr.is_null() {
                // SAFETY: pointer was returned by cerulion_take_last_error.
                let _ = ::std::ffi::CString::from_raw(ptr);
            }
        }
        #[no_mangle]
        pub extern "C" fn cerulion_node_init(ctx_ptr: *mut u8) -> u64 {
            let ptr = ctx_ptr.cast::<$crate::cerulion_core::graph::node::NodeContext>();
            let result = ::std::panic::catch_unwind(::std::panic::AssertUnwindSafe(|| {
                if ptr.is_null() {
                    __set_error("cerulion_node_init: NodeContext pointer was null".into());
                    return 0;
                }
                // SAFETY: ABI transfers ownership of the boxed context.
                let ctx = unsafe { ::std::boxed::Box::from_raw(ptr) };
                let rust_log = ctx.env_str("RUST_LOG", "");
                $crate::cerulion_core::graph::node::install_cdylib_stderr_tracing(
                    if rust_log.is_empty() { None } else { Some(rust_log.as_str()) },
                );
                let iox2_log = ctx.env_str("IOX2_LOG_LEVEL", "");
                $crate::cerulion_core::iceoryx_logger::init_iceoryx_log_level(
                    if iox2_log.is_empty() { None } else { Some(iox2_log.as_str()) },
                );
                // Every Host in this map is an instance of THIS node type (one
                // cdylib, one type), so an empty map means the first instance
                // (or the first after every earlier one shut down): the
                // Python side then forgets what an earlier load imported.
                // The map stays locked through `Host::init` and the insert, so
                // the detection and the registration are one step and two
                // concurrent inits cannot both be first. Lock order is the one
                // every other export takes (NODES, then the interpreter in
                // `tick`/`shutdown`/the `abi` helpers), so it adds no new order;
                // the init is caught on its own so a panic inside it answers
                // as before instead of poisoning the map for every later call.
                let mut nodes = match NODES.lock() {
                    Ok(nodes) => nodes,
                    Err(_) => {
                        __set_error("mutex poisoned".into());
                        return 0;
                    }
                };
                let first_instance = nodes.as_ref().is_none_or(|nodes| nodes.is_empty());
                let init = ::std::panic::catch_unwind(::std::panic::AssertUnwindSafe(|| {
                    $crate::Host::init(ctx, $module, &[$($path),*], $info, $spec, first_instance)
                }));
                match init {
                    Ok(Ok(host)) => {
                        let handle = NEXT_HANDLE.fetch_add(1, ::std::sync::atomic::Ordering::Relaxed);
                        nodes.get_or_insert_with(::std::collections::HashMap::new).insert(handle, host);
                        handle
                    }
                    Ok(Err(error)) => { __set_error(error.to_string()); 0 }
                    Err(_) => { __set_error("cerulion_node_init: panic caught by catch_unwind".into()); 0 }
                }
            }));
            result.unwrap_or_else(|_| { __set_error("cerulion_node_init: panic caught by catch_unwind".into()); 0 })
        }
        #[no_mangle]
        pub extern "C" fn cerulion_node_tick(handle: u64) -> i32 {
            let result = ::std::panic::catch_unwind(::std::panic::AssertUnwindSafe(|| {
                let mut nodes = match NODES.lock() { Ok(v) => v, Err(_) => { __set_error("mutex poisoned".into()); return 3; } };
                match nodes.as_mut().and_then(|v| v.get_mut(&handle)) {
                    Some(host) => match host.tick() { Ok(()) => 0, Err(error) => { __set_error(error.to_string()); 1 } },
                    None => { __set_error(format!("handle {handle} not found")); 4 }
                }
            }));
            result.unwrap_or_else(|_| { __set_error("cerulion_node_tick: panic caught by catch_unwind".into()); 2 })
        }
        #[no_mangle]
        pub extern "C" fn cerulion_node_shutdown(handle: u64) -> i32 {
            let result = ::std::panic::catch_unwind(::std::panic::AssertUnwindSafe(|| {
                let mut nodes = match NODES.lock() { Ok(v) => v, Err(_) => { __set_error("mutex poisoned".into()); return 3; } };
                match nodes.as_mut().and_then(|v| v.remove(&handle)) {
                    Some(mut host) => match host.shutdown() { Ok(()) => 0, Err(error) => { __set_error(error.to_string()); 1 } },
                    None => { __set_error(format!("handle {handle} not found")); 4 }
                }
            }));
            result.unwrap_or_else(|_| { __set_error("cerulion_node_shutdown: panic caught by catch_unwind".into()); 2 })
        }
    };
}

#[cfg(test)]
mod tests {
    use super::Host;
    use cerulion_core::graph::params::ParamValue;

    #[test]
    fn workspace_resolution_uses_explicit_then_node_ancestor_then_cwd() {
        let workspace = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../../examples/go2")
            .canonicalize()
            .unwrap();
        let explicit = workspace.parent().unwrap();
        assert_eq!(
            super::workspace_choice(Some(explicit), Some(&workspace)),
            Some(explicit)
        );
        assert_eq!(
            super::workspace_choice(Some(std::path::Path::new("")), Some(&workspace)),
            Some(workspace.as_path())
        );
        assert_eq!(super::workspace_choice(None, None), None);
        let node = workspace.join("nodes/dds_bridge");
        let paths = [node.to_str().unwrap()];
        assert_eq!(
            super::resolve_node_workspace(Some(&workspace), &[]).unwrap(),
            workspace
        );
        assert_eq!(
            super::resolve_node_workspace(None, &paths).unwrap(),
            workspace
        );
        assert_eq!(
            super::resolve_node_workspace(Some(std::path::Path::new("")), &paths).unwrap(),
            workspace
        );
        assert_eq!(
            super::resolve_node_workspace(None, &[]).unwrap(),
            std::env::current_dir().unwrap()
        );
    }

    const INFO: &[u8] =
        br#"{"inputs":[],"outputs":[{"name":"out","schema_hash":7}],"policy":{"period_ms":10}}"#;

    #[allow(unsafe_op_in_unsafe_fn)]
    mod abi_export_test {
        use super::INFO;

        crate::export_node! {
            module: "abi_value_test",
            sys_path: [],
            info: INFO
        }

        #[test]
        fn retained_tick_access_is_invalidated_on_drop_and_unwind() {
            use std::cell::{Cell, RefCell};
            use std::collections::HashMap;
            use std::rc::Rc;
            for unwind in [false, true] {
                let state = Rc::new(crate::HostTickShared {
                    publishers: Cell::new(std::ptr::dangling_mut::<()>()),
                    outputs: Rc::new(HashMap::new()),
                    schemas: Rc::new(
                        cerulion_core::dynamic::SchemaSet::from_schemas(Vec::new())
                            .unwrap()
                            .0,
                    ),
                    active: Cell::new(true),
                    loans: RefCell::new(Vec::new()),
                });
                let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                    let _guard = crate::TickAccessGuard(Rc::clone(&state));
                    if unwind {
                        panic!("tick access oracle");
                    }
                }));
                assert_eq!(result.is_err(), unwind);
                assert!(!state.active.get());
                assert!(state.publishers.get().is_null());
            }
        }

        #[test]
        fn exported_abi_version_carries_the_transport_kind() {
            assert_eq!(
                cerulion_abi_version(),
                cerulion_core::transport::TRANSPORT_KIND.cdylib_abi_version()
            );
        }

        #[test]
        fn exported_abi_version_reflects_the_local_transport_feature() {
            // A Python-node cdylib built with `--features
            // cerulion_pynode/local-transport` must tag its ABI value InProcess
            // so an in-process host accepts it; without the feature it must
            // tag CrossProcess, matching a generated Rust node's
            // `cerulion_core/local-transport` forwarding.
            use cerulion_core::transport::TransportKind;
            let expected = if cfg!(feature = "local-transport") {
                TransportKind::InProcess
            } else {
                TransportKind::CrossProcess
            };
            assert_eq!(
                cerulion_abi_version(),
                expected.cdylib_abi_version(),
                "the exported ABI tag must follow the build's transport kind"
            );
        }
    }

    #[test]
    fn declaration_matching_info_apart_from_schema_names_is_accepted() {
        let declaration = r#"{"inputs":[],"outputs":[{"name":"out","schema":"Point","schema_hash":7}],"policy":{"period_ms":10}}"#;
        assert_eq!(
            Host::validate_declaration_matches_info(INFO, declaration),
            Ok(())
        );
    }

    #[test]
    fn nul_terminated_info_is_accepted() {
        let info = [INFO, b"\0"].concat();
        let declaration = r#"{"inputs":[],"outputs":[{"name":"out","schema":"Point","schema_hash":7}],"policy":{"period_ms":10}}"#;
        assert_eq!(
            Host::validate_declaration_matches_info(&info, declaration),
            Ok(())
        );
    }

    #[test]
    fn changed_policy_is_reported_as_stale_metadata() {
        let declaration = r#"{"inputs":[],"outputs":[{"name":"out","schema":"Point","schema_hash":7}],"policy":{"period_ms":20}}"#;
        assert_eq!(
            Host::validate_declaration_matches_info(INFO, declaration),
            Err("node metadata is stale: compiled policy {\"period_ms\":10}, declaration {\"period_ms\":20}; run `cerulion node build`".to_string())
        );
    }

    #[test]
    fn key_missing_from_declaration_is_reported_as_absent() {
        let declaration =
            r#"{"inputs":[],"outputs":[{"name":"out","schema":"Point","schema_hash":7}]}"#;
        assert_eq!(
            Host::validate_declaration_matches_info(INFO, declaration),
            Err("node metadata is stale: compiled policy {\"period_ms\":10}, declaration absent; run `cerulion node build`".to_string())
        );
    }

    #[test]
    fn a_declaration_that_sets_publisher_for_every_output_is_refused() {
        let info = br#"{"inputs":[],"outputs":[{"name":"out","schema_hash":7}],"policy":{"period_ms":10},"publisher_for_every_output":true}"#;
        let declaration = r#"{"inputs":[],"outputs":[{"name":"out","schema":"Point","schema_hash":7}],"policy":{"period_ms":10},"publisher_for_every_output":true}"#;
        assert_eq!(
            Host::validate_declaration_matches_info(info, declaration),
            Err("`publisher_for_every_output` is set by the `#[cerulion_node]` macro and cannot appear in a Python node declaration".to_string())
        );
    }

    #[test]
    fn invalid_info_json_is_an_error() {
        assert!(Host::validate_declaration_matches_info(b"{", "{}")
            .unwrap_err()
            .starts_with("invalid node metadata"));
    }

    const PARAM_INFO: &[u8] = br#"{"inputs":[],"outputs":[],"policy":{"period_ms":10},"params":[{"name":"count","type":"u32","default":50,"min":1,"max":1000},{"name":"gain","type":"f64","default":1.5},{"name":"label","type":"String","default":"left"}]}"#;

    fn resolved(supplied: &str) -> Result<Vec<(String, ParamValue)>, String> {
        super::NodeParams::resolve(PARAM_INFO, supplied.as_bytes())
            .map(|params| params.values.into_iter().collect())
    }

    #[test]
    fn params_resolve_to_defaults_then_host_values_in_declaration_order() {
        let defaults = vec![
            ("count".to_string(), ParamValue::UInt(50)),
            ("gain".to_string(), ParamValue::Float(1.5)),
            ("label".to_string(), ParamValue::Str("left".into())),
        ];
        assert_eq!(resolved(""), Ok(defaults.clone()));
        assert_eq!(resolved("{}"), Ok(defaults));
        assert_eq!(
            resolved(r#"{"label":"right","count":7}"#),
            Ok(vec![
                ("count".to_string(), ParamValue::UInt(7)),
                ("gain".to_string(), ParamValue::Float(1.5)),
                ("label".to_string(), ParamValue::Str("right".into())),
            ])
        );
    }

    #[test]
    fn params_outside_the_declaration_are_refused_before_python_runs() {
        assert_eq!(
            resolved(r#"{"count":0}"#),
            Err("node 'Python node': param 'count' = 0 is outside [1, 1000]".to_string())
        );
        assert_eq!(
            resolved(r#"{"gain":2}"#),
            Err(
                "node 'Python node': param 'gain' expects f64, got integer 2; a float param \
                 takes a float value, for example 2.0"
                    .to_string()
            )
        );
        assert!(resolved(r#"{"gian":2.0}"#)
            .unwrap_err()
            .starts_with("node 'Python node': unknown param 'gian' (did you mean 'gain'?)"));
        assert!(resolved("[1]")
            .unwrap_err()
            .starts_with("invalid node params: "));
    }

    #[test]
    fn a_stale_param_declaration_is_reported_against_the_compiled_info() {
        let declaration = r#"{"inputs":[],"outputs":[],"policy":{"period_ms":10},"params":[{"name":"count","type":"u32","default":60,"min":1,"max":1000},{"name":"gain","type":"f64","default":1.5},{"name":"label","type":"String","default":"left"}]}"#;
        assert!(
            Host::validate_declaration_matches_info(PARAM_INFO, declaration)
                .unwrap_err()
                .starts_with("node metadata is stale: compiled params ")
        );
    }

    #[test]
    fn a_typed_failure_keeps_its_kind_and_an_untyped_one_has_none() {
        use cerulion_core::error::{NodeErrorKind, TransportError};
        let typed = super::HostError {
            kind: Some(NodeErrorKind::Fatal),
            reason: "FatalNodeError: map lost\n".into(),
        };
        match typed.into_transport("Python node") {
            TransportError::NodeFailed { kind, reason, .. } => {
                assert_eq!(
                    (kind, reason.as_str()),
                    (NodeErrorKind::Fatal, "FatalNodeError: map lost\n")
                )
            }
            other => panic!("typed failure became {other:?}"),
        }
        let untyped = super::HostError::from("RuntimeError: probe\n".to_string());
        match untyped.into_transport("Python node") {
            TransportError::NodeError { reason, .. } => assert_eq!(reason, "RuntimeError: probe\n"),
            other => panic!("untyped failure became {other:?}"),
        }
    }

    #[test]
    fn every_event_kind_round_trips_its_declared_name() {
        use super::EventKind;
        for kind in [
            EventKind::Backpressure,
            EventKind::ExpectWithin,
            EventKind::PromiseWithin,
            EventKind::Liveliness,
        ] {
            assert_eq!(EventKind::from_name(kind.name()), Some(kind));
        }
        assert_eq!(EventKind::from_name("deadline"), None);
    }
}
