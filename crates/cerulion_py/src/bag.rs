// SPDX-License-Identifier: AGPL-3.0-only
//! Native bag reading and writing for the Python binding.

use crate::errors::{map_bag_err, BagError};
use cerulion_bag::{
    AdviseCursor, BagCompleteness, BagReader, BagWriter, BagWriterConfig, ChunkCompression,
    CompressionErrorKind, FileSink, TopicSchema, WalkPosition, RESERVED_PREFIX,
};
use cerulion_core::WireHeader;
use pyo3::exceptions::{PyResourceWarning, PyRuntimeWarning, PyValueError};
use pyo3::prelude::*;
use pyo3::types::{PyBytes, PyString};
use std::cell::RefCell;
use std::collections::{BTreeMap, HashMap, HashSet};
use std::ffi::{CString, OsString};
use std::path::{Path, PathBuf};
use std::rc::Rc;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Mutex, MutexGuard};

/// The user messages of an unfinalized bag, read once at open and kept in
/// file order. The reader has no summary to answer `topics()` from and no
/// walk over such a bag, so the recovery scan is the only source.
struct RecoveredBag {
    /// Topic names in the order their first message appears.
    topics: Vec<String>,
    /// Per topic, the schema hash its first frame's wire header carries.
    schema_hashes: Vec<u64>,
    counts: Vec<u64>,
    messages: Vec<RecoveredMessage>,
}

struct RecoveredMessage {
    /// Index into [`RecoveredBag::topics`].
    topic: usize,
    log_time: u64,
    data: Vec<u8>,
}

struct OpenBag {
    reader: BagReader,
    recovered: Option<RecoveredBag>,
}

/// The bag a `Bag` and its iterators share; `close()` empties it for all.
type SharedBag = Rc<RefCell<Option<OpenBag>>>;

/// A bag reader. Record bytes are copied out of the read-only memory map;
/// `messages()` streams the data section, holding one walk position instead of
/// a span index, so its memory is independent of the record count. A bag that
/// did not end cleanly (opened with `allow_unfinalized`) holds its recovered
/// user messages in memory instead.
#[pyclass(unsendable, name = "Bag")]
pub struct PyBag {
    bag: SharedBag,
    completeness: &'static str,
}

enum Source {
    Walk {
        /// Topic per user channel, from the summary.
        topics: HashMap<u16, String>,
        /// The channels the topic filter selected; `None` selects every user
        /// channel.
        selected: Option<HashSet<u16>>,
        /// Where the walk resumes on the next record; `None` once the data
        /// section is consumed (or the walk failed).
        position: Option<WalkPosition>,
        /// This iterator's own advise-behind cursor: pages behind its walk are
        /// evicted as records are yielded.
        cursor: AdviseCursor,
    },
    Recovered {
        /// The topics (indices into `open.recovered.topics`) the filter selected.
        selected: Option<HashSet<usize>>,
        next: usize,
    },
}

#[pyclass(unsendable)]
pub struct BagRecordIter {
    bag: SharedBag,
    source: Source,
    /// The half-open `[start_ns, end_ns)` `log_time` window, applied before a
    /// record is copied; no `end_ns` leaves the upper end open.
    start_ns: u64,
    end_ns: Option<u64>,
    /// Set once `__next__` has raised for a closed bag; later calls stop.
    closure_reported: bool,
}

fn closed() -> PyErr {
    BagError::new_err("bag is closed")
}

/// Walk every user frame, evicting mapped pages behind the walk so a full
/// pass over a large bag does not stay resident. The terminal advise covers
/// a reserved or trace tail the walk skipped on its way to the end.
fn walk_user_frames(reader: &BagReader, mut visit: impl FnMut(u16)) -> PyResult<()> {
    let mut cursor = AdviseCursor::new();
    let mut walk = reader.user_frames().map_err(map_bag_err)?;
    while let Some((channel_id, _)) = walk.next_user_frame().map_err(map_bag_err)? {
        visit(channel_id);
        reader.advise_evict_behind_scoped(&mut cursor, walk.file_frontier());
    }
    reader.advise_evict_behind_scoped(&mut cursor, walk.file_frontier());
    Ok(())
}

/// Accept `str`, `bytes` or `os.PathLike`. A `bytes` path keeps its exact
/// filesystem bytes: it never round-trips through Unicode (this crate is
/// Unix-only, see `lib.rs`).
fn bag_path(path: &Bound<'_, PyAny>) -> PyResult<PathBuf> {
    let path = path.py().import("os")?.call_method1("fspath", (path,))?;
    if let Ok(bytes) = path.cast::<PyBytes>() {
        use std::os::unix::ffi::OsStrExt;
        return Ok(PathBuf::from(std::ffi::OsStr::from_bytes(bytes.as_bytes())));
    }
    path.cast::<PyString>()?.extract()
}

fn header_schema_hash(frame: &[u8]) -> u64 {
    frame
        .get(..8)
        .and_then(|bytes| bytes.try_into().ok())
        .map_or(0, u64::from_le_bytes)
}

/// Reader-side refusals (an unsupported wire header, a legacy upgrade cap, an
/// unsupported compression codec, or a decompressed byte budget hit) are errors
/// even with `allow_unfinalized`, never crash-recovery prefixes.
fn is_unrecoverable_reader_error(err: &cerulion_bag::BagError) -> bool {
    matches!(
        err,
        cerulion_bag::BagError::UnsupportedWireHeader { .. }
            | cerulion_bag::BagError::LegacyUpgrade { .. }
            | cerulion_bag::BagError::Compression {
                kind: CompressionErrorKind::LimitExceeded | CompressionErrorKind::Unsupported,
                ..
            }
    )
}

/// `open_torn` is the open-time scan having found corruption, which a clean
/// recovery pass does not erase. A channel or codec the reader cannot
/// interpret, or a reader budget limit, is an error here, not a short bag.
fn recover_user_messages(
    reader: &BagReader,
    open_torn: bool,
) -> PyResult<(RecoveredBag, &'static str)> {
    let (messages, verdict) = reader.recover_messages().map_err(map_bag_err)?;
    let completeness = match verdict {
        BagCompleteness::TornTail(e) if is_unrecoverable_reader_error(&e) => {
            return Err(map_bag_err(e));
        }
        BagCompleteness::TornTail(_) => "torn_tail",
        BagCompleteness::Finalized | BagCompleteness::TruncatedAtChunkBoundary if open_torn => {
            "torn_tail"
        }
        BagCompleteness::TruncatedAtChunkBoundary => "truncated_at_chunk_boundary",
        _ => {
            return Err(BagError::new_err(
                "the recovery scan and the open-time scan disagree about how the bag ended",
            ));
        }
    };
    let mut recovered = RecoveredBag {
        topics: Vec::new(),
        schema_hashes: Vec::new(),
        counts: Vec::new(),
        messages: Vec::new(),
    };
    let mut index: HashMap<String, usize> = HashMap::new();
    for message in messages {
        if message.topic.starts_with(RESERVED_PREFIX) {
            continue;
        }
        let topic = match index.get(&message.topic) {
            Some(&topic) => topic,
            None => {
                let topic = recovered.topics.len();
                recovered
                    .schema_hashes
                    .push(header_schema_hash(&message.data));
                recovered.counts.push(0);
                recovered.topics.push(message.topic.clone());
                index.insert(message.topic, topic);
                topic
            }
        };
        recovered.counts[topic] += 1;
        recovered.messages.push(RecoveredMessage {
            topic,
            log_time: message.log_time,
            data: message.data,
        });
    }
    Ok((recovered, completeness))
}

/// Open a bag, refusing one whose chunk CRCs or framing do not verify, one
/// that was never finalized, and one whose footer or summary does not
/// describe the file (an out-of-range `summary_start`, an unreadable
/// summary), so every later `topics()` or `messages()` call reads a bag that
/// was validated here.
///
/// With `allow_unfinalized`, a bag that ended at a record boundary
/// (`"truncated_at_chunk_boundary"`) or inside a record (`"torn_tail"`) opens
/// too, over the complete messages before the end: they are read into memory
/// once, and the bag has no summary, so `topics()` reports each topic's
/// first-frame schema hash and an empty schema name, and `metadata()` and
/// `attachments()` raise `BagError`.
#[pyfunction]
#[pyo3(signature = (path, *, allow_unfinalized=false))]
pub fn open_bag(path: &Bound<'_, PyAny>, allow_unfinalized: bool) -> PyResult<PyBag> {
    let reader = BagReader::open(bag_path(path)?).map_err(map_bag_err)?;
    let open_torn = match reader.completeness().map_err(map_bag_err)? {
        BagCompleteness::Finalized => {
            // The completeness gate checks the footer's fingerprint, not its
            // values: opening an as-recorded walk validates the footer's
            // summary offset and reports the bad value (it reads the footer
            // only and builds nothing, so a 32-byte-header bag pays no
            // upgrade here), and the channel table read validates the summary
            // itself.
            reader.user_frames_as_recorded().map_err(map_bag_err)?;
            reader.channels().map_err(map_bag_err)?;
            return Ok(PyBag {
                bag: Rc::new(RefCell::new(Some(OpenBag {
                    reader,
                    recovered: None,
                }))),
                completeness: "finalized",
            });
        }
        BagCompleteness::TornTail(e) if !allow_unfinalized || is_unrecoverable_reader_error(&e) => {
            return Err(map_bag_err(e));
        }
        BagCompleteness::TornTail(_) => true,
        BagCompleteness::TruncatedAtChunkBoundary if allow_unfinalized => false,
        _ => {
            return Err(BagError::new_err(
                "bag is not finalized: the recording ended without its summary",
            ));
        }
    };
    // An empty or foreign file also scans as a torn tail: refuse what never
    // was an MCAP bag.
    if !reader.bytes().starts_with(&cerulion_bag::record::MAGIC) {
        return Err(BagError::new_err(
            "not an MCAP bag: the leading magic is missing",
        ));
    }
    let (recovered, completeness) = recover_user_messages(&reader, open_torn)?;
    Ok(PyBag {
        bag: Rc::new(RefCell::new(Some(OpenBag {
            reader,
            recovered: Some(recovered),
        }))),
        completeness,
    })
}

fn log_time_window(start_ns: Option<u64>, end_ns: Option<u64>) -> PyResult<(u64, Option<u64>)> {
    let start = start_ns.unwrap_or(0);
    if let Some(end) = end_ns.filter(|&end| start > end) {
        return Err(PyValueError::new_err(format!(
            "start_ns {start} is after end_ns {end}"
        )));
    }
    Ok((start, end_ns))
}

#[pymethods]
impl PyBag {
    /// How the bag's data ended: `"finalized"`, `"truncated_at_chunk_boundary"`
    /// (the recorder stopped at a record boundary, without its summary) or
    /// `"torn_tail"` (it stopped inside a record or on a bad chunk CRC).
    #[getter]
    fn completeness(&self) -> &'static str {
        self.completeness
    }

    /// User channels in bag order with their per-channel counts, read from the
    /// summary's Statistics; a bag without that record is counted by one walk.
    fn topics(&self) -> PyResult<Vec<(String, String, u64, u64)>> {
        let guard = self.bag.borrow();
        let open = guard.as_ref().ok_or_else(closed)?;
        if let Some(recovered) = &open.recovered {
            return Ok(recovered
                .topics
                .iter()
                .zip(&recovered.schema_hashes)
                .zip(&recovered.counts)
                .map(|((topic, hash), count)| (topic.clone(), String::new(), *hash, *count))
                .collect());
        }
        let reader = &open.reader;
        let channels = reader.channels().map_err(map_bag_err)?;
        let counts: HashMap<u16, u64> =
            match reader.channel_message_counts().map_err(map_bag_err)? {
                Some(stats) => stats.into_iter().collect(),
                None => {
                    let mut counts = HashMap::new();
                    walk_user_frames(reader, |channel_id| {
                        *counts.entry(channel_id).or_default() += 1;
                    })?;
                    counts
                }
            };
        let topics = channels
            .into_iter()
            .filter(|channel| !channel.topic.starts_with(RESERVED_PREFIX))
            .map(|channel| {
                (
                    channel.topic,
                    channel.schema_name,
                    channel.descriptor.map(|d| d.schema_hash).unwrap_or(0),
                    counts.get(&channel.id).copied().unwrap_or(0),
                )
            })
            .collect::<Vec<_>>();
        Ok(topics)
    }

    /// `(topic, record bytes, log_time_ns)` for every user message in file
    /// order, restricted to `topics` and to the half-open `[start_ns, end_ns)`
    /// window of the MCAP `log_time`. Messages outside the filter are skipped
    /// without being copied.
    #[pyo3(signature = (topics=None, start_ns=None, end_ns=None))]
    fn messages(
        &self,
        topics: Option<Vec<String>>,
        start_ns: Option<u64>,
        end_ns: Option<u64>,
    ) -> PyResult<BagRecordIter> {
        let (start_ns, end_ns) = log_time_window(start_ns, end_ns)?;
        let guard = self.bag.borrow();
        let open = guard.as_ref().ok_or_else(closed)?;
        let unknown = |name: &str| PyValueError::new_err(format!("unknown topic {name:?}"));
        let source = if let Some(recovered) = &open.recovered {
            let selected = topics
                .map(|names| {
                    names
                        .iter()
                        .map(|name| {
                            recovered
                                .topics
                                .iter()
                                .position(|topic| topic == name)
                                .ok_or_else(|| unknown(name))
                        })
                        .collect::<PyResult<HashSet<usize>>>()
                })
                .transpose()?;
            Source::Recovered { selected, next: 0 }
        } else {
            let reader = &open.reader;
            let user_channels: HashMap<u16, String> = reader
                .channels()
                .map_err(map_bag_err)?
                .into_iter()
                .filter(|channel| !channel.topic.starts_with(RESERVED_PREFIX))
                .map(|channel| (channel.id, channel.topic))
                .collect();
            let selected = topics
                .map(|names| {
                    let mut selected = HashSet::new();
                    for name in names {
                        let mut ids = user_channels
                            .iter()
                            .filter(|(_, topic)| **topic == name)
                            .map(|(id, _)| *id)
                            .peekable();
                        if ids.peek().is_none() {
                            return Err(unknown(&name));
                        }
                        selected.extend(ids);
                    }
                    Ok(selected)
                })
                .transpose()?;
            Source::Walk {
                topics: user_channels,
                selected,
                position: Some(reader.user_frames().map_err(map_bag_err)?.into_position()),
                cursor: AdviseCursor::new(),
            }
        };
        Ok(BagRecordIter {
            bag: Rc::clone(&self.bag),
            source,
            start_ns,
            end_ns,
            closure_reported: false,
        })
    }

    /// Every MCAP Metadata record as `(name, {key: value})` in file order,
    /// read from the data section, so a finalized bag that omits the optional
    /// summary indexes still lists them. Raises `BagError` for a bag that did
    /// not end cleanly.
    fn metadata(&self) -> PyResult<Vec<(String, BTreeMap<String, String>)>> {
        let guard = self.bag.borrow();
        let open = guard.as_ref().ok_or_else(closed)?;
        if open.recovered.is_some() {
            return Err(no_summary("metadata"));
        }
        let (_, metadata) = open
            .reader
            .data_section_attachments_and_metadata()
            .map_err(map_bag_err)?;
        Ok(metadata
            .into_iter()
            .map(|record| (record.name, record.metadata))
            .collect())
    }

    /// Every attachment as `(name, media_type, data)` in file order, read from
    /// the data section, so a finalized bag that omits the optional summary
    /// indexes still lists them. Raises `BagError` for a bag that did not end
    /// cleanly.
    fn attachments<'py>(
        &self,
        py: Python<'py>,
    ) -> PyResult<Vec<(String, String, Bound<'py, PyBytes>)>> {
        let guard = self.bag.borrow();
        let open = guard.as_ref().ok_or_else(closed)?;
        if open.recovered.is_some() {
            return Err(no_summary("attachments"));
        }
        let (attachments, _) = open
            .reader
            .data_section_attachments_and_metadata()
            .map_err(map_bag_err)?;
        Ok(attachments
            .into_iter()
            .map(|attachment| {
                (
                    attachment.name,
                    attachment.media_type,
                    PyBytes::new(py, &attachment.data),
                )
            })
            .collect())
    }

    /// Unmap the bag. Iterators from `messages()` raise `BagError` afterwards;
    /// records already yielded stay valid.
    fn close(&mut self) {
        self.bag.borrow_mut().take();
    }
}

fn no_summary(what: &str) -> PyErr {
    BagError::new_err(format!(
        "bag has no summary, so its {what} are not indexed: the recording did not end cleanly"
    ))
}

#[pymethods]
impl BagRecordIter {
    fn __iter__(slf: Py<Self>) -> Py<Self> {
        slf
    }

    /// Resume the walk, copy the next selected record out of the map, suspend
    /// the walk again and evict the pages behind it. The copy happens before
    /// the advise, so a yielded record never depends on a mapped page.
    fn __next__<'py>(
        &mut self,
        py: Python<'py>,
    ) -> PyResult<Option<(String, Bound<'py, PyBytes>, u64)>> {
        if self.closure_reported {
            return Ok(None);
        }
        let guard = self.bag.borrow();
        let Some(open) = guard.as_ref() else {
            self.source = Source::Walk {
                topics: HashMap::new(),
                selected: None,
                position: None,
                cursor: AdviseCursor::new(),
            };
            self.closure_reported = true;
            return Err(closed());
        };
        let (start_ns, end_ns) = (self.start_ns, self.end_ns);
        let in_window = |log_time: u64| log_time >= start_ns && end_ns.is_none_or(|e| log_time < e);
        match &mut self.source {
            Source::Walk {
                topics,
                selected,
                position,
                cursor,
            } => {
                let reader = &open.reader;
                let Some(saved) = position.take() else {
                    return Ok(None);
                };
                let mut walk = reader.resume_user_frames(saved).map_err(map_bag_err)?;
                loop {
                    let Some((channel_id, span)) = walk.next_user_frame().map_err(map_bag_err)?
                    else {
                        reader.advise_evict_behind_scoped(cursor, walk.file_frontier());
                        return Ok(None);
                    };
                    let log_time = walk.last_log_time();
                    if selected
                        .as_ref()
                        .is_some_and(|selected| !selected.contains(&channel_id))
                        || !in_window(log_time)
                    {
                        reader.advise_evict_behind_scoped(cursor, walk.file_frontier());
                        continue;
                    }
                    let record = PyBytes::new(py, reader.frame(&span));
                    reader.advise_evict_behind_scoped(cursor, walk.file_frontier());
                    let topic = topics.get(&channel_id).cloned().unwrap_or_default();
                    *position = Some(walk.into_position());
                    return Ok(Some((topic, record, log_time)));
                }
            }
            Source::Recovered { selected, next } => {
                let Some(recovered) = open.recovered.as_ref() else {
                    return Ok(None);
                };
                while let Some(message) = recovered.messages.get(*next) {
                    *next += 1;
                    if selected
                        .as_ref()
                        .is_some_and(|selected| !selected.contains(&message.topic))
                        || !in_window(message.log_time)
                    {
                        continue;
                    }
                    return Ok(Some((
                        recovered.topics[message.topic].clone(),
                        PyBytes::new(py, &message.data),
                        message.log_time,
                    )));
                }
                Ok(None)
            }
        }
    }
}

struct StagedReplace {
    temp: PathBuf,
    dest: PathBuf,
}

struct OpenWriter {
    writer: BagWriter<FileSink>,
    path: PathBuf,
    staged: Option<StagedReplace>,
    /// The topics the caller registered, with the channel and schema hash a
    /// frame written to them must carry. The reserved `__cerulion/` channels
    /// the writer owns are not here, so no frame reaches them.
    topics: HashMap<String, RegisteredTopic>,
}

/// A bag being written. `finalize()` closes it with its summary; `abandon()`
/// closes it without one and leaves the file as written so far (or removes the
/// staged sibling file when `overwrite=True`, leaving the destination intact).
/// Dropped without `finalize()` or `abandon()`, it runs a best-effort finalize
/// and emits a Python warning.
#[pyclass(name = "BagWriter")]
pub struct PyBagWriter {
    state: Mutex<Option<OpenWriter>>,
}

impl PyBagWriter {
    fn lock_state(&self) -> MutexGuard<'_, Option<OpenWriter>> {
        self.state
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner())
    }
}

fn finalize_on_drop(mut open: OpenWriter) -> Result<PathBuf, (PathBuf, String)> {
    let recovery_path = open
        .staged
        .as_ref()
        .map(|s| s.temp.clone())
        .unwrap_or_else(|| open.path.clone());
    let flush_err = open.writer.flush_chunk().err();
    if let Err(err) = open.writer.finalize() {
        let reported = flush_err.unwrap_or(err);
        return Err((recovery_path, reported.to_string()));
    }
    if let Some(staged) = open.staged {
        if let Err(err) = std::fs::rename(&staged.temp, &staged.dest) {
            return Err((staged.temp, err.to_string()));
        }
        return Ok(staged.dest);
    }
    Ok(open.path)
}

fn emit_drop_warning(is_failure: bool, text: &str) {
    let warned = Python::try_attach(|py| {
        let Ok(c_text) = CString::new(text.replace('\0', "")) else {
            return false;
        };
        let result = if is_failure {
            PyErr::warn(py, &py.get_type::<PyRuntimeWarning>(), &c_text, 1)
        } else {
            PyErr::warn(py, &py.get_type::<PyResourceWarning>(), &c_text, 1)
        };
        result.is_ok()
    })
    .unwrap_or(false);
    if !warned {
        #[allow(clippy::print_stderr)]
        // Required fallback when Python warnings fail (for example -W error) or are unavailable at shutdown.
        {
            eprintln!("{text}");
        }
    }
}

impl Drop for PyBagWriter {
    fn drop(&mut self) {
        let Some(open) = self
            .state
            .get_mut()
            .unwrap_or_else(|poisoned| poisoned.into_inner())
            .take()
        else {
            return;
        };
        let _ = std::panic::catch_unwind(std::panic::AssertUnwindSafe(
            move || match finalize_on_drop(open) {
                Ok(path) => {
                    let msg = format!(
                        "cerulion: bag writer for {} was not finalized; finalized it on drop. \
                         Use \"with\" or call finalize().",
                        path.display()
                    );
                    emit_drop_warning(false, &msg);
                }
                Err((path, err)) => {
                    let msg = format!(
                        "cerulion: bag writer for {} was dropped without finalize and finalizing \
                         failed ({err}); the bag may be incomplete. Open it with \
                         allow_unfinalized=True to recover.",
                        path.display()
                    );
                    emit_drop_warning(true, &msg);
                }
            },
        ));
    }
}

static STAGED_TMP_COUNTER: AtomicU64 = AtomicU64::new(0);

fn staged_temp_path(dest: &Path, seq: u64) -> PyResult<PathBuf> {
    let file_name = dest
        .file_name()
        .ok_or_else(|| BagError::new_err("destination bag path has no file name"))?;
    let parent = match dest.parent() {
        Some(p) if !p.as_os_str().is_empty() => p,
        _ => Path::new("."),
    };
    let mut name = OsString::from(".");
    name.push(file_name);
    name.push(format!(".cerulion-tmp-{}-{seq}", std::process::id()));
    Ok(parent.join(name))
}

fn create_staged_writer(
    dest: PathBuf,
    config: BagWriterConfig,
    topics: &[TopicSchema],
) -> PyResult<(BagWriter<FileSink>, StagedReplace)> {
    if dest.is_dir() {
        return Err(BagError::new_err(format!(
            "cannot overwrite directory {}",
            dest.display()
        )));
    }
    for _ in 0..64 {
        let seq = STAGED_TMP_COUNTER.fetch_add(1, Ordering::Relaxed);
        let temp = staged_temp_path(&dest, seq)?;
        match BagWriter::create_new(&temp, config.clone(), topics) {
            Ok(writer) => return Ok((writer, StagedReplace { temp, dest })),
            Err(cerulion_bag::BagError::Io(ref io_err))
                if io_err.kind() == std::io::ErrorKind::AlreadyExists =>
            {
                continue;
            }
            Err(err) => return Err(map_bag_err(err)),
        }
    }
    Err(BagError::new_err(
        "could not allocate a unique temporary file beside the destination bag",
    ))
}

#[derive(Clone, Copy)]
struct RegisteredTopic {
    channel_id: u16,
    schema_hash: u64,
}

fn writer_closed() -> PyErr {
    BagError::new_err("bag writer is finalized or abandoned")
}

fn topic_schema(
    topic: String,
    schema_name: String,
    schema_hash: u64,
    wire_fixed_size: u32,
) -> TopicSchema {
    TopicSchema {
        topic,
        schema_name,
        schema_hash,
        wire_fixed_size,
    }
}

/// Create the bag at `path` with `topics` registered up front, each as
/// `(topic, schema_name, schema_hash, wire_fixed_size)`. `compression` is
/// `None` (uncompressed chunks) or `"zstd"` at `zstd_level` (default 3).
/// Refuses an existing path by default (`overwrite=False`); with
/// `overwrite=True`, writes to a separate sibling file and replaces `path`
/// atomically on `finalize()`.
#[pyfunction]
#[pyo3(signature = (path, topics, chunk_max_bytes=None, compression=None, zstd_level=None, overwrite=false))]
pub fn create_bag(
    path: &Bound<'_, PyAny>,
    topics: Vec<(String, String, u64, u32)>,
    chunk_max_bytes: Option<usize>,
    compression: Option<&str>,
    zstd_level: Option<i32>,
    overwrite: bool,
) -> PyResult<PyBagWriter> {
    let mut config = BagWriterConfig::default();
    if let Some(bytes) = chunk_max_bytes {
        config.chunk_max_bytes = bytes;
    }
    config.compression = match (compression, zstd_level) {
        (None, None) => ChunkCompression::None,
        (None, Some(_)) => {
            return Err(PyValueError::new_err(
                "zstd_level needs compression=\"zstd\"",
            ))
        }
        (Some("zstd"), None) => ChunkCompression::zstd_default(),
        (Some("zstd"), Some(level)) => ChunkCompression::Zstd { level },
        (Some(other), _) => {
            return Err(PyValueError::new_err(format!(
                "unknown compression {other:?}: use None or \"zstd\""
            )))
        }
    };
    let topics: Vec<TopicSchema> = topics
        .into_iter()
        .map(|(topic, name, hash, size)| topic_schema(topic, name, hash, size))
        .collect();
    let dest = bag_path(path)?;
    let (writer, staged) = if overwrite {
        let (writer, staged) = create_staged_writer(dest.clone(), config, &topics)?;
        (writer, Some(staged))
    } else {
        (
            BagWriter::create_new(&dest, config, &topics).map_err(map_bag_err)?,
            None,
        )
    };
    let registered = topics
        .iter()
        .filter_map(|topic| {
            let channel_id = writer.channel_id(&topic.topic)?;
            Some((
                topic.topic.clone(),
                RegisteredTopic {
                    channel_id,
                    schema_hash: topic.schema_hash,
                },
            ))
        })
        .collect();
    Ok(PyBagWriter {
        state: Mutex::new(Some(OpenWriter {
            writer,
            path: dest,
            staged,
            topics: registered,
        })),
    })
}

#[pymethods]
impl PyBagWriter {
    /// `True` once the writer is finalized or abandoned.
    #[getter]
    fn closed(&self) -> bool {
        self.lock_state().is_none()
    }

    /// The `(topic, schema_name, schema_hash, wire_fixed_size)` a user topic
    /// is registered with, or `None` when the topic is not registered.
    fn _registered_topic_schema(
        &self,
        topic: String,
    ) -> PyResult<Option<(String, String, u64, u32)>> {
        let guard = self.lock_state();
        let open = guard.as_ref().ok_or_else(writer_closed)?;
        Ok(open
            .writer
            .registered_topics()
            .into_iter()
            .find(|t| t.topic == topic)
            .map(|t| (t.topic, t.schema_name, t.schema_hash, t.wire_fixed_size)))
    }

    /// Register a topic after creation; returns its channel id. A reserved
    /// `__cerulion/` topic or one already registered raises `BagError`.
    fn register_topic(
        &self,
        topic: String,
        schema_name: String,
        schema_hash: u64,
        wire_fixed_size: u32,
    ) -> PyResult<u16> {
        let mut guard = self.lock_state();
        let open = guard.as_mut().ok_or_else(writer_closed)?;
        let channel_id = open
            .writer
            .register_topic(&topic_schema(
                topic.clone(),
                schema_name,
                schema_hash,
                wire_fixed_size,
            ))
            .map_err(map_bag_err)?;
        open.topics.insert(
            topic,
            RegisteredTopic {
                channel_id,
                schema_hash,
            },
        );
        Ok(channel_id)
    }

    /// Record one complete wire frame on a topic the caller registered. The
    /// frame's length and wire header are validated, and its `schema_hash`
    /// must equal the one the topic was registered with; a reserved
    /// `__cerulion/` topic or an unregistered one raises `BagError`.
    /// `sequence` and `publish_time_ns` default to the header's, and
    /// `log_time_ns` to `publish_time_ns`. No clock is read.
    #[pyo3(signature = (topic, frame, *, sequence=None, log_time_ns=None, publish_time_ns=None))]
    fn write_message(
        &self,
        topic: &str,
        frame: &Bound<'_, PyBytes>,
        sequence: Option<u32>,
        log_time_ns: Option<u64>,
        publish_time_ns: Option<u64>,
    ) -> PyResult<()> {
        let frame = frame.as_bytes();
        let header = WireHeader::read_from_buf(frame).ok_or_else(|| {
            BagError::new_err(format!(
                "frame is {} bytes, shorter than the {}-byte wire header",
                frame.len(),
                WireHeader::SIZE
            ))
        })?;
        let total_size = header.total_size;
        if total_size as usize != frame.len() {
            return Err(BagError::new_err(format!(
                "frame total_size={total_size} does not match frame length {}",
                frame.len()
            )));
        }
        let publish_time = publish_time_ns.unwrap_or(header.timestamp_ns);
        let mut guard = self.lock_state();
        let open = guard.as_mut().ok_or_else(writer_closed)?;
        let registered = match open.topics.get(topic) {
            Some(registered) => *registered,
            None if topic.starts_with(RESERVED_PREFIX) => {
                return Err(BagError::new_err(format!(
                    "topic {topic:?} is reserved: the `__cerulion/` channels belong to the writer"
                )));
            }
            None => {
                return Err(BagError::new_err(format!(
                    "topic {topic:?} is not registered: register it before writing to it"
                )));
            }
        };
        if header.schema_hash != registered.schema_hash {
            return Err(BagError::new_err(format!(
                "frame schema_hash 0x{:016x} does not match topic {topic:?}, registered with \
                 schema_hash 0x{:016x}",
                header.schema_hash, registered.schema_hash
            )));
        }
        open.writer
            .write_message(
                registered.channel_id,
                sequence.unwrap_or(header.sequence),
                log_time_ns.unwrap_or(publish_time),
                publish_time,
                &[frame],
            )
            .map_err(map_bag_err)
    }

    /// Write an MCAP Metadata record.
    fn write_metadata(&self, name: &str, values: BTreeMap<String, String>) -> PyResult<()> {
        let mut guard = self.lock_state();
        let open = guard.as_mut().ok_or_else(writer_closed)?;
        open.writer
            .write_metadata(name, &values)
            .map_err(map_bag_err)
    }

    /// Write an attachment. Both times default to 0: no clock is read.
    #[pyo3(signature = (name, media_type, data, *, log_time_ns=0, create_time_ns=0))]
    fn write_attachment(
        &self,
        name: &str,
        media_type: &str,
        data: &Bound<'_, PyBytes>,
        log_time_ns: u64,
        create_time_ns: u64,
    ) -> PyResult<()> {
        let mut guard = self.lock_state();
        let open = guard.as_mut().ok_or_else(writer_closed)?;
        open.writer
            .write_attachment(
                name,
                media_type,
                log_time_ns,
                create_time_ns,
                data.as_bytes(),
            )
            .map_err(map_bag_err)
    }

    /// End the open chunk now, so everything written so far survives a crash.
    fn flush(&self) -> PyResult<()> {
        let mut guard = self.lock_state();
        let open = guard.as_mut().ok_or_else(writer_closed)?;
        open.writer.flush_chunk().map_err(map_bag_err)
    }

    /// Write the summary and footer and close the file. A writer is finalized
    /// once; a failure here leaves it closed.
    fn finalize(&self) -> PyResult<()> {
        let open = self.lock_state().take().ok_or_else(writer_closed)?;
        if let Err(err) = open.writer.finalize() {
            if let Some(staged) = open.staged {
                let _ = std::fs::remove_file(&staged.temp);
            }
            return Err(map_bag_err(err));
        }
        if let Some(staged) = open.staged {
            if let Err(err) = std::fs::rename(&staged.temp, &staged.dest) {
                let _ = std::fs::remove_file(&staged.temp);
                return Err(map_bag_err(err.into()));
            }
        }
        Ok(())
    }

    /// Close the file without a summary, keeping the bytes written so far (a
    /// bag that opens with `allow_unfinalized`), or removing the staged file
    /// when `overwrite=True` so any existing destination stays untouched. A
    /// closed writer is left alone.
    fn abandon(&self) {
        if let Some(open) = self.lock_state().take() {
            open.writer.abandon();
            if let Some(staged) = open.staged {
                let _ = std::fs::remove_file(&staged.temp);
            }
        }
    }

    fn __enter__(slf: Py<Self>) -> Py<Self> {
        slf
    }

    fn __exit__(
        &self,
        exc_type: Option<&Bound<'_, PyAny>>,
        _exc: Option<&Bound<'_, PyAny>>,
        _tb: Option<&Bound<'_, PyAny>>,
    ) -> PyResult<bool> {
        if !self.closed() {
            if exc_type.is_none() {
                self.finalize()?;
            } else {
                self.abandon();
            }
        }
        Ok(false)
    }
}
