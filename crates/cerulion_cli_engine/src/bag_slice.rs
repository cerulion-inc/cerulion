// SPDX-License-Identifier: AGPL-3.0-only
//! `cerulion bag slice` -- extract a time- and topic-filtered slice of an MCAP
//! bag into a new, self-describing `.mcap` file.
//!
//! The input bag is never modified. Output is written to an exclusively claimed
//! sibling scratch file (`create_new`) through its open file descriptor
//! (`FileSink::from_file`) and published atomically with no-clobber semantics.

use std::collections::{BTreeMap, BTreeSet};
use std::path::{Path, PathBuf};

pub use cerulion_bag::ChunkCompression;
use cerulion_bag::{
    BagChannel, BagReader, BagWriter, BagWriterConfig, ChannelProvisioning, FileSink, TopicSchema,
    DESCRIPTOR_VERSION, FRAME_PRODUCERS_TOPIC, RESERVED_PREFIX, SCHEMA_ENCODING,
};
use cerulion_core::trace::bag::HASH_RECIPE;

use crate::error::{CliError, CliResult};

/// The MCAP Header `library` string written into sliced bags.
pub const SLICE_LIBRARY: &str = "cerulion_bag_slice";

/// Prefix for sibling scratch files claimed during slicing.
const SCRATCH_PREFIX: &str = ".slicing.";

/// Maximum retries when claiming a unique sibling scratch filename.
const SCRATCH_CLAIM_ATTEMPTS: u32 = 16;

/// Options for [`bag_slice`].
#[derive(Debug, Clone, Default)]
pub struct SliceOptions {
    /// Inclusive lower bound on message `log_time` (nanoseconds). `None` keeps
    /// messages from the start of the bag.
    pub t0: Option<u64>,
    /// Inclusive upper bound on message `log_time` (nanoseconds). `None` keeps
    /// messages through the end of the bag.
    pub t1: Option<u64>,
    /// Optional allowlist of user topics to keep. Empty keeps every user topic
    /// in the input bag.
    pub topics: Vec<String>,
    /// Output chunk compression. `None` preserves the input bag's detected
    /// compression mode.
    pub compression: Option<ChunkCompression>,
}

/// Summary of a completed [`bag_slice`] operation.
#[derive(Debug, Clone)]
pub struct SliceReport {
    /// Input bag path (never modified).
    pub input: PathBuf,
    /// Output sliced bag path.
    pub output: PathBuf,
    /// Total messages written to the sliced bag (user + kept reserved).
    pub messages_written: u64,
    /// Total messages filtered out from the input bag.
    pub messages_skipped: u64,
    /// User topics included in the sliced bag (sorted).
    pub topics_kept: Vec<String>,
    /// Number of MCAP attachments copied verbatim.
    pub attachments_copied: usize,
    /// Number of MCAP metadata records copied verbatim.
    pub metadata_copied: usize,
    /// Effective output chunk compression.
    pub compression: ChunkCompression,
    /// Final size of the output file on disk in bytes.
    pub output_bytes: u64,
    /// Inclusive lower time bound applied, if any.
    pub t0: Option<u64>,
    /// Inclusive upper time bound applied, if any.
    pub t1: Option<u64>,
}

/// Extract messages matching `[opts.t0, opts.t1]` and `opts.topics` from
/// `input` into a new finalized `.mcap` file at `output`.
///
/// Preserves schemas, filtered user channels (including provisioning metadata),
/// all attachments (including `__cerulion/schemas.json` and `graph.yaml`), and
/// all MCAP metadata records. Handles both uncompressed and Zstd-compressed
/// input bags.
pub fn bag_slice(input: &Path, output: &Path, opts: &SliceOptions) -> CliResult<SliceReport> {
    if let (Some(lo), Some(hi)) = (opts.t0, opts.t1) {
        if lo > hi {
            return Err(CliError::Validation(format!(
                "bag slice: --t0 ({lo}) must be less than or equal to --t1 ({hi})"
            )));
        }
    }

    if !input.exists() {
        return Err(CliError::Validation(format!(
            "bag slice: input bag '{}' does not exist",
            input.display()
        )));
    }

    if same_file(input, output) {
        return Err(CliError::Validation(format!(
            "bag slice: output '{}' resolves to the input bag; refusing to overwrite the input. \
             Pass -o with a different path.",
            output.display()
        )));
    }

    if output.exists() {
        return Err(CliError::Validation(format!(
            "bag slice: output '{}' already exists; refusing to overwrite it. Pass -o with a \
             path that does not exist.",
            output.display()
        )));
    }

    let reader = BagReader::open(input)
        .map_err(|e| CliError::Validation(format!("bag slice: cannot open input bag: {e}")))?;

    if !reader.has_readable_footer() {
        let how = match reader.completeness() {
            Ok(c) => format!("{c:?}"),
            Err(e) => format!("unreadable ({e})"),
        };
        return Err(CliError::Validation(format!(
            "bag slice: bag '{}' is not finalized ({how}); cannot slice a bag without a readable \
             summary footer.",
            input.display()
        )));
    }

    let channels = reader.channels().map_err(|e| {
        CliError::Validation(format!(
            "bag slice: cannot read channel table of '{}': {e}",
            input.display()
        ))
    })?;
    let (attachments, metadata_records) =
        reader
            .data_section_attachments_and_metadata()
            .map_err(|e| {
                CliError::Validation(format!(
                    "bag slice: cannot read attachments and metadata of '{}': {e}",
                    input.display()
                ))
            })?;

    let (kept_channels, kept_topic_set) = select_user_channels(&channels, &opts.topics)?;
    let topics = build_topic_schemas(&kept_channels)?;
    let provisioning: BTreeMap<String, ChannelProvisioning> = kept_channels
        .iter()
        .filter(|c| !c.provisioning.is_empty())
        .map(|c| (c.topic.clone(), c.provisioning))
        .collect();

    let compression = match opts.compression {
        Some(c) => c,
        None => reader.detected_chunk_compression().map_err(|e| {
            CliError::Validation(format!(
                "bag slice: cannot inspect chunk compression of '{}': {e}",
                input.display()
            ))
        })?,
    };

    let scratch = ScratchFile::claim(output)?;
    let write_outcome = write_sliced_contents(
        &reader,
        input,
        &scratch,
        &topics,
        provisioning,
        &kept_topic_set,
        &attachments,
        &metadata_records,
        opts.t0,
        opts.t1,
        compression,
    );

    let (messages_written, messages_skipped) = match write_outcome {
        Ok(counts) => {
            scratch.adopt_permissions_of(&reader);
            install_no_clobber(&scratch, output)?;
            counts
        }
        Err(e) => {
            scratch.remove_if_ours();
            return Err(e);
        }
    };

    let output_bytes = std::fs::metadata(output).map(|m| m.len()).unwrap_or(0);
    let topics_kept: Vec<String> = kept_topic_set.into_iter().collect();

    Ok(SliceReport {
        input: input.to_path_buf(),
        output: output.to_path_buf(),
        messages_written,
        messages_skipped,
        topics_kept,
        attachments_copied: attachments.len(),
        metadata_copied: metadata_records.len(),
        compression,
        output_bytes,
        t0: opts.t0,
        t1: opts.t1,
    })
}

/// Render a human-readable summary of a completed slice.
pub fn render_slice_summary(report: &SliceReport) -> String {
    let comp_label = match report.compression {
        ChunkCompression::None => "none",
        ChunkCompression::Zstd { .. } => "zstd",
    };
    let mut out = String::new();
    out.push_str(&format!(
        "Sliced bag written to {} ({} bytes, compression: {comp_label})\n",
        report.output.display(),
        report.output_bytes
    ));
    out.push_str(&format!(
        "  messages: {} written, {} skipped\n",
        report.messages_written, report.messages_skipped
    ));
    out.push_str(&format!(
        "  topics ({}): {}\n",
        report.topics_kept.len(),
        if report.topics_kept.is_empty() {
            "(none)".to_string()
        } else {
            report.topics_kept.join(", ")
        }
    ));
    out.push_str(&format!(
        "  preserved: {} attachment(s), {} metadata record(s)\n",
        report.attachments_copied, report.metadata_copied
    ));
    out.push_str(&format!(
        "  source '{}' is unchanged.\n",
        report.input.display()
    ));
    out
}

fn in_time_window(log_time: u64, t0: Option<u64>, t1: Option<u64>) -> bool {
    t0.is_none_or(|lo| log_time >= lo) && t1.is_none_or(|hi| log_time <= hi)
}

fn select_user_channels<'a>(
    channels: &'a [BagChannel],
    requested: &[String],
) -> CliResult<(Vec<&'a BagChannel>, BTreeSet<String>)> {
    let user_channels: Vec<&BagChannel> = channels
        .iter()
        .filter(|c| !c.topic.starts_with(RESERVED_PREFIX))
        .collect();
    let available: BTreeSet<&str> = user_channels.iter().map(|c| c.topic.as_str()).collect();

    if requested.is_empty() {
        let kept_set: BTreeSet<String> = user_channels.iter().map(|c| c.topic.clone()).collect();
        return Ok((user_channels, kept_set));
    }

    let mut wanted: BTreeSet<String> = BTreeSet::new();
    let mut missing: Vec<String> = Vec::new();
    for raw in requested {
        let topic = raw.trim();
        if topic.is_empty() {
            return Err(CliError::Validation(
                "bag slice: --topics received an empty topic name".to_string(),
            ));
        }
        if topic.starts_with(RESERVED_PREFIX) {
            return Err(CliError::Validation(format!(
                "bag slice: topic '{topic}' uses the reserved '{RESERVED_PREFIX}' prefix; \
                 specify only user topics in --topics"
            )));
        }
        if !available.contains(topic) {
            if !missing.iter().any(|m| m == topic) {
                missing.push(topic.to_string());
            }
        } else {
            wanted.insert(topic.to_string());
        }
    }

    if !missing.is_empty() {
        let avail_list: Vec<&str> = available.into_iter().collect();
        let avail_str = if avail_list.is_empty() {
            "(none)".to_string()
        } else {
            avail_list.join(", ")
        };
        return Err(CliError::Validation(format!(
            "bag slice: requested topic(s) not found in input bag: {}. Available user topics: {}",
            missing.join(", "),
            avail_str
        )));
    }

    let kept: Vec<&BagChannel> = user_channels
        .into_iter()
        .filter(|c| wanted.contains(&c.topic))
        .collect();
    Ok((kept, wanted))
}

fn build_topic_schemas(channels: &[&BagChannel]) -> CliResult<Vec<TopicSchema>> {
    let mut out = Vec::with_capacity(channels.len());
    for ch in channels {
        let Some(d) = ch.descriptor else {
            return Err(CliError::Validation(format!(
                "bag slice: channel '{}' carries no Cerulion schema descriptor (schema encoding \
                 '{}'); cannot preserve it faithfully",
                ch.topic, ch.schema_encoding
            )));
        };
        if d.hash_recipe != HASH_RECIPE {
            return Err(CliError::Validation(format!(
                "bag slice: channel '{}' was recorded with schema descriptor version {} / hash \
                 recipe {}, while this build writes version {DESCRIPTOR_VERSION} / recipe \
                 {HASH_RECIPE}. Run `cerulion bag migrate` first.",
                ch.topic,
                d.descriptor_version(),
                d.hash_recipe
            )));
        }
        if ch.schema_encoding != SCHEMA_ENCODING || ch.message_encoding != SCHEMA_ENCODING {
            return Err(CliError::Validation(format!(
                "bag slice: channel '{}' uses schema encoding '{}' / message encoding '{}', \
                 expected '{SCHEMA_ENCODING}'",
                ch.topic, ch.schema_encoding, ch.message_encoding
            )));
        }
        out.push(TopicSchema {
            topic: ch.topic.clone(),
            schema_name: ch.schema_name.clone(),
            schema_hash: d.schema_hash,
            wire_fixed_size: d.wire_fixed_size,
        });
    }
    Ok(out)
}

#[allow(clippy::too_many_arguments)]
fn write_sliced_contents(
    reader: &BagReader,
    input: &Path,
    scratch: &ScratchFile,
    topics: &[TopicSchema],
    provisioning: BTreeMap<String, ChannelProvisioning>,
    kept_topics: &BTreeSet<String>,
    attachments: &[cerulion_bag::BagAttachment],
    metadata_records: &[cerulion_bag::BagMetadata],
    t0: Option<u64>,
    t1: Option<u64>,
    compression: ChunkCompression,
) -> CliResult<(u64, u64)> {
    let temp = scratch.path();
    let config = BagWriterConfig {
        library: SLICE_LIBRARY.to_string(),
        provisioning,
        compression,
        ..Default::default()
    };
    let sink = FileSink::from_file(scratch.writer_handle()?).map_err(|e| {
        CliError::Validation(format!(
            "bag slice: cannot open writer on scratch file '{}': {e}",
            temp.display()
        ))
    })?;
    let mut writer = BagWriter::with_sink(sink, config, topics).map_err(|e| {
        CliError::Validation(format!(
            "bag slice: cannot create '{}': {e}",
            temp.display()
        ))
    })?;

    let mut written: u64 = 0;
    let mut skipped: u64 = 0;
    let mut unupgradable_kept: u64 = 0;
    let mut prev_passthrough = reader.legacy_passthrough_count();

    let messages = reader.messages().map_err(|e| {
        CliError::Validation(format!(
            "bag slice: cannot stream messages from '{}': {e}",
            input.display()
        ))
    })?;

    for item in messages {
        let m = item.map_err(|e| {
            CliError::Validation(format!(
                "bag slice: cannot read a message from '{}': {e}",
                input.display()
            ))
        })?;
        let now_passthrough = reader.legacy_passthrough_count();
        let was_passthrough = now_passthrough > prev_passthrough;
        prev_passthrough = now_passthrough;

        if !in_time_window(m.log_time, t0, t1) {
            skipped += 1;
            continue;
        }
        if m.topic == FRAME_PRODUCERS_TOPIC {
            // Producer records carry input-bag channel ids and stream ordinals
            // that do not apply after filtering channels or time ranges.
            skipped += 1;
            continue;
        }
        if m.topic.starts_with(RESERVED_PREFIX) {
            if writer.channel_id(&m.topic).is_none() {
                skipped += 1;
                continue;
            }
        } else if !kept_topics.contains(&m.topic) {
            skipped += 1;
            continue;
        }

        if was_passthrough {
            unupgradable_kept += 1;
            continue;
        }

        writer
            .write_message(&m.topic, m.sequence, m.log_time, m.publish_time, &[&m.data])
            .map_err(|e| {
                CliError::Validation(format!(
                    "bag slice: cannot write message on '{}': {e}",
                    m.topic
                ))
            })?;
        written += 1;
    }

    if unupgradable_kept > 0 {
        return Err(CliError::Validation(format!(
            "bag slice: '{}' holds {unupgradable_kept} kept frame(s) recorded with the 32-byte \
             wire header that cannot be upgraded (shorter than the header, or declaring a size \
             past their end). Writing them under a descriptor stating the current header layout \
             would mislabel their offsets. Nothing was written.",
            input.display()
        )));
    }

    for a in attachments {
        writer
            .write_attachment(&a.name, &a.media_type, a.log_time, a.create_time, &a.data)
            .map_err(|e| {
                CliError::Validation(format!(
                    "bag slice: cannot write attachment '{}': {e}",
                    a.name
                ))
            })?;
    }

    for meta in metadata_records {
        writer
            .write_metadata(&meta.name, &meta.metadata)
            .map_err(|e| {
                CliError::Validation(format!(
                    "bag slice: cannot write metadata record '{}': {e}",
                    meta.name
                ))
            })?;
    }

    writer.finalize().map_err(|e| {
        CliError::Validation(format!(
            "bag slice: cannot finalize '{}': {e}",
            temp.display()
        ))
    })?;

    Ok((written, skipped))
}

fn same_file(a: &Path, b: &Path) -> bool {
    if let (Ok(ca), Ok(cb)) = (a.canonicalize(), b.canonicalize()) {
        return ca == cb;
    }
    let dir_of = |p: &Path| {
        p.parent()
            .filter(|d| !d.as_os_str().is_empty())
            .unwrap_or(Path::new("."))
            .canonicalize()
            .ok()
    };
    match (dir_of(a), dir_of(b)) {
        (Some(da), Some(db)) => da == db && a.file_name() == b.file_name(),
        _ => a == b,
    }
}

struct ScratchFile {
    path: PathBuf,
    file: std::fs::File,
    dev: u64,
    ino: u64,
}

impl ScratchFile {
    fn claim(output: &Path) -> CliResult<Self> {
        use std::os::unix::fs::{MetadataExt as _, OpenOptionsExt as _};

        let name = output
            .file_name()
            .map(|n| n.to_string_lossy().into_owned())
            .unwrap_or_else(|| "bag.mcap".to_string());
        let pid = std::process::id();
        let mut last_err: Option<std::io::Error> = None;

        for attempt in 0..SCRATCH_CLAIM_ATTEMPTS {
            let nonce = scratch_nonce();
            let path = output.with_file_name(format!(
                "{SCRATCH_PREFIX}{name}.{pid}.{nonce:016x}.{attempt}"
            ));
            match std::fs::OpenOptions::new()
                .write(true)
                .create_new(true)
                .mode(0o600)
                .open(&path)
            {
                Ok(file) => {
                    let md = file.metadata().map_err(|e| {
                        CliError::Validation(format!(
                            "bag slice: cannot stat scratch file '{}': {e}",
                            path.display()
                        ))
                    })?;
                    return Ok(Self {
                        dev: md.dev(),
                        ino: md.ino(),
                        path,
                        file,
                    });
                }
                Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => {
                    last_err = Some(e);
                }
                Err(e) => {
                    return Err(CliError::Validation(format!(
                        "bag slice: cannot create scratch file beside '{}': {e}. Ensure the \
                         output directory exists and is writable.",
                        output.display()
                    )));
                }
            }
        }

        Err(CliError::Validation(format!(
            "bag slice: could not claim a scratch file beside '{}' after \
             {SCRATCH_CLAIM_ATTEMPTS} attempts ({})",
            output.display(),
            last_err
                .map(|e| e.to_string())
                .unwrap_or_else(|| "no error recorded".to_string())
        )))
    }

    fn path(&self) -> &Path {
        &self.path
    }

    fn writer_handle(&self) -> CliResult<std::fs::File> {
        self.file.try_clone().map_err(|e| {
            CliError::Validation(format!(
                "bag slice: cannot duplicate scratch file handle '{}': {e}",
                self.path.display()
            ))
        })
    }

    fn adopt_permissions_of(&self, reader: &BagReader) {
        use std::os::unix::fs::{MetadataExt as _, PermissionsExt as _};
        let outcome = reader
            .file()
            .ok_or_else(|| std::io::Error::other("reader has no file handle"))
            .and_then(|f| f.metadata())
            .and_then(|src_md| {
                let dst_md = self.file.metadata()?;
                let mode = safe_output_mode(src_md.mode(), src_md.gid(), dst_md.gid());
                self.file
                    .set_permissions(std::fs::Permissions::from_mode(mode))
            });
        if let Err(e) = outcome {
            tracing::warn!(
                error = %e,
                "bag slice: could not mirror input file permissions onto output bag"
            );
        }
    }

    fn is_ours(&self, path: &Path) -> bool {
        use std::os::unix::fs::MetadataExt as _;
        std::fs::symlink_metadata(path)
            .map(|md| md.dev() == self.dev && md.ino() == self.ino)
            .unwrap_or(false)
    }

    fn remove_if_ours(&self) {
        if self.is_ours(&self.path) {
            let _ = std::fs::remove_file(&self.path);
        }
    }
}

fn install_no_clobber(scratch: &ScratchFile, output: &Path) -> CliResult<()> {
    let temp = scratch.path();
    match std::fs::hard_link(temp, output) {
        Ok(()) => {
            if !scratch.is_ours(output) {
                let _ = std::fs::remove_file(output);
                scratch.remove_if_ours();
                return Err(CliError::Validation(format!(
                    "bag slice: '{}' does not match the inode written by this command; refusing \
                     to publish an unverified file",
                    output.display()
                )));
            }
            scratch.remove_if_ours();
            Ok(())
        }
        Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => {
            scratch.remove_if_ours();
            Err(CliError::Validation(format!(
                "bag slice: '{}' already exists; refusing to overwrite it",
                output.display()
            )))
        }
        Err(e) => Err(CliError::Validation(format!(
            "bag slice: cannot install sliced bag at '{}': {e}. The completed file remains at '{}'.",
            output.display(),
            temp.display()
        ))),
    }
}

/// Compute the Unix permission mode for the output file from the source file's
/// mode and group ownership. When the output file inherits a different group
/// than the source, strip group permission bits (`0o070`) so the sliced file
/// never grants access to a different group than could read the source.
/// Special bits (`setuid`/`setgid`/`sticky`) are never copied.
fn safe_output_mode(source_mode: u32, source_gid: u32, dest_gid: u32) -> u32 {
    let base = source_mode & 0o777;
    if source_gid == dest_gid {
        base
    } else {
        base & !0o070
    }
}

fn scratch_nonce() -> u64 {
    use std::sync::atomic::{AtomicU64, Ordering};
    static COUNTER: AtomicU64 = AtomicU64::new(0);
    let nanos = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_nanos() as u64)
        .unwrap_or(0);
    nanos
        ^ (COUNTER
            .fetch_add(1, Ordering::Relaxed)
            .wrapping_mul(0x9E37_79B9_7F4A_7C15))
}

#[cfg(test)]
mod tests {
    use super::safe_output_mode;

    #[test]
    fn safe_output_mode_preserves_group_bits_only_when_gid_matches() {
        assert_eq!(safe_output_mode(0o100640, 1000, 1000), 0o640);
        assert_eq!(safe_output_mode(0o100640, 1000, 2000), 0o600);
        assert_eq!(safe_output_mode(0o100664, 1000, 2000), 0o604);
        assert_eq!(safe_output_mode(0o104755, 1000, 1000), 0o755);
        assert_eq!(safe_output_mode(0o102750, 1000, 2000), 0o700);
    }
}
