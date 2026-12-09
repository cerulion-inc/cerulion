use std::collections::{BTreeMap, BTreeSet};
use std::ffi::OsString;
use std::fs::OpenOptions;
use std::io::{self, Write};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};

use serde::Serialize;

const EDIT_STATUS_ENV: &str = "CERULION_RMW_EDIT_STATUS_FILE";
static NEXT_TMP: AtomicU64 = AtomicU64::new(0);

use super::super::log::ProcessHeader;
use super::feed::{Alignment, FeedRefusal};
use super::outbag::BagStatus;
use super::timeline::Endpoint;

#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) struct Fingerprint {
    pub hash: u64,
    pub len: u32,
}

pub(super) type OutputHistory = BTreeMap<Endpoint, Vec<Fingerprint>>;

#[derive(Serialize)]
pub(super) struct Provenance {
    format: u8,
    ros_distro: String,
    built_for: String,
    recorded_library_digest: String,
    live_library_digest: String,
}

impl Provenance {
    pub(super) fn new(recorded: &ProcessHeader, live: &ProcessHeader) -> Self {
        Self {
            format: recorded.format,
            ros_distro: recorded.ros_distro.clone(),
            built_for: recorded.built_for.clone(),
            recorded_library_digest: recorded.library_digest.clone(),
            live_library_digest: live.library_digest.clone(),
        }
    }
}

#[derive(Serialize, PartialEq, Eq, PartialOrd, Ord)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub(super) enum Deviation {
    CommandLine,
    IncompleteLog { reason: String },
    NodeAdded { name: String },
    NodeMissing { name: String },
    EntityMissing { name: String, inputs_dropped: usize },
    Unfed { name: String },
    FeedRefused { name: String, refusal: FeedRefusal },
    GraphInferred { name: String, query: String },
    LocalOnly { name: String, query: String },
    RequestUnanswered { name: String, sequence: i64 },
    InputsSkipped { name: String, inputs_dropped: usize },
    DecodeFailed { name: String },
}

#[derive(Default, Serialize)]
struct PublisherDiff {
    same: usize,
    changed: usize,
    extra: usize,
    missing: usize,
}

pub(super) struct Report {
    pub provenance: Provenance,
    pub deviations: BTreeSet<Deviation>,
    pub edited: OutputHistory,
    pub feed_alignment: Option<Alignment>,
    pub output_bag: BagStatus,
}

impl Report {
    pub(super) fn write(
        &self,
        log: &Path,
        status: &str,
        reason: Option<&str>,
        recorded: &OutputHistory,
    ) -> io::Result<()> {
        let publishers: BTreeSet<_> = recorded.keys().chain(self.edited.keys()).collect();
        let diff: BTreeMap<_, _> = publishers
            .into_iter()
            .map(|key| {
                let old = recorded.get(key).map(Vec::as_slice).unwrap_or_default();
                let new = self.edited.get(key).map(Vec::as_slice).unwrap_or_default();
                let mut diff = PublisherDiff {
                    extra: new.len().saturating_sub(old.len()),
                    missing: old.len().saturating_sub(new.len()),
                    ..PublisherDiff::default()
                };
                for (a, b) in old.iter().zip(new) {
                    if a == b {
                        diff.same += 1;
                    } else {
                        diff.changed += 1;
                    }
                }
                (key.label(), diff)
            })
            .collect();
        write_json(
            log,
            &serde_json::json!({
                "status": status,
                "reason": reason,
                "provenance": self.provenance,
                "deviations": self.deviations,
                "publisher_diff": diff,
                "feed_alignment": self.feed_alignment,
                "output_bag": self.output_bag,
            }),
        )
    }
}

pub(super) fn path(log: &Path) -> PathBuf {
    let mut base = OsString::from(log.as_os_str());
    base.push(".edit.json");
    PathBuf::from(base)
}

pub(super) fn write_refused(log: &Path, reason: &str) {
    if let Err(error) = write_json(
        log,
        &serde_json::json!({"status": "refused", "reason": reason}),
    ) {
        tracing::error!(error = %error, "could not write edit replay report");
    }
}

fn write_json(log: &Path, value: &serde_json::Value) -> io::Result<()> {
    let destination = path(log);
    write_json_to(&destination, value)?;
    if let Some(status_path) = std::env::var_os(EDIT_STATUS_ENV).filter(|v| !v.is_empty()) {
        write_json_to(Path::new(&status_path), value)?;
    }
    Ok(())
}

fn write_json_to(destination: &Path, value: &serde_json::Value) -> io::Result<()> {
    let mut temporary = destination.as_os_str().to_os_string();
    let seq = NEXT_TMP.fetch_add(1, Ordering::Relaxed);
    temporary.push(format!(".{}.{seq}.tmp", std::process::id()));
    let temporary = PathBuf::from(temporary);
    let mut f = OpenOptions::new()
        .write(true)
        .create_new(true)
        .open(&temporary)?;
    let result = (|| {
        serde_json::to_writer_pretty(&mut f, value)?;
        f.write_all(b"\n")?;
        drop(f);
        std::fs::rename(&temporary, destination)
    })();
    if result.is_err() {
        let _ = std::fs::remove_file(temporary);
    }
    result
}
