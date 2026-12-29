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
    let status_path = std::env::var_os(EDIT_STATUS_ENV)
        .filter(|v| !v.is_empty())
        .map(PathBuf::from);
    write_json_with_status(log, status_path.as_deref(), value)
}

fn write_json_with_status(
    log: &Path,
    status_path: Option<&Path>,
    value: &serde_json::Value,
) -> io::Result<()> {
    let destination = path(log);
    let public = write_json_to(&destination, value);
    let status_value;
    let private_value = match &public {
        Ok(()) => value,
        Err(error) => {
            let status = match value.get("status").and_then(serde_json::Value::as_str) {
                Some("refused") => "refused",
                _ => "capture_failed",
            };
            status_value = serde_json::json!({
                "status": status,
                "reason": format!("could not write edit replay report: {error}"),
            });
            &status_value
        }
    };
    let private = status_path
        .map(|dest| write_json_to(dest, private_value))
        .transpose();
    match (public, private) {
        (Err(err), _) => Err(err),
        (Ok(()), Err(err)) => Err(err),
        (Ok(()), Ok(_)) => Ok(()),
    }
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn failed_public_report_write_still_delivers_failure_status_to_private_file() {
        let dir =
            std::env::temp_dir().join(format!("cerulion-edit-report-test-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).expect("create test temp dir");
        let status_file = dir.join("status.json");
        let missing_log = dir.join("missing-parent").join("sample.rdl.mcap");

        assert!(write_json_with_status(
            &missing_log,
            Some(&status_file),
            &serde_json::json!({"status": "complete"}),
        )
        .is_err());
        let saved: serde_json::Value =
            serde_json::from_slice(&std::fs::read(&status_file).expect("read private status"))
                .expect("parse private status");
        assert_eq!(saved["status"], "capture_failed");

        assert!(write_json_with_status(
            &missing_log,
            Some(&status_file),
            &serde_json::json!({"status": "refused", "reason": "bad schema"}),
        )
        .is_err());
        let saved: serde_json::Value =
            serde_json::from_slice(&std::fs::read(&status_file).expect("read private status"))
                .expect("parse private status");
        assert_eq!(saved["status"], "refused");

        let _ = std::fs::remove_dir_all(&dir);
    }
}
