// SPDX-License-Identifier: AGPL-3.0-only
//! Offline graph edit replay in an isolated namespace.

mod control;
mod native;
mod schedule;

use std::collections::{BTreeMap, BTreeSet};
use std::ffi::OsString;
use std::fs::{self, File};
use std::io::{self, Write};
use std::os::unix::fs::{MetadataExt, PermissionsExt};
use std::path::{Component, Path, PathBuf};
use std::process::Command;
use std::sync::atomic::AtomicBool;

use cerulion_bag::edit_output::{BagStatus, OutBag};
use cerulion_bag::TopicSchema;
use cerulion_core::graph::{default_prefix, validation::validate_ros2_replay_graph};
pub use cerulion_core::graph_replay::Schedule;
use cerulion_core::resim_slots::{
    claim_and_reclaim_resim_slot, resim_segment_dir, resim_slot_lock_dir, RESIM_NAMESPACE_SLOTS,
};
use cerulion_core::transport::dead_node_sweep::STARTUP_DEAD_NODE_SWEEP_BUDGET;
use iceoryx2::config::Config;
use serde::Deserialize;
use serde_json::{json, Value};

use crate::error::{CliError, CliResult};
use crate::{graph_cmd, ros2_cmd, ros2_graph};
use control::{PrivateDir, Supervisor};

pub struct Request<'a> {
    pub root: &'a Path,
    pub graph: &'a str,
    pub index: &'a Path,
    pub input_bag: &'a Path,
    pub record_out: &'a Path,
    pub schedule: Schedule,
    pub resume_at: Option<&'a str>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Index {
    version: u32,
    ros_logs: BTreeMap<String, PathBuf>,
}

impl Index {
    fn read(reader: impl io::Read) -> CliResult<Self> {
        // YAML mappings reject duplicate keys. Deserializing straight into a
        // BTreeMap would silently pick the last delivery log for a process.
        let index: Self = serde_yaml::from_reader::<_, serde_yaml::Value>(reader)
            .and_then(serde_yaml::from_value)
            .map_err(|e| fail(format!("invalid graph recording index: {e}")))?;
        if index.version != 1 {
            return Err(fail(format!(
                "unsupported graph recording index version {}",
                index.version
            )));
        }
        Ok(index)
    }
}

fn fail(reason: impl Into<String>) -> CliError {
    CliError::Validation(reason.into())
}
fn plain(name: &str) -> bool {
    let mut c = Path::new(name).components();
    matches!((c.next(),c.next()),(Some(Component::Normal(n)),None) if n==name)
}

// Match the first installed ament package, as ros2 run does, and own the executable
// directly so its PID and inherited lease belong to the process that takes the grant.
fn executable(package: &str, name: &str, prefixes: &std::ffi::OsStr) -> CliResult<PathBuf> {
    if !plain(package) || !plain(name) {
        return Err(fail("ROS package and executable must be plain names"));
    }
    let prefix = std::env::split_paths(prefixes)
        .find(|p| {
            p.join("share/ament_index/resource_index/packages")
                .join(package)
                .is_file()
        })
        .ok_or_else(|| {
            fail(format!(
                "ROS package {package} is not installed in a sourced prefix"
            ))
        })?;
    let mut dirs = vec![prefix.join("lib").join(package)];
    let mut found = None;
    while let Some(dir) = dirs.pop() {
        for item in fs::read_dir(&dir)? {
            let entry = item?;
            if entry.file_type()?.is_dir() {
                dirs.push(entry.path());
            } else if entry.file_name() == name {
                let meta = fs::metadata(entry.path())?;
                if meta.is_file()
                    && meta.permissions().mode() & 0o111 != 0
                    && found.replace(entry.path()).is_some()
                {
                    return Err(fail(format!(
                        "ambiguous executable {name} in ROS package {package}"
                    )));
                }
            }
        }
    }
    found.ok_or_else(|| fail(format!("no executable {name} in ROS package {package}")))
}

struct Artifacts {
    stage: PrivateDir,
    out: PathBuf,
    report: PathBuf,
}
impl Artifacts {
    fn reserve(out: &Path) -> CliResult<Self> {
        let out = std::path::absolute(out)?;
        let mut report: OsString = out.as_os_str().to_owned();
        report.push(".edit.json");
        let report = PathBuf::from(report);
        match fs::symlink_metadata(&out) {
            Ok(_) => {
                return Err(fail(format!(
                    "output bag already exists: {}",
                    out.display()
                )))
            }
            Err(e) if e.kind() == io::ErrorKind::NotFound => (),
            Err(e) => return Err(e.into()),
        }
        let stage = PrivateDir::new(
            out.parent()
                .ok_or_else(|| fail("output bag requires a parent directory"))?,
        )?;
        let owned = Self { stage, out, report };
        owned.write_status(&json!({"status":"running"}), true)?;
        Ok(owned)
    }

    fn write_status(&self, status: &Value, first: bool) -> CliResult<()> {
        let draft = self.stage.0.join("report");
        let mut f = File::create(&draft)?;
        serde_json::to_writer_pretty(&mut f, status).map_err(|e| fail(e.to_string()))?;
        f.write_all(b"\n")?;
        f.sync_all()?;
        drop(f);
        if first {
            fs::hard_link(&draft, &self.report).map_err(|e| {
                fail(format!(
                    "cannot reserve report {}: {e}",
                    self.report.display()
                ))
            })?;
            fs::remove_file(draft)?;
        } else {
            fs::rename(draft, &self.report)?;
        }
        Ok(())
    }
}

pub fn run(request: Request<'_>, running: &AtomicBool) -> CliResult<()> {
    let Request {
        root,
        graph,
        index,
        input_bag,
        record_out,
        schedule: policy,
        resume_at,
    } = request;
    if !plain(graph) {
        return Err(fail("graph must be a workspace graph name"));
    }
    let resume = resume_at.map(|value| {
        ros2_cmd::resume::seconds(value)
            .and_then(|ns| u64::try_from(ns).ok())
            .ok_or_else(|| fail("graph --resume-at requires nonnegative ROS seconds; a process-local anchor is not a graph cut"))
    }).transpose()?;
    let root = root.canonicalize()?;
    let graph_path = root.join("graphs").join(format!("{graph}.yaml"));
    let index_path = index.canonicalize()?;
    let input = input_bag.canonicalize()?;
    let mut used = BTreeSet::new();
    for path in [&index_path, &input, &graph_path] {
        let meta = fs::metadata(path)?;
        if !meta.is_file() || !used.insert((meta.dev(), meta.ino())) {
            return Err(fail(
                "graph, recording index, bag and per-process logs must be distinct regular files",
            ));
        }
    }
    let mut cfg = graph_cmd::graph_read(&root.join("graphs"), graph)?;
    if cfg.prefix.is_empty() {
        cfg.prefix = default_prefix(cfg.identity());
    }
    validate_ros2_replay_graph(&cfg).map_err(|e| fail(e.to_string()))?;
    let index = Index::read(File::open(&index_path)?)?;
    let ros = ros2_graph::take_ros2_entries(&mut cfg);
    let ids: BTreeSet<_> = ros.iter().map(|r| &r.id).collect();
    if ros.is_empty() || ids != index.ros_logs.keys().collect() {
        return Err(fail(
            "ros_logs must name exactly the graph's ROS process IDs",
        ));
    }
    let env = ros2_graph::stage_ros2_child_env()?;
    let prefixes = std::env::var_os("AMENT_PREFIX_PATH").unwrap_or_default();
    let mut jobs = BTreeMap::new();
    for entry in ros {
        let id = &entry.id;
        let def = &entry.def;
        let (Some(pkg), Some(exe), None) = (&def.package, &def.executable, &def.launch) else {
            return Err(fail(format!(
                "process {id}: graph replay requires an individual ROS executable"
            )));
        };
        let argv = ros2_graph::spawn_argv(&entry, &root)?;
        let log = index_path
            .parent()
            .expect("canonical index file has a parent")
            .join(&index.ros_logs[id])
            .canonicalize()?;
        let meta = log.metadata()?;
        if !meta.is_file() || !used.insert((meta.dev(), meta.ino())) {
            return Err(fail(format!(
                "process {id}: delivery log must be a distinct regular file"
            )));
        }
        let mut cmd = Command::new(executable(pkg, exe, &prefixes)?);
        cmd.args(&argv[3..])
            .current_dir(&root)
            .envs(env.iter().cloned())
            .env_remove(ros2_cmd::DELIVERY_LOG_CHILD_ENV)
            .env_remove(ros2_cmd::REPLAY_INPUT_BAG_CHILD_ENV)
            .env_remove(ros2_cmd::REPLAY_RECORD_OUT_CHILD_ENV)
            .env_remove("CERULION_RMW_RESUME_AT")
            .env_remove("CERULION_RMW_RESUME_PREROLL")
            .env(ros2_cmd::REPLAY_CHILD_ENV, log)
            .env(ros2_cmd::REPLAY_MODE_CHILD_ENV, "edit");
        jobs.insert(id.clone(), cmd);
    }
    for node in cfg.nodes {
        let mut cmd = Command::new(std::env::current_exe()?);
        cmd.args(["ros2", "resim-worker"])
            .arg(&graph_path)
            .arg(&node.id)
            .arg(&input)
            .current_dir(&root);
        jobs.insert(node.id, cmd);
    }
    let artifacts = Artifacts::reserve(record_out)?;
    let result = (|| {
        let base = Config::global_config();
        let lease = claim_and_reclaim_resim_slot(
            base,
            &resim_slot_lock_dir(base),
            resim_segment_dir(),
            RESIM_NAMESPACE_SLOTS,
            STARTUP_DEAD_NODE_SWEEP_BUDGET,
        )
        .map_err(fail)?
        .share_with_workers();
        let mut supervisor = Supervisor::new(running)?;
        for (id, cmd) in jobs {
            supervisor.spawn(id, cmd, &lease, resume).map_err(fail)?;
        }
        let recordings = supervisor.ready().map_err(fail)?;
        let temp_bag = artifacts.stage.0.join("emissions.mcap");
        let mut writer = OutBag::open(&temp_bag).map_err(fail)?;
        let mut report = schedule::run(
            &recordings,
            &input,
            policy,
            resume,
            |id, step| supervisor.turn(id, step),
            |stamp, e| {
                writer.append_granted(
                    &TopicSchema {
                        topic: e.topic.clone(),
                        schema_hash: e.schema_hash,
                        schema_name: e.schema_name.clone(),
                        wire_fixed_size: e.fixed_size,
                    },
                    e.frame.clone(),
                    stamp,
                )
            },
        )
        .map_err(fail)?;
        supervisor.finish().map_err(fail)?;
        let status = writer.finalize();
        if let BagStatus::Failed { reason, .. } = status {
            return Err(fail(reason));
        }
        report["status"] = json!("complete");
        report["output_bag"] = serde_json::to_value(status).map_err(|e| fail(e.to_string()))?;
        fs::hard_link(&temp_bag, &artifacts.out)?;
        artifacts.write_status(&report, false)
    })();
    if let Err(e) = &result {
        artifacts.write_status(&json!({"status":"failed","reason":e.to_string()}), false)?;
    }
    result
}

/// Internal native process entry. Its namespace lease arrives on standard input.
pub fn native_worker(graph: &Path, id: &str, bag: &Path) -> CliResult<()> {
    native::worker(graph, id, bag).map_err(fail)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn an_index_cannot_assign_two_recordings_to_the_same_process() {
        let yaml = "version: 1\nros_logs:\n  camera: first.mcap\n  camera: second.mcap\n";
        let error = Index::read(yaml.as_bytes()).err().expect("ambiguous index");
        assert!(
            error
                .to_string()
                .contains("duplicate entry with key \"camera\""),
            "{error}"
        );
    }
    #[test]
    fn report_reservation_never_clobbers_an_input_or_another_session() {
        let d = tempfile::tempdir().unwrap();
        let out = d.path().join("edited.mcap");
        let input = d.path().join("in.mcap");
        fs::write(&input, b"original").unwrap();
        std::os::unix::fs::symlink(&input, d.path().join("edited.mcap.edit.json")).unwrap();
        assert!(Artifacts::reserve(&out).is_err());
        assert_eq!(fs::read(&input).unwrap(), b"original");
        fs::remove_file(d.path().join("edited.mcap.edit.json")).unwrap();
        let _first = Artifacts::reserve(&out).unwrap();
        assert!(Artifacts::reserve(&out).is_err());
    }
}
