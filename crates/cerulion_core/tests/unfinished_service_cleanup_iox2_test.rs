// SPDX-License-Identifier: AGPL-3.0-only
//! Regression tests for dead-node cleanup of unfinished `.service` files.
//!
//! 1. When a node is killed while creating a service, it can leave a mode-0600
//!    `.service` file alongside its `.service_tag`. Dead-node cleanup must
//!    reclaim that unfinished service so a new node can create and use it.
//! 2. When a live node holds a tag for a service whose `.service` file is
//!    present (even unfinished at mode 0600), dead-node cleanup for another
//!    killed node that also tagged the service must never remove the live
//!    creator's `.service` file.

#![cfg(all(unix, not(feature = "local-transport")))]

use std::fs::{self, Permissions};
use std::io::{BufRead, BufReader, Read, Write};
use std::os::unix::fs::{MetadataExt, PermissionsExt};
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::time::Duration;

use cerulion_core::testing::iceoryx_test_config;
use iceoryx2::config::Config;
use iceoryx2::node::{Node, NodeBuilder, NodeState};
use iceoryx2::prelude::{ipc, CallbackProgression, Path as IoxPath, SemanticString, ServiceName};

const CHILD_CONFIG_ENV: &str = "CER_UNFINISHED_SVC_CHILD_CONFIG";
const CHILD_TOPIC_ENV: &str = "CER_UNFINISHED_SVC_CHILD_TOPIC";
const CHILD_MODE_ENV: &str = "CER_UNFINISHED_SVC_CHILD_MODE";
const CHILD_READY_MARKER: &str = "CHILD_READY";

struct ChildGuard {
    child: Child,
}

impl ChildGuard {
    fn kill_and_wait(&mut self) {
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

impl Drop for ChildGuard {
    fn drop(&mut self) {
        self.kill_and_wait();
    }
}

struct PermissionRestoreGuard {
    path: PathBuf,
    original_mode: u32,
    armed: bool,
}

impl PermissionRestoreGuard {
    fn new(path: PathBuf, original_mode: u32) -> Self {
        Self {
            path,
            original_mode,
            armed: true,
        }
    }

    fn restore_now(&mut self) {
        if self.armed {
            fs::set_permissions(&self.path, Permissions::from_mode(self.original_mode))
                .expect("restore original .service permissions");
            self.armed = false;
        }
    }
}

impl Drop for PermissionRestoreGuard {
    fn drop(&mut self) {
        if self.armed {
            let _ = fs::set_permissions(&self.path, Permissions::from_mode(self.original_mode));
        }
    }
}

fn isolated_temp_config(root_dir: &Path) -> Config {
    let mut config = iceoryx_test_config();
    let root_str = root_dir
        .to_str()
        .expect("temp root directory path must be valid UTF-8");
    let iox_root = IoxPath::new(root_str.as_bytes()).expect("build iceoryx2 root path");
    config.global.set_root_path(&iox_root);
    config.global.creation_timeout = Duration::from_millis(200);
    config
}

fn find_files_with_suffix(root: &Path, suffix: &str) -> Vec<PathBuf> {
    let mut found = Vec::new();
    let mut stack = vec![root.to_path_buf()];
    while let Some(dir) = stack.pop() {
        let Ok(entries) = fs::read_dir(&dir) else {
            continue;
        };
        for entry in entries.flatten() {
            let path = entry.path();
            if path.is_dir() {
                stack.push(path);
            } else if path
                .file_name()
                .and_then(|name| name.to_str())
                .is_some_and(|name| name.ends_with(suffix))
            {
                found.push(path);
            }
        }
    }
    found.sort();
    found
}

fn spawn_child_and_wait_ready(config_path: &Path, topic: &str, mode: &str) -> ChildGuard {
    let exe = std::env::current_exe().expect("locate current test executable");
    let mut child = Command::new(exe)
        .arg("--exact")
        .arg("child_service_holder_entrypoint")
        .arg("--nocapture")
        .arg("--test-threads=1")
        .env(CHILD_CONFIG_ENV, config_path)
        .env(CHILD_TOPIC_ENV, topic)
        .env(CHILD_MODE_ENV, mode)
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .expect("spawn child test process");

    let stdout = child.stdout.take().expect("capture child stdout");
    let mut reader = BufReader::new(stdout);
    let mut line = String::new();
    let mut captured_stdout = String::new();
    let mut ready = false;

    loop {
        line.clear();
        let bytes = reader.read_line(&mut line).expect("read child stdout");
        if bytes == 0 {
            break;
        }
        if line.contains(CHILD_READY_MARKER) {
            ready = true;
            break;
        }
        captured_stdout.push_str(&line);
    }

    if !ready {
        let mut stderr_buf = String::new();
        if let Some(mut stderr) = child.stderr.take() {
            let _ = stderr.read_to_string(&mut stderr_buf);
        }
        let status = child.wait().expect("wait for failed child");
        panic!(
            "child exited before signaling ready (status={status:?})\nstdout:\n{captured_stdout}\nstderr:\n{stderr_buf}"
        );
    }

    ChildGuard { child }
}

/// Subprocess entrypoint invoked by the tests via `current_exe()`.
/// No-op during normal `cargo test` runs when `CHILD_CONFIG_ENV` is unset.
#[test]
fn child_service_holder_entrypoint() {
    let Ok(config_path) = std::env::var(CHILD_CONFIG_ENV) else {
        return;
    };
    let topic = std::env::var(CHILD_TOPIC_ENV).expect("child topic env var");
    let mode = std::env::var(CHILD_MODE_ENV).expect("child mode env var");

    let raw = fs::read_to_string(&config_path).expect("read serialized iceoryx2 config");
    let cfg: Config = serde_json::from_str(&raw).expect("deserialize iceoryx2 config");
    let svc_name = ServiceName::new(&topic).expect("build service name");

    let node = NodeBuilder::new()
        .config(&cfg)
        .create::<ipc::Service>()
        .expect("child create node");

    let _service = match mode.as_str() {
        "create" => node
            .service_builder(&svc_name)
            .publish_subscribe::<u64>()
            .create()
            .expect("child create service"),
        "open" => node
            .service_builder(&svc_name)
            .publish_subscribe::<u64>()
            .open()
            .expect("child open service"),
        other => panic!("unexpected child mode: {other}"),
    };

    let mut stdout = std::io::stdout().lock();
    writeln!(stdout, "{CHILD_READY_MARKER}").expect("write ready marker");
    stdout.flush().expect("flush ready marker");
    drop(stdout);

    // Block deterministically on stdin until the parent kills this process.
    let mut buf = [0u8; 16];
    let _ = std::io::stdin().read(&mut buf);
}

#[test]
fn dead_node_cleanup_reclaims_unfinished_service_file_so_a_new_node_can_create_it() {
    let temp = tempfile::tempdir().expect("create isolated tempdir");
    let cfg = isolated_temp_config(temp.path());
    let config_path = temp.path().join("iox2_config.json");
    fs::write(
        &config_path,
        serde_json::to_string(&cfg).expect("serialize config"),
    )
    .expect("write config file");

    let topic = "unfinished_service_cleanup_reclaim";
    let mut child = spawn_child_and_wait_ready(&config_path, topic, "create");
    child.kill_and_wait();

    let service_files = find_files_with_suffix(temp.path(), ".service");
    assert_eq!(
        service_files.len(),
        1,
        "killed creator must leave one .service file"
    );
    assert!(
        !find_files_with_suffix(temp.path(), ".service_tag").is_empty(),
        "killed creator must leave its .service_tag file"
    );

    // Simulate a node killed before finalizing .service permissions to read-only.
    fs::set_permissions(&service_files[0], Permissions::from_mode(0o600))
        .expect("mark .service as unfinished (mode 0600)");

    let mut cleaned_dead_nodes = 0usize;
    Node::<ipc::Service>::list(&cfg, |state| {
        if let NodeState::Dead(view) = state {
            view.try_remove_stale_resources()
                .expect("dead-node cleanup must remove unfinished service resources");
            cleaned_dead_nodes += 1;
        }
        CallbackProgression::Continue
    })
    .expect("list nodes for dead-node cleanup");

    assert_eq!(
        cleaned_dead_nodes, 1,
        "expected exactly one dead node to be cleaned up"
    );
    assert!(
        find_files_with_suffix(temp.path(), ".service").is_empty(),
        "dead-node cleanup must remove the killed node's unfinished .service file"
    );
    assert!(
        find_files_with_suffix(temp.path(), ".service_tag").is_empty(),
        "dead-node cleanup must remove the killed node's .service_tag file"
    );

    // A new node must now be able to create and use the service cleanly.
    let svc_name = ServiceName::new(topic).expect("build service name");
    let node = NodeBuilder::new()
        .config(&cfg)
        .create::<ipc::Service>()
        .expect("create replacement node");
    let service = node
        .service_builder(&svc_name)
        .publish_subscribe::<u64>()
        .create()
        .expect("create service after dead-node cleanup");

    let publisher = service
        .publisher_builder()
        .create()
        .expect("create publisher");
    let subscriber = service
        .subscriber_builder()
        .create()
        .expect("create subscriber");

    let expected: u64 = 0xCAFE_BABE_1234_5678;
    publisher.send_copy(expected).expect("publish sample");
    let received = subscriber
        .receive()
        .expect("receive sample")
        .expect("sample must be delivered");
    assert_eq!(*received, expected);
}

#[test]
fn dead_node_cleanup_never_removes_a_live_creators_service_file() {
    let temp = tempfile::tempdir().expect("create isolated tempdir");
    let cfg = isolated_temp_config(temp.path());
    let config_path = temp.path().join("iox2_config.json");
    fs::write(
        &config_path,
        serde_json::to_string(&cfg).expect("serialize config"),
    )
    .expect("write config file");

    let topic = "unfinished_service_cleanup_live_creator";
    let svc_name = ServiceName::new(topic).expect("build service name");

    // Live creator in the parent process owns the service and holds a live tag.
    let live_node = NodeBuilder::new()
        .config(&cfg)
        .create::<ipc::Service>()
        .expect("create live creator node");
    let live_service = live_node
        .service_builder(&svc_name)
        .publish_subscribe::<u64>()
        .create()
        .expect("live creator creates service");

    // Another process opens the same service (acquiring a service tag) and is killed.
    let mut dead_peer = spawn_child_and_wait_ready(&config_path, topic, "open");
    dead_peer.kill_and_wait();

    let service_files = find_files_with_suffix(temp.path(), ".service");
    assert_eq!(
        service_files.len(),
        1,
        "expected exactly one .service file for the live creator"
    );
    let service_path = service_files[0].clone();
    let initial_meta = fs::metadata(&service_path).expect("stat .service file");
    let original_mode = initial_meta.permissions().mode() & 0o777;
    let original_ino = initial_meta.ino();

    // Mark the .service file as unfinished (mode 0600) while the live creator
    // still holds its tag, simulating dead-node cleanup racing a live creator.
    let mut perm_guard = PermissionRestoreGuard::new(service_path.clone(), original_mode);
    fs::set_permissions(&service_path, Permissions::from_mode(0o600))
        .expect("mark live creator's .service file as unfinished (mode 0600)");

    let mut saw_dead_node = false;
    Node::<ipc::Service>::list(&cfg, |state| {
        if let NodeState::Dead(view) = state {
            saw_dead_node = true;
            let _ = view.try_remove_stale_resources();
        }
        CallbackProgression::Continue
    })
    .expect("list nodes while live creator's .service is unfinished");

    assert!(saw_dead_node, "expected dead peer node to be visible");
    assert!(
        service_path.exists(),
        "dead-node cleanup must never remove a live creator's .service file"
    );
    let after_meta = fs::metadata(&service_path).expect("stat preserved .service file");
    assert_eq!(
        after_meta.ino(),
        original_ino,
        "live creator's .service file inode must remain intact"
    );

    // Once the live creator finishes (permissions restored), dead-node cleanup
    // can reclaim the dead peer while keeping the live creator's service intact.
    perm_guard.restore_now();

    let mut cleaned_dead_nodes = 0usize;
    Node::<ipc::Service>::list(&cfg, |state| {
        if let NodeState::Dead(view) = state {
            view.try_remove_stale_resources()
                .expect("reclaim dead peer once live creator finished");
            cleaned_dead_nodes += 1;
        }
        CallbackProgression::Continue
    })
    .expect("list nodes after live creator finished");

    assert_eq!(cleaned_dead_nodes, 1, "expected dead peer to be reclaimed");
    assert!(
        service_path.exists(),
        "live creator's .service file must remain after dead peer cleanup"
    );
    assert_eq!(
        fs::metadata(&service_path)
            .expect("stat .service file after dead peer cleanup")
            .ino(),
        original_ino,
        "live creator's .service file inode must still match"
    );

    let publisher = live_service
        .publisher_builder()
        .create()
        .expect("live creator creates publisher");
    let subscriber = live_service
        .subscriber_builder()
        .create()
        .expect("live creator creates subscriber");
    let expected: u64 = 0x1122_3344_5566_7788;
    publisher.send_copy(expected).expect("publish sample");
    let received = subscriber
        .receive()
        .expect("receive sample")
        .expect("sample must be delivered");
    assert_eq!(*received, expected);
}
