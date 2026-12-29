// SPDX-License-Identifier: AGPL-3.0-only
//! A node whose shared memory cannot be set up fails within its creation
//! timeout, and the transport singleton reports that failure instead of
//! aborting the process.
//!
//! macOS and FreeBSD emulate POSIX shared memory with one `<name>.shm_state`
//! file per segment in `/tmp`. A process that stops between writing that file
//! and creating the segment leaves a file that names absent shared memory, or
//! an empty one. Every node creation opens or creates the namespace's global
//! management segment, so such a file on that segment used to make every later
//! node creation in the namespace spin at full CPU forever.
//!
//! Every arm runs on its own isolated prefix with a short creation timeout.
//! A planted state file is named by that prefix, so no arm reads or writes the
//! default namespace, and each planted file is removed on drop. The segments
//! a successful creation leaves are reclaimed with `cerulion clean`'s reclaimer.
//!
//! The singleton arm runs alone (`-- --test-threads=1`): it is the only arm
//! that installs the process singleton, and every assertion about
//! `TransportManager::get()` lives inside it.

// Every arm builds a real iceoryx2 node for other processes to see, which
// local-transport refuses.
#![cfg(not(feature = "local-transport"))]

use cerulion_core::testing::iceoryx_test_config;
use cerulion_core::{TransportConfig, TransportError, TransportManager, VirtualClock};
use iceoryx2::config::Config;
use iceoryx2::prelude::CallbackProgression;
use serial_test::serial;
use std::sync::Arc;
use std::time::{Duration, Instant};

type Service = iceoryx2::service::ipc_threadsafe::Service;

/// The creation timeout every arm configures. Short, so a bounded failure is
/// quick, and long enough to tell "waited the timeout" from "failed at once".
const CREATION_TIMEOUT: Duration = Duration::from_millis(200);
/// A call still running after this long is taken to spin forever.
const WATCHDOG: Duration = Duration::from_secs(20);

fn isolated_config() -> Config {
    let mut config = iceoryx_test_config();
    config.global.creation_timeout = CREATION_TIMEOUT;
    config
}

fn transport_config(node_name: &str) -> TransportConfig {
    TransportConfig {
        node_name: node_name.to_string(),
        clock: Arc::new(VirtualClock::new()),
        subscriber_buffer_size: 4,
        network: None,
    }
}

/// Run `call` on a helper thread and return its result and duration, or run
/// `on_timeout` and fail the test when it is still running after [`WATCHDOG`].
/// The helper thread is what lets a spinning call fail the test instead of
/// hanging it; a panic in `call` is raised again here.
fn bounded_with_cleanup<T: Send + 'static>(
    call: impl FnOnce() -> T + Send + 'static,
    on_timeout: impl FnOnce(),
) -> (T, Duration) {
    let (done, finished) = std::sync::mpsc::channel();
    let worker = std::thread::spawn(move || {
        let start = Instant::now();
        let result = call();
        let _ = done.send(start.elapsed());
        result
    });
    match finished.recv_timeout(WATCHDOG) {
        Ok(elapsed) => match worker.join() {
            Ok(result) => (result, elapsed),
            Err(panic) => std::panic::resume_unwind(panic),
        },
        Err(std::sync::mpsc::RecvTimeoutError::Disconnected) => match worker.join() {
            Err(panic) => std::panic::resume_unwind(panic),
            Ok(_) => unreachable!("the worker sends before it returns"),
        },
        Err(std::sync::mpsc::RecvTimeoutError::Timeout) => {
            on_timeout();
            panic!("the call was still running after {WATCHDOG:?}: it spins instead of failing")
        }
    }
}

/// Run `call` on a helper thread and return its result and duration, or fail
/// the test when it is still running after [`WATCHDOG`].
fn bounded<T: Send + 'static>(call: impl FnOnce() -> T + Send + 'static) -> (T, Duration) {
    bounded_with_cleanup(call, || {})
}

fn registered_nodes(config: &Config) -> usize {
    let mut nodes = 0;
    iceoryx2::node::Node::<Service>::list(config, |_| {
        nodes += 1;
        CallbackProgression::Continue
    })
    .expect("list the nodes of the isolated namespace");
    nodes
}

/// The happy path the failure arms are measured against: a fresh namespace
/// gives a node, and the node is registered.
#[test]
#[serial]
fn node_creation_succeeds_on_a_clean_isolated_namespace() {
    let config = isolated_config();
    let probe = config.clone();

    let (manager, _) = bounded(move || {
        TransportManager::detached_with_config(transport_config("clean_probe"), config)
    });

    let manager = manager.expect("a clean namespace creates a node");
    assert_eq!(registered_nodes(&probe), 1);
    drop(manager);
    #[cfg(any(target_os = "macos", target_os = "freebsd"))]
    dangling_state_file::reclaim_state_files(&probe);
}

/// The message a user reads when node creation fails names the command that
/// removes shared memory state a stopped process left behind.
#[test]
#[serial]
fn node_creation_error_names_cerulion_clean() {
    let message = TransportError::NodeCreation {
        node_name: "camera_node".to_string(),
        reason: "UnableToGenerateUniqueNodeId".to_string(),
    }
    .to_string();
    assert_eq!(
        message,
        "Failed to create node 'camera_node': UnableToGenerateUniqueNodeId. Check that no \
         other Cerulion process is using the same node name, and that shared memory \
         permissions are correct. If a Cerulion process stopped while it started, run \
         `cerulion clean` to remove the shared memory state it left behind."
    );
}

#[cfg(any(target_os = "macos", target_os = "freebsd"))]
mod dangling_state_file {
    use super::*;

    /// Slack on top of [`CREATION_TIMEOUT`] for a loaded machine.
    const RETURN_GRACE: Duration = Duration::from_secs(3);
    /// The directory the PAL keeps state files in, compiled into iceoryx2.
    const STATE_DIRECTORY: &str = "/tmp";
    /// The name of the global management segment after a namespace's prefix:
    /// the hash iceoryx2 derives from the segment's stored type, `_node`, then
    /// iceoryx2's version and the segment suffix. Read from the file a real node
    /// creation leaves in `/tmp` for the default `iox2_` prefix.
    const GLOBAL_MGMT_STEM: &str =
        "9204dd183d1c4d8e1ff592a30766ffa6765aa8b5_node.0_10_0.global_mgmt";
    /// On macOS a state file holds the real shared memory name in a 33-byte,
    /// NUL-padded field. FreeBSD only checks that the file exists.
    const REAL_NAME_FIELD_LEN: usize = 33;
    /// A real name begins with its creator's pid, and no process has pid 0, so
    /// no shared memory under this name exists.
    const ABSENT_REAL_NAME: &[u8] = b"0_0_0_0";
    /// What iceoryx2 reports when the management segment cannot be opened.
    const REASON: &str = "UnableToGenerateUniqueNodeId";

    fn state_file_prefix(config: &Config) -> String {
        let prefix = config.global.prefix.to_string();
        assert!(
            prefix.starts_with("test_prefix_"),
            "only an isolated namespace may be touched, got {prefix}"
        );
        prefix
    }

    /// Every state file in `/tmp` the namespace's prefix names, sorted.
    fn state_files(config: &Config) -> Vec<std::path::PathBuf> {
        let prefix = state_file_prefix(config);
        let mut files: Vec<std::path::PathBuf> = std::fs::read_dir(STATE_DIRECTORY)
            .expect("read the state directory")
            .flatten()
            .map(|entry| entry.path())
            .filter(|path| {
                path.file_name()
                    .and_then(|name| name.to_str())
                    .is_some_and(|name| name.starts_with(&prefix) && name.ends_with(".shm_state"))
            })
            .collect();
        files.sort();
        files
    }

    /// Reclaim the segments a successful creation left in the namespace with
    /// the reclaimer `cerulion clean` uses: object first, state file second.
    /// Its registry and age checks are not needed on a private prefix.
    pub(super) fn reclaim_state_files(config: &Config) {
        for file in state_files(config) {
            let _ = cerulion_cli_engine::shm_state::remove_unused_state_file(
                &file,
                &cerulion_cli_engine::shm_state::LibcProbe,
            );
        }
    }

    /// A state file planted for one namespace, removed on drop.
    struct PlantedStateFile(std::path::PathBuf);

    impl PlantedStateFile {
        fn for_global_mgmt(config: &Config, content: &[u8]) -> Self {
            let path = global_mgmt_state_file(config);
            let mut file = std::fs::OpenOptions::new()
                .write(true)
                .create_new(true)
                .open(&path)
                .expect("plant the state file");
            std::io::Write::write_all(&mut file, content).expect("write the state file");
            Self(path)
        }

        fn remove(&self) {
            std::fs::remove_file(&self.0).expect("remove the planted state file");
        }
    }

    impl Drop for PlantedStateFile {
        fn drop(&mut self) {
            let _ = std::fs::remove_file(&self.0);
        }
    }

    fn global_mgmt_state_file(config: &Config) -> std::path::PathBuf {
        let prefix = state_file_prefix(config);
        std::path::PathBuf::from(format!(
            "{STATE_DIRECTORY}/{prefix}{GLOBAL_MGMT_STEM}.shm_state"
        ))
    }

    fn dangling_name() -> [u8; REAL_NAME_FIELD_LEN] {
        let mut content = [0u8; REAL_NAME_FIELD_LEN];
        content[..ABSENT_REAL_NAME.len()].copy_from_slice(ABSENT_REAL_NAME);
        content
    }

    fn create_detached(
        config: &Config,
        node_name: &'static str,
    ) -> (Result<Arc<TransportManager>, TransportError>, Duration) {
        let config = config.clone();
        bounded(move || TransportManager::detached_with_config(transport_config(node_name), config))
    }

    /// A node creation that waited its timeout, then refused with the reason
    /// iceoryx2 gives, and registered nothing.
    fn assert_bounded_refusal(
        config: &Config,
        result: Result<Arc<TransportManager>, TransportError>,
        elapsed: Duration,
        node_name: &str,
    ) {
        match result {
            Err(TransportError::NodeCreation {
                node_name: refused,
                reason,
            }) => {
                assert_eq!(refused, node_name);
                assert_eq!(reason, REASON);
            }
            Err(other) => panic!("expected NodeCreation, got {other:?}"),
            Ok(_) => panic!("a dangling management segment cannot give a node"),
        }
        assert!(
            elapsed >= CREATION_TIMEOUT,
            "the refusal came after {elapsed:?}, before the {CREATION_TIMEOUT:?} timeout"
        );
        assert!(
            elapsed < CREATION_TIMEOUT + RETURN_GRACE,
            "the refusal took {elapsed:?}, far past the {CREATION_TIMEOUT:?} timeout"
        );
        assert_eq!(
            registered_nodes(config),
            0,
            "a refused node is not registered"
        );
        assert_eq!(
            state_files(config),
            vec![global_mgmt_state_file(config)],
            "a refused node creates no segment"
        );
    }

    /// The reported shape: the state file names shared memory that does not
    /// exist.
    #[test]
    #[serial]
    fn node_creation_fails_within_its_timeout_on_a_state_file_that_names_absent_shared_memory() {
        let config = isolated_config();
        let _planted = PlantedStateFile::for_global_mgmt(&config, &dangling_name());

        let (result, elapsed) = create_detached(&config, "dangling_probe");

        assert_bounded_refusal(&config, result, elapsed, "dangling_probe");
    }

    /// A state file with no content, the other shape an interrupted creation
    /// leaves.
    #[test]
    #[serial]
    fn node_creation_fails_within_its_timeout_on_an_empty_state_file() {
        let config = isolated_config();
        let _planted = PlantedStateFile::for_global_mgmt(&config, &[]);

        let (result, elapsed) = create_detached(&config, "empty_probe");

        assert_bounded_refusal(&config, result, elapsed, "empty_probe");
    }

    /// Two attempts against the same dangling state give the same verdict in
    /// the same bound: nothing in the first attempt changes the second.
    #[test]
    #[serial]
    fn node_creation_fails_the_same_way_on_every_attempt_against_a_dangling_state_file() {
        let config = isolated_config();
        let _planted = PlantedStateFile::for_global_mgmt(&config, &dangling_name());

        for _ in 0..2 {
            let (result, elapsed) = create_detached(&config, "repeat_probe");
            assert_bounded_refusal(&config, result, elapsed, "repeat_probe");
        }
    }

    /// The singleton reports the bounded failure as an error, stays unset
    /// through repeated attempts, and initializes once the stale state is gone.
    #[test]
    #[serial]
    fn singleton_init_returns_node_creation_and_stays_unset_until_the_state_is_removed() {
        let config = isolated_config();
        let planted = PlantedStateFile::for_global_mgmt(&config, &dangling_name());

        for _ in 0..2 {
            let attempt = config.clone();
            let (result, elapsed) = bounded(move || {
                TransportManager::init_with_config(transport_config("singleton_probe"), attempt)
            });
            assert_bounded_refusal(&config, result, elapsed, "singleton_probe");
            assert!(
                matches!(TransportManager::get(), Err(TransportError::NotInitialized)),
                "a failed init must leave the singleton unset"
            );
        }

        planted.remove();
        let attempt = config.clone();
        let (result, _) = bounded(move || {
            TransportManager::init_with_config(transport_config("singleton_probe"), attempt)
        });

        let manager = result.expect("the singleton initializes once the stale state is gone");
        let installed = TransportManager::get().expect("the singleton is installed");
        assert!(Arc::ptr_eq(&manager, &installed));
        assert_eq!(registered_nodes(&config), 1);
        reclaim_state_files(&config);
    }
}

#[cfg(unix)]
mod unfinished_service_cleanup {
    //! Regression tests for dead-node cleanup of unfinished `.service` files
    //! and `.sl.<32 hex>` service lock-file reclamation under publisher churn.
    //!
    //! 1. When a node is killed while creating a service, it can leave a mode-0600
    //!    `.service` file alongside its `.service_tag`. Dead-node cleanup must
    //!    reclaim that unfinished service so a new node can create and use it.
    //! 2. When a live node holds a tag for a service whose `.service` file is
    //!    present (even unfinished at mode 0600), dead-node cleanup for another
    //!    killed node that also tagged the service must never remove the live
    //!    creator's `.service` file.
    //! 3. Repeatedly creating, advertising, withdrawing, and dropping ROS
    //!    publisher markers via `advertise_publisher` must not accumulate
    //!    `.sl.<32 hex>` service lock files, leaving zero after teardown.

    use std::fs::{self, Permissions};
    use std::io::{BufRead, BufReader, Read, Write};
    use std::os::unix::fs::{MetadataExt, PermissionsExt};
    use std::path::{Path, PathBuf};
    use std::process::{Child, ChildStderr, ChildStdout, Command, ExitStatus, Stdio};
    use std::sync::{mpsc, Arc, Mutex};
    use std::thread::JoinHandle;
    use std::time::Duration;

    use cerulion_core::testing::iceoryx_test_config;
    use cerulion_core::transport::rmw_graph_registry::{EndpointRecord, QosSnapshot};
    use cerulion_core::wire::MaxSliceLen;
    use cerulion_core::TransportManager;
    use iceoryx2::config::Config;
    use iceoryx2::node::{Node, NodeBuilder, NodeState};
    use iceoryx2::prelude::{
        ipc, CallbackProgression, Path as IoxPath, SemanticString, ServiceName,
    };
    use serial_test::serial;

    const CHILD_CONFIG_ENV: &str = "CER_UNFINISHED_SVC_CHILD_CONFIG";
    const CHILD_TOPIC_ENV: &str = "CER_UNFINISHED_SVC_CHILD_TOPIC";
    const CHILD_MODE_ENV: &str = "CER_UNFINISHED_SVC_CHILD_MODE";
    const CHILD_READY_MARKER: &str = "CHILD_READY";
    /// Bound waiting for the child test process to emit [`CHILD_READY_MARKER`],
    /// strictly shorter than the outer 20 s [`super::WATCHDOG`].
    const CHILD_READY_TIMEOUT: Duration = Duration::from_secs(10);

    #[derive(Clone, Default)]
    struct ChildDiagnostics {
        status: Option<ExitStatus>,
        stdout: String,
        stderr: String,
    }

    struct ChildState {
        child: Option<Child>,
        stdout_thread: Option<JoinHandle<String>>,
        stderr_thread: Option<JoinHandle<String>>,
        diagnostics: ChildDiagnostics,
    }

    impl ChildState {
        fn new(child: Child) -> Self {
            Self {
                child: Some(child),
                stdout_thread: None,
                stderr_thread: None,
                diagnostics: ChildDiagnostics::default(),
            }
        }

        /// Kill the child, reap it with `wait()`, then join both drain threads
        /// and retain their captured diagnostics. Idempotent across explicit
        /// teardown, `Drop`, and watchdog timeout cleanup.
        fn kill_reap_and_join(&mut self) -> ChildDiagnostics {
            if let Some(mut child) = self.child.take() {
                let _ = child.kill();
                self.diagnostics.status = child.wait().ok();
            }
            if let Some(handle) = self.stdout_thread.take() {
                self.diagnostics.stdout = handle.join().unwrap_or_default();
            }
            if let Some(handle) = self.stderr_thread.take() {
                self.diagnostics.stderr = handle.join().unwrap_or_default();
            }
            self.diagnostics.clone()
        }
    }

    #[derive(Clone, Default)]
    struct ChildReaper {
        children: Arc<Mutex<Vec<Arc<Mutex<ChildState>>>>>,
    }

    impl ChildReaper {
        fn register(&self, state: Arc<Mutex<ChildState>>) {
            let mut children = self
                .children
                .lock()
                .unwrap_or_else(std::sync::PoisonError::into_inner);
            children.push(state);
        }

        fn kill_and_wait_all(&self) {
            let states: Vec<Arc<Mutex<ChildState>>> = {
                let children = self
                    .children
                    .lock()
                    .unwrap_or_else(std::sync::PoisonError::into_inner);
                children.clone()
            };
            for state in states {
                let mut inner = state
                    .lock()
                    .unwrap_or_else(std::sync::PoisonError::into_inner);
                inner.kill_reap_and_join();
            }
        }
    }

    struct ChildGuard {
        state: Arc<Mutex<ChildState>>,
    }

    impl ChildGuard {
        fn new(child: Child, reaper: &ChildReaper) -> Self {
            let state = Arc::new(Mutex::new(ChildState::new(child)));
            reaper.register(Arc::clone(&state));
            Self { state }
        }

        fn take_stdio(&self) -> (ChildStdout, ChildStderr) {
            let mut inner = self
                .state
                .lock()
                .unwrap_or_else(std::sync::PoisonError::into_inner);
            let child = inner
                .child
                .as_mut()
                .expect("child handle must be present before taking stdio");
            let stdout = child.stdout.take().expect("capture child stdout");
            let stderr = child.stderr.take().expect("capture child stderr");
            (stdout, stderr)
        }

        fn set_stdout_thread(&self, handle: JoinHandle<String>) {
            let mut inner = self
                .state
                .lock()
                .unwrap_or_else(std::sync::PoisonError::into_inner);
            inner.stdout_thread = Some(handle);
        }

        fn set_stderr_thread(&self, handle: JoinHandle<String>) {
            let mut inner = self
                .state
                .lock()
                .unwrap_or_else(std::sync::PoisonError::into_inner);
            inner.stderr_thread = Some(handle);
        }

        fn kill_and_wait(&mut self) -> ChildDiagnostics {
            let mut inner = self
                .state
                .lock()
                .unwrap_or_else(std::sync::PoisonError::into_inner);
            inner.kill_reap_and_join()
        }
    }

    impl Drop for ChildGuard {
        fn drop(&mut self) {
            let _ = self.kill_and_wait();
        }
    }

    fn bounded_with_children<T: Send + 'static>(
        call: impl FnOnce(ChildReaper) -> T + Send + 'static,
    ) -> (T, Duration) {
        let reaper = ChildReaper::default();
        let watchdog_reaper = reaper.clone();
        super::bounded_with_cleanup(
            move || call(reaper),
            move || {
                watchdog_reaper.kill_and_wait_all();
            },
        )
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

    fn isolated_tempdir() -> tempfile::TempDir {
        // Keep iceoryx2 Unix datagram socket paths below macOS's 104-byte `sun_path` limit;
        // the default macOS `TMPDIR` under `/var/folders/.../T/` exceeds it.
        tempfile::tempdir_in("/tmp").expect("create isolated tempdir in /tmp")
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

    fn is_service_lock_file_name(name: &str) -> bool {
        name.strip_prefix(".sl.").is_some_and(|hex| {
            hex.len() == 32 && hex.bytes().all(|b| matches!(b, b'0'..=b'9' | b'a'..=b'f'))
        })
    }

    fn find_service_lock_files(root: &Path) -> Vec<PathBuf> {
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
                    .is_some_and(is_service_lock_file_name)
                {
                    found.push(path);
                }
            }
        }
        found.sort();
        found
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

    fn spawn_child_and_wait_ready(
        reaper: &ChildReaper,
        config_path: &Path,
        topic: &str,
        mode: &str,
    ) -> ChildGuard {
        let exe = std::env::current_exe().expect("locate current test executable");
        let child = Command::new(exe)
            .arg("--exact")
            .arg("unfinished_service_cleanup::child_service_holder_entrypoint")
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

        // Guard the child immediately and register it with the watchdog reaper
        // so any panic, readiness failure, timeout, or outer watchdog firing
        // kills, reaps, and joins both drain threads through the same path.
        let mut guard = ChildGuard::new(child, reaper);
        let (stdout, mut stderr) = guard.take_stdio();

        // Drain stderr continuously so a noisy child cannot block on a full pipe.
        let stderr_thread = std::thread::spawn(move || {
            let mut stderr_buf = String::new();
            if let Err(err) = stderr.read_to_string(&mut stderr_buf) {
                stderr_buf.push_str(&format!("[stderr read error: {err}]\n"));
            }
            stderr_buf
        });
        guard.set_stderr_thread(stderr_thread);

        let (ready_tx, ready_rx) = mpsc::channel();
        let stdout_thread = std::thread::spawn(move || {
            let mut reader = BufReader::new(stdout);
            let mut line = String::new();
            let mut captured_stdout = String::new();
            let mut signaled = false;
            loop {
                line.clear();
                match reader.read_line(&mut line) {
                    Ok(0) => break,
                    Ok(_) => {
                        if !signaled && line.contains(CHILD_READY_MARKER) {
                            signaled = true;
                            let _ = ready_tx.send(true);
                        } else {
                            captured_stdout.push_str(&line);
                        }
                    }
                    Err(err) => {
                        captured_stdout.push_str(&format!("[stdout read error: {err}]\n"));
                        break;
                    }
                }
            }
            if !signaled {
                let _ = ready_tx.send(false);
            }
            captured_stdout
        });
        guard.set_stdout_thread(stdout_thread);

        match ready_rx.recv_timeout(CHILD_READY_TIMEOUT) {
            Ok(true) => guard,
            Ok(false) => {
                let diag = guard.kill_and_wait();
                panic!(
                    "child exited or closed stdout before signaling ready (status={:?})\nstdout:\n{}\nstderr:\n{}",
                    diag.status, diag.stdout, diag.stderr
                );
            }
            Err(err) => {
                let diag = guard.kill_and_wait();
                panic!(
                    "child failed to signal ready within {CHILD_READY_TIMEOUT:?} ({err:?}, status={:?})\nstdout:\n{}\nstderr:\n{}",
                    diag.status, diag.stdout, diag.stderr
                );
            }
        }
    }

    /// Subprocess entrypoint invoked by the tests via `current_exe()`.
    /// No-op during normal `cargo test` runs when `CHILD_CONFIG_ENV` is unset.
    #[test]
    #[serial]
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
    #[serial]
    fn dead_node_cleanup_reclaims_unfinished_service_file_so_a_new_node_can_create_it() {
        bounded_with_children(|reaper| {
            let temp = isolated_tempdir();
            let cfg = isolated_temp_config(temp.path());
            let config_path = temp.path().join("iox2_config.json");
            fs::write(
                &config_path,
                serde_json::to_string(&cfg).expect("serialize config"),
            )
            .expect("write config file");

            let topic = "unfinished_service_cleanup_reclaim";
            let mut child = spawn_child_and_wait_ready(&reaper, &config_path, topic, "create");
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
        });
    }

    #[test]
    #[serial]
    fn dead_node_cleanup_never_removes_a_live_creators_service_file() {
        bounded_with_children(|reaper| {
            let temp = isolated_tempdir();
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
            let mut dead_peer = spawn_child_and_wait_ready(&reaper, &config_path, topic, "open");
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
        });
    }

    #[test]
    #[serial]
    fn publisher_churn_via_advertise_publisher_does_not_accumulate_service_locks() {
        super::bounded(|| {
            const CHURN_ITERATIONS: usize = 120;

            let temp = isolated_tempdir();
            let cfg = isolated_temp_config(temp.path());
            let tm = TransportManager::detached_with_config(
                super::transport_config("publisher_churn_probe"),
                cfg,
            )
            .expect("create isolated transport manager");
            let writer = tm.open_rmw_graph_writer();
            let topic = "/publisher_churn_lock_reclaim";
            let topic_config = tm.default_topic_config();

            let baseline_locks = find_service_lock_files(temp.path()).len();

            for _ in 0..CHURN_ITERATIONS {
                let port = tm
                    .create_publisher_with_topic_config(
                        topic,
                        MaxSliceLen::const_new(256),
                        0,
                        topic_config,
                    )
                    .expect("create publisher port");
                let record = EndpointRecord {
                    node_name: "churn_node".into(),
                    node_namespace: "/".into(),
                    type_name: "std_msgs/msg/UInt64".into(),
                    endpoint_gid: port.publisher_id().to_le_bytes(),
                    qos: QosSnapshot {
                        reliability: 1,
                        durability: 2,
                        history: 1,
                        requested_depth: 8,
                        provisioned_depth: 0,
                    },
                };
                writer
                    .advertise_publisher(topic, &record)
                    .expect("advertise ROS publisher marker");
                writer.withdraw_publisher(record.endpoint_gid);
                drop(port);
            }

            let locks_after_churn = find_service_lock_files(temp.path());
            assert!(
                locks_after_churn.len() <= baseline_locks,
                "expected .sl.<32 hex> service lock count after {CHURN_ITERATIONS} publisher churn \
                 iterations to stay <= baseline ({baseline_locks}), got {} files: {:?}",
                locks_after_churn.len(),
                locks_after_churn
            );

            drop(writer);
            drop(tm);

            let locks_after_teardown = find_service_lock_files(temp.path());
            assert!(
                locks_after_teardown.is_empty(),
                "expected 0 .sl.<32 hex> service lock files remaining after teardown, got {}: {:?}",
                locks_after_teardown.len(),
                locks_after_teardown
            );
        });
    }
}
