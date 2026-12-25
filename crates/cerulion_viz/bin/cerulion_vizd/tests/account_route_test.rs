// SPDX-License-Identifier: AGPL-3.0-only
//! Real vizd control requests must preserve account refusals without LAN fallback.
//! Each daemon has isolated shared memory, no network configuration, a memory
//! render sink, and an injected refusing query plane. Run this binary serially.

#![cfg(unix)]

use std::io::{BufRead, BufReader, ErrorKind, Write};
use std::os::unix::net::UnixStream;
use std::path::PathBuf;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

use cerulion_core::clock::VirtualClock;
use cerulion_core::transport::{TransportConfig, TransportManager};
use cerulion_core::{CatalogReply, SchemaReply};
use cerulion_viz::schema_registry::builtin_walker;
use cerulion_viz::sink::SinkState;
use cerulion_viz::worker::VizLogWorker;
use cerulion_vizd::{start_with_demand_plane, DemandPlane, DEFAULT_POLL_INTERVAL};
use serde_json::{json, Value};

const CATALOG_REFUSAL: &str = "account catalog authorization revoked";
const SCHEMA_REFUSAL: &str = "account schema authorization revoked";
const ROUTE_REFUSAL: &str = "account robot route requires 64 lowercase hexadecimal digits";
/// SO_RCVTIMEO and SO_SNDTIMEO on the test client's control socket: each recv
/// or send gives up after this long.
const BOUND: Duration = Duration::from_secs(15);

#[derive(Default)]
struct RefusingPlane {
    catalogs: AtomicUsize,
    schemas: AtomicUsize,
    demands: AtomicUsize,
    releases: AtomicUsize,
}

impl DemandPlane for RefusingPlane {
    fn demand(&self, _robot: &str, _topic: &str, _schema_hash: u64) -> Result<(), String> {
        self.demands.fetch_add(1, Ordering::SeqCst);
        Err("test forbids creating a demand".into())
    }

    fn release(&self, _robot: &str, _topic: &str) -> Result<(), String> {
        self.releases.fetch_add(1, Ordering::SeqCst);
        Ok(())
    }

    fn query_catalog(&self, _robot: &str) -> Result<Vec<CatalogReply>, String> {
        self.catalogs.fetch_add(1, Ordering::SeqCst);
        Err(CATALOG_REFUSAL.into())
    }

    fn query_catalog_all(&self) -> Result<Vec<CatalogReply>, String> {
        panic!("an explicit robot must not fall back to a robot-less catalog query")
    }

    fn query_schema(&self, _robot: &str, _requested: &str) -> Result<Vec<SchemaReply>, String> {
        self.schemas.fetch_add(1, Ordering::SeqCst);
        Err(SCHEMA_REFUSAL.into())
    }
}

impl RefusingPlane {
    fn assert_calls(&self, catalogs: usize, schemas: usize) {
        assert_eq!(self.catalogs.load(Ordering::SeqCst), catalogs);
        assert_eq!(self.schemas.load(Ordering::SeqCst), schemas);
        assert_eq!(self.demands.load(Ordering::SeqCst), 0);
        assert_eq!(self.releases.load(Ordering::SeqCst), 0);
    }
}

fn read_line_with_diagnostic(
    reader: &mut BufReader<UnixStream>,
    request: &str,
    bound: Duration,
) -> String {
    let started = Instant::now();
    let mut reply = String::new();
    match reader.read_line(&mut reply) {
        Ok(read) => assert_ne!(
            read, 0,
            "the daemon closed the connection before it answered {request}"
        ),
        Err(error) if matches!(error.kind(), ErrorKind::WouldBlock | ErrorKind::TimedOut) => {
            panic!(
                "no complete reply to {request} within {bound:?} ({:?} elapsed, \
                 received {reply:?}): {error}",
                started.elapsed()
            )
        }
        Err(error) => panic!("reading the reply to {request}: {error}"),
    }
    reply
}

fn write_line_with_diagnostic(writer: &mut UnixStream, request: &Value, bound: Duration) {
    let started = Instant::now();
    match writeln!(writer, "{request}") {
        Ok(()) => {}
        Err(error) if matches!(error.kind(), ErrorKind::WouldBlock | ErrorKind::TimedOut) => {
            panic!(
                "writing {request} did not finish within {bound:?} ({:?} elapsed): {error}",
                started.elapsed()
            )
        }
        Err(error) => panic!("writing {request}: {error}"),
    }
}

struct Client {
    writer: UnixStream,
    reader: BufReader<UnixStream>,
}

impl Client {
    fn connect(socket: &std::path::Path) -> Self {
        let writer = UnixStream::connect(socket).expect("connect test daemon");
        writer.set_read_timeout(Some(BOUND)).unwrap();
        writer.set_write_timeout(Some(BOUND)).unwrap();
        let mut reader = BufReader::new(writer.try_clone().unwrap());
        let hello = read_line_with_diagnostic(&mut reader, "hello", BOUND);
        let _: Value = serde_json::from_str(&hello).expect("hello JSON");
        Self { writer, reader }
    }

    fn request(&mut self, request: Value) -> Value {
        write_line_with_diagnostic(&mut self.writer, &request, BOUND);
        let reply = read_line_with_diagnostic(&mut self.reader, &request.to_string(), BOUND);
        serde_json::from_str(&reply).expect("reply JSON")
    }

    fn attach(&mut self, robot: &str, schema: Option<&str>) -> Value {
        self.request(json!({
            "id": 17,
            "method": "attach",
            "topic": "/account_test/vector",
            "robot": robot,
            "schema": schema,
        }))
    }
}

struct TestDirectory(PathBuf);

impl Drop for TestDirectory {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

/// Run `body`, then tear down `shutdown`. On a normal return `shutdown` runs
/// synchronously so every daemon thread is joined before the test exits. On a
/// panic (such as a client timeout while a daemon connection thread is stuck),
/// `shutdown` runs on a helper thread with a bounded wait so a wedged join
/// cannot hang unwinding and swallow the timeout panic text.
fn run_with_bounded_shutdown_on_panic(
    body: impl FnOnce(),
    shutdown: impl FnOnce() + Send + 'static,
    panic_shutdown_bound: Duration,
) {
    match std::panic::catch_unwind(std::panic::AssertUnwindSafe(body)) {
        Ok(()) => shutdown(),
        Err(payload) => {
            let (tx, rx) = std::sync::mpsc::channel();
            std::thread::spawn(move || {
                shutdown();
                let _ = tx.send(());
            });
            let _ = rx.recv_timeout(panic_shutdown_bound);
            std::panic::resume_unwind(payload);
        }
    }
}

fn with_daemon(test: impl FnOnce(&mut Client, &RefusingPlane)) {
    static NEXT: AtomicUsize = AtomicUsize::new(0);
    let suffix = format!(
        "{}_{}",
        std::process::id(),
        NEXT.fetch_add(1, Ordering::Relaxed)
    );
    let directory = TestDirectory(PathBuf::from(format!("/tmp/cer-viz-account-{suffix}")));
    std::fs::create_dir(&directory.0).expect("create unique test directory");
    let socket = directory.0.join("vizd.sock");
    let manager = TransportManager::init_for_test(
        TransportConfig {
            node_name: format!("account_viz_{suffix}"),
            clock: Arc::new(VirtualClock::new()),
            subscriber_buffer_size: 16,
            network: None,
        },
        cerulion_core::testing::iceoryx_test_config(),
    )
    .expect("isolated transport");
    let (recording, _storage) = rerun::RecordingStreamBuilder::new("account_route_test")
        .recording_id(suffix)
        .memory()
        .expect("memory sink");
    let worker = VizLogWorker::spawn(recording, builtin_walker(), SinkState::new()).unwrap();
    let plane = Arc::new(RefusingPlane::default());
    let mut daemon = start_with_demand_plane(
        socket.clone(),
        DEFAULT_POLL_INTERVAL,
        manager,
        worker,
        builtin_walker(),
        None,
        plane.clone(),
    )
    .expect("start isolated daemon");
    run_with_bounded_shutdown_on_panic(
        || {
            let mut client = Client::connect(&socket);
            test(&mut client, &plane);
        },
        move || daemon.shutdown(),
        Duration::from_secs(2),
    );
}

fn assert_refusal(reply: &Value, error: &str) {
    assert_eq!(reply["id"], 17);
    assert_eq!(reply["ok"], false);
    assert_eq!(reply["error"], error);
    assert_eq!(reply["topic"], "/account_test/vector");
    assert!(
        reply.get("retry").is_none(),
        "refusal must not invite retry: {reply}"
    );
}

#[test]
fn account_catalog_and_schema_refusals_survive_the_real_control_socket() {
    with_daemon(|client, plane| {
        let robot = cerulion_netd::account_access::robot_route(&[0xab; 32]);
        for _ in 0..2 {
            assert_refusal(&client.attach(&robot, None), CATALOG_REFUSAL);
            assert_refusal(
                &client.attach(&robot, Some("account_test/RemoteOnly")),
                SCHEMA_REFUSAL,
            );
        }
        // Both schema-less and pinned attaches consult the catalog (pinned
        // attaches read the optional wire hash for recipe-3 robots, falling
        // back to recipe 4 when the catalog refuses or is unavailable).
        plane.assert_calls(4, 2);
        let listed = client.request(json!({ "id": 18, "method": "list" }));
        assert_eq!(listed["ok"], true);
        assert_eq!(listed["attached"], json!([]));
    });
}

#[test]
fn malformed_reserved_routes_are_refused_even_with_a_known_pinned_schema() {
    with_daemon(|client, plane| {
        let valid = cerulion_netd::account_access::robot_route(&[0xab; 32]);
        let malformed = [
            "account:".to_string(),
            "account:bad".to_string(),
            format!(" {valid}"),
            format!("{valid}\t"),
            format!("account:{}", "AB".repeat(32)),
            format!("account:{}g0", "ab".repeat(31)),
        ];
        for robot in malformed {
            for schema in [
                None,
                Some("geometry_msgs/Vector3"),
                Some("account_test/RemoteOnly"),
            ] {
                assert_refusal(&client.attach(&robot, schema), ROUTE_REFUSAL);
            }
        }
        plane.assert_calls(0, 0);
    });
}

#[test]
fn ordinary_lan_names_keep_the_existing_transient_fallback() {
    with_daemon(|client, plane| {
        for schema in [None, Some("account_test/RemoteOnly")] {
            let reply = client.attach("ordinary-robot", schema);
            assert_eq!(reply["ok"], false);
            assert!(reply["error"]
                .as_str()
                .unwrap()
                .contains("not network-configured"));
        }
        plane.assert_calls(2, 1);
    });
}

#[test]
fn timeout_diagnostics_and_stuck_shutdown_preserve_panic_text() {
    let panic_text = |payload: Box<dyn std::any::Any + Send>| -> String {
        payload
            .downcast_ref::<String>()
            .cloned()
            .or_else(|| payload.downcast_ref::<&str>().map(|s| (*s).to_owned()))
            .unwrap_or_default()
    };

    // Hello read timeout names "hello" and elapsed time.
    let (client, _peer) = UnixStream::pair().expect("unix stream pair");
    let short = Duration::from_millis(50);
    client.set_read_timeout(Some(short)).unwrap();
    let mut reader = BufReader::new(client);
    let hello_err = panic_text(
        std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            read_line_with_diagnostic(&mut reader, "hello", short);
        }))
        .expect_err("silent peer must time out hello"),
    );
    assert!(
        hello_err.contains("hello") && hello_err.contains("elapsed"),
        "hello timeout must name hello and elapsed time, got: {hello_err}"
    );

    // Request write failure names the request instead of a bare errno.
    let (mut writer, peer) = UnixStream::pair().expect("unix stream pair");
    drop(peer);
    let req = json!({ "id": 19, "method": "list" });
    let write_err = panic_text(
        std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            write_line_with_diagnostic(&mut writer, &req, short);
        }))
        .expect_err("closed peer must fail write"),
    );
    assert!(
        write_err.contains("\"method\":\"list\""),
        "write failure must name the request, got: {write_err}"
    );

    // A stuck shutdown during unwinding must not swallow the original timeout panic. A
    // machine that pauses for seconds makes one of three tries late.
    let limit = Duration::from_secs(2);
    let mut late = Vec::new();
    while late.len() < 3 {
        let (release_tx, release_rx) = std::sync::mpsc::channel::<()>();
        let started = Instant::now();
        let unwound = panic_text(
            std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                run_with_bounded_shutdown_on_panic(
                    || panic!("no complete reply to list within 15s (15.0s elapsed)"),
                    // Stuck until released, but not for ever: a helper that waited on
                    // this thread would return after 10 s, far past the limit.
                    move || {
                        let _ = release_rx.recv_timeout(Duration::from_secs(10));
                    },
                    Duration::from_millis(50),
                );
            }))
            .expect_err("original timeout panic must propagate"),
        );
        let took = started.elapsed();
        let _ = release_tx.send(());
        assert!(
            unwound.contains("no complete reply to list within 15s"),
            "original timeout panic text must survive stuck shutdown, got: {unwound}"
        );
        if took < limit {
            return;
        }
        late.push(took);
    }
    panic!("bounded panic shutdown must not block on a stuck thread; three took {late:?}");
}
