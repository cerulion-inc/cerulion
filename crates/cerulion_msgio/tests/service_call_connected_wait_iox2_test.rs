// SPDX-License-Identifier: AGPL-3.0-only
//! `service call` waits for a server and then sends its request once, so the
//! request must reach the server the wait counted, and a request that reached a
//! server must not be reported as lost to a full queue.
//!
//! The wait and the count after the send read the call client's own connections
//! (`ServiceClient::server_available` and `server_count`), not the number the
//! request topic's data service has registered: a server claims its slot in the
//! service a moment before an existing client can send to it, and a request
//! sent in that gap reaches nobody. With a server counted at the data service
//! but not yet connected, that is exit 3 with "the server's request queue was
//! full". The load test builds the shape `cerulion service call` has, a fresh
//! client per call and a server that comes up while it waits, with the server
//! created on a lowest-priority thread (what a busy host does to it). The gap is
//! microseconds wide, so on a quiet machine the load test passes with either
//! count; it pins the contract, and the other tests pin what the call reports.
//!
//! The service is `demo_srvs/srv/Echo`, `int64 value` for the request and for
//! the response. Every expected value is written by hand.

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use cerulion_core::transport::service::derive_client_guid;
use cerulion_core::wire::{MaxSliceLen, WireHeader};
use cerulion_core::TransportManager;
use cerulion_msgio::service::{
    resolve_store_service_types, service_call, service_call_gated, CallRequest, ServiceTypes,
};
use cerulion_msgio::text::{body_to_json, message_frame, EXIT_UNAVAILABLE, EXIT_USAGE};
use serial_test::serial;

/// Calls of the load test.
const ROUNDS: u64 = 500;

/// How long a call in the load test waits for a server and a response. Never
/// reached in a passing run.
const CALL_TIMEOUT: Duration = Duration::from_secs(5);

const SLICE: MaxSliceLen = MaxSliceLen::const_new(4 * 1024 * 1024);
const TYPE: &str = "demo_srvs/srv/Echo";

/// The answer every server in this file gives: `{"value": 7}`.
const ANSWER: &str = r#"{"value":7}"#;

fn store() -> tempfile::TempDir {
    let dir = tempfile::tempdir().expect("tempdir");
    let path = dir.path().join("demo_srvs/srv/Echo.srv");
    std::fs::create_dir_all(path.parent().unwrap()).unwrap();
    std::fs::write(path, "int64 value\n---\nint64 value\n").unwrap();
    dir
}

fn types(dir: &tempfile::TempDir) -> ServiceTypes {
    resolve_store_service_types(TYPE, Some(dir.path())).expect("types")
}

fn unique(tag: &str) -> String {
    use std::sync::atomic::AtomicU64;
    static N: AtomicU64 = AtomicU64::new(0);
    format!(
        "/c1417_msgio_svc/{tag}/{}/{}",
        std::process::id(),
        N.fetch_add(1, Ordering::Relaxed)
    )
}

/// Gives the calling thread the lowest scheduling priority, so it is the one a
/// busy machine preempts.
fn deprioritize_this_thread() {
    #[cfg(target_os = "macos")]
    // SAFETY: sets the QoS class of the calling thread; no pointers are passed.
    unsafe {
        libc::pthread_set_qos_class_self_np(libc::qos_class_t::QOS_CLASS_BACKGROUND, 0);
    }
    #[cfg(target_os = "linux")]
    // SAFETY: `gettid` and `setpriority` take and return plain integers; the
    // nice value applies to the calling thread only.
    unsafe {
        libc::setpriority(
            libc::PRIO_PROCESS,
            libc::syscall(libc::SYS_gettid) as libc::id_t,
            19,
        );
    }
}

/// A server on `service` that answers every request with [`ANSWER`] and records
/// the request as JSON, until `stop` is set. It reports itself ready once its
/// server exists.
struct Server {
    requests: Arc<Mutex<Vec<String>>>,
    stop: Arc<AtomicBool>,
    thread: Option<std::thread::JoinHandle<()>>,
}

impl Server {
    /// `serving` false makes a server that exists and never takes a request.
    fn start(service: &str, types: &ServiceTypes, low_priority: bool, serving: bool) -> Self {
        let requests = Arc::new(Mutex::new(Vec::new()));
        let stop = Arc::new(AtomicBool::new(false));
        let ready = Arc::new(AtomicBool::new(false));
        let thread = {
            let (requests, stop, ready) = (requests.clone(), stop.clone(), ready.clone());
            let service = service.to_string();
            let walker = types.walker.clone();
            let (request_type, response_type) = (types.request.clone(), types.response.clone());
            std::thread::spawn(move || {
                let request_hash = walker.schema_hash_for(&request_type).expect("request hash");
                let response_hash = walker
                    .schema_hash_for(&response_type)
                    .expect("response hash");
                let transport = TransportManager::get_or_init().expect("transport");
                let create = move || {
                    if low_priority {
                        deprioritize_this_thread();
                    }
                    transport
                        .create_service_server(&service, SLICE, request_hash, response_hash)
                        .expect("server")
                };
                // The server is created on a lowest-priority thread, which is where a
                // busy host makes the gap between its slot and its connection
                // wide, and served from this one: a thread at the lowest priority
                // can go seconds without running on a loaded machine.
                let mut server = if low_priority {
                    std::thread::spawn(create).join().expect("server creation")
                } else {
                    create()
                };
                let reply =
                    message_frame(&walker, &response_type, "value: 7", 0).expect("reply frame");
                ready.store(true, Ordering::SeqCst);
                while serving && !stop.load(Ordering::SeqCst) {
                    let mut got = None;
                    server
                        .try_take_one_request(|envelope, body| {
                            got = Some((
                                envelope,
                                body_to_json(&walker, request_hash, body).expect("request json"),
                            ))
                        })
                        .expect("take");
                    match got {
                        Some((envelope, json)) => {
                            requests.lock().unwrap().push(json);
                            server
                                .send_response(&envelope, &reply[WireHeader::SIZE..])
                                .expect("respond");
                        }
                        None => std::thread::yield_now(),
                    }
                }
                while !serving && !stop.load(Ordering::SeqCst) {
                    std::thread::sleep(Duration::from_millis(2)); // ALLOW: holds a server that never takes, until the test ends
                }
            })
        };
        // Owned before the wait, so a panic in it still stops and joins the thread.
        let server = Self {
            requests,
            stop,
            thread: Some(thread),
        };
        let began = Instant::now();
        while !ready.load(Ordering::SeqCst) && !low_priority {
            assert!(
                began.elapsed() < Duration::from_secs(10),
                "server never came up"
            );
            std::thread::yield_now();
        }
        server
    }

    /// Stop the server and return the requests it took.
    fn finish(mut self) -> Vec<String> {
        self.stop_and_join();
        self.requests.lock().unwrap().clone()
    }

    /// Stops the worker and waits for it, which frees the server's ports. Safe to
    /// call twice: the second call finds no thread. A worker that panicked is
    /// reported unless this thread is already unwinding.
    fn stop_and_join(&mut self) {
        self.stop.store(true, Ordering::SeqCst);
        if let Some(thread) = self.thread.take() {
            let joined = thread.join();
            if !std::thread::panicking() {
                joined.expect("server thread");
            }
        }
    }
}

impl Drop for Server {
    fn drop(&mut self) {
        self.stop_and_join();
    }
}

fn call<'a>(service: &'a str, request: &'a str, timeout: Duration) -> CallRequest<'a> {
    CallRequest {
        service,
        type_name: TYPE,
        request,
        timeout,
    }
}

/// A server that was up before the call gets the request once and its answer
/// comes back.
#[test]
#[serial]
fn a_server_that_is_up_gets_the_request_once_and_its_answer_comes_back() {
    let dir = store();
    let types = types(&dir);
    let service = unique("happy");
    let server = Server::start(&service, &types, false, true);
    let running = AtomicBool::new(true);
    let out = service_call(
        &call(&service, "value: 1417", Duration::from_secs(5)),
        &types,
        &running,
    );
    assert_eq!(out.expect("call"), ANSWER);
    assert_eq!(server.finish(), vec![r#"{"value":1417}"#.to_string()]);
}

/// The shape `cerulion service call` has: a fresh client per call, a server that
/// comes up while it waits, one request. No call may fail, and each request
/// arrives once with its value.
#[test]
#[serial]
fn a_call_reaches_a_server_that_comes_up_while_it_waits_in_every_round() {
    let dir = store();
    let types = types(&dir);
    let service = unique("load");
    // A client that stays open keeps the request topic's service alive across the
    // rounds, so each round's server attaches to a service that exists. Two
    // threads of one process that create the same service at once trip an
    // iceoryx2 registry check that two processes never meet, and the call and
    // its server are two processes in use.
    let request_hash = types.walker.schema_hash_for(&types.request).expect("hash");
    let response_hash = types.walker.schema_hash_for(&types.response).expect("hash");
    let _anchor = TransportManager::get_or_init()
        .expect("transport")
        .create_service_client(
            &service,
            derive_client_guid("c1417-anchor", &service, 0),
            SLICE,
            request_hash,
            response_hash,
        )
        .expect("anchor client");
    let running = AtomicBool::new(true);
    let mut failed = Vec::new();
    for round in 0..ROUNDS {
        let value = round as i64 + 1;
        let server = Server::start(&service, &types, true, true);
        let out = service_call(
            &call(&service, &format!("value: {value}"), CALL_TIMEOUT),
            &types,
            &running,
        );
        let took = server.finish();
        if !matches!(out.as_deref(), Ok(ANSWER)) || took != vec![format!(r#"{{"value":{value}}}"#)]
        {
            failed.push(format!("round {round}: {out:?}, server took {took:?}"));
        }
    }
    assert_eq!(failed, Vec::<String>::new(), "calls that did not complete");
}

/// A server that exists but never takes a request is not a full queue: the call
/// waits out its timeout for the response and says so, with no claim that the
/// request queue was full.
#[test]
#[serial]
fn a_request_a_server_never_answers_is_a_missing_response_not_a_full_queue() {
    let dir = store();
    let types = types(&dir);
    let service = unique("silent");
    let server = Server::start(&service, &types, false, false);
    let running = AtomicBool::new(true);
    let err = service_call(
        &call(&service, "value: 1", Duration::from_millis(400)),
        &types,
        &running,
    )
    .unwrap_err();
    server.finish();
    assert_eq!(err.exit_code(), EXIT_UNAVAILABLE);
    let text = err.to_string();
    assert!(
        text.starts_with(&format!(
            "service '{service}' sent no response within 0.4 s"
        )),
        "{text}"
    );
    assert!(!text.contains("queue was full"), "{text}");
}

/// A server that has left is not waited on as if it were there: the second call
/// finds no server and says so, and does not report a full queue.
#[test]
#[serial]
fn a_server_that_has_left_is_no_server() {
    let dir = store();
    let types = types(&dir);
    let service = unique("left");
    let running = AtomicBool::new(true);
    let server = Server::start(&service, &types, false, true);
    let first = service_call(
        &call(&service, "value: 2", Duration::from_secs(5)),
        &types,
        &running,
    );
    assert_eq!(first.expect("first call"), ANSWER);
    assert_eq!(server.finish(), vec![r#"{"value":2}"#.to_string()]);

    let err = service_call(
        &call(&service, "value: 3", Duration::from_millis(300)),
        &types,
        &running,
    )
    .unwrap_err();
    assert_eq!(err.exit_code(), EXIT_UNAVAILABLE);
    assert!(
        err.to_string().starts_with("no server for service"),
        "{err}"
    );
}

/// Two calls to the same server give the same answer and the same request, in
/// the same order.
#[test]
#[serial]
fn the_same_calls_give_the_same_answers_and_requests_on_every_run() {
    let dir = store();
    let types = types(&dir);
    let service = unique("twice");
    let running = AtomicBool::new(true);
    let mut runs = Vec::new();
    for _ in 0..2 {
        let server = Server::start(&service, &types, false, true);
        let answers: Vec<String> = ["value: 5", "value: 6"]
            .iter()
            .map(|request| {
                service_call(
                    &call(&service, request, Duration::from_secs(5)),
                    &types,
                    &running,
                )
                .expect("call")
            })
            .collect();
        runs.push((answers, server.finish()));
    }
    let want = (
        vec![ANSWER.to_string(), ANSWER.to_string()],
        vec![r#"{"value":5}"#.to_string(), r#"{"value":6}"#.to_string()],
    );
    assert_eq!(runs, vec![want.clone(), want]);
}

/// No server in the timeout is exit 3 naming the service and its request topic.
#[test]
#[serial]
fn no_server_within_the_timeout_is_exit_3_naming_the_request_topic() {
    let dir = store();
    let types = types(&dir);
    let service = unique("absent");
    let running = AtomicBool::new(true);
    // A machine that pauses for seconds makes one call late. A call that does not
    // keep its timeout is late all three times.
    let mut late = Vec::new();
    while late.len() < 3 {
        let began = Instant::now();
        let err = service_call(
            &call(&service, "value: 1", Duration::from_millis(300)),
            &types,
            &running,
        )
        .unwrap_err();
        assert_eq!(err.exit_code(), EXIT_UNAVAILABLE);
        assert_eq!(
            err.to_string(),
            format!(
                "no server for service '{service}' on this machine within 0.3 s (nothing \
                 subscribes to svc{service}/request)"
            )
        );
        let took = began.elapsed();
        if took < Duration::from_secs(3) {
            return;
        }
        late.push(took);
    }
    panic!("three calls with a 0.3 s timeout took {late:?}");
}

/// A call stopped before its request goes out sends nothing, whether `running`
/// is cleared or the gate does not run the send; a request that does not fit its
/// type or a type nobody knows fails before anything opens.
#[test]
#[serial]
fn a_stopped_call_a_bad_request_and_an_unknown_type_send_nothing() {
    let dir = store();
    let types = types(&dir);
    let service = unique("refused");
    let server = Server::start(&service, &types, false, true);
    let timeout = Duration::from_secs(5);

    let cleared = AtomicBool::new(false);
    let err = service_call(&call(&service, "value: 1", timeout), &types, &cleared).unwrap_err();
    assert_eq!(err.exit_code(), EXIT_UNAVAILABLE);

    let running = AtomicBool::new(true);
    let err = service_call_gated(
        &call(&service, "value: 1", timeout),
        &types,
        &running,
        |_send| {},
    )
    .unwrap_err();
    assert_eq!(err.exit_code(), EXIT_UNAVAILABLE);
    assert_eq!(
        err.to_string(),
        format!("the call to '{service}' was stopped before its request was sent")
    );

    let err = service_call(
        &call(&service, r#"value: "fast""#, timeout),
        &types,
        &running,
    )
    .unwrap_err();
    assert_eq!(err.exit_code(), cerulion_msgio::text::EXIT_ENCODE);

    let err = resolve_store_service_types("demo_srvs/srv/Missing", Some(dir.path()))
        .err()
        .expect("unknown type");
    assert_eq!(err.exit_code(), EXIT_USAGE);

    assert_eq!(server.finish(), Vec::<String>::new());
}
