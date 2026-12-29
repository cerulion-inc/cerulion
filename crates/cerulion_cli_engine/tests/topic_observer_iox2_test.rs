// SPDX-License-Identifier: AGPL-3.0-only
//! End-to-end pins for the EVENT-DRIVEN `cerulion topic echo` /
//! `topic hz` observer loops over real iceoryx2 shared memory.
//!
//! The observers now block on the subscriber's iceoryx2 event listener
//! (`wait_for_message`) instead of a `try_receive` + sleep poll loop:
//!  - a data event wakes them the instant a frame arrives (µs display
//!    latency, zero idle CPU while data flows);
//!  - on timeout they STILL drain the queue, so a NON-NOTIFYING publisher
//!    (a foreign raw-iceoryx2 writer that puts data on `{topic}/data`
//!    without ringing `{topic}/event`) degrades to heartbeat-cadence
//!    batched display rather than silence (Principle #6: no data loss).
//!
//! These tests open REAL iceoryx2 SHM services on the process-global
//! namespace (the observers call `TransportManager::get_or_init()` /
//! `Config::global_config()`), so they are `#[serial]` and must run with
//! `--test-threads=1`. Run them on their own (the machine's SHM is shared
//! across the workspace). Topic names are pid + nanos
//! unique so a stale service from a prior run cannot collide.
//!
//! Run:
//! ```bash
//! cargo test -p cerulion_cli_engine --test topic_observer_iox2_test -- --test-threads=1
//! ```

#[cfg(unix)]
#[path = "../src/fresh_executable.rs"]
mod fresh_executable;

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::thread::JoinHandle;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use cerulion_cli_engine::topic_cmd::{
    topic_echo, topic_hz, topic_info, STD_MSGS_STRING_SCHEMA_HASH,
};
use cerulion_core::{PubSubEvent, WireHeader};
use iceoryx2::service::port_factory::PortFactory as _;
use serial_test::serial;

/// The raw iceoryx2 service policy used by the foreign-writer fixtures.
/// The on-SHM service identity is identical across `ipc::Service` and the
/// `ipc_threadsafe::Service` the CLI subscriber uses (only the in-process
/// port-wrapping policy differs), so a service created here opens fine via
/// the CLI's open-only subscriber — see `open_only_subscriber_iox2_test.rs`.
type RawService = iceoryx2::service::ipc::Service;

/// A pid + nanosecond unique canonical (`/`-prefixed) topic name so a stale
/// SHM service from a prior run on the shared Mac cannot collide.
fn unique_topic(tag: &str) -> String {
    let nanos = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap()
        .as_nanos();
    format!("/{tag}/{}/{}", std::process::id(), nanos)
}

/// Build a wire frame for a `std_msgs/String`-shaped payload that
/// `topic_echo` prints as the YAML line `data: "<s>"`.
///
/// Layout: 40-byte [`WireHeader`] (schema hash = the pinned
/// `std_msgs/String` hash so echo recognizes it), then the payload — an
/// 8-byte offset table (`offset = 8`, `len = s.len()`) followed by the
/// UTF-8 bytes. `total_size` is the full frame length.
fn build_string_frame(seq: u32, ts_ns: u64, s: &str) -> Vec<u8> {
    let sbytes = s.as_bytes();
    let payload_len = 8 + sbytes.len();
    let total = WireHeader::SIZE + payload_len;
    let mut frame = vec![0u8; total];

    let mut header = WireHeader::new(STD_MSGS_STRING_SCHEMA_HASH, seq, ts_ns);
    header.total_size = total as u32;
    header.write_to_buf(&mut frame[..WireHeader::SIZE]);

    let payload = &mut frame[WireHeader::SIZE..];
    payload[0..4].copy_from_slice(&8u32.to_le_bytes()); // offset
    payload[4..8].copy_from_slice(&(sbytes.len() as u32).to_le_bytes()); // len
    payload[8..8 + sbytes.len()].copy_from_slice(sbytes);
    frame
}

/// Build a bare 40-byte frame (header only, empty payload) carrying an
/// arbitrary `schema_hash` — `topic_info` reads only the header, so this drives
/// the unknown-hash resolution arm without a decodable payload.
fn build_frame_with_hash(hash: u64, seq: u32, ts_ns: u64) -> Vec<u8> {
    let mut frame = vec![0u8; WireHeader::SIZE];
    let mut header = WireHeader::new(hash, seq, ts_ns);
    header.total_size = WireHeader::SIZE as u32;
    header.write_to_buf(&mut frame);
    frame
}

/// RAII env-var guard for the `#[serial]` kill-switch tests (restores
/// the prior value on drop, panic-safe).
struct EnvGuard {
    key: &'static str,
    prev: Option<String>,
}

impl EnvGuard {
    fn set(key: &'static str, val: &str) -> Self {
        let prev = std::env::var(key).ok();
        std::env::set_var(key, val);
        Self { key, prev }
    }
}

impl Drop for EnvGuard {
    fn drop(&mut self) {
        match &self.prev {
            Some(v) => std::env::set_var(self.key, v),
            None => std::env::remove_var(self.key),
        }
    }
}

/// Recipient and listener notification counts returned by a single publish.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct PublishCounts {
    recipients: usize,
    notified: usize,
}

/// A foreign raw-iceoryx2 writer on `{topic}/data` (+ optionally
/// `{topic}/event`). Holding the node/services/ports alive keeps the
/// topic discoverable by `topic list` for the whole test.
struct RawTopicWriter {
    topic: String,
    // Order-independent liveness holders; the publisher is the port we send on.
    _node: iceoryx2::node::Node<RawService>,
    _data_service:
        iceoryx2::service::port_factory::publish_subscribe::PortFactory<RawService, [u8], ()>,
    publisher: iceoryx2::port::publisher::Publisher<RawService, [u8], ()>,
    /// Present only for the NOTIFYING fixture; `None` = pure data writer
    /// (the adversarial timeout-drain case).
    notifier: Option<iceoryx2::port::notifier::Notifier<RawService>>,
    event_service: Option<iceoryx2::service::port_factory::event::PortFactory<RawService>>,
}

impl RawTopicWriter {
    /// Create the `{topic}/data` publish-subscribe service (+ a publisher)
    /// and, when `notifying`, the `{topic}/event` service (+ a notifier).
    fn new(topic: &str, notifying: bool) -> Self {
        let node = iceoryx2::node::NodeBuilder::new()
            .create::<RawService>()
            .expect("raw iceoryx2 node");

        let data_name: iceoryx2::service::service_name::ServiceName = format!("{topic}/data")
            .as_str()
            .try_into()
            .expect("data name");
        let data_service = node
            .service_builder(&data_name)
            .publish_subscribe::<[u8]>()
            // Room for several frames between the observer's drains.
            .subscriber_max_buffer_size(16)
            .create_with_attributes(
                &cerulion_core::transport::wire_header_attribute::data_service_specifier()
                    .expect("attribute"),
            )
            .expect("raw data service");
        let publisher = data_service
            .publisher_builder()
            .initial_max_slice_len(4096)
            .create()
            .expect("raw publisher");

        let (event_service, notifier) = if notifying {
            let event_name: iceoryx2::service::service_name::ServiceName = format!("{topic}/event")
                .as_str()
                .try_into()
                .expect("event name");
            let event_service = node
                .service_builder(&event_name)
                .event()
                .create()
                .expect("raw event service");
            let notifier = event_service
                .notifier_builder()
                .create()
                .expect("raw notifier");
            (Some(event_service), Some(notifier))
        } else {
            (None, None)
        };

        Self {
            topic: topic.to_string(),
            _node: node,
            _data_service: data_service,
            publisher,
            notifier,
            event_service,
        }
    }

    /// Publish one wire frame into `{topic}/data`, optionally ring
    /// `SentSample`, and return both the connected subscriber recipient count
    /// and the notified event-listener count.
    fn publish_with_counts(&self, frame: &[u8]) -> PublishCounts {
        let mut sample = self
            .publisher
            .loan_slice_uninit(frame.len())
            .expect("raw publisher loan");
        let buf = sample.payload_mut();
        for (i, &b) in frame.iter().enumerate() {
            buf[i].write(b);
        }
        // SAFETY: bytes [0, frame.len()) were all initialized above.
        let sample = unsafe { sample.assume_init() };
        let recipients = sample.send().expect("raw publisher send");

        let notified = match &self.notifier {
            Some(notifier) => notifier
                .notify_with_custom_event_id(PubSubEvent::SentSample.into())
                .expect("raw notify SentSample"),
            None => 0,
        };
        PublishCounts {
            recipients,
            notified,
        }
    }

    /// Publish one wire frame into `{topic}/data` and return how many
    /// subscribers the send reached. Rings the `SentSample` event ONLY if this
    /// writer was built notifying; the adversarial fixture never notifies,
    /// forcing the observer's timeout-drain path.
    fn publish(&self, frame: &[u8]) -> usize {
        self.publish_with_counts(frame).recipients
    }

    /// [`Self::publish`] for a frame the observer under test must take: a send
    /// that reaches nobody fails the test at the send, naming the topic,
    /// instead of leaving the test to wait out its deadline. Call it only after
    /// [`Self::await_connected`] returned `true`; the count of recipients proves
    /// delivery to that observer while it is the only subscriber on the topic.
    fn publish_to_reader(&self, frame: &[u8]) {
        let reached = self.publish(frame);
        assert!(
            reached >= 1,
            "a send reached no subscriber on {} although one was connected",
            self.topic
        );
    }

    /// Wait until this writer's publisher is connected to at least `n`
    /// subscribers (and, for a notifying writer, at least `n` event listeners
    /// are attached on `{topic}/event`), then return `true`.
    /// Reading the publisher's own count runs the connection update a send
    /// runs, so the next send reaches the subscriber counted. Waiting for
    /// `number_of_listeners() >= n` closes the window between data-subscriber
    /// creation and event-listener creation in `finish_subscriber`, ensuring
    /// the first `notify_with_custom_event_id` actually notifies the observer.
    /// Returns `false`, without sleeping or retrying a send, when `abort()`
    /// turns true or `deadline` passes first.
    fn await_connected(
        &self,
        n: usize,
        deadline: std::time::Instant,
        abort: impl Fn() -> bool,
    ) -> bool {
        loop {
            let subscribers_ready = self
                .publisher
                .number_of_connected_subscribers()
                .expect("raw publisher connection update")
                >= n;
            let listeners_ready = match &self.event_service {
                Some(event_service) => event_service.dynamic_config().number_of_listeners() >= n,
                None => true,
            };
            if subscribers_ready && listeners_ready {
                return true;
            }
            if abort() || std::time::Instant::now() >= deadline {
                return false;
            }
            std::thread::yield_now();
        }
    }
}

/// An observer thread that is stopped and joined when this drops, so an assert
/// or a send that panics before the test reaches its own join does not leave
/// the observer running into the next test. The stop flag is made here and
/// handed to the body, so the flag the guard clears is the one the body reads.
struct ObserverThread<T> {
    running: Arc<AtomicBool>,
    handle: Option<JoinHandle<T>>,
}

impl<T: Send + 'static> ObserverThread<T> {
    /// Run `body` on a thread with the flag the observer stops on. A body that
    /// has no loop to stop (`topic info`) ignores it and ends on its own.
    fn spawn(body: impl FnOnce(Arc<AtomicBool>) -> T + Send + 'static) -> Self {
        let running = Arc::new(AtomicBool::new(true));
        let for_body = Arc::clone(&running);
        Self {
            running,
            handle: Some(std::thread::spawn(move || body(for_body))),
        }
    }

    fn is_finished(&self) -> bool {
        self.handle.as_ref().is_none_or(JoinHandle::is_finished)
    }

    /// Stop the observer, wait for it and return what it produced.
    fn finish(mut self) -> T {
        self.running.store(false, Ordering::Relaxed);
        self.handle
            .take()
            .expect("observer handle")
            .join()
            .expect("observer thread")
    }
}

impl<T> Drop for ObserverThread<T> {
    fn drop(&mut self) {
        self.running.store(false, Ordering::Relaxed);
        if let Some(handle) = self.handle.take() {
            let _ = handle.join();
        }
    }
}

/// Run `f` while a background thread rings `{topic}/event` as fast as
/// it can, publishing NOTHING — the progress-free event churn that would
/// otherwise pin a core. The flood stops when the returned guard drops.
struct NotifyFlood {
    stop: Arc<AtomicBool>,
    handle: Option<JoinHandle<u64>>,
}

impl NotifyFlood {
    fn start(topic: &str) -> Self {
        let stop = Arc::new(AtomicBool::new(false));
        let topic = topic.to_string();
        let stop_c = stop.clone();
        let handle = std::thread::spawn(move || {
            // A SEPARATE notifier on the same event service — the fixture's own
            // writer stays available to the test for real publishes.
            let node = iceoryx2::node::NodeBuilder::new()
                .create::<RawService>()
                .expect("flood node");
            let event_name: iceoryx2::service::service_name::ServiceName = format!("{topic}/event")
                .as_str()
                .try_into()
                .expect("event name");
            let svc = node
                .service_builder(&event_name)
                .event()
                .open_or_create()
                .expect("flood event service");
            let notifier = svc.notifier_builder().create().expect("flood notifier");
            let mut rung = 0u64;
            while !stop_c.load(Ordering::Relaxed) {
                if notifier
                    .notify_with_custom_event_id(PubSubEvent::SentSample.into())
                    .is_ok()
                {
                    rung += 1;
                }
                // Yield so a low-core runner still schedules the observer: the
                // point is a HIGH event rate, not starving the thread under
                // test. Hundreds of thousands of wakes/s is far more than
                // enough to drive an unpaced loop into a tight spin.
                std::thread::yield_now();
            }
            rung
        });
        Self {
            stop,
            handle: Some(handle),
        }
    }

    /// Stop the flood and return how many notifications it managed to ring.
    fn stop(mut self) -> u64 {
        self.stop.store(true, Ordering::Relaxed);
        self.handle
            .take()
            .expect("flood handle")
            .join()
            .unwrap_or(0)
    }
}

impl Drop for NotifyFlood {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(h) = self.handle.take() {
            let _ = h.join();
        }
    }
}

/// The anti-vacuity floor for the flood fixture — proof the notifier
/// thread really started and rang REPEATEDLY, so a `paced > 0` assertion is not
/// being satisfied by some other path.
///
/// Deliberately modest, and NOT the load-bearing assertion. The pin is
/// `observer_pacing_engaged_count() > 0`; this only rules out a fixture that
/// silently did nothing. A 10,000-ring floor fails on
/// a contended desk at 1,620 — an absolute event-count floor is a function of
/// the flood thread's scheduler share, i.e. exactly the load-sensitive class
/// these arms avoid everywhere else. 200 is ~25x the eight
/// consecutive progress-free iterations pacing needs, so it still proves a
/// genuine flood, while an idle desk rings 2-3 million.
const MIN_FLOOD_EVENTS: u64 = 200;

/// The CALLING THREAD's own CPU time, for the DIAGNOSTIC print in the
/// flood arm.
///
/// Thread-scoped, not process-scoped, deliberately: the flood fixture spins a
/// thread of its own on purpose, so a process-wide reading is ~a full core no
/// matter how well the observer behaves and would say nothing about the loop
/// under test.
///
/// Never asserted on. A CPU-percentage gate fails OPEN on a loaded runner —
/// a starved spinner accumulates LESS CPU and so passes the very check meant to
/// catch it (the class) — so the enforceable contract lives in the pure
/// `decide_observer_pacing` oracle vectors and this is evidence for a human.
fn thread_cpu_time() -> Duration {
    let mut ts: libc::timespec = unsafe { std::mem::zeroed() };
    // SAFETY: `ts` is a valid, zeroed `timespec` this call fills in.
    if unsafe { libc::clock_gettime(libc::CLOCK_THREAD_CPUTIME_ID, &mut ts) } != 0 {
        return Duration::ZERO;
    }
    Duration::from_secs(ts.tv_sec as u64) + Duration::from_nanos(ts.tv_nsec as u64)
}

/// Spawn `topic_hz` like [`spawn_hz`], additionally reporting how much CPU the
/// OBSERVER THREAD itself burned (the diagnostic).
fn spawn_hz_timed(topic: String) -> ObserverThread<(ObserverOutcome, Duration)> {
    ObserverThread::spawn(move |running| {
        let mut buf: Vec<u8> = Vec::new();
        let cpu_before = thread_cpu_time();
        let res = topic_hz(&topic, None, running, &mut buf);
        let cpu = thread_cpu_time().saturating_sub(cpu_before);
        ((res, String::from_utf8_lossy(&buf).into_owned()), cpu)
    })
}

/// A finished observer run: its `Result` + everything it wrote to the
/// output sink before `running` was cleared.
type ObserverOutcome = (cerulion_cli_engine::error::CliResult<()>, String);

/// Spawn `topic_echo` on its own thread, returning a guard whose `finish`
/// clears its stop flag and yields its `Result` + everything it wrote.
fn spawn_echo(topic: String) -> ObserverThread<ObserverOutcome> {
    ObserverThread::spawn(move |running| {
        let mut buf: Vec<u8> = Vec::new();
        let res = topic_echo(
            &topic,
            None,
            running,
            &mut buf,
            cerulion_cli_engine::topic_cmd::DEFAULT_ECHO_TRUNCATE_LENGTH,
        );
        (res, String::from_utf8_lossy(&buf).into_owned())
    })
}

/// Spawn `topic_hz` on its own thread (same contract as [`spawn_echo`]).
fn spawn_hz(topic: String) -> ObserverThread<ObserverOutcome> {
    ObserverThread::spawn(move |running| {
        let mut buf: Vec<u8> = Vec::new();
        let res = topic_hz(&topic, None, running, &mut buf);
        (res, String::from_utf8_lossy(&buf).into_owned())
    })
}

/// An output sink the observer fills and the test reads while the observer runs, so a
/// test waits for the lines it needs instead of sleeping a fixed time. It keeps the
/// length of the output after each write, and when the observer made that write.
#[derive(Clone, Default)]
struct SharedOutput(Arc<std::sync::Mutex<Written>>);

#[derive(Default)]
struct Written {
    bytes: Vec<u8>,
    writes: Vec<(usize, std::time::Instant)>,
}

impl SharedOutput {
    fn text(&self) -> String {
        String::from_utf8_lossy(&self.0.lock().expect("output lock").bytes).into_owned()
    }

    /// The time the observer finished writing each occurrence of `line`.
    fn write_times(&self, line: &str) -> Vec<std::time::Instant> {
        let written = self.0.lock().expect("output lock");
        let text = String::from_utf8_lossy(&written.bytes);
        text.match_indices(line)
            .filter_map(|(at, _)| {
                let end = at + line.len();
                let write = written.writes.iter().find(|(len, _)| *len >= end);
                write.map(|(_, when)| *when)
            })
            .collect()
    }

    /// The time between each `line` written at or after `since` and the one before it.
    fn gaps_since(&self, line: &str, since: std::time::Instant) -> Vec<Duration> {
        let times: Vec<_> = self
            .write_times(line)
            .into_iter()
            .filter(|when| *when >= since)
            .collect();
        times.windows(2).map(|pair| pair[1] - pair[0]).collect()
    }
}

impl std::io::Write for SharedOutput {
    fn write(&mut self, bytes: &[u8]) -> std::io::Result<usize> {
        let mut written = self.0.lock().expect("output lock");
        written.bytes.extend_from_slice(bytes);
        let len = written.bytes.len();
        written.writes.push((len, std::time::Instant::now()));
        Ok(bytes.len())
    }

    fn flush(&mut self) -> std::io::Result<()> {
        Ok(())
    }
}

/// [`spawn_hz`] whose output is also readable while it runs.
fn spawn_hz_watched(topic: String) -> (ObserverThread<ObserverOutcome>, SharedOutput) {
    let shared = SharedOutput::default();
    let mut sink = shared.clone();
    let handle = ObserverThread::spawn(move |running| {
        let res = topic_hz(&topic, None, running, &mut sink);
        (res, sink.text())
    });
    (handle, shared)
}

/// The most a test waits for an event it is sure to get (a frame displayed, a report
/// printed). The wait returns the moment the event happens, so this only stops a run
/// that is stuck, and it is far longer than any stall a shared runner can have.
const EVENT_WAIT: Duration = Duration::from_secs(30);

/// How long an observer that showed its frames may take to end after its stop flag
/// clears. It only stops a stuck run:
/// [`echo_silent_topic_prints_nothing_and_exits_clean_and_promptly`] holds the tight
/// limit.
const EXIT_WAIT: Duration = Duration::from_secs(8);

/// Wait until `ready(output)` holds. Fails if the observer ends first or `EVENT_WAIT`
/// passes, and prints what it had.
fn wait_for_output(
    handle: &ObserverThread<ObserverOutcome>,
    out: &SharedOutput,
    what: &str,
    ready: impl Fn(&str) -> bool,
) {
    let deadline = std::time::Instant::now() + EVENT_WAIT;
    while !ready(&out.text()) {
        assert!(
            !handle.is_finished() && std::time::Instant::now() < deadline,
            "waiting for {what}; the output so far:\n{}",
            out.text()
        );
        std::thread::sleep(Duration::from_millis(10));
    }
}

/// Captures `topic_echo` output and signals once the final complete YAML
/// document suffix (`data: "<last>"\n---\n`) has been written.
struct EchoOutput {
    bytes: Vec<u8>,
    last_document: String,
    drained: std::sync::mpsc::Sender<()>,
    signaled: bool,
}

impl EchoOutput {
    fn new(last_document: String, drained: std::sync::mpsc::Sender<()>) -> Self {
        Self {
            bytes: Vec::new(),
            last_document,
            drained,
            signaled: false,
        }
    }
}

impl std::io::Write for EchoOutput {
    fn write(&mut self, bytes: &[u8]) -> std::io::Result<usize> {
        self.bytes.extend_from_slice(bytes);
        if !self.signaled && self.bytes.ends_with(self.last_document.as_bytes()) {
            self.signaled = true;
            let _ = self.drained.send(());
        }
        Ok(bytes.len())
    }

    fn flush(&mut self) -> std::io::Result<()> {
        Ok(())
    }
}

/// Verify the exact output contract for a consecutive notified string burst:
/// every payload `{prefix}-{0..expected_count}` appears once, the total count
/// matches, the wire schema header is present, and no gap markers were emitted.
fn verify_notified_echo_output(out: &str, prefix: &str, expected_count: u32) -> Result<(), String> {
    for seq in 0..expected_count {
        let needle = format!("data: \"{prefix}-{seq}\"");
        let count = out.matches(&needle).count();
        if count != 1 {
            return Err(format!(
                "payload {seq} must display exactly once (accumulate-all, no \
                 drain-to-latest, no duplicate); saw {count}:\n{out}"
            ));
        }
    }
    let total = out.matches(&format!("data: \"{prefix}-")).count();
    if total != expected_count as usize {
        return Err(format!(
            "exactly the {expected_count} published frames must display; saw {total}:\n{out}"
        ));
    }
    let schema_marker = format!("schema=0x{STD_MSGS_STRING_SCHEMA_HASH:016x}");
    if !out.contains(&schema_marker) {
        return Err(format!(
            "echo must print the wire header schema line; got:\n{out}"
        ));
    }
    let gaps = out.matches("[gap: ").count();
    if gaps != 0 {
        return Err(format!(
            "a gap-free consecutive stream must print NO gap markers; saw {gaps}:\n{out}"
        ));
    }
    Ok(())
}

// ─────────────────────────────────────────────────────────────────────
// Test 1a (behavioral + ACCUMULATE-ALL): a NOTIFYING publisher's frames
// are ALL echoed - N DISTINCT payloads, each displayed exactly once
// (multiplicity oracle). A drain-to-latest regression (displaying only
// the newest queued frame per wake) fails the exactly-once counts.
// ─────────────────────────────────────────────────────────────────────
#[test]
#[serial]
fn echo_displays_all_distinct_notified_frames_exactly_once() {
    let _network = EnvGuard::set("CERULION_NETWORK", "off");
    let topic = unique_topic("echo_flow");
    // Create the topic BEFORE the observer so `require_topic_exists` passes.
    let writer = RawTopicWriter::new(&topic, /* notifying = */ true);

    const N: u32 = 5;
    let (drained, completed) = std::sync::mpsc::channel();
    let handle = {
        let topic = topic.clone();
        ObserverThread::spawn(move |running| {
            let mut output =
                EchoOutput::new(format!("data: \"obs-notify-{}\"\n---\n", N - 1), drained);
            let res = topic_echo(
                &topic,
                None,
                running,
                &mut output,
                cerulion_cli_engine::topic_cmd::DEFAULT_ECHO_TRUNCATE_LENGTH,
            );
            (
                res,
                String::from_utf8(output.bytes).expect("echo output is UTF-8"),
            )
        })
    };

    // Wait for both the data subscriber and the event listener to attach, then
    // publish N DISTINCT payloads as a BURST (back-to-back, one notify each):
    // several frames are queued by the time echo wakes, so accumulate-all vs
    // drain-to-latest is genuinely discriminated.
    let deadline = std::time::Instant::now() + Duration::from_secs(10);
    let connected = writer.await_connected(1, deadline, || handle.is_finished());
    let final_drain = if connected {
        for seq in 0..N {
            let counts = writer.publish_with_counts(&build_string_frame(
                seq,
                1_000 + seq as u64,
                &format!("obs-notify-{seq}"),
            ));
            assert_eq!(
                counts.recipients, 1,
                "frame {seq} must reach the echo subscriber"
            );
            assert_eq!(
                counts.notified, 1,
                "frame {seq} must notify the echo event listener"
            );
        }
        Some(completed.recv_timeout(EVENT_WAIT))
    } else {
        None
    };

    let stop_at = std::time::Instant::now();
    let (res, out) = handle.finish();
    let exit_latency = stop_at.elapsed();
    res.expect("topic_echo must return Ok on a live topic");
    assert!(
        connected,
        "the echo subscriber and event listener must connect before the first send:\n{out}"
    );
    final_drain
        .expect("connected branch must have awaited final document")
        .expect("the last notified document must display before echo is stopped");
    assert!(
        exit_latency < EXIT_WAIT,
        "echo must exit within {EXIT_WAIT:?} after running=false; took {exit_latency:?}"
    );

    verify_notified_echo_output(&out, "obs-notify", N).unwrap_or_else(|e| panic!("{e}"));
}

// ─────────────────────────────────────────────────────────────────────
// Test 1a-late: reproduces late observer attachment behind a controlled
// delay (> 500ms). Publishing before attachment reaches 0 recipients and
// notifies 0 listeners; once released, the synchronized fixture waits for
// actual subscriber + listener attachment and delivers all 5 notified
// frames cleanly.
// ─────────────────────────────────────────────────────────────────────
#[test]
#[serial]
fn echo_notified_fixture_waits_for_late_attaching_observer() {
    let _network = EnvGuard::set("CERULION_NETWORK", "off");
    let topic = unique_topic("echo_late_attach");
    let writer = RawTopicWriter::new(&topic, /* notifying = */ true);

    const N: u32 = 5;
    let (release_tx, release_rx) = std::sync::mpsc::channel::<()>();
    let (drained, completed) = std::sync::mpsc::channel();
    let handle = {
        let topic = topic.clone();
        ObserverThread::spawn(move |running| {
            loop {
                if !running.load(Ordering::Relaxed) {
                    return (Ok(()), String::new());
                }
                match release_rx.recv_timeout(Duration::from_millis(10)) {
                    Ok(()) => break,
                    Err(std::sync::mpsc::RecvTimeoutError::Timeout) => continue,
                    Err(std::sync::mpsc::RecvTimeoutError::Disconnected) => {
                        return (Ok(()), String::new());
                    }
                }
            }
            // Controlled delay exceeding the legacy 500ms blind sleep.
            std::thread::sleep(Duration::from_millis(600));
            if !running.load(Ordering::Relaxed) {
                return (Ok(()), String::new());
            }
            let mut output =
                EchoOutput::new(format!("data: \"obs-late-{}\"\n---\n", N - 1), drained);
            let res = topic_echo(
                &topic,
                None,
                running,
                &mut output,
                cerulion_cli_engine::topic_cmd::DEFAULT_ECHO_TRUNCATE_LENGTH,
            );
            (
                res,
                String::from_utf8(output.bytes).expect("echo output is UTF-8"),
            )
        })
    };

    // Prove the unattached failure mode: a frame sent before observer attach
    // has 0 data recipients and 0 notified listeners.
    let pre_attach = writer.publish_with_counts(&build_string_frame(0, 500, "obs-pre-attach"));
    assert_eq!(
        pre_attach,
        PublishCounts {
            recipients: 0,
            notified: 0,
        },
        "publishing before observer attachment must report 0 recipients and 0 notified listeners"
    );

    let wait_started = std::time::Instant::now();
    release_tx.send(()).expect("release delayed observer");

    let deadline = wait_started + Duration::from_secs(10);
    let connected = writer.await_connected(1, deadline, || handle.is_finished());
    let attach_wait = wait_started.elapsed();
    let final_drain = if connected {
        for seq in 0..N {
            let counts = writer.publish_with_counts(&build_string_frame(
                seq,
                2_000 + seq as u64,
                &format!("obs-late-{seq}"),
            ));
            assert_eq!(
                counts.recipients, 1,
                "late-attached frame {seq} must reach the echo subscriber"
            );
            assert_eq!(
                counts.notified, 1,
                "late-attached frame {seq} must notify the echo event listener"
            );
        }
        Some(completed.recv_timeout(EVENT_WAIT))
    } else {
        None
    };

    let stop_at = std::time::Instant::now();
    let (res, out) = handle.finish();
    let exit_latency = stop_at.elapsed();
    res.expect("topic_echo must return Ok after late attach");
    assert!(
        connected,
        "await_connected must wait for late-attaching subscriber and listener:\n{out}"
    );
    assert!(
        attach_wait >= Duration::from_millis(550),
        "await_connected returned before the controlled late-attach delay elapsed ({attach_wait:?})"
    );
    final_drain
        .expect("connected branch must have awaited final document")
        .expect("the last late-attached document must display before echo is stopped");
    assert!(
        exit_latency < EXIT_WAIT,
        "echo must exit within {EXIT_WAIT:?} after running=false; took {exit_latency:?}"
    );
    assert!(
        !out.contains("obs-pre-attach"),
        "pre-attach frame must not appear in late-attached observer output:\n{out}"
    );
    verify_notified_echo_output(&out, "obs-late", N).unwrap_or_else(|e| panic!("{e}"));
}

// ─────────────────────────────────────────────────────────────────────
// Test 1a-neg (negative control): if a delivered frame is missing from a
// notified echo run, the verification oracle rejects it cleanly instead
// of silently passing.
// ─────────────────────────────────────────────────────────────────────
#[test]
#[serial]
fn echo_notified_output_oracle_rejects_missing_delivered_frame() {
    let _network = EnvGuard::set("CERULION_NETWORK", "off");
    let topic = unique_topic("echo_missing_neg");
    let writer = RawTopicWriter::new(&topic, /* notifying = */ true);

    const DELIVERED: u32 = 4;
    const EXPECTED: u32 = 5;
    let (drained, completed) = std::sync::mpsc::channel();
    let handle = {
        let topic = topic.clone();
        ObserverThread::spawn(move |running| {
            let mut output = EchoOutput::new(
                format!("data: \"obs-missing-{}\"\n---\n", DELIVERED - 1),
                drained,
            );
            let res = topic_echo(
                &topic,
                None,
                running,
                &mut output,
                cerulion_cli_engine::topic_cmd::DEFAULT_ECHO_TRUNCATE_LENGTH,
            );
            (
                res,
                String::from_utf8(output.bytes).expect("echo output is UTF-8"),
            )
        })
    };

    let deadline = std::time::Instant::now() + Duration::from_secs(10);
    let connected = writer.await_connected(1, deadline, || handle.is_finished());
    let final_drain = if connected {
        for seq in 0..DELIVERED {
            let counts = writer.publish_with_counts(&build_string_frame(
                seq,
                3_000 + seq as u64,
                &format!("obs-missing-{seq}"),
            ));
            assert_eq!(counts.recipients, 1);
            assert_eq!(counts.notified, 1);
        }
        Some(completed.recv_timeout(EVENT_WAIT))
    } else {
        None
    };

    let stop_at = std::time::Instant::now();
    let (res, out) = handle.finish();
    let exit_latency = stop_at.elapsed();
    res.expect("topic_echo must return Ok");
    assert!(connected, "observer must connect before send:\n{out}");
    final_drain
        .expect("connected branch must have awaited final document")
        .expect("the 4th delivered document must display before echo is stopped");
    assert!(
        exit_latency < EXIT_WAIT,
        "echo must exit within {EXIT_WAIT:?} after running=false; took {exit_latency:?}"
    );

    // Positive check for the 4 actually delivered frames.
    verify_notified_echo_output(&out, "obs-missing", DELIVERED).unwrap_or_else(|e| panic!("{e}"));

    // Negative control 1: missing trailing frame (4 of 5 delivered).
    let trailing_err = verify_notified_echo_output(&out, "obs-missing", EXPECTED)
        .expect_err("oracle must reject output missing frame 4 of 5");
    assert!(
        trailing_err.contains("payload 4 must display exactly once")
            && trailing_err.contains("saw 0"),
        "unexpected error for missing trailing frame: {trailing_err}"
    );

    // Negative control 2: missing interior frame (frame 2 omitted).
    let without_middle = out.replace("data: \"obs-missing-2\"\n", "");
    let middle_err = verify_notified_echo_output(&without_middle, "obs-missing", DELIVERED)
        .expect_err("oracle must reject output missing interior frame 2");
    assert!(
        middle_err.contains("payload 2 must display exactly once") && middle_err.contains("saw 0"),
        "unexpected error for missing interior frame: {middle_err}"
    );
}

// ─────────────────────────────────────────────────────────────────────
// Test 1b (behavioral): a silent topic echoes NOTHING and exits clean —
// AND exits promptly: the join after `running = false`
// completes within 2x the observer heartbeat in one of three tries (a machine
// that pauses for seconds makes one try late). Guards BOTH a heartbeat
// bump (the 2 s bound is a hardcoded literal, deliberately NOT derived
// from the const) and a wait that stops rechecking `running` between waits.
// (echo prints only inside its per-message callback — "no messages" is a
// `hz`-only line; see test 3.)
// ─────────────────────────────────────────────────────────────────────
#[test]
#[serial]
fn echo_silent_topic_prints_nothing_and_exits_clean_and_promptly() {
    let mut late = Vec::new();
    while late.len() < 3 {
        let topic = unique_topic("echo_silent");
        // Topic exists (data service) but nothing is ever published.
        let _writer = RawTopicWriter::new(&topic, /* notifying = */ false);

        let handle = spawn_echo(topic.clone());

        // Span > 1 heartbeat so a spurious wakeup would have surfaced output.
        std::thread::sleep(Duration::from_millis(1500));
        let stop_at = std::time::Instant::now();

        let (res, out) = handle.finish();
        let exit_latency = stop_at.elapsed();
        res.expect("topic_echo must return Ok on a silent topic");
        assert!(
            out.trim().is_empty(),
            "a silent topic must produce NO echo output; got:\n{out}"
        );
        // 2s = 2x the 1000ms OBSERVER_HEARTBEAT (worst case: the flag flips just
        // after a wait began, so one full heartbeat plus scheduling slack).
        if exit_latency < Duration::from_millis(2000) {
            return;
        }
        late.push(exit_latency);
    }
    panic!(
        "echo must exit within 2x the observer heartbeat of running=false (the wait must \
         re-check `running` every heartbeat); three exits took {late:?}"
    );
}

// ─────────────────────────────────────────────────────────────────────
// Test 2 (THE ADVERSARIAL PIN): a NON-NOTIFYING raw publisher still
// displays via the timeout-drain path — data goes onto `{topic}/data`
// with the `{topic}/event` notifier NEVER rung, so the ONLY way echo can
// see it is the on-timeout queue drain.
// ─────────────────────────────────────────────────────────────────────
#[test]
#[serial]
fn echo_displays_non_notifying_publisher_via_timeout_drain() {
    let topic = unique_topic("echo_drain");
    // notifying = false: pure data writer, no event notifier at all.
    let writer = RawTopicWriter::new(&topic, /* notifying = */ false);
    assert!(
        writer.notifier.is_none(),
        "fixture must NOT hold a notifier — the adversarial case rings no event"
    );

    const N: u32 = 12;
    let _network = EnvGuard::set("CERULION_NETWORK", "off");
    let (drained, completed) = std::sync::mpsc::channel();
    let handle = ObserverThread::spawn(move |running| {
        let mut output = EchoOutput::new(format!("data: \"obs-drain-{}\"\n---\n", N - 1), drained);
        let res = topic_echo(
            &topic,
            None,
            running,
            &mut output,
            cerulion_cli_engine::topic_cmd::DEFAULT_ECHO_TRUNCATE_LENGTH,
        );
        (
            res,
            String::from_utf8(output.bytes).expect("echo output is UTF-8"),
        )
    });

    let deadline = std::time::Instant::now() + Duration::from_secs(10);
    let connected = writer.await_connected(1, deadline, || handle.is_finished());
    let final_drain = if connected {
        // The 200 ms cadence queues several frames per heartbeat within the 16-frame buffer.
        for seq in 0..N {
            let reached = writer.publish(&build_string_frame(
                seq,
                5_000 + seq as u64,
                &format!("obs-drain-{seq}"),
            ));
            assert_eq!(reached, 1, "frame {seq} must reach the echo subscriber");
            if seq + 1 < N {
                std::thread::sleep(Duration::from_millis(200));
            }
        }
        Some(completed.recv_timeout(EVENT_WAIT))
    } else {
        None
    };

    let (res, out) = handle.finish();
    res.expect("topic_echo must return Ok");
    assert!(
        connected,
        "the echo subscriber must connect before the first send: {out}"
    );

    // Hand oracle: EVERY distinct payload displayed EXACTLY once even though
    // NO event was ever fired — the timeout drain accumulates ALL frames
    // (a drain-to-latest regression would show only the newest per drain).
    for seq in 0..N {
        let needle = format!("data: \"obs-drain-{seq}\"");
        let count = out.matches(&needle).count();
        assert_eq!(
            count, 1,
            "non-notified payload {seq} must display exactly once via the \
             timeout drain; saw {count}:\n{out}"
        );
    }
    assert_eq!(
        out.matches("data: \"obs-drain-").count(),
        N as usize,
        "exactly the {N} published frames must display; got:\n{out}"
    );
    final_drain
        .expect("connected branch must have awaited final drain")
        .expect("the last non-notified document must display before echo is stopped");
}

// ─────────────────────────────────────────────────────────────────────
// Test 3 (behavioral): hz's 1s report still TICKS on a silent topic.
// The `min(heartbeat, next-report-deadline)` wait must never block past
// the report deadline, so "no messages received" prints ~once per second.
// ─────────────────────────────────────────────────────────────────────
#[test]
#[serial]
fn hz_reports_tick_on_silent_topic() {
    let reports = silent_hz_reports(unique_topic("hz_silent"));
    assert!(
        reports
            .iter()
            .all(|line| line.starts_with("no messages received ")),
        "hz must report silence on every line: {reports:?}"
    );
}

// ─────────────────────────────────────────────────────────────────────
// Test 4: hz's rate-computation branch against hand-computed
// values. The fixture hand-builds wire headers, so the
// timestamps are exact inputs: ts = {0, 0.1, 0.3, 0.6, 1.0}s gives
//   count 5, span 1.0s          → average = (5−1)/1.0 = 4.00 Hz
//   intervals {0.1,0.2,0.3,0.4} → min 0.1000s, max 0.4000s
//   mean 0.25, var ((.15)²+(.05)²+(.05)²+(.15)²)/4 = 0.0125
//                               → std = √0.0125 = 0.1118…s
// so the report line is EXACTLY (given the {:.2}/{:.4} format specs):
//   "average rate: 4.00 Hz, min: 0.1000s max: 0.4000s std: 0.1118s window: 5"
// Every value is distinct, so a swapped/miscomputed field cannot pass.
// A second phase pins the single-sample branch: exactly ONE frame in a
// report window prints "waiting for more messages... (received 1)".
// ─────────────────────────────────────────────────────────────────────
#[test]
#[serial]
fn hz_rate_line_matches_hand_computed_values_and_single_sample_branch() {
    let _network = EnvGuard::set("CERULION_NETWORK", "off");
    let topic = unique_topic("hz_rate");
    let writer = RawTopicWriter::new(&topic, /* notifying = */ true);

    let (handle, shared) = spawn_hz_watched(topic.clone());

    // Phase A: after attach, burst all 5 frames (one notify each) well
    // inside the FIRST 1s report window. hz wakes on the notify and pushes
    // all 5 wire timestamps before the report fires.
    let deadline = std::time::Instant::now() + Duration::from_secs(10);
    assert!(
        writer.await_connected(1, deadline, || handle.is_finished()),
        "hz subscriber and listener must connect before Phase A burst"
    );
    const TS_NS: [u64; 5] = [
        0,             // t = 0.0s
        100_000_000,   // t = 0.1s
        300_000_000,   // t = 0.3s
        600_000_000,   // t = 0.6s
        1_000_000_000, // t = 1.0s
    ];
    for (seq, ts) in TS_NS.iter().enumerate() {
        writer.publish(&build_string_frame(seq as u32, *ts, "hz-rate"));
    }
    // Wait for the report that holds the burst. A report that would show a wrong
    // count has the same `window:` ending, so it ends this wait and fails below.
    wait_for_output(&handle, &shared, "the report of the 5-frame burst", |out| {
        out.lines().any(|l| l.contains("window: "))
    });

    // Phase B: the report cleared the window; exactly ONE more frame in the
    // next window → the single-sample branch.
    writer.publish(&build_string_frame(5, 2_000_000_000, "hz-single"));
    wait_for_output(&handle, &shared, "the single-sample report", |out| {
        out.contains("waiting for more messages... (received 1)")
    });

    let (res, out) = handle.finish();
    res.expect("topic_hz must return Ok");

    // Hand-computed oracle line (see the header derivation).
    let expected = "average rate: 4.00 Hz, min: 0.1000s max: 0.4000s std: 0.1118s window: 5";
    assert!(
        out.contains(expected),
        "hz must print the hand-computed rate line {expected:?}; got:\n{out}"
    );
    assert!(
        out.contains("waiting for more messages... (received 1)"),
        "a single-sample report window must print the waiting branch; got:\n{out}"
    );
}

// ─────────────────────────────────────────────────────────────────────
// Test 5: the non-notifying degrade window can overflow the
// bounded drop_oldest queue (fixture ceiling: 16) under a fast publisher —
// the loss must be VISIBLE. A 40-frame burst lands entirely between two
// timeout drains, so the queue keeps only the newest 16 and echo's gap
// marker must account for EVERY evicted frame:
//   sum of all reported gap Ns == published − displayed   (hand oracle)
// robust to a drain landing mid-burst (each frame is either displayed or
// inside exactly one gap — the sequences are contiguous 0..=40).
//
// FLAKE-HARDENED: on a preempted macOS CI VM the 40-publish
// burst loop (normally ≪1 ms) can be stretched across ≥3 of echo's 1 s
// timeout-drain windows (`OBSERVER_HEARTBEAT`), so the 16-deep queue is
// emptied mid-burst repeatedly, ALL 41 frames display, and no eviction
// ever happens — the run proves nothing about the gap marker (observed
// on the shared macOS runner: both display anchors passed, gap_total ==
// 0). Same whole-window-stall class the flat_latency/cross_thread_rtt
// gates are hardened against. The fix keeps the feature pin
// UNWEAKENED via attempt semantics:
//   - the EXACT-ACCOUNTING half (published == displayed + sum(gaps)) is
//     asserted on EVERY attempt whose anchors displayed — a wrong or
//     missing marker on a real eviction still fails attempt 1;
//   - an attempt with zero evictions (nothing to account for) is NON-
//     PROBATIVE, not a pass: it is retried on a fresh topic, and only an
//     attempt that REALLY evicted (gap_total > 0) completes the test;
//   - MAX_ATTEMPTS all non-probative fails loudly (needs the µs-scale
//     burst stalled across ≥3 separate 1 s windows, 3 times in a row).
// ─────────────────────────────────────────────────────────────────────
#[test]
#[serial]
fn echo_gap_marker_accounts_for_queue_overflow_loss() {
    let _network = EnvGuard::set("CERULION_NETWORK", "off");
    const MAX_ATTEMPTS: usize = 3;
    const LAST_SEQ: u32 = 40;

    for attempt in 1..=MAX_ATTEMPTS {
        let topic = unique_topic("echo_gap");
        let writer = RawTopicWriter::new(&topic, /* notifying = */ false);

        let handle = spawn_echo(topic.clone());

        // Step 1 (baseline): one frame, then a full heartbeat so a timeout
        // drain displays it — the gap accounting needs seq 0 as the anchor
        // (the first-ever displayed frame only baselines, never gaps).
        let deadline = std::time::Instant::now() + Duration::from_secs(10);
        assert!(
            writer.await_connected(1, deadline, || handle.is_finished()),
            "echo subscriber must connect before baseline frame"
        );
        writer.publish(&build_string_frame(0, 10_000, "obs-ovf-0"));
        std::thread::sleep(Duration::from_millis(1600));

        // Step 2 (overflow burst): 40 more frames back-to-back (µs–ms), no
        // notify — far above the 16-deep queue, inside one idle window.
        for seq in 1..=LAST_SEQ {
            writer.publish(&build_string_frame(
                seq,
                10_000 + seq as u64,
                &format!("obs-ovf-{seq}"),
            ));
        }
        // A full heartbeat so the post-burst timeout drain runs.
        std::thread::sleep(Duration::from_millis(1600));

        let (res, out) = handle.finish();
        res.expect("topic_echo must return Ok");

        // The anchor + the newest frame must have displayed. Absence is the
        // slow-attach flavor of the same VM-stall class (echo subscribed or
        // drained too late) — non-probative, retry on a fresh topic.
        let anchors_displayed = out.contains("data: \"obs-ovf-0\"")
            && out.contains(&format!("data: \"obs-ovf-{LAST_SEQ}\""));
        if !anchors_displayed {
            eprintln!(
                "attempt {attempt}/{MAX_ATTEMPTS}: display anchors missing \
                 (observer attached/drained too late — CI VM stall); retrying"
            );
            continue;
        }

        // Delivery accounting — asserted on EVERY anchored attempt: parse
        // every gap marker's N and every displayed frame; published ==
        // displayed + sum(gaps) EXACTLY. This is the feature-correctness
        // half and is never deferred to a retry.
        let displayed = out.lines().filter(|l| l.starts_with("# seq=")).count();
        let gap_total: u64 = out
            .lines()
            .filter_map(|l| {
                l.strip_prefix("# [gap: ")
                    .and_then(|rest| rest.split(' ').next())
                    .and_then(|n| n.parse::<u64>().ok())
            })
            .sum();
        let published = u64::from(LAST_SEQ) + 1;
        assert_eq!(
            gap_total + displayed as u64,
            published,
            "gap markers must account for EXACTLY the evicted frames \
             (published {published} = displayed {displayed} + gaps {gap_total}); got:\n{out}"
        );

        if gap_total > 0 {
            // Probative: a real eviction happened and every evicted frame
            // was accounted for by a gap marker. Done.
            return;
        }
        eprintln!(
            "attempt {attempt}/{MAX_ATTEMPTS}: no eviction occurred (echo's \
             1 s timeout drains landed mid-burst — CI VM stretched the \
             µs-scale burst loop); accounting held (all {published} \
             displayed); retrying on a fresh topic"
        );
    }
    panic!(
        "{MAX_ATTEMPTS} attempts produced zero evictions: a 40-frame burst \
         into a 16-deep queue kept being fully drained mid-burst — either \
         the environment is pathologically stalled or the fixture ceiling \
         is no longer 16 (check RawTopicWriter's subscriber_max_buffer_size)"
    );
}

// ─────────────────────────────────────────────────────────────────────
// `topic_info`'s schema-NAME resolution (item 2)
// wired through the live command output. A frame carrying a built-in's hash
// yields `Schema: pkg/Type (0x…)`; a frame carrying an unknown hash yields
// `Schema hash: 0x… (…unresolved…)`. Driven over the real observer harness.
// ─────────────────────────────────────────────────────────────────────
fn topic_info_after_one_frame(topic: &str, frame: &[u8]) -> String {
    let writer = RawTopicWriter::new(topic, true);
    let observer_topic = topic.to_owned();
    let deadline = Instant::now() + Duration::from_secs(10);
    let handle = ObserverThread::spawn(move |_| topic_info(&observer_topic, None));
    let connected = writer.await_connected(1, deadline, || handle.is_finished());
    if connected {
        writer.publish_to_reader(frame);
    }
    let info = handle
        .finish()
        .expect("topic_info must return Ok on a live topic");
    assert!(connected, "no subscriber connected to {topic}: {info}");
    info
}

#[test]
#[serial]
fn topic_info_names_known_builtin_schema() {
    let _guard = EnvGuard::set("CERULION_NETWORK", "off");
    let topic = unique_topic("info_known");
    let info = topic_info_after_one_frame(&topic, &build_string_frame(0, 1_000, "info-known"));
    assert!(
        info.contains(&format!(
            "Schema: std_msgs/String (0x{STD_MSGS_STRING_SCHEMA_HASH:016x})"
        )),
        "topic_info must name the built-in schema, not just the hash: {info}"
    );
    assert!(info.contains(&format!("Topic: {topic}")), "{info}");
}

#[test]
#[serial]
fn topic_info_reports_unknown_hash_with_hint() {
    let _guard = EnvGuard::set("CERULION_NETWORK", "off");
    let topic = unique_topic("info_unknown");
    let frame = build_frame_with_hash(0x0123_4567_89AB_CDEF, 0, 2_000);
    let info = topic_info_after_one_frame(&topic, &frame);
    assert!(
        info.contains("Schema hash: 0x0123456789abcdef ("),
        "the delivered frame's unknown hash must be shown verbatim: {info}"
    );
    assert!(
        info.contains("schema name unresolved")
            && info.contains("add the robot's `.msg` under `schemas/` to name it"),
        "an unknown hash carries the resolution hint: {info}"
    );
    assert!(
        info.ends_with("Last sequence: 0\nLast timestamp: 2000ns"),
        "topic_info must describe the one delivered frame: {info}"
    );
}

#[test]
#[serial]
fn topic_info_silent_topic_reports_no_messages() {
    let _guard = EnvGuard::set("CERULION_NETWORK", "off");
    let topic = unique_topic("info_silent");
    let _writer = RawTopicWriter::new(&topic, true);
    let info = topic_info(&topic, None).expect("topic_info must return Ok on a silent topic");
    assert_eq!(
        info,
        format!("Topic: {topic}\nStatus: active (no messages yet)")
    );
}

// ─────────────────────────────────────────────────────────────────────
// Under the CERULION_NETWORK=off kill-switch, a
// topic absent locally errors EXPLICITLY about the disabled remote discovery
// — it must NOT claim robots were searched / promise auto-demand.
// ─────────────────────────────────────────────────────────────────────
#[test]
#[serial]
fn echo_missing_topic_under_kill_switch_says_network_off() {
    let _guard = EnvGuard::set("CERULION_NETWORK", "off");
    // Never created → not a local topic; the kill-switch skips the remote search.
    let topic = unique_topic("kill_switch_missing");
    let running = Arc::new(AtomicBool::new(true));
    let mut buf: Vec<u8> = Vec::new();
    let err = topic_echo(
        &topic,
        None,
        running,
        &mut buf,
        cerulion_cli_engine::topic_cmd::DEFAULT_ECHO_TRUNCATE_LENGTH,
    )
    .expect_err("a missing topic under the kill-switch must error");
    let msg = err.to_string();
    assert!(
        msg.contains("CERULION_NETWORK=off"),
        "the kill-switch not-found error names the switch: {msg}"
    );
    assert!(
        msg.contains("not found locally"),
        "the error states that only the local check ran: {msg}"
    );
    // It must NOT imply robots were searched (the generic not-found wording).
    assert!(
        !msg.contains("on any discovered robot"),
        "the kill-switch path must not claim robots were searched: {msg}"
    );
}

// ═════════════════════════════════════════════════════════════════════
// The observer loops must not pin a core, and "attached but
// nothing arriving" must be VISIBLE.
//
// The enforceable pacing contract is pinned PURELY (the
// `decide_observer_pacing` oracle vectors in `topic_cmd.rs`) rather than
// by a CPU-percentage assertion here: on a loaded runner such a gate
// fails OPEN, because a starved spinner accumulates LESS CPU and so
// passes the very check meant to catch it (the class). What
// these behavioral arms pin is that the pacing did not break anything
// under exactly the pathological condition — the report still ticks and
// frames still flow — plus the silence surface itself.
// ═════════════════════════════════════════════════════════════════════

fn silent_hz_reports(topic: String) -> Vec<String> {
    const LINE: &str = "no messages received";
    let min_gap = Duration::from_millis(750);
    let max_gap = Duration::from_millis(1200);

    let _guard = EnvGuard::set("CERULION_NETWORK", "off");
    let writer = RawTopicWriter::new(&topic, /* notifying = */ false);
    let (handle, shared) = spawn_hz_watched(topic);
    let connect_deadline = Instant::now() + EVENT_WAIT;
    let connected = writer.await_connected(1, connect_deadline, || handle.is_finished());
    let publisher_observed_at = Instant::now();
    if connected {
        // Two reports in a row come about 1 s apart. A machine that pauses for seconds
        // spreads one pair; a report that is slower than its second spreads all of them.
        // Ignore reports written before the publisher confirmed attachment, and measure
        // write times directly so a test thread that reads late changes nothing.
        wait_for_output(&handle, &shared, "two silent reports 1 s apart", |_| {
            let gaps = shared.gaps_since(LINE, publisher_observed_at);
            gaps.iter().any(|gap| *gap < max_gap) || gaps.len() >= 8
        });
    }

    let stop_at = Instant::now();
    let (res, out) = handle.finish();
    let exit_latency = stop_at.elapsed();
    res.expect("topic_hz must return Ok on a silent topic");
    assert!(
        exit_latency < EXIT_WAIT,
        "topic_hz must exit within {EXIT_WAIT:?} after running=false; took {exit_latency:?}"
    );
    assert!(connected, "the silent observer did not connect");

    let times: Vec<_> = shared
        .write_times(LINE)
        .into_iter()
        .filter(|when| *when >= publisher_observed_at)
        .collect();
    assert!(
        times.len() >= 2,
        "expected at least two silence reports after attachment confirmation; saw:\n{out}"
    );
    let gaps = shared.gaps_since(LINE, publisher_observed_at);
    assert!(
        gaps.iter().all(|gap| *gap >= min_gap),
        "hz must not tick faster than its 1s cadence; the reports came {gaps:?} apart:\n{out}"
    );
    assert!(
        gaps.iter().any(|gap| *gap < max_gap),
        "hz must tick its 1s report on a silent topic; the reports came {gaps:?} apart:\n{out}"
    );
    out.lines().map(str::to_owned).collect()
}

#[test]
#[serial]
fn hz_silent_report_names_the_source_and_the_elapsed_silence() {
    let reports = silent_hz_reports(unique_topic("hz_silence_named"));
    let mut prev_seconds = 0u64;
    for line in &reports {
        assert!(
            line.starts_with("no messages received ")
                && line.contains("attached to a local producer"),
            "silence report must name the local source: {line}"
        );
        let seconds: u64 = line
            .rsplit_once("; 0 decodable frames in ")
            .and_then(|(_, rest)| rest.strip_suffix('s'))
            .and_then(|n| n.parse().ok())
            .unwrap_or_else(|| {
                panic!("silence report must state elapsed silence in seconds: {line}")
            });
        assert!(
            seconds > prev_seconds,
            "elapsed silence must advance across reports (prev {prev_seconds}s, got {seconds}s): {reports:?}"
        );
        prev_seconds = seconds;
    }
}

/// THE SHAPE: an external event source rings `{topic}/event` as fast
/// as it can while publishing NOTHING. Every one of those events returns the
/// observer's blocking wait instantly with no frame to show, which without
/// pacing sends the loop straight back around — an unbounded tight loop (measured at
/// ~100% of a core on a live robot).
///
/// The pacing floor must bound that WITHOUT changing behaviour: the 1s report
/// must still tick on time, and real frames published during the flood must
/// still be timed and reported. CPU is PRINTED as evidence, never asserted.
#[test]
#[serial]
fn hz_under_a_progress_free_event_flood_still_reports_and_still_times_frames() {
    let topic = unique_topic("hz_flood");
    let writer = RawTopicWriter::new(&topic, /* notifying = */ true);

    let flood = NotifyFlood::start(&topic);
    let paced_before = cerulion_cli_engine::topic_cmd::observer_pacing_engaged_count();
    let wall_start = std::time::Instant::now();
    let handle = spawn_hz_timed(topic.clone());

    // Publish a REAL ~20 Hz stream through the flood: hand-stamped wire
    // timestamps 50ms apart, so a reported rate is computed from known input.
    let mut ts_ns: u64 = 1_000_000_000;
    for seq in 0..40u32 {
        writer.publish(&build_string_frame(seq, ts_ns, "flood"));
        ts_ns += 50_000_000;
        std::thread::sleep(Duration::from_millis(50));
    }

    let ((res, out), cpu) = handle.finish();
    let wall = wall_start.elapsed();
    let rung = flood.stop();
    res.expect("topic_hz must return Ok under an event flood");

    // The flood really did flood (anti-vacuity: without this the whole test
    // could pass on a thread that never rang a single event).
    assert!(
        rung > MIN_FLOOD_EVENTS,
        "the fixture must actually flood the event service; rang only {rung}"
    );
    // THE PACING PIN. Without it the whole fix can go INERT at the call site
    // with every other assertion green: moving `let mut idle_churn = 0;` from
    // outside the `while running` loop to inside it resets the churn budget
    // every iteration, so `decide_observer_pacing` can never reach
    // `OBSERVER_CHURN_TOLERANCE` and the spin is fully restored — while the
    // code compiles clean under lints stricter than this crate's, every
    // structural assertion passes character for character, and the pure oracles
    // stay green because they thread their OWN `&mut churn` and are blind to
    // the call site's state by construction.
    //
    // A LOWER bound, and therefore load-IMMUNE in exactly the way the
    // CPU-percentage gate this file rejects is not: a slow runner DELAYS the
    // eighth consecutive churning iteration, it cannot prevent it, against the
    // >= MIN_FLOOD_EVENTS progress-free events the arm establishes. (An upper
    // bound inverts under load — a starved spinner accumulates less CPU and
    // passes.)
    let paced = cerulion_cli_engine::topic_cmd::observer_pacing_engaged_count() - paced_before;
    assert!(
        paced > 0,
        "the observer must ENGAGE its pacing floor under a progress-free event \
         flood ({rung} events rung, 0 pacings recorded) — the loop is spinning"
    );

    // Frames still get through and still get TIMED — the flood does not
    // starve the data path, and pacing does not swallow arrivals.
    assert!(
        out.contains("average rate:"),
        "frames published during the flood must still be timed and reported; \
         hz said:\n{out}"
    );

    // DIAGNOSTIC ONLY — never an assertion (see the module note above).
    eprintln!(
        "flood arm: wall={:?} observer_thread_cpu={:?} events_rung={} \
         pacings={} (an unpaced observer thread spins at ~100% of a core)",
        wall, cpu, rung, paced
    );
}

/// THE LATENCY CONTRACT, e2e: a topic that is actually FLOWING is never paced.
///
/// `decide_observer_pacing`'s first rule exists so the starvation floor can
/// never sit between a frame and its display, and the pure oracles pin that
/// rule — but they call the decision directly, so they cannot see the CALL
/// SITE passing the wrong argument. Handing `0` where the delivered
/// count belongs makes every wake on a healthy 50 Hz stream look like
/// progress-free churn, and the floor engages on a topic that is streaming
/// perfectly. Lower severity than the spin (it over-paces rather than pinning a
/// core) but wrong in the direction the design most cares about, and it left
/// the suite green before this arm existed.
///
/// `== 0` is the exact bound, not a tolerance: every delivered frame resets the
/// churn budget, so reaching `OBSERVER_CHURN_TOLERANCE` needs 8 CONSECUTIVE
/// progress-free iterations, which a stream delivering ~60 frames over the
/// window cannot produce.
#[test]
#[serial]
fn a_flowing_topic_is_never_paced() {
    let topic = unique_topic("hz_flowing");
    let writer = RawTopicWriter::new(&topic, /* notifying = */ true);

    let paced_before = cerulion_cli_engine::topic_cmd::observer_pacing_engaged_count();
    let handle = spawn_hz(topic.clone());

    // A steady ~50 Hz stream with hand-stamped wire timestamps 20 ms apart.
    let mut ts_ns: u64 = 1_000_000_000;
    for seq in 0..60u32 {
        writer.publish(&build_string_frame(seq, ts_ns, "flowing"));
        ts_ns += 20_000_000;
        std::thread::sleep(Duration::from_millis(20));
    }

    let (res, out) = handle.finish();
    let paced = cerulion_cli_engine::topic_cmd::observer_pacing_engaged_count() - paced_before;
    res.expect("topic_hz must return Ok on a flowing topic");

    // Anti-vacuity: frames really did flow (without this, a silent topic would
    // also record zero pacings and the assertion below would prove nothing).
    assert!(
        out.contains("average rate:"),
        "the stream must actually be timed and reported; hz said:\n{out}"
    );
    assert_eq!(
        paced, 0,
        "a FLOWING topic must never be paced — the starvation floor may not sit \
         between a frame and its display; hz said:\n{out}"
    );
}

/// The same flood against `topic echo`. Two contracts: the observer must not
/// fabricate output from events that carry no frame (an event is not a
/// message), and a REAL frame published during the flood must still display.
#[test]
#[serial]
fn echo_under_a_progress_free_event_flood_shows_no_phantom_frames_but_still_shows_real_ones() {
    let _network = EnvGuard::set("CERULION_NETWORK", "off");
    let topic = unique_topic("echo_flood");
    let writer = RawTopicWriter::new(&topic, /* notifying = */ true);

    let flood = NotifyFlood::start(&topic);
    let paced_before = cerulion_cli_engine::topic_cmd::observer_pacing_engaged_count();
    let handle = spawn_echo(topic.clone());

    let deadline = std::time::Instant::now() + Duration::from_secs(10);
    assert!(
        writer.await_connected(1, deadline, || handle.is_finished()),
        "echo subscriber and listener must connect under event flood"
    );

    // Let the flood run alone first — nothing may be displayed for it.
    std::thread::sleep(Duration::from_millis(600));

    writer.publish(&build_string_frame(0, 1_000, "real"));
    std::thread::sleep(Duration::from_millis(600));

    let (res, out) = handle.finish();
    let rung = flood.stop();
    res.expect("topic_echo must return Ok under an event flood");

    assert!(
        rung > MIN_FLOOD_EVENTS,
        "the fixture must actually flood the event service; rang only {rung}"
    );
    // THE PACING PIN — echo's own. The counter is wired into BOTH loops, but a
    // counter nothing OBSERVES pins nothing: with this assertion only on the hz
    // arm, moving `let mut idle_churn = 0;` inside echo's `while running` loop
    // restored the full observer spin on the echo path with all 12 tests green
    // (reproduced). Same load-immunity argument as the hz arm: a LOWER bound a
    // slow runner can delay but not prevent, against the >= MIN_FLOOD_EVENTS progress-free
    // events this arm has already established.
    let paced = cerulion_cli_engine::topic_cmd::observer_pacing_engaged_count() - paced_before;
    assert!(
        paced > 0,
        "topic_echo must ENGAGE its pacing floor under a progress-free event \
         flood ({rung} events rung, 0 pacings recorded) — the loop is spinning"
    );
    // Hand oracle: EXACTLY the one real frame, despite tens of thousands of
    // events. An event is not a message.
    assert_eq!(
        out.matches("data: \"real\"").count(),
        1,
        "the one real frame must display exactly once under the flood; saw:\n{out}"
    );
    assert_eq!(
        out.matches("seq=").count(),
        1,
        "no phantom frames may be displayed for events that carried none; saw:\n{out}"
    );
}

/// The explicit scope must reach the local-frame decoder fallback as well as
/// the missing-topic rung. A genuine local writer carries a hand-written frame
/// with an unknown schema; echo must display its bytes without starting netd.
#[test]
#[serial]
fn explicit_local_echo_reads_unknown_schema_without_remote_fallback() {
    use cerulion_cli_engine::topic_cmd::{topic_echo_with_scope, TopicScope};
    struct StopOnFrame {
        output: Vec<u8>,
        running: Arc<AtomicBool>,
    }
    impl std::io::Write for StopOnFrame {
        fn write(&mut self, bytes: &[u8]) -> std::io::Result<usize> {
            self.output.extend_from_slice(bytes);
            self.running.store(false, Ordering::Relaxed);
            Ok(bytes.len())
        }
        fn flush(&mut self) -> std::io::Result<()> {
            Ok(())
        }
    }
    let root = tempfile::tempdir().unwrap();
    let socket = root.path().join("netd.sock");
    let _env = EnvGuard::set("CERULION_NETWORK", "");
    let _socket = EnvGuard::set("CERULION_NETD_SOCK", socket.to_str().unwrap());
    let binary = root.path().join("netd-start-detector");
    let marker = root.path().join("netd-started");
    fresh_executable::install_script(
        &binary,
        "#!/bin/sh\n: > \"$CERULION_LOCAL_TEST_START_MARKER\"\nexit 0\n",
    );
    // The production binary-selection seam runs a real child if reached. This
    // detector has a control proving it can record that forbidden side effect.
    assert!(std::process::Command::new(&binary)
        .env("CERULION_LOCAL_TEST_START_MARKER", &marker)
        .status()
        .unwrap()
        .success());
    assert!(marker.exists());
    std::fs::remove_file(&marker).unwrap();
    let _marker = EnvGuard::set("CERULION_LOCAL_TEST_START_MARKER", marker.to_str().unwrap());
    let _binary = EnvGuard::set("CERULION_NETD_BIN", binary.to_str().unwrap());
    let topic = unique_topic("explicit_local_unknown");
    let writer = RawTopicWriter::new(&topic, true);
    let handle = {
        let topic = topic.clone();
        ObserverThread::spawn(move |running| {
            let mut output = StopOnFrame {
                output: Vec::new(),
                running: running.clone(),
            };
            let result =
                topic_echo_with_scope(&topic, None, running, &mut output, 128, TopicScope::Local);
            (result, String::from_utf8(output.output).unwrap())
        })
    };
    // Synchronize against the count a send goes by, not a timer guess and not
    // the topic-wide count, which turns nonzero before the writer can send to
    // the observer. An observer that ends first returns its own result below.
    let deadline = std::time::Instant::now() + Duration::from_secs(10);
    let connected = writer.await_connected(1, deadline, || handle.is_finished());
    let mut frame = vec![0u8; WireHeader::SIZE + 4];
    let mut header = WireHeader::new(0x0123_4567_89AB_CDEF, 7, 2_000);
    header.total_size = frame.len() as u32;
    header.write_to_buf(&mut frame[..WireHeader::SIZE]);
    frame[WireHeader::SIZE..].copy_from_slice(&[0x11, 0x22, 0x33, 0x44]);
    if connected {
        writer.publish_to_reader(&frame);
    }
    // Stop synchronously at the output boundary after a frame arrives. A bounded
    // watchdog makes a missed frame fail without leaving an observer thread alive.
    while !handle.is_finished() && std::time::Instant::now() < deadline {
        std::thread::yield_now();
    }
    let (result, output) = handle.finish();
    result.unwrap();
    assert!(connected, "no subscriber connected to {topic}: {output}");
    assert!(output.contains("0x0123456789abcdef"), "{output}");
    assert!(output.contains("seq=7"), "{output}");
    assert!(output.contains("payload: 11 22 33 44"), "{output}");
    assert!(
        !marker.exists(),
        "the unknown local schema triggered netd startup"
    );
    assert!(
        !socket.exists(),
        "the unknown local schema triggered netd startup"
    );
}

#[test]
#[serial]
fn explicit_local_scope_refuses_a_shared_memory_remote_mirror() {
    use cerulion_cli_engine::topic_cmd::{topic_info_with_scope, TopicScope};
    use cerulion_core::wire::MaxSliceLen;
    let root = tempfile::tempdir().unwrap();
    let socket = root.path().join("netd.sock");
    let _env = EnvGuard::set("CERULION_NETWORK", "");
    let _socket = EnvGuard::set("CERULION_NETD_SOCK", socket.to_str().unwrap());
    let topic = unique_topic("explicit_local_mirror");
    let manager = cerulion_core::TransportManager::get_or_init().unwrap();
    let _injector = manager
        .create_ingress_injector(
            &topic,
            STD_MSGS_STRING_SCHEMA_HASH,
            MaxSliceLen::const_new(256),
        )
        .unwrap();
    manager
        .register_mirror_provenance(&topic, "source-robot")
        .unwrap();
    let error = topic_info_with_scope(&topic, None, TopicScope::Local)
        .unwrap_err()
        .to_string();
    assert!(
        error.contains("exists locally as a network mirror of robot 'source-robot'"),
        "{error}"
    );
    assert!(error.contains("--local forbids demanding it"), "{error}");
    assert!(!error.contains("not found locally"), "{error}");
    assert!(!socket.exists());
    manager.unregister_mirror_provenance(&topic).unwrap();
}

#[test]
#[serial]
fn local_observers_refuse_marked_mirrors_with_absent_or_failed_attribution() {
    use cerulion_cli_engine::topic_cmd::{
        gather_mirror_identities, topic_echo_with_scope, topic_hz_with_scope,
        topic_info_with_scope, TopicScope,
    };
    use cerulion_core::wire::MaxSliceLen;
    let root = tempfile::tempdir().unwrap();
    let socket = root.path().join("netd.sock");
    let marker = root.path().join("netd-started");
    let binary = root.path().join("netd-start-detector");
    fresh_executable::install_script(
        &binary,
        "#!/bin/sh\n: > \"$CERULION_LOCAL_TEST_START_MARKER\"\nexit 0\n",
    );
    // Positive control: the forbidden startup seam would actually record a start.
    assert!(std::process::Command::new(&binary)
        .env("CERULION_LOCAL_TEST_START_MARKER", &marker)
        .status()
        .unwrap()
        .success());
    assert!(marker.exists());
    std::fs::remove_file(&marker).unwrap();
    let _env = EnvGuard::set("CERULION_NETWORK", "");
    let _socket = EnvGuard::set("CERULION_NETD_SOCK", socket.to_str().unwrap());
    let _binary = EnvGuard::set("CERULION_NETD_BIN", binary.to_str().unwrap());
    let _marker = EnvGuard::set("CERULION_LOCAL_TEST_START_MARKER", marker.to_str().unwrap());
    let manager = cerulion_core::TransportManager::get_or_init().unwrap();
    for failed in [false, true] {
        let topic = unique_topic("unattributed_mirror");
        let _injector = manager
            .create_remote_ingress_injector(
                &topic,
                STD_MSGS_STRING_SCHEMA_HASH,
                MaxSliceLen::const_new(256),
            )
            .unwrap();
        if failed {
            assert!(manager
                .register_mirror_provenance(&topic, &"x".repeat(257))
                .is_err());
        }
        assert_eq!(
            gather_mirror_identities()
                .unwrap()
                .get(&topic)
                .map(String::as_str),
            Some("origin unavailable")
        );
        let mut output = Vec::new();
        let echo = topic_echo_with_scope(
            &topic,
            None,
            Arc::new(AtomicBool::new(true)),
            &mut output,
            128,
            TopicScope::Local,
        )
        .unwrap_err();
        let hz = topic_hz_with_scope(
            &topic,
            None,
            Arc::new(AtomicBool::new(true)),
            &mut output,
            TopicScope::Local,
        )
        .unwrap_err();
        let info = topic_info_with_scope(&topic, None, TopicScope::Local).unwrap_err();
        for error in [echo, hz, info] {
            let error = error.to_string();
            assert!(
                error.contains("network mirror with origin unavailable"),
                "{error}"
            );
        }
        assert!(output.is_empty());
        assert!(!socket.exists());
        assert!(!marker.exists(), "local observation started a daemon");
    }
}

/// A producer can leave its service alive through the observing subscriber.
/// Local scope must protect that subscriber for the whole observation, rather
/// than accepting a network replacement after a one-time source check.
#[test]
#[serial]
fn explicit_local_observer_rejects_network_takeover_until_it_exits() {
    observe_source_replacement(cerulion_cli_engine::topic_cmd::TopicScope::Local, "", true);
}

#[test]
#[serial]
fn environment_local_observer_rejects_network_takeover_until_it_exits() {
    observe_source_replacement(
        cerulion_cli_engine::topic_cmd::TopicScope::Automatic,
        "off",
        true,
    );
}

#[test]
#[serial]
fn automatic_local_observer_keeps_existing_network_takeover_behavior() {
    observe_source_replacement(
        cerulion_cli_engine::topic_cmd::TopicScope::Automatic,
        "",
        false,
    );
}

fn observe_source_replacement(
    scope: cerulion_cli_engine::topic_cmd::TopicScope,
    network_environment: &str,
    expect_blocked: bool,
) {
    use cerulion_cli_engine::topic_cmd::topic_echo_with_scope;
    use cerulion_core::wire::MaxSliceLen;
    struct Frames(std::sync::mpsc::Sender<Vec<u8>>);
    impl std::io::Write for Frames {
        fn write(&mut self, bytes: &[u8]) -> std::io::Result<usize> {
            self.0.send(bytes.to_vec()).unwrap();
            Ok(bytes.len())
        }
        fn flush(&mut self) -> std::io::Result<()> {
            Ok(())
        }
    }
    let root = tempfile::tempdir().unwrap();
    let socket = root.path().join("netd.sock");
    let _env = EnvGuard::set("CERULION_NETWORK", network_environment);
    let _socket = EnvGuard::set("CERULION_NETD_SOCK", socket.to_str().unwrap());
    let topic = unique_topic("explicit_local_takeover");
    let writer = RawTopicWriter::new(&topic, true);
    let (sender, receiver) = std::sync::mpsc::channel();
    let handle = {
        let topic = topic.clone();
        ObserverThread::spawn(move |running| {
            topic_echo_with_scope(&topic, None, running, &mut Frames(sender), 128, scope)
        })
    };
    let deadline = std::time::Instant::now() + Duration::from_secs(10);
    if writer.await_connected(1, deadline, || handle.is_finished()) {
        writer.publish_to_reader(&build_string_frame(0, 1_000, "local-before"));
    }
    let mut output = String::new();
    while !output.contains("local-before") && std::time::Instant::now() < deadline {
        if let Ok(bytes) = receiver.recv_timeout(Duration::from_millis(100)) {
            output.push_str(&String::from_utf8(bytes).unwrap());
        }
    }
    // Positive control establishes that this is a live, attached local observer.
    let attached = output.contains("local-before");
    drop(writer);
    let manager = cerulion_core::TransportManager::get_or_init().unwrap();
    let takeover = manager.create_remote_ingress_injector(
        &topic,
        STD_MSGS_STRING_SCHEMA_HASH,
        MaxSliceLen::const_new(256),
    );
    if let Ok(injector) = &takeover {
        let frame = build_string_frame(42, 2_000, "remote-after");
        injector.reinject_raw(&frame);
        let until = std::time::Instant::now() + Duration::from_secs(2);
        while !output.contains("remote-after") && std::time::Instant::now() < until {
            if let Ok(bytes) = receiver.recv_timeout(Duration::from_millis(100)) {
                output.push_str(&String::from_utf8(bytes).unwrap());
            }
        }
    }
    handle.finish().unwrap();
    assert!(
        attached,
        "local positive control never reached the observer: {output}"
    );
    if expect_blocked {
        assert!(
            takeover.is_err(),
            "network publisher replaced a live local observer's source: {output}"
        );
        assert!(
            !output.contains("remote-after"),
            "local observer consumed a network frame: {output}"
        );
    } else {
        assert!(
            takeover.is_ok(),
            "Automatic observation acquired a local lease"
        );
        assert!(
            output.contains("remote-after"),
            "Automatic observation changed its existing source behavior: {output}"
        );
    }
    drop(takeover);
    assert!(!socket.exists());
    // Exiting releases the lease: a remote source can now reuse the service.
    let _remote = manager
        .create_remote_ingress_injector(
            &topic,
            STD_MSGS_STRING_SCHEMA_HASH,
            MaxSliceLen::const_new(256),
        )
        .unwrap();
}

/// A graph's own live run-gateway ingress topic retains its required
/// `MirrorOrigin` marker (refusing local-producer source leases and remote
/// re-export), while its companion `RunIngressOrigin` marker allows CLI
/// observers (`topic echo`, `topic info`, `topic list`, `topic list -t`) to
/// attach a read-only subscriber in BOTH `Automatic` and `Local` scopes
/// without granting a `LocalObservationLease` and without contacting or
/// starting `cerulion-netd` (which could not open a second writer on the
/// single-writer channel). A daemon-owned mirror (`register_ingress_topic`)
/// remains refused in `Local` scope and listed under REMOTE.
#[test]
#[serial]
#[cfg(unix)]
fn run_gateway_ingress_is_observable_in_both_scopes_while_daemon_mirror_refuses_local() {
    use cerulion_cli_engine::topic_cmd::introspect::{type_local_topics, InternalTopics};
    use cerulion_cli_engine::topic_cmd::{
        gather_mirror_identities, topic_echo_with_scope, topic_info_with_scope, TopicInfo,
        TopicScope,
    };
    use cerulion_core::transport::network::NetworkConfig;
    use cerulion_core::transport::{
        PublisherProvisioning, TeardownWait, TopicServiceConfig, TransportConfig, TransportManager,
    };
    use cerulion_core::wire::MaxSliceLen;
    use cerulion_core::{LanAccess, TransportError};

    struct Frames(std::sync::mpsc::Sender<Vec<u8>>);
    impl std::io::Write for Frames {
        fn write(&mut self, bytes: &[u8]) -> std::io::Result<usize> {
            self.0.send(bytes.to_vec()).unwrap();
            Ok(bytes.len())
        }
        fn flush(&mut self) -> std::io::Result<()> {
            Ok(())
        }
    }

    let root = tempfile::tempdir().unwrap();
    let home = root.path().join("home");
    let socket = root.path().join("netd.sock");
    let marker = root.path().join("netd-started");
    let binary = root.path().join("netd-start-detector");
    fresh_executable::install_script(
        &binary,
        "#!/bin/sh\n: > \"$CERULION_LOCAL_TEST_START_MARKER\"\nexit 0\n",
    );
    let _home = EnvGuard::set("CERULION_HOME", home.to_str().unwrap());
    let _lan = EnvGuard::set("CERULION_LAN_ACCESS", "");
    let _env = EnvGuard::set("CERULION_NETWORK", "");
    let _socket = EnvGuard::set("CERULION_NETD_SOCK", socket.to_str().unwrap());
    let _binary = EnvGuard::set("CERULION_NETD_BIN", binary.to_str().unwrap());
    let _marker = EnvGuard::set("CERULION_LOCAL_TEST_START_MARKER", marker.to_str().unwrap());

    let observer_mgr = TransportManager::get_or_init().unwrap();
    let global_ix = iceoryx2::config::Config::global_config().clone();
    let run_topic = unique_topic("run_gw_obs");
    let daemon_topic = unique_topic("daemon_mirror_obs");

    // Pre-provision the declared graph ingress channel as SingleWriter (matching
    // `GraphRuntime::build` for `network: ingress:` topics) so any second writer
    // attempt is refused by iceoryx2.
    let sw_cfg = TopicServiceConfig::for_topology(
        observer_mgr.default_topic_config(),
        16,
        1,
        PublisherProvisioning::SingleWriter,
        0,
        0,
    );
    let seed_pub = observer_mgr
        .create_publisher_with_topic_config(&run_topic, MaxSliceLen::const_new(256), 0, sw_cfg)
        .unwrap();
    let _graph_consumer = observer_mgr.create_subscriber(&run_topic).unwrap();
    drop(seed_pub);

    // Separate detached gateway manager on the same global SHM namespace.
    let gw_mgr = TransportManager::detached_with_config(
        TransportConfig {
            node_name: format!("test_run_gw_{}", std::process::id()),
            network: Some(NetworkConfig::default()),
            ..Default::default()
        },
        global_ix,
    )
    .unwrap();
    gw_mgr.network().unwrap().set_lan_access(LanAccess::Open);
    gw_mgr
        .register_run_ingress_topic(
            &run_topic,
            STD_MSGS_STRING_SCHEMA_HASH,
            MaxSliceLen::const_new(256),
        )
        .unwrap();
    // Prove the channel is truly SingleWriter: a second writer is refused.
    assert!(gw_mgr
        .create_ingress_publisher(&run_topic, MaxSliceLen::const_new(256))
        .is_err());
    gw_mgr
        .register_ingress_topic(
            &daemon_topic,
            STD_MSGS_STRING_SCHEMA_HASH,
            MaxSliceLen::const_new(256),
        )
        .unwrap();

    // Security invariants remain intact: run-gateway ingress carries BOTH
    // `MirrorOrigin` (refusing local-producer source leases & export planes)
    // and the companion `RunIngressOrigin` marker; daemon mirror carries ONLY
    // `MirrorOrigin`.
    assert!(observer_mgr
        .is_network_mirror(&run_topic, TeardownWait::Bounded)
        .unwrap());
    assert!(observer_mgr
        .is_run_ingress(&run_topic, TeardownWait::Bounded)
        .unwrap());
    assert!(matches!(
        observer_mgr.acquire_local_topic_lease(&run_topic),
        Err(TransportError::LocalObservationLease { .. })
    ));
    assert!(observer_mgr
        .is_network_mirror(&daemon_topic, TeardownWait::Bounded)
        .unwrap());
    assert!(!observer_mgr
        .is_run_ingress(&daemon_topic, TeardownWait::Bounded)
        .unwrap());

    // `topic list` keeps active run-owned ingress under LOCAL (absent from
    // remote mirror identities), while the unattributed daemon mirror stays
    // REMOTE (`origin unavailable`).
    let identities = gather_mirror_identities().unwrap();
    assert!(
        !identities.contains_key(&run_topic),
        "run-owned ingress should stay under LOCAL in topic list: {identities:?}"
    );
    assert_eq!(
        identities.get(&daemon_topic).map(String::as_str),
        Some("origin unavailable")
    );

    // Observe the live run-owned ingress topic in BOTH `Automatic` and `Local`
    // scopes: `topic echo`, `topic info`, and `topic list -t` all attach
    // read-only subscribers without touching netd or opening a second writer.
    let gw_net = gw_mgr.network().unwrap();
    for (seq, (scope, label)) in [
        (TopicScope::Automatic, "run-ingress-automatic"),
        (TopicScope::Local, "run-ingress-local"),
    ]
    .into_iter()
    .enumerate()
    {
        let (sender, receiver) = std::sync::mpsc::channel();
        let topic_clone = run_topic.clone();
        let handle = ObserverThread::spawn(move |running| {
            topic_echo_with_scope(&topic_clone, None, running, &mut Frames(sender), 128, scope)
        });
        let frame = build_string_frame(seq as u32 + 1, (seq as u64 + 1) * 1_000, label);
        let deadline = std::time::Instant::now() + Duration::from_secs(10);
        let mut output = String::new();
        while !output.contains(label) && std::time::Instant::now() < deadline {
            gw_net
                .publish_to_network(&run_topic, frame.clone())
                .unwrap();
            if let Ok(bytes) = receiver.recv_timeout(Duration::from_millis(50)) {
                output.push_str(&String::from_utf8(bytes).unwrap());
            }
        }
        handle.finish().unwrap();
        assert!(
            output.contains(label),
            "topic echo ({scope:?}) failed to observe live run-gateway ingress: {output}"
        );

        let info = topic_info_with_scope(&run_topic, None, scope)
            .unwrap_or_else(|e| panic!("topic info ({scope:?}) must succeed on run ingress: {e}"));
        assert!(
            info.contains(&run_topic),
            "topic info ({scope:?}) should name the run-owned ingress topic: {info}"
        );

        let (walker, _) = cerulion_core::codegen::FrameWalker::new(Vec::new());
        let typed = type_local_topics(
            &[TopicInfo {
                name: run_topic.clone(),
            }],
            &walker,
            scope == TopicScope::Local,
            InternalTopics::Skip,
        )
        .unwrap();
        assert!(
            typed.unread.is_empty(),
            "type_local_topics ({scope:?}) must open run-owned ingress without error: {:?}",
            typed.unread
        );
        assert!(
            typed.silent.contains(&run_topic),
            "type_local_topics ({scope:?}) must open run-owned ingress rather than treating it as Absent: silent={:?} unread={:?}",
            typed.silent,
            typed.unread
        );
    }

    // Daemon-owned mirror is STILL refused under `--local` scope.
    let mut daemon_out = Vec::new();
    let daemon_echo = topic_echo_with_scope(
        &daemon_topic,
        None,
        Arc::new(AtomicBool::new(true)),
        &mut daemon_out,
        128,
        TopicScope::Local,
    )
    .unwrap_err();
    let daemon_info = topic_info_with_scope(&daemon_topic, None, TopicScope::Local).unwrap_err();
    for err in [daemon_echo, daemon_info] {
        let text = err.to_string();
        assert!(
            text.contains("network mirror with origin unavailable"),
            "daemon mirror must remain refused in Local scope: {text}"
        );
    }
    assert!(!socket.exists(), "observation must not contact netd");
    assert!(!marker.exists(), "observation must not start netd");

    // Teardown releases both markers and restores local-source availability.
    gw_mgr.unregister_ingress_topic(&run_topic).unwrap();
    gw_mgr.unregister_ingress_topic(&daemon_topic).unwrap();
    assert!(!observer_mgr
        .is_network_mirror(&run_topic, TeardownWait::Bounded)
        .unwrap());
    assert!(!observer_mgr
        .is_run_ingress(&run_topic, TeardownWait::Bounded)
        .unwrap());
    drop(_graph_consumer);
    let _local = observer_mgr.acquire_local_topic_lease(&run_topic).unwrap();
}

/// Under explicit `--local` scope (or `CERULION_NETWORK=off`), a live
/// `topic echo` attached to a graph run-gateway ingress topic must stop and
/// never print frames from a daemon-owned network mirror that claims the freed
/// publisher slot after the run gateway tears down.
#[test]
#[serial]
fn local_observer_on_run_ingress_stops_and_rejects_daemon_mirror_takeover() {
    use cerulion_cli_engine::topic_cmd::{
        arm_echo_before_wait_hook_for_test, topic_echo_with_scope, TopicScope,
    };
    use cerulion_core::transport::network::NetworkConfig;
    use cerulion_core::transport::{TeardownWait, TransportConfig, TransportManager};
    use cerulion_core::wire::MaxSliceLen;
    use cerulion_core::LanAccess;

    struct Frames(std::sync::mpsc::Sender<Vec<u8>>);
    impl std::io::Write for Frames {
        fn write(&mut self, bytes: &[u8]) -> std::io::Result<usize> {
            let _ = self.0.send(bytes.to_vec());
            Ok(bytes.len())
        }
        fn flush(&mut self) -> std::io::Result<()> {
            Ok(())
        }
    }

    let root = tempfile::tempdir().unwrap();
    let socket = root.path().join("netd.sock");
    let _socket = EnvGuard::set("CERULION_NETD_SOCK", socket.to_str().unwrap());

    for (scope, net_env, tag) in [
        (TopicScope::Local, "", "explicit_local"),
        (TopicScope::Automatic, "off", "env_kill"),
    ] {
        let _env = EnvGuard::set("CERULION_NETWORK", net_env);
        let observer_mgr = TransportManager::get_or_init().unwrap();
        let global_ix = observer_mgr.iox_config().clone();
        let topic = unique_topic(&format!("run_ingress_takeover_{tag}"));

        let gw_mgr = TransportManager::detached_with_config(
            TransportConfig {
                node_name: format!("test_run_gw_takeover_{tag}_{}", std::process::id()),
                network: Some(NetworkConfig::default()),
                ..Default::default()
            },
            global_ix,
        )
        .unwrap();
        gw_mgr.network().unwrap().set_lan_access(LanAccess::Open);
        gw_mgr
            .register_run_ingress_topic(
                &topic,
                STD_MSGS_STRING_SCHEMA_HASH,
                MaxSliceLen::const_new(256),
            )
            .unwrap();

        let (sender, receiver) = std::sync::mpsc::channel();
        let topic_clone = topic.clone();
        let handle = ObserverThread::spawn(move |running| {
            topic_echo_with_scope(&topic_clone, None, running, &mut Frames(sender), 128, scope)
        });

        // Positive control: observer attaches and prints a live run-gateway frame.
        let gw_net = gw_mgr.network().unwrap();
        let before_frame = build_string_frame(1, 1_000, "run-before");
        let deadline = std::time::Instant::now() + Duration::from_secs(10);
        let mut output = String::new();
        while !output.contains("run-before") && std::time::Instant::now() < deadline {
            gw_net
                .publish_to_network(&topic, before_frame.clone())
                .unwrap();
            if let Ok(bytes) = receiver.recv_timeout(Duration::from_millis(50)) {
                output.push_str(&String::from_utf8(bytes).unwrap());
            }
        }
        assert!(
            output.contains("run-before"),
            "({tag}) observer must receive run-gateway ingress frame before teardown: {output}"
        );

        // Park the observer at its next pre-`wait_for_message` boundary, then
        // replace the publisher while it is known to be there. The daemon frame
        // injected before release is queued for the observer, so the resumed
        // wait delivers it and the per-frame check decides whether it prints.
        let arm_park = Arc::new(AtomicBool::new(false));
        let parked_once = Arc::new(AtomicBool::new(false));
        let (at_boundary_tx, at_boundary_rx) = std::sync::mpsc::sync_channel::<()>(0);
        let (release_tx, release_rx) = std::sync::mpsc::sync_channel::<()>(0);
        let release_rx = Arc::new(std::sync::Mutex::new(Some(release_rx)));
        let arm_hook = Arc::clone(&arm_park);
        let parked_hook = Arc::clone(&parked_once);
        let release_hook = Arc::clone(&release_rx);
        let _seam = arm_echo_before_wait_hook_for_test(Box::new(move || {
            if !arm_hook.load(Ordering::SeqCst) {
                return;
            }
            if parked_hook.swap(true, Ordering::SeqCst) {
                return;
            }
            let _ = at_boundary_tx.send(());
            let rx = release_hook
                .lock()
                .expect("echo release lock")
                .take()
                .expect("echo release must arm once");
            let _ = rx.recv();
        }));
        arm_park.store(true, Ordering::SeqCst);
        at_boundary_rx
            .recv_timeout(Duration::from_secs(5))
            .unwrap_or_else(|_| {
                panic!("({tag}) topic echo must reach the pre-wait seam before takeover")
            });
        while let Ok(bytes) = receiver.try_recv() {
            output.push_str(&String::from_utf8(bytes).unwrap());
        }

        // Run gateway stops and drops both markers; the observer's subscriber
        // keeps the SHM data service alive so a daemon-owned mirror can claim
        // the freed publisher slot and inject a replacement frame.
        gw_mgr.unregister_ingress_topic(&topic).unwrap();
        assert!(!observer_mgr
            .is_run_ingress(&topic, TeardownWait::Bounded)
            .unwrap());

        let daemon_injector = observer_mgr
            .create_remote_ingress_injector(
                &topic,
                STD_MSGS_STRING_SCHEMA_HASH,
                MaxSliceLen::const_new(256),
            )
            .expect("daemon mirror claims freed publisher slot after run gateway stops");
        let daemon_frame = build_string_frame(2, 2_000, "daemon-after");
        assert_eq!(
            daemon_injector.reinject_raw(&daemon_frame),
            cerulion_core::transport::network::ReinjectOutcome::Injected { recipients: 1 },
            "({tag}) daemon mirror frame must be waiting in the parked observer's queue"
        );
        release_tx.send(()).unwrap_or_else(|_| {
            panic!("({tag}) echo observer must still be parked on the pre-wait seam")
        });
        drop(_seam);

        let exit_deadline = std::time::Instant::now() + Duration::from_secs(5);
        while !handle.is_finished() && std::time::Instant::now() < exit_deadline {
            if let Ok(bytes) = receiver.recv_timeout(Duration::from_millis(25)) {
                output.push_str(&String::from_utf8(bytes).unwrap());
            }
        }
        while let Ok(bytes) = receiver.try_recv() {
            output.push_str(&String::from_utf8(bytes).unwrap());
        }
        assert!(
            handle.is_finished(),
            "({tag}) local observer must exit on its own once run-gateway ingress stops"
        );
        let result = handle.finish();
        assert!(
            result.is_err(),
            "({tag}) local observer must report source loss when run-gateway ingress stops: {result:?}"
        );
        assert!(
            !output.contains("daemon-after"),
            "({tag}) local observer must never print frames from a replacement daemon mirror: {output}"
        );
        drop(daemon_injector);
    }
}

/// High-rate `topic hz` on a run-gateway ingress topic must not overflow the
/// drop-oldest subscriber queue by opening the marker service on every sample:
/// caching the verified publisher origin keeps the reported rate faithful to
/// the published 500 Hz cadence.
#[test]
#[serial]
fn topic_hz_on_run_ingress_keeps_up_at_high_publish_rate() {
    use cerulion_cli_engine::topic_cmd::{topic_hz_with_scope, TopicScope};
    use cerulion_core::transport::network::NetworkConfig;
    use cerulion_core::transport::{TransportConfig, TransportManager};
    use cerulion_core::wire::MaxSliceLen;
    use cerulion_core::LanAccess;

    struct Lines(std::sync::mpsc::Sender<Vec<u8>>);
    impl std::io::Write for Lines {
        fn write(&mut self, bytes: &[u8]) -> std::io::Result<usize> {
            let _ = self.0.send(bytes.to_vec());
            Ok(bytes.len())
        }
        fn flush(&mut self) -> std::io::Result<()> {
            Ok(())
        }
    }

    let root = tempfile::tempdir().unwrap();
    let socket = root.path().join("netd.sock");
    let _socket = EnvGuard::set("CERULION_NETD_SOCK", socket.to_str().unwrap());
    let _env = EnvGuard::set("CERULION_NETWORK", "");

    let observer_mgr = TransportManager::get_or_init().unwrap();
    let global_ix = observer_mgr.iox_config().clone();
    let topic = unique_topic("run_ingress_high_rate_hz");

    let gw_mgr = TransportManager::detached_with_config(
        TransportConfig {
            node_name: format!("test_run_gw_hz_{}", std::process::id()),
            network: Some(NetworkConfig::default()),
            ..Default::default()
        },
        global_ix,
    )
    .unwrap();
    gw_mgr.network().unwrap().set_lan_access(LanAccess::Open);
    gw_mgr
        .register_run_ingress_topic(
            &topic,
            STD_MSGS_STRING_SCHEMA_HASH,
            MaxSliceLen::const_new(256),
        )
        .unwrap();

    let (sender, receiver) = std::sync::mpsc::channel();
    let topic_clone = topic.clone();
    let handle = ObserverThread::spawn(move |running| {
        topic_hz_with_scope(
            &topic_clone,
            None,
            running,
            &mut Lines(sender),
            TopicScope::Local,
        )
    });

    // Publish at 500 Hz (2 ms spacing in both wall time and wire timestamp)
    // until `topic hz` emits its first rate report after 1 s.
    let gw_net = gw_mgr.network().unwrap();
    let period = Duration::from_millis(2);
    let step_ns: u64 = 2_000_000;
    let start = std::time::Instant::now();
    let deadline = start + Duration::from_secs(6);
    let mut seq: u32 = 1;
    let mut output = String::new();
    let mut reported_hz: Option<f64> = None;

    while reported_hz.is_none() && std::time::Instant::now() < deadline {
        let frame = build_string_frame(seq, u64::from(seq) * step_ns, "tick");
        gw_net.publish_to_network(&topic, frame).unwrap();
        seq += 1;
        while let Ok(bytes) = receiver.try_recv() {
            output.push_str(&String::from_utf8(bytes).unwrap());
            for line in output.lines() {
                if let Some(rest) = line.strip_prefix("average rate: ") {
                    if let Some(val) = rest.split_whitespace().next() {
                        if let Ok(hz) = val.parse::<f64>() {
                            reported_hz = Some(hz);
                        }
                    }
                }
            }
        }
        let target = start + period * seq;
        if let Some(rem) = target.checked_duration_since(std::time::Instant::now()) {
            std::thread::sleep(rem);
        }
    }

    handle.finish().unwrap();
    gw_mgr.unregister_ingress_topic(&topic).unwrap();

    let hz = reported_hz.unwrap_or_else(|| {
        panic!("topic hz did not emit an average rate report at 500 Hz: {output:?}")
    });
    assert!(
        hz >= 400.0,
        "high-rate run-ingress topic hz must not lose frames to per-sample marker opens: got {hz:.1} Hz (expected >= 400 Hz)\n{output}"
    );
}

/// `topic bw` attached to a graph run-gateway ingress topic must verify
/// run-ingress identity per frame before pushing into the bandwidth ring, so a
/// daemon mirror claiming the freed publisher slot after teardown can never
/// have its frames counted or reported.
#[test]
#[serial]
fn topic_bw_on_run_ingress_stops_and_rejects_daemon_mirror_takeover() {
    use cerulion_cli_engine::topic_cmd::introspect::{
        arm_bw_before_wait_hook_for_test, take_bw_counted_sizes_for_test, topic_bw_with_scope,
    };
    use cerulion_cli_engine::topic_cmd::TopicScope;
    use cerulion_core::transport::network::NetworkConfig;
    use cerulion_core::transport::{TeardownWait, TransportConfig, TransportManager};
    use cerulion_core::wire::MaxSliceLen;
    use cerulion_core::LanAccess;
    use std::num::NonZeroUsize;

    struct Lines(std::sync::mpsc::Sender<Vec<u8>>);
    impl std::io::Write for Lines {
        fn write(&mut self, bytes: &[u8]) -> std::io::Result<usize> {
            let _ = self.0.send(bytes.to_vec());
            Ok(bytes.len())
        }
        fn flush(&mut self) -> std::io::Result<()> {
            Ok(())
        }
    }

    let root = tempfile::tempdir().unwrap();
    let socket = root.path().join("netd.sock");
    let _socket = EnvGuard::set("CERULION_NETD_SOCK", socket.to_str().unwrap());
    let _env = EnvGuard::set("CERULION_NETWORK", "");

    let observer_mgr = TransportManager::get_or_init().unwrap();
    let global_ix = observer_mgr.iox_config().clone();
    let topic = unique_topic("run_ingress_bw_takeover");

    let gw_mgr = TransportManager::detached_with_config(
        TransportConfig {
            node_name: format!("test_run_gw_bw_{}", std::process::id()),
            network: Some(NetworkConfig::default()),
            ..Default::default()
        },
        global_ix,
    )
    .unwrap();
    gw_mgr.network().unwrap().set_lan_access(LanAccess::Open);
    gw_mgr
        .register_run_ingress_topic(
            &topic,
            STD_MSGS_STRING_SCHEMA_HASH,
            MaxSliceLen::const_new(512),
        )
        .unwrap();

    let (sender, receiver) = std::sync::mpsc::channel();
    let topic_clone = topic.clone();
    let handle = ObserverThread::spawn(move |running| {
        topic_bw_with_scope(
            &topic_clone,
            None,
            running,
            &mut Lines(sender),
            TopicScope::Local,
            NonZeroUsize::new(100).unwrap(),
        )
    });

    // Positive control: publish small run-gateway frames until `topic bw`
    // emits a real bandwidth rate line (not the silence or waiting line).
    let gw_net = gw_mgr.network().unwrap();
    let deadline = std::time::Instant::now() + Duration::from_secs(6);
    let mut seq: u32 = 1;
    let mut output = String::new();
    while !output.lines().any(|line| line.starts_with("bandwidth: "))
        && std::time::Instant::now() < deadline
    {
        let frame = build_string_frame(seq, u64::from(seq) * 50_000_000, "a");
        gw_net.publish_to_network(&topic, frame).unwrap();
        seq += 1;
        if let Ok(bytes) = receiver.recv_timeout(Duration::from_millis(50)) {
            output.push_str(&String::from_utf8(bytes).unwrap());
        }
    }
    assert!(
        output.lines().any(|line| line.starts_with("bandwidth: ")),
        "topic bw positive control must emit a real bandwidth rate line for run-gateway frames: {output:?}"
    );

    // The recorder must have seen the positive-control run frames. If the
    // note beside `push_bw_frame` is removed, this fails even when the
    // post-takeover list would otherwise stay empty. Taken here, before the
    // drain below clears the recorder.
    let counted_before_takeover = take_bw_counted_sizes_for_test();
    let run_frame_bytes = 8 + 1;
    assert!(
        counted_before_takeover.contains(&run_frame_bytes),
        "topic bw must record positive-control run frames before takeover: {counted_before_takeover:?}"
    );

    // Park the observer at the next pre-`wait_for_message` boundary, then
    // replace the publisher while it is known to be there. A daemon frame
    // injected after that release arrives inside the wait and must fail
    // `check_run_ingress_sample` (never a fixed sleep to "aim" at a report).
    let arm_park = Arc::new(AtomicBool::new(false));
    let parked_once = Arc::new(AtomicBool::new(false));
    let (at_boundary_tx, at_boundary_rx) = std::sync::mpsc::sync_channel::<()>(0);
    let (release_tx, release_rx) = std::sync::mpsc::sync_channel::<()>(0);
    let release_rx = Arc::new(std::sync::Mutex::new(Some(release_rx)));
    let drained_one_wait = Arc::new(AtomicBool::new(false));
    let arm_hook = Arc::clone(&arm_park);
    let parked_hook = Arc::clone(&parked_once);
    let drained_hook = Arc::clone(&drained_one_wait);
    let release_hook = Arc::clone(&release_rx);
    let _seam = arm_bw_before_wait_hook_for_test(Box::new(move || {
        if !arm_hook.load(Ordering::SeqCst) {
            return;
        }
        if parked_hook.load(Ordering::SeqCst) {
            return;
        }
        // Drain in-flight positive-control frames before parking. The first
        // armed boundary lets one `wait_for_message` run. Each later boundary
        // follows a completed wait, which drains every queued sample, so an
        // empty count there means nothing was left unread. A quiet wait ends
        // within `OBSERVER_HEARTBEAT` (1 s), inside the 5 s boundary timeout.
        if !drained_hook.swap(true, Ordering::SeqCst) {
            return;
        }
        if !take_bw_counted_sizes_for_test().is_empty() {
            return;
        }
        parked_hook.store(true, Ordering::SeqCst);
        // Rendezvous: the send returns only once the test has observed that
        // the observer is paused immediately before `wait_for_message`.
        let _ = at_boundary_tx.send(());
        let rx = release_hook
            .lock()
            .expect("bw release lock")
            .take()
            .expect("bw release must arm once");
        let _ = rx.recv();
    }));
    arm_park.store(true, Ordering::SeqCst);
    at_boundary_rx
        .recv_timeout(Duration::from_secs(5))
        .expect("topic bw must reach the pre-wait seam before takeover");
    // Drain lines written while the current wait finished and the seam
    // parked: those precede takeover and must not count as post-takeover
    // reports.
    while let Ok(bytes) = receiver.try_recv() {
        output.push_str(&String::from_utf8(bytes).unwrap());
    }
    let initial_lines = output.lines().count();
    // Positive-control frames counted while the drain ran are pre-takeover,
    // so clear them before the takeover window opens.
    let _ = take_bw_counted_sizes_for_test();

    gw_mgr.unregister_ingress_topic(&topic).unwrap();
    assert!(!observer_mgr
        .is_run_ingress(&topic, TeardownWait::Bounded)
        .unwrap());

    let daemon_injector = observer_mgr
        .create_remote_ingress_injector(
            &topic,
            STD_MSGS_STRING_SCHEMA_HASH,
            MaxSliceLen::const_new(512),
        )
        .expect("daemon mirror claims freed publisher slot after run gateway stops");
    let big_payload = "D".repeat(320);
    let daemon_frame = build_string_frame(999, 999_000_000_000, &big_payload);
    assert_eq!(
        daemon_injector.reinject_raw(&daemon_frame),
        cerulion_core::transport::network::ReinjectOutcome::Injected { recipients: 1 },
        "daemon mirror frame must be waiting in the subscriber queue before the bw wait resumes"
    );
    release_tx
        .send(())
        .expect("bw observer must still be parked on the pre-wait seam");
    drop(_seam);

    let exit_deadline = std::time::Instant::now() + Duration::from_secs(5);
    while !handle.is_finished() && std::time::Instant::now() < exit_deadline {
        if let Ok(bytes) = receiver.recv_timeout(Duration::from_millis(25)) {
            output.push_str(&String::from_utf8(bytes).unwrap());
        }
    }
    while let Ok(bytes) = receiver.try_recv() {
        output.push_str(&String::from_utf8(bytes).unwrap());
    }
    assert!(
        handle.is_finished(),
        "topic bw must exit on its own once run-gateway ingress stops"
    );
    let result = handle.finish();
    assert!(
        result.is_err(),
        "topic bw must report source loss when run-gateway ingress stops: {result:?}"
    );
    let extra_lines: Vec<&str> = output.lines().skip(initial_lines).collect();
    assert!(
        extra_lines.is_empty(),
        "topic bw must not count or print a report line after daemon mirror takeover: {extra_lines:?}\nfull output:\n{output}"
    );
    let counted_after_takeover = take_bw_counted_sizes_for_test();
    let daemon_frame_bytes = (daemon_frame.len() - WireHeader::SIZE) as u64;
    assert!(
        !counted_after_takeover.contains(&daemon_frame_bytes),
        "topic bw counted the daemon mirror frame after takeover: counted sizes {counted_after_takeover:?}, daemon frame {daemon_frame_bytes} bytes"
    );
    assert!(
        counted_after_takeover.is_empty(),
        "topic bw counted frames after daemon mirror takeover: {counted_after_takeover:?}"
    );
    drop(daemon_injector);
}

/// Typed local listing must still report a frame's schema type while the
/// run-gateway ingress is ACTIVE. A broken `check_run_ingress_sample` that
/// rejects every run-ingress frame would make this Unknown/unread and fail
/// here; the takeover test alone cannot catch that (it also expects Unknown).
#[test]
#[serial]
fn typed_listing_on_active_run_ingress_reports_schema_type_from_frame() {
    use cerulion_cli_engine::topic_cmd::introspect::{
        type_local_topics, InternalTopics, TopicType,
    };
    use cerulion_cli_engine::topic_cmd::TopicInfo;
    use cerulion_core::transport::network::NetworkConfig;
    use cerulion_core::transport::{TransportConfig, TransportManager};
    use cerulion_core::wire::MaxSliceLen;
    use cerulion_core::LanAccess;

    let root = tempfile::tempdir().unwrap();
    let socket = root.path().join("netd.sock");
    let _socket = EnvGuard::set("CERULION_NETD_SOCK", socket.to_str().unwrap());
    let _env = EnvGuard::set("CERULION_NETWORK", "");

    let observer_mgr = TransportManager::get_or_init().unwrap();
    let global_ix = observer_mgr.iox_config().clone();
    let topic = unique_topic("run_ingress_typed_active");

    let gw_mgr = TransportManager::detached_with_config(
        TransportConfig {
            node_name: format!("test_run_gw_typed_active_{}", std::process::id()),
            network: Some(NetworkConfig::default()),
            ..Default::default()
        },
        global_ix,
    )
    .unwrap();
    gw_mgr.network().unwrap().set_lan_access(LanAccess::Open);
    gw_mgr
        .register_run_ingress_topic(
            &topic,
            STD_MSGS_STRING_SCHEMA_HASH,
            MaxSliceLen::const_new(256),
        )
        .unwrap();

    // Sentinel after `topic` proves `open_genuine_local(&topic)` finished
    // before we publish the active-ingress frame.
    let sentinel_topic = unique_topic("run_ingress_typed_active_sentinel");
    let sentinel_writer = RawTopicWriter::new(&sentinel_topic, true);

    let topic_clone = topic.clone();
    let sentinel_clone = sentinel_topic.clone();
    let listing_thread = std::thread::spawn(move || {
        let (walker, _) = cerulion_core::codegen::FrameWalker::new(Vec::new());
        type_local_topics(
            &[
                TopicInfo { name: topic_clone },
                TopicInfo {
                    name: sentinel_clone,
                },
            ],
            &walker,
            true,
            InternalTopics::Skip,
        )
        .unwrap()
    });

    assert!(
        sentinel_writer.await_connected(
            1,
            std::time::Instant::now() + Duration::from_secs(5),
            || listing_thread.is_finished(),
        ),
        "type_local_topics must open the run-ingress topic before the active frame is sent"
    );

    {
        let probe_node = iceoryx2::node::NodeBuilder::new()
            .config(&observer_mgr.iox_config())
            .create::<RawService>()
            .expect("probe iceoryx2 node");
        let data_name: iceoryx2::service::service_name::ServiceName = format!("{topic}/data")
            .as_str()
            .try_into()
            .expect("run-ingress data service name");
        let data_service = probe_node
            .service_builder(&data_name)
            .publish_subscribe::<[u8]>()
            .open()
            .expect("run-ingress data service must exist while listing holds subscriber");
        assert_eq!(
            data_service.dynamic_config().number_of_subscribers(),
            1,
            "type_local_topics must hold an open subscriber on the active run-ingress topic"
        );
    }

    let gw_net = gw_mgr.network().unwrap();
    let active_frame = build_string_frame(1, 1_000, "active-run-ingress");
    gw_net
        .publish_to_network(&topic, active_frame)
        .expect("active run-gateway frame must publish into the open listing subscriber");
    sentinel_writer.publish_with_counts(&build_string_frame(1, 1_000, "sentinel"));

    let typed = listing_thread.join().unwrap();
    drop(sentinel_writer);
    gw_mgr.unregister_ingress_topic(&topic).unwrap();

    assert_eq!(typed.topics.len(), 2);
    assert_eq!(
        typed.topics[0].ty,
        TopicType::Unnamed(STD_MSGS_STRING_SCHEMA_HASH),
        "typed listing must report the schema type of a frame from an ACTIVE run-gateway ingress: {typed:?}"
    );
    assert_eq!(
        typed.topics[1].ty,
        TopicType::Unnamed(STD_MSGS_STRING_SCHEMA_HASH),
        "sentinel topic in the same batch must still be typed normally: {typed:?}"
    );
    assert!(
        typed.unread.is_empty(),
        "active run-ingress frame must not be reported as unread: {:?}",
        typed.unread
    );
    assert!(
        !typed.silent.contains(&topic),
        "active run-ingress topic that delivered a frame must not be silent: {:?}",
        typed.silent
    );
}

/// Typed local listing (`type_local_topics`) must hold a run-ingress guard
/// through `TYPED_LISTING_WAIT` so a daemon mirror that claims the freed
/// publisher slot during the 1 s typing wait cannot spoof the topic's type as
/// run-gateway ingress.
#[test]
#[serial]
fn typed_listing_on_run_ingress_rejects_daemon_mirror_takeover_during_wait() {
    use cerulion_cli_engine::topic_cmd::introspect::{
        type_local_topics, InternalTopics, TopicType,
    };
    use cerulion_cli_engine::topic_cmd::TopicInfo;
    use cerulion_core::transport::network::NetworkConfig;
    use cerulion_core::transport::{TeardownWait, TransportConfig, TransportManager};
    use cerulion_core::wire::MaxSliceLen;
    use cerulion_core::LanAccess;

    let root = tempfile::tempdir().unwrap();
    let socket = root.path().join("netd.sock");
    let _socket = EnvGuard::set("CERULION_NETD_SOCK", socket.to_str().unwrap());
    let _env = EnvGuard::set("CERULION_NETWORK", "");

    let observer_mgr = TransportManager::get_or_init().unwrap();
    let global_ix = observer_mgr.iox_config().clone();
    let topic = unique_topic("run_ingress_typed_takeover");

    let gw_mgr = TransportManager::detached_with_config(
        TransportConfig {
            node_name: format!("test_run_gw_typed_{}", std::process::id()),
            network: Some(NetworkConfig::default()),
            ..Default::default()
        },
        global_ix,
    )
    .unwrap();
    gw_mgr.network().unwrap().set_lan_access(LanAccess::Open);
    gw_mgr
        .register_run_ingress_topic(
            &topic,
            STD_MSGS_STRING_SCHEMA_HASH,
            MaxSliceLen::const_new(256),
        )
        .unwrap();

    // Create a second local topic (`sentinel_topic`) placed AFTER `topic` in
    // the batch. Because `type_local_batch` opens every topic in `batch` in
    // order before entering `TYPED_LISTING_WAIT`, observing `sentinel_topic`'s
    // subscriber/listener attach is a deterministic happens-before barrier
    // proving `open_genuine_local(&topic)` already passed its post-open
    // `is_run_ingress` recheck and returned `LocalOpen::Opened`.
    let sentinel_topic = unique_topic("run_ingress_typed_sentinel");
    let sentinel_writer = RawTopicWriter::new(&sentinel_topic, true);

    let topic_clone = topic.clone();
    let sentinel_clone = sentinel_topic.clone();
    let listing_thread = std::thread::spawn(move || {
        let (walker, _) = cerulion_core::codegen::FrameWalker::new(Vec::new());
        type_local_topics(
            &[
                TopicInfo { name: topic_clone },
                TopicInfo {
                    name: sentinel_clone,
                },
            ],
            &walker,
            true,
            InternalTopics::Skip,
        )
        .unwrap()
    });

    assert!(
        sentinel_writer.await_connected(
            1,
            std::time::Instant::now() + Duration::from_secs(5),
            || listing_thread.is_finished(),
        ),
        "type_local_topics must finish open_genuine_local(&topic) and open the following sentinel topic before run-gateway teardown"
    );

    // Prove `open_genuine_local(&topic)` returned `LocalOpen::Opened` (not
    // `LocalOpen::Failed` or `LocalOpen::Absent`, which would leave 0
    // subscribers on `{topic}/data` while still letting the sentinel open).
    {
        let probe_node = iceoryx2::node::NodeBuilder::new()
            .config(&observer_mgr.iox_config())
            .create::<RawService>()
            .expect("probe iceoryx2 node");
        let data_name: iceoryx2::service::service_name::ServiceName = format!("{topic}/data")
            .as_str()
            .try_into()
            .expect("run-ingress data service name");
        let data_service = probe_node
            .service_builder(&data_name)
            .publish_subscribe::<[u8]>()
            .open()
            .expect("run-ingress data service must exist while listing holds subscriber");
        assert_eq!(
            data_service.dynamic_config().number_of_subscribers(),
            1,
            "type_local_topics must hold an open subscriber on the run-ingress topic before teardown"
        );
    }

    let takeover_start = std::time::Instant::now();

    // Tear down the run gateway mid-wait and let a daemon mirror claim the
    // freed publisher slot and inject a valid `std_msgs/String` frame.
    gw_mgr.unregister_ingress_topic(&topic).unwrap();
    assert!(!observer_mgr
        .is_run_ingress(&topic, TeardownWait::Bounded)
        .unwrap());

    let daemon_injector = observer_mgr
        .create_remote_ingress_injector(
            &topic,
            STD_MSGS_STRING_SCHEMA_HASH,
            MaxSliceLen::const_new(256),
        )
        .expect("daemon mirror claims freed publisher slot during TYPED_LISTING_WAIT");
    let daemon_frame = build_string_frame(1, 1_000, "daemon-type-spoof");
    // Prove the daemon frame was physically delivered to the listing's open
    // subscriber on `{topic}/data` (`recipients == 1`), not dropped with 0
    // subscribers as would happen under `LocalOpen::Failed`.
    assert_eq!(
        daemon_injector.reinject_raw(&daemon_frame),
        cerulion_core::transport::network::ReinjectOutcome::Injected { recipients: 1 },
        "daemon mirror frame must be delivered to the listing's open run-ingress subscriber"
    );
    // Also send one frame on the sentinel topic so `type_local_batch` finishes
    // promptly instead of waiting out the full 1 s deadline on the sentinel.
    sentinel_writer.publish_with_counts(&build_string_frame(1, 1_000, "sentinel"));

    let typed = listing_thread.join().unwrap();
    let takeover_elapsed = takeover_start.elapsed();
    drop(daemon_injector);
    drop(sentinel_writer);

    assert!(
        takeover_elapsed < Duration::from_millis(800),
        "daemon frame must wake first_schema_hash and fail via check_run_ingress_sample well before the 1 s TYPED_LISTING_WAIT deadline (elapsed={takeover_elapsed:?})"
    );

    assert_eq!(typed.topics.len(), 2);
    assert_eq!(
        typed.topics[0].ty,
        TopicType::Unknown,
        "typed listing must never type a run-ingress topic from a replacement daemon mirror frame: {typed:?}"
    );
    assert_eq!(
        typed.topics[1].ty,
        TopicType::Unnamed(STD_MSGS_STRING_SCHEMA_HASH),
        "sentinel topic in the same batch must still be typed normally: {typed:?}"
    );
    assert_eq!(
        typed.unread,
        vec![topic.clone()],
        "mid-wait run-ingress stop/takeover must be reported in unread (proving the listing opened the topic and caught the takeover rather than skipping it as Absent): {typed:?}"
    );
    assert!(
        !typed.silent.contains(&topic),
        "stopped run-ingress topic should not be reported as silent: {:?}",
        typed.silent
    );
}

/// In automatic scope, an active run-gateway ingress topic still goes through
/// `automatic::topic_candidates(topic, true, ...)` before attaching directly:
/// - when a remote catalog also advertises the same topic name, automatic
///   `topic echo` and `topic info` return `CliError::AmbiguousTopic` naming
///   both `local` and the remote robot and prompting `--robot NAME`;
/// - `--local` skips remote queries and still attaches a read-only subscriber
///   directly to the run-gateway ingress stream;
/// - with no remote duplicate, automatic scope attaches directly without
///   contacting `netd`.
#[test]
#[serial]
#[cfg(unix)]
fn run_gateway_ingress_automatic_scope_errors_when_remote_catalog_duplicates_topic() {
    use cerulion_cli_engine::error::CliError;
    use cerulion_cli_engine::topic_cmd::{
        topic_echo_with_scope, topic_info_with_scope, TopicScope,
    };
    use cerulion_core::transport::cerulion_q::{CatalogEntry, CatalogReply, CATALOG_WIRE_VERSION};
    use cerulion_core::transport::network::NetworkConfig;
    use cerulion_core::transport::{
        PublisherProvisioning, TeardownWait, TopicServiceConfig, TransportConfig, TransportManager,
    };
    use cerulion_core::wire::MaxSliceLen;
    use cerulion_core::{LanAccess, TransportError};
    use cerulion_netd::account_access::{
        AccountAccessReply, AccountAccessRequest, AccountAccessResponse, RobotCatalog, RobotPath,
        RobotPresence, RobotTrustSource,
    };
    use cerulion_netd::protocol::{Hello, Request, Response};
    use std::io::{BufRead, BufReader, Write};
    use std::os::unix::net::UnixListener;

    struct Frames(std::sync::mpsc::Sender<Vec<u8>>);
    impl std::io::Write for Frames {
        fn write(&mut self, bytes: &[u8]) -> std::io::Result<usize> {
            self.0.send(bytes.to_vec()).unwrap();
            Ok(bytes.len())
        }
        fn flush(&mut self) -> std::io::Result<()> {
            Ok(())
        }
    }

    let root = tempfile::tempdir_in("/tmp").unwrap();
    let paired_home = root.path().join("paired_home");
    std::fs::create_dir_all(paired_home.join("identity")).unwrap();
    let key_path = paired_home.join("identity/device.key");
    std::fs::write(&key_path, [0x22u8; 32]).unwrap();
    {
        use std::os::unix::fs::PermissionsExt as _;
        std::fs::set_permissions(&key_path, std::fs::Permissions::from_mode(0o600)).unwrap();
    }
    let peer_key_hex = "11".repeat(32);
    std::fs::write(
        paired_home.join("robots.toml"),
        format!("[robots]\npeer-bot = \"{peer_key_hex}\"\n"),
    )
    .unwrap();
    let socket = root.path().join("netd.sock");
    let listener = UnixListener::bind(&socket).unwrap();
    listener.set_nonblocking(true).unwrap();

    let observer_mgr = TransportManager::get_or_init().unwrap();
    let global_ix = iceoryx2::config::Config::global_config().clone();
    let run_topic = unique_topic("run_gw_ambig");

    let sw_cfg = TopicServiceConfig::for_topology(
        observer_mgr.default_topic_config(),
        16,
        1,
        PublisherProvisioning::SingleWriter,
        0,
        0,
    );
    let seed_pub = observer_mgr
        .create_publisher_with_topic_config(&run_topic, MaxSliceLen::const_new(256), 0, sw_cfg)
        .unwrap();
    let _graph_consumer = observer_mgr.create_subscriber(&run_topic).unwrap();
    drop(seed_pub);

    let gw_mgr = TransportManager::detached_with_config(
        TransportConfig {
            node_name: format!("test_run_gw_ambig_{}", std::process::id()),
            network: Some(NetworkConfig::default()),
            ..Default::default()
        },
        global_ix,
    )
    .unwrap();
    gw_mgr.network().unwrap().set_lan_access(LanAccess::Open);
    gw_mgr
        .register_run_ingress_topic(
            &run_topic,
            STD_MSGS_STRING_SCHEMA_HASH,
            MaxSliceLen::const_new(256),
        )
        .unwrap();

    // Stand-in netd UDS answering automatic::discover() with `peer-bot`
    // advertising the same topic name. Build the catalog fixture on the test
    // thread before spawning so any schema mismatch fails loudly immediately.
    let entry: CatalogEntry = serde_json::from_value(serde_json::json!({
        "topic": run_topic,
        "schema_hash": STD_MSGS_STRING_SCHEMA_HASH,
        "provenance": "boot",
    }))
    .unwrap();
    let robot = RobotCatalog {
        route: "peer-bot".to_string(),
        name: "peer-bot".to_string(),
        endpoint_key: Some([0x11; 32]),
        trust: RobotTrustSource::Paired,
        presence: RobotPresence::Online,
        path: RobotPath::Direct,
        catalog: Some(CatalogReply {
            version: CATALOG_WIRE_VERSION,
            robot: "peer-bot".to_string(),
            entries: vec![entry],
            error: None,
            wire_header_version: cerulion_core::wire::WIRE_HEADER_VERSION,
        }),
    };
    let stop_server = Arc::new(AtomicBool::new(false));
    let stop_flag = Arc::clone(&stop_server);
    let server = std::thread::spawn(move || {
        while !stop_flag.load(Ordering::Relaxed) {
            match listener.accept() {
                Ok((mut stream, _)) => {
                    stream.set_nonblocking(false).unwrap();
                    stream
                        .set_read_timeout(Some(Duration::from_secs(2)))
                        .unwrap();
                    let hello = serde_json::to_string(&Hello::new()).unwrap();
                    let _ = writeln!(stream, "{hello}");
                    let _ = stream.flush();
                    let mut reader = BufReader::new(stream);
                    let mut line = String::new();
                    while reader.read_line(&mut line).unwrap_or(0) > 0 {
                        let req: Request = serde_json::from_str(line.trim()).unwrap();
                        line.clear();
                        let resp = match req {
                            Request::AccountAccess {
                                id,
                                action: AccountAccessRequest::InstallPaired { robots },
                            } => Response::AccountAccess(AccountAccessResponse {
                                id,
                                account_access: AccountAccessReply::PairedInstalled {
                                    robot_count: robots.len(),
                                },
                            }),
                            Request::AccountAccess {
                                id,
                                action: AccountAccessRequest::Discover { .. },
                            } => Response::AccountAccess(AccountAccessResponse {
                                id,
                                account_access: AccountAccessReply::Discovery {
                                    robots: vec![robot.clone()],
                                },
                            }),
                            other => panic!("unexpected netd request: {other:?}"),
                        };
                        let payload = serde_json::to_string(&resp).unwrap();
                        let _ = writeln!(reader.get_mut(), "{payload}");
                        let _ = reader.get_mut().flush();
                    }
                }
                Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                    std::thread::sleep(Duration::from_millis(10));
                }
                Err(_) => break,
            }
        }
    });

    let absent_bin = root.path().join("absent-netd");
    {
        let _home = EnvGuard::set("CERULION_HOME", paired_home.to_str().unwrap());
        let _lan = EnvGuard::set("CERULION_LAN_ACCESS", "");
        let _net = EnvGuard::set("CERULION_NETWORK", "");
        let _sock = EnvGuard::set("CERULION_NETD_SOCK", socket.to_str().unwrap());
        let _bin = EnvGuard::set("CERULION_NETD_BIN", absent_bin.to_str().unwrap());

        // Anti-tautology: confirm the stand-in netd actually delivered `peer-bot`'s
        // catalog through `automatic::discover()`.
        let discovered = cerulion_cli_engine::account_robot_access::automatic::discover().unwrap();
        assert_eq!(
            discovered.robots.len(),
            1,
            "stand-in netd must deliver peer-bot catalog; diagnostics={:?}",
            discovered.diagnostics
        );
        assert!(
            discovered.robots[0].catalog.is_some(),
            "peer-bot catalog missing; diagnostics={:?}",
            discovered.diagnostics
        );
        drop(discovered);

        // (a) Automatic scope sees both local run-gateway ingress and `peer-bot`
        //     and refuses with AmbiguousTopic instead of silently picking one.
        let mut echo_out = Vec::new();
        let echo_err = topic_echo_with_scope(
            &run_topic,
            None,
            Arc::new(AtomicBool::new(true)),
            &mut echo_out,
            128,
            TopicScope::Automatic,
        )
        .unwrap_err();
        let info_err = topic_info_with_scope(&run_topic, None, TopicScope::Automatic).unwrap_err();
        for err in [echo_err, info_err] {
            assert!(
                matches!(err, CliError::AmbiguousTopic(_)),
                "expected AmbiguousTopic when remote catalog duplicates run ingress, got {err:?}"
            );
            let msg = err.to_string();
            assert!(
                msg.contains("local") && msg.contains("peer-bot") && msg.contains("--robot NAME"),
                "ambiguity error must name local, remote robot, and --robot remedy: {msg}"
            );
        }
        assert!(echo_out.is_empty());

        // (b) `--local` skips remote queries and reads the run-owned stream directly.
        let (sender, receiver) = std::sync::mpsc::channel();
        let topic_clone = run_topic.clone();
        let handle = ObserverThread::spawn(move |running| {
            topic_echo_with_scope(
                &topic_clone,
                None,
                running,
                &mut Frames(sender),
                128,
                TopicScope::Local,
            )
        });
        let frame = build_string_frame(1, 1_000, "local-scope-wins");
        let deadline = std::time::Instant::now() + Duration::from_secs(10);
        let mut output = String::new();
        while !output.contains("local-scope-wins") && std::time::Instant::now() < deadline {
            gw_mgr
                .network()
                .unwrap()
                .publish_to_network(&run_topic, frame.clone())
                .unwrap();
            if let Ok(bytes) = receiver.recv_timeout(Duration::from_millis(50)) {
                output.push_str(&String::from_utf8(bytes).unwrap());
            }
        }
        handle.finish().unwrap();
        assert!(
            output.contains("local-scope-wins"),
            "--local must still read live run-gateway ingress directly: {output}"
        );
        let info = topic_info_with_scope(&run_topic, None, TopicScope::Local).unwrap();
        assert!(info.contains(&run_topic), "{info}");
    }

    stop_server.store(true, Ordering::Relaxed);
    server.join().unwrap();

    // (c) With no remote duplicate (empty CERULION_HOME), automatic scope reads
    //     the run-owned stream directly without touching netd.
    let empty_home = root.path().join("empty_home");
    let absent_sock = root.path().join("absent-netd.sock");
    {
        let _home = EnvGuard::set("CERULION_HOME", empty_home.to_str().unwrap());
        let _lan = EnvGuard::set("CERULION_LAN_ACCESS", "");
        let _net = EnvGuard::set("CERULION_NETWORK", "");
        let _sock = EnvGuard::set("CERULION_NETD_SOCK", absent_sock.to_str().unwrap());

        let (sender, receiver) = std::sync::mpsc::channel();
        let topic_clone = run_topic.clone();
        let handle = ObserverThread::spawn(move |running| {
            topic_echo_with_scope(
                &topic_clone,
                None,
                running,
                &mut Frames(sender),
                128,
                TopicScope::Automatic,
            )
        });
        let frame = build_string_frame(2, 2_000, "auto-unique-direct");
        let deadline = std::time::Instant::now() + Duration::from_secs(10);
        let mut output = String::new();
        while !output.contains("auto-unique-direct") && std::time::Instant::now() < deadline {
            gw_mgr
                .network()
                .unwrap()
                .publish_to_network(&run_topic, frame.clone())
                .unwrap();
            if let Ok(bytes) = receiver.recv_timeout(Duration::from_millis(50)) {
                output.push_str(&String::from_utf8(bytes).unwrap());
            }
        }
        handle.finish().unwrap();
        assert!(
            output.contains("auto-unique-direct"),
            "automatic scope with no remote duplicate must read directly: {output}"
        );
        let info = topic_info_with_scope(&run_topic, None, TopicScope::Automatic).unwrap();
        assert!(info.contains(&run_topic), "{info}");
    }

    // Security invariants unchanged throughout.
    assert!(observer_mgr
        .is_network_mirror(&run_topic, TeardownWait::Bounded)
        .unwrap());
    assert!(matches!(
        observer_mgr.acquire_local_topic_lease(&run_topic),
        Err(TransportError::LocalObservationLease { .. })
    ));

    gw_mgr.unregister_ingress_topic(&run_topic).unwrap();
    drop(_graph_consumer);
    let _local = observer_mgr.acquire_local_topic_lease(&run_topic).unwrap();
}

/// After a run gateway stops, an independent subscriber can keep the imported
/// topic's channel listed with no publisher. A local-scope observer started on
/// that publisherless channel must not keep a local-producer lease, or the
/// restarted run gateway is refused and the graph runs without network ingress.
#[test]
#[serial]
fn local_echo_on_publisherless_stopped_run_ingress_does_not_block_gateway_restart() {
    use cerulion_cli_engine::topic_cmd::{topic_echo_with_scope, TopicScope};
    use cerulion_core::transport::network::NetworkConfig;
    use cerulion_core::transport::{
        PublisherProvisioning, TeardownWait, TopicServiceConfig, TransportConfig, TransportManager,
    };
    use cerulion_core::wire::MaxSliceLen;
    use cerulion_core::{LanAccess, TransportError};

    let root = tempfile::tempdir().unwrap();
    let socket = root.path().join("netd.sock");
    let _socket = EnvGuard::set("CERULION_NETD_SOCK", socket.to_str().unwrap());
    let _env = EnvGuard::set("CERULION_NETWORK", "");

    let observer_mgr = TransportManager::get_or_init().unwrap();
    let global_ix = observer_mgr.iox_config().clone();
    let topic = unique_topic("run_gw_restart_publisherless");

    let sw_cfg = TopicServiceConfig::for_topology(
        observer_mgr.default_topic_config(),
        16,
        1,
        PublisherProvisioning::SingleWriter,
        0,
        0,
    );
    let seed_pub = observer_mgr
        .create_publisher_with_topic_config(&topic, MaxSliceLen::const_new(256), 0, sw_cfg)
        .unwrap();
    // The independent subscriber (a second graph) that outlives the gateway.
    let _other_graph_consumer = observer_mgr.create_subscriber(&topic).unwrap();
    drop(seed_pub);

    let gw_mgr = TransportManager::detached_with_config(
        TransportConfig {
            node_name: format!("test_run_gw_restart_{}", std::process::id()),
            network: Some(NetworkConfig::default()),
            ..Default::default()
        },
        global_ix,
    )
    .unwrap();
    gw_mgr.network().unwrap().set_lan_access(LanAccess::Open);
    gw_mgr
        .register_run_ingress_topic(
            &topic,
            STD_MSGS_STRING_SCHEMA_HASH,
            MaxSliceLen::const_new(256),
        )
        .unwrap();
    // The importing graph stops: publisher and markers go, the channel stays.
    gw_mgr.unregister_ingress_topic(&topic).unwrap();
    assert!(!observer_mgr
        .is_network_mirror(&topic, TeardownWait::Bounded)
        .unwrap());
    assert!(observer_mgr.topic_publisher_ids(&topic).unwrap().is_empty());
    let consumers_before = observer_mgr.topic_subscriber_count(&topic);

    let topic_clone = topic.clone();
    let handle = ObserverThread::spawn(move |running| {
        let mut out = Vec::new();
        let result = topic_echo_with_scope(
            &topic_clone,
            None,
            running,
            &mut out,
            128,
            TopicScope::Local,
        );
        (result, String::from_utf8_lossy(&out).into_owned())
    });
    // A local echo on this publisherless channel must never open a subscriber
    // on it. Watch the subscriber count until the echo ends on its own, and
    // remember any rise, however brief. An echo that attaches and stays (the
    // old behavior) is stopped by the bounded deadline below.
    let deadline = std::time::Instant::now() + Duration::from_secs(10);
    let mut attached = false;
    while !handle.is_finished() && std::time::Instant::now() < deadline {
        attached |= observer_mgr.topic_subscriber_count(&topic) > consumers_before;
        std::thread::yield_now();
    }
    attached |= observer_mgr.topic_subscriber_count(&topic) > consumers_before;

    // Restart the importing graph's gateway while the observer is still alive.
    let restart = gw_mgr.register_run_ingress_topic(
        &topic,
        STD_MSGS_STRING_SCHEMA_HASH,
        MaxSliceLen::const_new(256),
    );
    let observer_finished_early = handle.is_finished();
    let (echo_result, echo_out) = handle.finish();
    let echo_refused = echo_result.is_err();
    let restart_ok = restart.is_ok();
    let restart_err = restart.err().map(|e| e.to_string()).unwrap_or_default();

    // Invariants after restart: the restarted run ingress is marked, refuses a
    // local-producer lease, and a daemon mirror cannot take the slot.
    let marked = observer_mgr
        .is_network_mirror(&topic, TeardownWait::Bounded)
        .unwrap_or(false);
    let run_marked = observer_mgr
        .is_run_ingress(&topic, TeardownWait::Bounded)
        .unwrap_or(false);
    let lease_refused = matches!(
        observer_mgr.acquire_local_topic_lease(&topic),
        Err(TransportError::LocalObservationLease { .. })
    );
    // A daemon mirror must not take over the restarted run ingress channel.
    let daemon_takeover_refused = restart_ok
        && gw_mgr
            .register_ingress_topic(
                &topic,
                STD_MSGS_STRING_SCHEMA_HASH,
                MaxSliceLen::const_new(256),
            )
            .is_err();
    let still_run_marked = observer_mgr
        .is_run_ingress(&topic, TeardownWait::Bounded)
        .unwrap_or(false);
    if restart_ok {
        gw_mgr.unregister_ingress_topic(&topic).unwrap();
    }
    assert!(
        restart_ok,
        "restarted run gateway must register ingress while a local echo sits on the publisherless channel: {restart_err} (attached={attached}, echo ended early={observer_finished_early}, echo={echo_result:?} {echo_out})"
    );
    assert!(
        observer_finished_early && echo_refused,
        "local echo on the publisherless channel must refuse instead of holding a lease: {echo_result:?} {echo_out}"
    );
    let echo_error = echo_result
        .as_ref()
        .err()
        .map(|e| e.to_string())
        .unwrap_or_default();
    assert!(
        echo_error.contains("not found locally")
            && echo_error.contains("remote discovery is disabled by --local"),
        "local echo on the publisherless channel must report the local not-found error: {echo_result:?}"
    );
    assert!(
        !attached,
        "local echo on the publisherless channel must not open a subscriber on it"
    );
    assert!(
        daemon_takeover_refused && still_run_marked,
        "daemon mirror must not take over the restarted run ingress"
    );
    assert!(
        marked && run_marked,
        "restarted run ingress must carry both markers"
    );
    assert!(
        lease_refused,
        "restarted run ingress must refuse a local-producer lease"
    );
}
