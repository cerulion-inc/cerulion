// SPDX-License-Identifier: AGPL-3.0-only
//! `topic type`, the typed local listing and `topic bw` over real iceoryx2
//! shared memory: the error arms (a topic that sends nothing, a hash no type
//! names), a first wait that returns with no sample, the mirror recheck and
//! the batches of the typed listing, and the bandwidth of a publisher slower
//! than one report a second.
//!
//! These tests open REAL iceoryx2 services on the process-global namespace
//! (the engine calls `TransportManager::get_or_init()`), so every test is
//! `#[serial]`; run the binary on its own:
//! ```bash
//! cargo test -p cerulion_cli_engine --test topic_type_iox2_test -- --test-threads=1
//! ```

use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use cerulion_cli_engine::topic_cmd::introspect::{
    topic_bw_with_scope, topic_type_with_scope, type_local_topics, InternalTopics, TopicType,
    TYPED_LISTING_BATCH,
};
use cerulion_cli_engine::topic_cmd::{
    local_walker_from_workspace, observer_pacing_engaged_count, TopicInfo, TopicScope,
    STD_MSGS_STRING_SCHEMA_HASH,
};
use cerulion_core::{PubSubEvent, WireHeader};
use serial_test::serial;

/// The raw iceoryx2 service policy of the foreign-writer fixture (the
/// on-SHM identity the CLI's open-only subscriber opens).
type RawService = iceoryx2::service::ipc::Service;

/// A pid + nanosecond unique topic, so a stale service cannot collide.
fn unique_topic(tag: &str) -> String {
    let nanos = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap()
        .as_nanos();
    format!("/{tag}/{}/{}", std::process::id(), nanos)
}

/// A `std_msgs/String` frame carrying `s`.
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

/// A header-only frame carrying an arbitrary `schema_hash`.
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

/// A foreign raw-iceoryx2 writer on `{topic}/data` (+ optionally
/// `{topic}/event`). Holding the node/services/ports alive keeps the
/// topic discoverable by `topic list` for the whole test.
struct RawTopicWriter {
    topic: String,
    // Order-independent liveness holders; the publisher is the port we send on.
    _node: iceoryx2::node::Node<RawService>,
    data_service:
        iceoryx2::service::port_factory::publish_subscribe::PortFactory<RawService, [u8], ()>,
    publisher: iceoryx2::port::publisher::Publisher<RawService, [u8], ()>,
    /// Present only for the NOTIFYING fixture; `None` = pure data writer
    /// (the adversarial timeout-drain case).
    notifier: Option<iceoryx2::port::notifier::Notifier<RawService>>,
    _event_service: Option<iceoryx2::service::port_factory::event::PortFactory<RawService>>,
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
            // Room for the second port of `second_publisher`.
            .max_publishers(2)
            .create()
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
            data_service,
            publisher,
            notifier,
            _event_service: event_service,
        }
    }

    /// Publish one wire frame into `{topic}/data` and return how many
    /// subscribers the send reached. Rings the `SentSample` event ONLY if this
    /// writer was built notifying. The adversarial fixture never notifies,
    /// forcing the observer's timeout-drain path.
    fn publish(&self, frame: &[u8]) -> usize {
        self.publish_on(&self.publisher, frame)
    }

    /// [`Self::publish`] for a frame the reader under test must take: a send
    /// that reaches nobody fails the test at the send, naming the topic,
    /// instead of leaving the test to wait out its deadline. Call it only after
    /// [`Self::await_connected`] returned `true`; the count of recipients proves
    /// delivery to that reader while it is the only subscriber on the topic.
    fn publish_to_reader(&self, frame: &[u8]) {
        let reached = self.publish(frame);
        assert!(
            reached >= 1,
            "a send reached no subscriber on {} although one was connected",
            self.topic
        );
    }

    /// Wait until this writer's publisher is connected to at least `n`
    /// subscribers, the count a send goes by; see [`await_connected`].
    fn await_connected(&self, n: usize, within: Duration, abort: impl Fn() -> bool) -> bool {
        await_connected(&self.publisher, n, within, abort)
    }

    /// A second publisher port on this writer's `{topic}/data` service, with
    /// its own iceoryx2 publisher identity. Send on it with
    /// [`Self::publish_on`].
    fn second_publisher(&self) -> iceoryx2::port::publisher::Publisher<RawService, [u8], ()> {
        self.data_service
            .publisher_builder()
            .initial_max_slice_len(4096)
            .create()
            .expect("second raw publisher")
    }

    /// [`Self::publish`] on `publisher` instead of this writer's own port.
    fn publish_on(
        &self,
        publisher: &iceoryx2::port::publisher::Publisher<RawService, [u8], ()>,
        frame: &[u8],
    ) -> usize {
        let mut sample = publisher
            .loan_slice_uninit(frame.len())
            .expect("raw publisher loan");
        let buf = sample.payload_mut();
        for (i, &b) in frame.iter().enumerate() {
            buf[i].write(b);
        }
        // SAFETY: bytes [0, frame.len()) were all initialized above.
        let sample = unsafe { sample.assume_init() };
        let reached = sample.send().expect("raw publisher send");
        if let Some(notifier) = &self.notifier {
            notifier
                .notify_with_custom_event_id(PubSubEvent::SentSample.into())
                .expect("raw notify SentSample");
        }
        reached
    }

    /// Ring `{topic}/event` with NO sample behind it: the early-return
    /// wait a reader must retry past.
    fn ring_without_a_sample(&self) {
        self.notifier
            .as_ref()
            .expect("a notifying writer")
            .notify_with_custom_event_id(PubSubEvent::SentSample.into())
            .expect("raw notify SentSample");
    }
}

/// Wait up to `within` until `publisher` is connected to at least `n`
/// subscribers: the count a send goes by, which a send from this publisher
/// reaches. iceoryx2's topic-wide count is not that count. A subscriber claims
/// its slot in the service first and the publisher can send to it a moment
/// later, so a frame sent right after the topic-wide count turns nonzero can
/// reach nobody, and nothing sends it again. Reading the publisher's own count
/// runs the connection update a send runs, so the next send reaches the
/// subscriber counted. Returns `false`, without sleeping or retrying a send,
/// when `abort()` turns true or `within` passes first.
fn await_connected(
    publisher: &iceoryx2::port::publisher::Publisher<RawService, [u8], ()>,
    n: usize,
    within: Duration,
    abort: impl Fn() -> bool,
) -> bool {
    let deadline = Instant::now() + within;
    while publisher
        .number_of_connected_subscribers()
        .expect("raw publisher connection update")
        < n
    {
        if abort() || Instant::now() >= deadline {
            return false;
        }
        std::thread::yield_now();
    }
    true
}

/// A second reader on `topic`, opened before the reader under test, that
/// proves the frames a test sent were really delivered.
fn delivery_witness(topic: &str) -> cerulion_core::CerulionSubscriber {
    cerulion_core::TransportManager::get_or_init()
        .expect("transport")
        .create_subscriber_open_only(topic)
        .expect("witness subscriber")
}

/// How many frames the witness holds, waiting up to one second for the first.
fn delivered_to(witness: &cerulion_core::CerulionSubscriber) -> usize {
    let mut frames = 0;
    let deadline = Instant::now() + Duration::from_secs(1);
    while frames == 0 && Instant::now() < deadline {
        let remaining = deadline.saturating_duration_since(Instant::now());
        witness
            .wait_for_message(remaining, |_| frames += 1)
            .expect("witness receive");
    }
    frames
}

/// A reader thread that stops and is joined when this drops, so an assert or a
/// send that panics before the test reaches its own join does not leave the
/// reader running into the next test. The stop flag is made here and handed to
/// the body, so the flag the guard clears is the one the body reads. A
/// `topic bw` or `topic echo` run stops on it. A `topic type` probe and a typed
/// listing have no loop to stop and ignore it: a drop waits until they end on
/// their own, which is `LOCAL_FRAME_WAIT` (one second) for each topic after the
/// topic is opened, plus the time that open takes.
struct ReaderThread<T> {
    running: std::sync::Arc<std::sync::atomic::AtomicBool>,
    handle: Option<std::thread::JoinHandle<T>>,
}

impl<T: Send + 'static> ReaderThread<T> {
    fn spawn(
        body: impl FnOnce(std::sync::Arc<std::sync::atomic::AtomicBool>) -> T + Send + 'static,
    ) -> Self {
        let running = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(true));
        let for_body = std::sync::Arc::clone(&running);
        Self {
            running,
            handle: Some(std::thread::spawn(move || body(for_body))),
        }
    }

    fn is_finished(&self) -> bool {
        self.handle
            .as_ref()
            .is_none_or(std::thread::JoinHandle::is_finished)
    }

    /// Stop the reader, wait for it and return what it produced.
    fn finish(mut self) -> T {
        self.running
            .store(false, std::sync::atomic::Ordering::Relaxed);
        self.handle
            .take()
            .expect("reader handle")
            .join()
            .expect("reader thread")
    }
}

impl<T> Drop for ReaderThread<T> {
    fn drop(&mut self) {
        self.running
            .store(false, std::sync::atomic::Ordering::Relaxed);
        if let Some(handle) = self.handle.take() {
            let _ = handle.join();
        }
    }
}

/// A report buffer that a reader thread fills and the test reads while the reader runs,
/// so a test waits for a line instead of a fixed time.
#[derive(Clone, Default)]
struct SharedOutput(std::sync::Arc<std::sync::Mutex<Vec<u8>>>);

impl SharedOutput {
    fn text(&self) -> String {
        String::from_utf8_lossy(&self.0.lock().expect("report lock")).into_owned()
    }
}

impl std::io::Write for SharedOutput {
    fn write(&mut self, buf: &[u8]) -> std::io::Result<usize> {
        self.0.lock().expect("report lock").extend_from_slice(buf);
        Ok(buf.len())
    }

    fn flush(&mut self) -> std::io::Result<()> {
        Ok(())
    }
}

/// Run `topic type --local` on a thread, then call `act` once `writer` is
/// connected to its subscriber, so a frame `act` sends reaches the probe. A
/// probe that ends before it connects returns its own result and `act` does not
/// run.
fn type_while(writer: &RawTopicWriter, act: impl FnOnce()) -> Result<String, String> {
    let probe = {
        let topic = writer.topic.clone();
        ReaderThread::spawn(move |_| {
            topic_type_with_scope(&topic, None, TopicScope::Local).map_err(|e| e.to_string())
        })
    };
    if writer.await_connected(1, Duration::from_secs(5), || probe.is_finished()) {
        act();
    } else {
        assert!(
            probe.is_finished(),
            "the topic type probe never connected to {}",
            writer.topic
        );
    }
    probe.finish()
}

#[test]
#[serial]
fn topic_type_names_a_builtin_from_one_frame() {
    let _net = EnvGuard::set("CERULION_NETWORK", "off");
    let topic = unique_topic("type_known");
    let writer = RawTopicWriter::new(&topic, true);
    let ty = type_while(&writer, || {
        writer.publish_to_reader(&build_string_frame(0, 1_000, "x"))
    });
    assert_eq!(ty.as_deref(), Ok("std_msgs/String"));
}

#[test]
#[serial]
fn topic_type_of_a_topic_that_sends_nothing_names_the_topic_and_the_wait() {
    let _net = EnvGuard::set("CERULION_NETWORK", "off");
    let topic = unique_topic("type_silent");
    let writer = RawTopicWriter::new(&topic, true);
    let err = type_while(&writer, || {}).unwrap_err();
    assert_eq!(
        err,
        format!(
            "topic '{topic}' sent no message within 1s, so its type is unknown; retry while \
             its publisher is sending"
        )
    );
}

#[test]
#[serial]
fn topic_type_of_a_hash_no_type_names_shows_the_hash() {
    let _net = EnvGuard::set("CERULION_NETWORK", "off");
    let topic = unique_topic("type_unnamed");
    let writer = RawTopicWriter::new(&topic, true);
    let bogus = 0x0123_4567_89AB_CDEFu64;
    let err = type_while(&writer, || {
        writer.publish_to_reader(&build_frame_with_hash(bogus, 0, 1))
    })
    .unwrap_err();
    assert_eq!(
        err,
        format!(
            "topic '{topic}' carries schema hash 0x0123456789abcdef, which no built-in or \
             workspace type names; add its `.msg` under `schemas/` to name it"
        )
    );
}

#[test]
#[serial]
fn topic_type_waits_past_an_event_that_carried_no_sample() {
    let _net = EnvGuard::set("CERULION_NETWORK", "off");
    let topic = unique_topic("type_early");
    let writer = RawTopicWriter::new(&topic, true);
    let paced_before = observer_pacing_engaged_count();
    let ty = type_while(&writer, || {
        // Ring events with no sample until the probe has taken a run of
        // early, empty returns and kept waiting: its pacing floor engages
        // only after that run, so the count moving is the handshake. Only
        // then does the frame come.
        let deadline = Instant::now() + Duration::from_millis(800);
        while observer_pacing_engaged_count() == paced_before {
            assert!(
                Instant::now() < deadline,
                "the probe never waited past an event with no sample"
            );
            writer.ring_without_a_sample();
            std::thread::sleep(Duration::from_millis(1));
        }
        writer.publish_to_reader(&build_string_frame(0, 1_000, "late"));
    });
    assert_eq!(ty.as_deref(), Ok("std_msgs/String"));
}

/// Type one topic through the typed local listing while `publish` sends a
/// frame every 10 ms for the WHOLE listing, from before its subscriber opens
/// until it returns, so every wait it makes has frames to see. Also asserts
/// that a witness reader received them, so an `Unknown` answer never comes
/// from a frame that was missed or never sent.
fn type_listed(topic: &str, local_only: bool, publish: impl Fn()) -> TopicType {
    let witness = delivery_witness(topic);
    let handle = {
        let topic = topic.to_string();
        ReaderThread::spawn(move |_| {
            let walker = local_walker_from_workspace(None);
            type_local_topics(
                &[TopicInfo { name: topic }],
                &walker,
                local_only,
                InternalTopics::Read,
            )
            .expect("typed listing")
        })
    };
    while !handle.is_finished() {
        publish();
        std::thread::sleep(Duration::from_millis(10));
    }
    let mut typed = handle.finish();
    assert!(delivered_to(&witness) > 0, "no frame was delivered");
    assert_eq!(typed.topics.len(), 1);
    assert!(typed.unread.is_empty(), "read failed: {:?}", typed.unread);
    typed.topics.remove(0).ty
}

#[test]
#[serial]
fn the_typed_listing_types_a_genuine_local_topic() {
    let _net = EnvGuard::set("CERULION_NETWORK", "off");
    for local_only in [false, true] {
        let topic = unique_topic("listed_local");
        let writer = RawTopicWriter::new(&topic, true);
        let ty = type_listed(&topic, local_only, || {
            writer.publish(&build_string_frame(0, 1_000, "x"));
        });
        assert_eq!(
            ty,
            TopicType::Named("std_msgs/String".to_string()),
            "local_only = {local_only}"
        );
    }
}

#[test]
#[serial]
fn the_typed_listing_drops_a_topic_that_is_a_network_mirror() {
    use cerulion_core::wire::MaxSliceLen;
    let _net = EnvGuard::set("CERULION_NETWORK", "off");
    let manager = cerulion_core::TransportManager::get_or_init().unwrap();
    for local_only in [false, true] {
        let topic = unique_topic("listed_mirror");
        // A re-injected remote stream: listed locally, marked as a mirror.
        let injector = manager
            .create_remote_ingress_injector(
                &topic,
                STD_MSGS_STRING_SCHEMA_HASH,
                MaxSliceLen::const_new(256),
            )
            .unwrap();
        let ty = type_listed(&topic, local_only, || {
            injector.reinject_raw(&build_string_frame(0, 1_000, "remote"));
        });
        assert_eq!(ty, TopicType::Unknown, "local_only = {local_only}");
    }
}

/// A local topic the listing cannot open is not silently unknown: with every
/// local-observation lease of the topic already held by other observers, the
/// local-scope listing cannot take one, so the topic is named as unread
/// (`topic find` turns that into its stderr note). The same topic is read
/// once a lease is free again.
#[test]
#[serial]
fn the_typed_listing_names_a_topic_it_cannot_open() {
    let _net = EnvGuard::set("CERULION_NETWORK", "off");
    let manager = cerulion_core::TransportManager::get_or_init().unwrap();
    let topic = unique_topic("listed_unopenable");
    let writer = RawTopicWriter::new(&topic, true);
    let mut leases = Vec::new();
    while let Ok(lease) = manager.acquire_local_topic_lease(&topic) {
        leases.push(lease);
        assert!(leases.len() <= 1024, "the lease quota never ran out");
    }
    assert!(!leases.is_empty(), "no lease was ever taken");
    let walker = local_walker_from_workspace(None);
    let listing = type_local_topics(
        &[TopicInfo {
            name: topic.clone(),
        }],
        &walker,
        true,
        InternalTopics::Read,
    )
    .expect("typed listing");
    assert_eq!(listing.unread, vec![topic.clone()]);
    assert_eq!(listing.topics.len(), 1);
    assert_eq!(listing.topics[0].ty, TopicType::Unknown);

    leases.pop();
    let ty = type_listed(&topic, true, || {
        writer.publish(&build_string_frame(0, 1_000, "x"));
    });
    assert_eq!(ty, TopicType::Named("std_msgs/String".to_string()));
}

/// More topics than one batch holds: the listing releases a batch before it
/// opens the next, and every topic of every batch is still typed, in the
/// order given. The last topic does not exist (it is gone since the
/// listing), so it is unknown in its own (second) batch, and not unread.
#[test]
#[serial]
fn the_typed_listing_types_every_topic_across_batches() {
    let _net = EnvGuard::set("CERULION_NETWORK", "off");
    let live: Vec<String> = (0..=TYPED_LISTING_BATCH)
        .map(|i| unique_topic(&format!("listed_batch{i}")))
        .collect();
    let silent = unique_topic("listed_batch_silent");
    let writers: Vec<RawTopicWriter> = live.iter().map(|t| RawTopicWriter::new(t, true)).collect();
    let listing: Vec<TopicInfo> = live
        .iter()
        .chain(std::iter::once(&silent))
        .map(|name| TopicInfo { name: name.clone() })
        .collect();
    let handle = ReaderThread::spawn(move |_| {
        let walker = local_walker_from_workspace(None);
        type_local_topics(&listing, &walker, false, InternalTopics::Read).expect("typed listing")
    });
    while !handle.is_finished() {
        for writer in &writers {
            writer.publish(&build_string_frame(0, 1_000, "x"));
        }
        std::thread::sleep(Duration::from_millis(10));
    }
    let listing = handle.finish();
    assert!(
        listing.unread.is_empty(),
        "read failed: {:?}",
        listing.unread
    );
    let typed = listing.topics;
    let names: Vec<&str> = typed.iter().map(|t| t.name.as_str()).collect();
    let expected: Vec<&str> = live
        .iter()
        .chain(std::iter::once(&silent))
        .map(String::as_str)
        .collect();
    assert_eq!(names, expected);
    for t in &typed[..live.len()] {
        assert_eq!(
            t.ty,
            TopicType::Named("std_msgs/String".to_string()),
            "{}",
            t.name
        );
    }
    assert_eq!(typed[live.len()].ty, TopicType::Unknown);
    assert!(
        listing.silent.is_empty(),
        "a topic gone since the listing did not open, so it is not silent: {:?}",
        listing.silent
    );
}

/// A topic that opens but sends nothing in the wait is unknown, and named as
/// silent (not as unread, since nothing failed), so `topic find` can say it
/// was not searched.
#[test]
#[serial]
fn the_typed_listing_names_a_topic_that_sends_nothing() {
    let _net = EnvGuard::set("CERULION_NETWORK", "off");
    let quiet = unique_topic("listed_quiet");
    let _writer = RawTopicWriter::new(&quiet, true);
    let walker = local_walker_from_workspace(None);
    let listing = type_local_topics(
        &[TopicInfo {
            name: quiet.clone(),
        }],
        &walker,
        false,
        InternalTopics::Read,
    )
    .expect("typed listing");
    assert_eq!(listing.topics.len(), 1);
    assert_eq!(listing.topics[0].ty, TopicType::Unknown);
    assert_eq!(listing.silent, vec![quiet]);
    assert!(listing.unread.is_empty(), "{:?}", listing.unread);
}

#[test]
#[serial]
fn bw_measures_a_publisher_slower_than_one_report_a_second() {
    use std::num::NonZeroUsize;

    let _net = EnvGuard::set("CERULION_NETWORK", "off");
    let topic = unique_topic("bw_slow");
    let writer = RawTopicWriter::new(&topic, true);
    let out = SharedOutput::default();
    let handle = {
        let topic = topic.clone();
        let mut out = out.clone();
        ReaderThread::spawn(move |running| {
            topic_bw_with_scope(
                &topic,
                None,
                running,
                &mut out,
                TopicScope::Local,
                NonZeroUsize::new(100).unwrap(),
            )
            .expect("topic bw");
        })
    };
    assert!(
        writer.await_connected(1, Duration::from_secs(5), || handle.is_finished()),
        "the bw reader never connected to {topic}"
    );
    // Two 300 byte payloads (an 8 byte string header and 292 bytes) sent
    // 2.5 s apart, so at least one whole one-second report between them is
    // silent. Their wire stamps are 10 s apart, NOT 2.5 s: the rate must come
    // from the stamps (Replay = Live), so a figure taken from arrival times
    // (120 B/s) is a different number from the right one.
    let text = "b".repeat(292);
    writer.publish_to_reader(&build_string_frame(0, 0, &text));
    std::thread::sleep(Duration::from_millis(2_500));
    writer.publish_to_reader(&build_string_frame(1, 10_000_000_000, &text));
    // Wait for the next report, which sees the second frame, instead of a fixed
    // time. A wrong rate also ends the wait, so it fails on its own assert below.
    // The deadline only stops a reader that never reports.
    let deadline = Instant::now() + Duration::from_secs(30);
    while !out.text().lines().any(|l| l.ends_with("window: 2")) {
        assert!(
            !handle.is_finished() && Instant::now() < deadline,
            "no two-frame bandwidth report:\n{}",
            out.text()
        );
        std::thread::sleep(Duration::from_millis(10));
    }
    handle.finish();
    let report = out.text();
    assert!(
        report.contains("no messages received: attached to"),
        "a silent second prints its notice:\n{report}"
    );
    // The two frames' stamps are 10 s apart: 300 bytes over 10 s is 30 B/s.
    assert!(
        report
            .lines()
            .any(|l| l == "bandwidth: 30 B/s, mean: 300 B, min: 300 B, max: 300 B, window: 2"),
        "the slow publisher measures its rate on the wire stamps:\n{report}"
    );
    assert!(
        !report.contains("bandwidth: 120 B/s"),
        "the rate never comes from arrival times:\n{report}"
    );
}

/// Two publishers of one topic on clocks 995 s apart (a sim clock near 5 s,
/// a wall clock near 1000 s), each sending 100 byte payloads stamped 100 ms
/// apart. Each one is measured on its own stamps, so the topic reads the sum:
/// 1000 B/s from each is 2000 B/s, worked by hand. One window over both
/// clocks would span about 995 s and print a few bytes a second, or keep
/// clearing itself on the lower clock and wait for more messages.
#[test]
#[serial]
fn bw_sums_publishers_whose_clocks_disagree() {
    use std::num::NonZeroUsize;

    let _net = EnvGuard::set("CERULION_NETWORK", "off");
    let topic = unique_topic("bw_two_clocks");
    let writer = RawTopicWriter::new(&topic, true);
    let second = writer.second_publisher();
    let handle = {
        let topic = topic.clone();
        ReaderThread::spawn(move |running| {
            let mut out: Vec<u8> = Vec::new();
            topic_bw_with_scope(
                &topic,
                None,
                running,
                &mut out,
                TopicScope::Local,
                NonZeroUsize::new(10).unwrap(),
            )
            .expect("topic bw");
            String::from_utf8(out).expect("utf-8 report")
        })
    };
    assert!(
        writer.await_connected(1, Duration::from_secs(5), || handle.is_finished())
            && await_connected(&second, 1, Duration::from_secs(5), || handle.is_finished()),
        "the bw reader never connected both publishers of {topic}"
    );
    // An 8 byte string header and 92 bytes: a 100 byte payload.
    let text = "c".repeat(92);
    const SIM_NS: u64 = 5_000_000_000;
    const WALL_NS: u64 = 1_000_000_000_000;
    for i in 0..25u32 {
        let step = u64::from(i) * 100_000_000;
        writer.publish(&build_string_frame(i, SIM_NS + step, &text));
        writer.publish_on(&second, &build_string_frame(i, WALL_NS + step, &text));
        std::thread::sleep(Duration::from_millis(100));
    }
    let report = handle.finish();
    assert!(
        report
            .lines()
            .any(|l| l == "bandwidth: 2.00 KB/s, mean: 100 B, min: 100 B, max: 100 B, window: 10"),
        "each publisher is measured on its own clock and the rates add:\n{report}"
    );
}

/// A reader on its own raw node, the way a reader in another process attaches
/// to a writer's service.
struct RawReader {
    node: iceoryx2::node::Node<RawService>,
}

/// A subscriber of one topic's data service, with the service it holds open.
struct Attached {
    _service: iceoryx2::service::port_factory::publish_subscribe::PortFactory<RawService, [u8], ()>,
    subscriber: iceoryx2::port::subscriber::Subscriber<RawService, [u8], ()>,
}

impl Attached {
    /// The first frame this subscriber holds, if any.
    fn take(&self) -> Option<Vec<u8>> {
        self.subscriber
            .receive()
            .expect("raw receive")
            .map(|sample| sample.payload().to_vec())
    }
}

impl RawReader {
    fn new() -> Self {
        Self {
            node: iceoryx2::node::NodeBuilder::new()
                .create::<RawService>()
                .expect("reader node"),
        }
    }

    /// Attach a subscriber to `{topic}/data` now.
    fn attach(&self, topic: &str) -> Attached {
        let name: iceoryx2::service::service_name::ServiceName = format!("{topic}/data")
            .as_str()
            .try_into()
            .expect("data name");
        let service = self
            .node
            .service_builder(&name)
            .publish_subscribe::<[u8]>()
            .open()
            .expect("open the data service");
        let subscriber = service
            .subscriber_builder()
            .create()
            .expect("raw subscriber");
        Attached {
            _service: service,
            subscriber,
        }
    }
}

/// The frame round `round` sends, built by hand from the round number so no
/// run is compared with another.
fn round_frame(round: u32) -> Vec<u8> {
    build_string_frame(round, 1_000 + u64::from(round), &format!("round-{round}"))
}

/// Peer threads that keep two cores busy until dropped, or for one minute at
/// most, so the reader's thread competes for a core as it does on a loaded
/// host. Two threads, a flag and a time limit: nothing here outlives the test.
/// A thread that reaches the limit sets `expired`, so a run that outlasted its
/// load is reported instead of passing as an idle run.
struct Load {
    stop: std::sync::Arc<std::sync::atomic::AtomicBool>,
    expired: std::sync::Arc<std::sync::atomic::AtomicBool>,
    threads: Vec<std::thread::JoinHandle<()>>,
}

impl Load {
    fn two_cores() -> Self {
        let stop = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
        let expired = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
        let threads = (0..2)
            .map(|_| {
                let stop = std::sync::Arc::clone(&stop);
                let expired = std::sync::Arc::clone(&expired);
                std::thread::spawn(move || {
                    let limit = Instant::now() + Duration::from_secs(60);
                    while !stop.load(std::sync::atomic::Ordering::Relaxed) {
                        if Instant::now() >= limit {
                            expired.store(true, std::sync::atomic::Ordering::Relaxed);
                            return;
                        }
                        std::hint::spin_loop();
                    }
                })
            })
            .collect();
        Self {
            stop,
            expired,
            threads,
        }
    }

    /// Whether a load thread gave up at its time limit.
    fn expired(&self) -> bool {
        self.expired.load(std::sync::atomic::Ordering::Relaxed)
    }
}

impl Drop for Load {
    fn drop(&mut self) {
        self.stop.store(true, std::sync::atomic::Ordering::Relaxed);
        for thread in self.threads.drain(..) {
            let _ = thread.join();
        }
    }
}

/// What [`contended_rounds`] saw.
struct Rounds {
    /// What each round's reader received: `None` for a frame that never arrived.
    received: Vec<Option<Vec<u8>>>,
    /// How many subscribers each round's send reached.
    recipients: Vec<usize>,
    /// Rounds after which the service still counted a subscriber although the
    /// reader had dropped it. iceoryx2 leaves one registered now and then under
    /// this load, and a registration that outlives its subscriber would count
    /// for the next round's wait, so the next round gets a new service. Unrelated
    /// to which count the sender waits on.
    leaked_registrations: u32,
    /// The load stopped at its time limit before the last round, so the run
    /// was partly idle and proves nothing about a loaded host.
    load_expired: bool,
}

/// The shape of every send in this binary that waits on a count: a writer and
/// its publisher already exist, a reader attaches on another thread while the
/// sender waits on a count, and the sender sends one frame. Each round builds a
/// NEW publisher port on the writer's service, because a fresh publisher is the
/// shape that opens the window widest. The reader takes the frame once the
/// sender reports its send, then detaches.
fn contended_rounds(
    rounds: u32,
    loaded: bool,
    ready: impl Fn(&RawTopicWriter, &iceoryx2::port::publisher::Publisher<RawService, [u8], ()>) -> bool,
) -> Rounds {
    use iceoryx2::service::port_factory::PortFactory as _;
    use std::sync::mpsc::channel;
    let load = loaded.then(Load::two_cores);
    let (attach_tx, attach_rx) = channel::<String>();
    let (sent_tx, sent_rx) = channel::<()>();
    let (result_tx, result_rx) = channel::<Option<Vec<u8>>>();
    let mut out = Rounds {
        received: Vec::new(),
        recipients: Vec::new(),
        leaked_registrations: 0,
        load_expired: false,
    };
    std::thread::scope(|scope| {
        scope.spawn(move || {
            let reader = RawReader::new();
            while let Ok(topic) = attach_rx.recv() {
                let attached = reader.attach(&topic);
                // A sender that never reports ends the round at the bound.
                let bound = Instant::now() + Duration::from_secs(10);
                let mut reported = false;
                let frame = loop {
                    if let Some(frame) = attached.take() {
                        break Some(frame);
                    }
                    if sent_rx.try_recv().is_ok() {
                        // The send returned before it was reported, so a frame
                        // sent to this subscriber is already queued.
                        reported = true;
                        break attached.take();
                    }
                    if Instant::now() >= bound {
                        break None;
                    }
                    std::thread::yield_now();
                };
                // One report per round: take it, so the next round does not
                // read this round's report as its own.
                if !reported {
                    let _ = sent_rx.recv_timeout(Duration::from_secs(10));
                }
                drop(attached);
                if result_tx.send(frame).is_err() {
                    return;
                }
            }
        });
        let mut writer = RawTopicWriter::new(&unique_topic("connected_round"), false);
        for round in 0..rounds {
            let publisher = writer.second_publisher();
            attach_tx.send(writer.topic.clone()).expect("reader thread");
            let waited = Instant::now() + Duration::from_secs(10);
            while !ready(&writer, &publisher) {
                assert!(
                    Instant::now() < waited,
                    "round {round}: the reader never attached"
                );
                std::thread::yield_now();
            }
            out.recipients
                .push(writer.publish_on(&publisher, &round_frame(round)));
            sent_tx.send(()).expect("reader thread");
            out.received.push(result_rx.recv().expect("reader result"));
            drop(publisher);
            if writer.data_service.dynamic_config().number_of_subscribers() != 0 {
                out.leaked_registrations += 1;
                writer = RawTopicWriter::new(&unique_topic("connected_round"), false);
            }
        }
        drop(attach_tx);
    });
    out.load_expired = load.as_ref().is_some_and(Load::expired);
    out
}

/// The wait this binary's sends use: the writer's publisher is connected to a
/// subscriber.
fn connected(
    _writer: &RawTopicWriter,
    publisher: &iceoryx2::port::publisher::Publisher<RawService, [u8], ()>,
) -> bool {
    await_connected(publisher, 1, Duration::ZERO, || false)
}

/// A send right after the connected wait reaches the reader it counted, in
/// every round of a loaded run: no send reaches nobody. Against the topic-wide
/// count this loses sends: the same loop with the service's
/// `number_of_subscribers()` as the wait sends into the gap before the
/// publisher can reach the reader, and that send reaches nobody. A send that
/// reaches two is a registration left by an earlier reader, which the wait
/// cannot tell from a reader and this test does not measure.
#[test]
#[serial]
fn a_send_after_the_connected_wait_reaches_the_reader_it_counted_under_load() {
    let _net = EnvGuard::set("CERULION_NETWORK", "off");
    let run = contended_rounds(3000, true, connected);
    let to_nobody: Vec<usize> = run
        .recipients
        .iter()
        .enumerate()
        .filter(|&(_, &reached)| reached == 0)
        .map(|(round, _)| round)
        .collect();
    assert!(
        !run.load_expired,
        "the load stopped at its time limit before the last round"
    );
    assert!(
        to_nobody.is_empty(),
        "rounds whose send reached nobody: {to_nobody:?}"
    );
}

/// Every reader holds the frame written for its round, and two runs of the
/// same rounds give the same frames, each equal to the values written here by
/// hand, and every send reaches a subscriber.
#[test]
#[serial]
fn the_connected_wait_delivers_the_same_frames_on_every_run() {
    let _net = EnvGuard::set("CERULION_NETWORK", "off");
    let expected: Vec<Option<Vec<u8>>> = (0..20).map(|r| Some(round_frame(r))).collect();
    for run in 0..2 {
        let rounds = contended_rounds(20, false, connected);
        assert_eq!(rounds.received, expected, "run {run}");
        assert!(
            rounds.recipients.iter().all(|&reached| reached >= 1),
            "run {run}: {:?}",
            rounds.recipients
        );
    }
}

/// The count follows subscribers coming and going, and a publisher reads it
/// without sending: 0, 1, 2, 1, 0 for none, one, two, one dropped, both dropped.
#[test]
#[serial]
fn a_writer_counts_the_subscribers_it_is_connected_to() {
    let _net = EnvGuard::set("CERULION_NETWORK", "off");
    let topic = unique_topic("connected_count");
    let writer = RawTopicWriter::new(&topic, false);
    let connected_count = |writer: &RawTopicWriter| {
        writer
            .publisher
            .number_of_connected_subscribers()
            .expect("count")
    };
    assert_eq!(connected_count(&writer), 0);
    let reader = RawReader::new();
    let first = reader.attach(&topic);
    assert_eq!(connected_count(&writer), 1);
    let second = reader.attach(&topic);
    assert_eq!(connected_count(&writer), 2);
    drop(first);
    assert_eq!(connected_count(&writer), 1);
    drop(second);
    assert_eq!(connected_count(&writer), 0);
}

/// The wait gives up instead of hanging, and says so, when no subscriber comes,
/// when the abort turns true first, and a count already reached returns at once
/// even with the abort set. A wait only reads a count. The two waits that give
/// up with a reader attached (a wait for two while one is connected, by
/// deadline and by abort) leave that reader no frame; the two before it run with
/// nobody attached, so nothing is checked for them. The same reader then holds
/// the frame a later send puts there, so its empty check is one that can see a
/// frame.
#[test]
#[serial]
fn the_connected_wait_ends_at_its_deadline_and_on_abort() {
    let _net = EnvGuard::set("CERULION_NETWORK", "off");
    let topic = unique_topic("connected_wait_ends");
    let writer = RawTopicWriter::new(&topic, false);
    let started = Instant::now();
    assert!(!writer.await_connected(1, Duration::from_millis(30), || false));
    assert!(
        started.elapsed() >= Duration::from_millis(30),
        "the wait gave up before its deadline"
    );
    let aborted_at = Instant::now();
    assert!(!writer.await_connected(1, Duration::from_secs(30), || true));
    assert!(
        aborted_at.elapsed() < Duration::from_secs(30),
        "the abort did not end the wait"
    );
    let reader = RawReader::new();
    let witness = reader.attach(&topic);
    assert!(writer.await_connected(1, Duration::from_secs(5), || true));
    assert!(
        !writer.await_connected(2, Duration::from_millis(10), || false),
        "one subscriber does not satisfy a wait for two"
    );
    assert!(
        !writer.await_connected(2, Duration::from_secs(30), || true),
        "the abort did not end a wait for two"
    );
    assert_eq!(
        witness.take(),
        None,
        "a wait that gave up put a frame on the topic"
    );
    let frame = build_string_frame(0, 1_000, "x");
    writer.publish_to_reader(&frame);
    assert_eq!(
        witness.take(),
        Some(frame),
        "the witness does not see a frame that was sent"
    );
}

/// A send that reaches nobody fails at the send and names the topic exactly.
/// With a reader connected the same send passes and the reader holds that
/// frame. It does not check what the failed send left behind: the service keeps
/// no history, so a reader that attaches later could not see a frame whatever
/// the send did.
#[test]
#[serial]
fn a_send_to_a_writer_with_no_subscriber_fails_at_the_send() {
    let _net = EnvGuard::set("CERULION_NETWORK", "off");
    let topic = unique_topic("connected_nobody");
    let writer = RawTopicWriter::new(&topic, false);
    let frame = build_string_frame(0, 1_000, "x");
    let failure = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        writer.publish_to_reader(&frame);
    }))
    .expect_err("a send that reached nobody must fail");
    let message = failure
        .downcast_ref::<String>()
        .expect("a formatted failure message");
    assert_eq!(
        message,
        &format!("a send reached no subscriber on {topic} although one was connected")
    );
    let reader = RawReader::new();
    let connected = reader.attach(&topic);
    assert!(writer.await_connected(1, Duration::from_secs(5), || false));
    writer.publish_to_reader(&frame);
    assert_eq!(connected.take(), Some(frame));
}
