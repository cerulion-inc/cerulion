// SPDX-License-Identifier: AGPL-3.0-only
#![cfg(not(feature = "local-transport"))]
// Needs an iceoryx2 that counts a publisher's connections; the workspace's
// fork does, and `cerulion_core/build.rs` sets this cfg when it is there.
#![cfg(iceoryx2_connected_subscribers)]
//! A sender that waits until it counts a subscriber and then sends once must
//! reach that subscriber.
//!
//! `cerulion topic pub`, `cerulion service call` and a ROS 2 node's
//! `wait_for_service` all do that: read a count, see it turn nonzero, send once.
//! The service's own subscriber count turns nonzero when a subscriber claims its
//! slot, a moment before a publisher that already exists can send to it, so a
//! single send right after the count could reach nobody. The counts these tests
//! wait on are the ones a send goes by: the request publisher's connections for
//! a service client, the injection publisher's connections for an ingress
//! injector.
//!
//! The fresh-publisher shape is the one `cerulion topic pub` and
//! `ros2 topic pub --once` have: every round builds a NEW publisher, the
//! subscriber is created on another thread while the sender polls, and the
//! sender sends exactly one frame. A round that loses its frame is one in which
//! the send returned zero recipients.
//!
//! The window is a race, so the loss is probabilistic without the fix and
//! absent with it: the oracle is "no round lost its frame", with the frame bytes
//! written by hand in each test. On a quiet machine the window rarely opens, so
//! the subscriber is created on a thread at the lowest priority, which is what a
//! busy host does to it (see `deprioritize_this_thread`). Against the topic-wide
//! count the loaded test
//! (`a_fresh_publisher_that_waits_on_the_count_and_sends_once_loses_no_frame_under_load`)
//! loses frames; against the publisher's own count it loses none. It is the one
//! test here that fails against the topic-wide count. The others pin what the
//! count means (it follows subscribers coming and going, it equals the recipients
//! of a send, a history read still wakes) and give the same values in a quiet run
//! with either count.

use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant, SystemTime};

use cerulion_core::clock::RealClock;
use cerulion_core::transport::events::PubSubEvent;
use cerulion_core::transport::service::{derive_client_guid, request_topic};
use cerulion_core::wire::{MaxSliceLen, StepTag, WireHeader};
use cerulion_core::{FullQueueSend, ReinjectOutcome, TransportConfig, TransportManager};
use serial_test::serial;

/// Rounds per shape. Each round builds a publisher, a subscriber and sends once.
const ROUNDS: u64 = 1500;

/// How long one round may wait for a count to turn nonzero or a frame to arrive
/// before the test fails it. Never reached in a passing run.
const ROUND_BOUND: Duration = Duration::from_secs(10);

const SLICE: MaxSliceLen = MaxSliceLen::const_new(256);
const REQUEST_HASH: u64 = 0x1417_0000_0000_0001;
const RESPONSE_HASH: u64 = 0x1417_0000_0000_0002;
const TOPIC_HASH: u64 = 0x1417_0000_0000_0003;

/// What one shape counted over its rounds.
#[derive(Debug, Default, PartialEq, Eq)]
struct Tally {
    rounds: u64,
    /// Rounds whose single send returned zero recipients.
    reached_nobody: u64,
    /// Rounds whose subscriber never took the frame the sender sent.
    never_received: u64,
}

/// Gives the calling thread the lowest scheduling priority, so it is the one a
/// busy machine preempts. The subscriber is created on such a thread: that is
/// how a loaded host widens the gap between a subscriber claiming its slot and
/// a publisher being able to send to it, with no load generator and no
/// competing busy loop. A no-op where the platform has no per-thread priority.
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

/// Wait up to [`ROUND_BOUND`] for `ready`, yielding between reads. A count that
/// never turns nonzero fails the test instead of hanging it.
fn wait_until(what: &str, mut ready: impl FnMut() -> bool) {
    let deadline = Instant::now() + ROUND_BOUND;
    while !ready() {
        assert!(
            Instant::now() < deadline,
            "{what} did not happen within {ROUND_BOUND:?}"
        );
        std::thread::yield_now();
    }
}

/// The service-call shape: a fresh `ServiceClient` per round waits on
/// `server_available`, a server comes up on another thread, the client sends one
/// request.
fn service_call_shape(transport: &Arc<TransportManager>, service: &str, rounds: u64) -> Tally {
    let mut tally = Tally::default();
    for round in 0..rounds {
        let guid = derive_client_guid("connected_subscribers", service, round);
        let mut client = transport
            .create_service_client(service, guid, SLICE, REQUEST_HASH, RESPONSE_HASH)
            .expect("client");
        let payload = format!("call-{round}").into_bytes();
        let sent = AtomicBool::new(false);
        let received = std::thread::scope(|s| {
            let server_thread = s.spawn(|| {
                deprioritize_this_thread();
                let mut server = transport
                    .create_service_server(service, SLICE, REQUEST_HASH, RESPONSE_HASH)
                    .expect("server");
                poll_for_frame(&sent, || {
                    let mut got = None;
                    server
                        .try_take_one_request(|_envelope, body| got = Some(body.to_vec()))
                        .expect("take");
                    got
                })
            });
            wait_until("a server turning available", || client.server_available());
            let (_sequence, reached) = client.send_request_counted(&payload).expect("send");
            if reached == 0 {
                tally.reached_nobody += 1;
            }
            sent.store(true, Ordering::Release);
            server_thread.join().expect("server thread")
        });
        tally.rounds += 1;
        if received.as_deref() != Some(payload.as_slice()) {
            tally.never_received += 1;
        }
    }
    tally
}

/// Polls `take` until it yields a frame. Once the sender has reported its send,
/// the frame is already in the queue, so a short grace ends the wait on a frame
/// that was never sent instead of the full bound.
fn poll_for_frame(sent: &AtomicBool, mut take: impl FnMut() -> Option<Vec<u8>>) -> Option<Vec<u8>> {
    let deadline = Instant::now() + ROUND_BOUND;
    let mut sent_seen = None;
    while Instant::now() < deadline {
        if let Some(frame) = take() {
            return Some(frame);
        }
        if sent.load(Ordering::Acquire) {
            let seen = *sent_seen.get_or_insert_with(Instant::now);
            if seen.elapsed() > Duration::from_millis(100) {
                return None;
            }
        }
        std::thread::yield_now();
    }
    None
}

/// A wire frame whose bytes are written here, not read back from the code under
/// test: header for `sequence`, then the eight bytes `payload`.
fn frame(sequence: u32, payload: [u8; 8]) -> Vec<u8> {
    let header = WireHeader {
        schema_hash: TOPIC_HASH,
        total_size: (WireHeader::SIZE + payload.len()) as u32,
        offset_table_offset: 0,
        offset_table_count: 0,
        sequence,
        timestamp_ns: 0,
        step_tag: StepTag::UNTAGGED,
    };
    let mut frame = vec![0u8; WireHeader::SIZE + payload.len()];
    header.write_to_buf(&mut frame[..WireHeader::SIZE]);
    frame[WireHeader::SIZE..].copy_from_slice(&payload);
    frame
}

/// The `cerulion topic pub` shape: a fresh ingress injector per round waits on
/// `subscriber_count`, a subscriber comes up on another thread, the injector
/// re-injects one frame.
fn topic_pub_shape(transport: &Arc<TransportManager>, topic: &str, rounds: u64) -> Tally {
    let mut tally = Tally::default();
    for round in 0..rounds {
        let injector = transport
            .create_ingress_injector_with(topic, TOPIC_HASH, SLICE, FullQueueSend::Discard)
            .expect("injector");
        let payload = (round + 1).to_le_bytes();
        let sent = AtomicBool::new(false);
        let received = std::thread::scope(|s| {
            let subscriber_thread = s.spawn(|| {
                deprioritize_this_thread();
                let subscriber = transport.create_subscriber(topic).expect("subscriber");
                poll_for_frame(&sent, || {
                    let mut got = None;
                    subscriber
                        .try_receive_one(|msg| got = Some(msg.payload().to_vec()))
                        .expect("receive");
                    got
                })
            });
            wait_until("a subscriber being counted", || {
                injector.subscriber_count().unwrap_or(0) > 0
            });
            match injector.reinject_raw(&frame(round as u32 + 1, payload)) {
                ReinjectOutcome::Injected { recipients: 0 } => tally.reached_nobody += 1,
                ReinjectOutcome::Injected { .. } => {}
                other => panic!("round {round}: the injector did not publish: {other:?}"),
            }
            sent.store(true, Ordering::Release);
            subscriber_thread.join().expect("subscriber thread")
        });
        tally.rounds += 1;
        if received.as_deref() != Some(payload.as_slice()) {
            tally.never_received += 1;
        }
    }
    tally
}

/// A transport on an isolated iceoryx2 root, so no other binary shares its
/// services.
fn transport(tag: &str) -> Arc<TransportManager> {
    TransportManager::init_for_test(
        TransportConfig {
            node_name: format!("connected_subscribers_{tag}"),
            clock: Arc::new(RealClock),
            subscriber_buffer_size: 4,
            network: None,
        },
        cerulion_core::testing::iceoryx_test_config(),
    )
    .expect("transport")
}

fn unique(base: &str) -> String {
    static N: AtomicU64 = AtomicU64::new(0);
    let nanos = SystemTime::now()
        .duration_since(SystemTime::UNIX_EPOCH)
        .expect("clock")
        .as_nanos();
    format!(
        "/connected_subscribers/{base}/{nanos}/{}",
        N.fetch_add(1, Ordering::Relaxed)
    )
}

/// The two fresh-publisher shapes run side by side, each with its subscriber on
/// a lowest-priority thread. No round may lose its frame.
#[test]
#[serial]
fn a_fresh_publisher_that_waits_on_the_count_and_sends_once_loses_no_frame_under_load() {
    let transport = transport("load");
    let service = unique("svc");
    let topic = unique("topic");
    let (service_tally, topic_tally) = std::thread::scope(|s| {
        let service_run = s.spawn(|| service_call_shape(&transport, &service, ROUNDS));
        let topic_run = s.spawn(|| topic_pub_shape(&transport, &topic, ROUNDS));
        (
            service_run.join().expect("service shape"),
            topic_run.join().expect("topic shape"),
        )
    });
    let expected = Tally {
        rounds: ROUNDS,
        reached_nobody: 0,
        never_received: 0,
    };
    assert_eq!(
        (&service_tally, &topic_tally),
        (&expected, &expected),
        "service-call shape, then topic-pub shape; request topic {}",
        request_topic(&service)
    );
}

/// What one scripted publisher saw as subscribers came and went: the count it
/// reads, then the recipients of one send, at each step.
#[derive(Debug, PartialEq, Eq)]
struct Script {
    counts: Vec<usize>,
    recipients: Vec<usize>,
}

/// Zero subscribers, one, two, one, zero: after each step the publisher reads
/// its connected count and sends one frame.
fn scripted_counts() -> Script {
    let transport = transport("script");
    let topic = unique("script");
    let mut publisher = transport
        .create_publisher(&topic, SLICE, 0)
        .expect("publisher");
    let mut counts = Vec::new();
    let mut recipients = Vec::new();
    let mut observe = |publisher: &mut cerulion_core::CerulionPublisher, seq: u32| {
        counts.push(publisher.connected_subscribers().expect("count"));
        recipients.push(
            publisher
                .publish_raw(&frame(seq, [seq as u8; 8]))
                .expect("send"),
        );
    };
    observe(&mut publisher, 1);
    let first = transport.create_subscriber(&topic).expect("first");
    observe(&mut publisher, 2);
    let second = transport.create_subscriber(&topic).expect("second");
    observe(&mut publisher, 3);
    drop(second);
    observe(&mut publisher, 4);
    drop(first);
    observe(&mut publisher, 5);
    Script { counts, recipients }
}

/// A subscriber created before the read is counted by it, the send that follows
/// reaches it with the bytes that were sent, and a subscriber that leaves is not
/// counted again.
#[test]
#[serial]
fn the_connected_count_matches_the_subscribers_a_send_reaches() {
    let script = scripted_counts();
    assert_eq!(script.counts, [0, 1, 2, 1, 0]);
    assert_eq!(script.recipients, [0, 1, 2, 1, 0]);
}

/// Two runs of the same script read the same counts and reach the same
/// recipients: the count carries no timing.
#[test]
#[serial]
fn the_connected_count_is_the_same_on_every_run() {
    assert_eq!(scripted_counts(), scripted_counts());
}

/// The frame a subscriber takes after the count turned nonzero is the frame that
/// was sent, byte for byte.
#[test]
#[serial]
fn a_frame_sent_right_after_the_count_arrives_with_its_bytes() {
    let transport = transport("bytes");
    let topic = unique("bytes");
    let mut publisher = transport
        .create_publisher(&topic, SLICE, 0)
        .expect("publisher");
    let subscriber = transport.create_subscriber(&topic).expect("subscriber");
    assert_eq!(publisher.connected_subscribers().expect("count"), 1);
    let sent = frame(7, [0xDE, 0xAD, 0xBE, 0xEF, 0x01, 0x02, 0x03, 0x04]);
    assert_eq!(publisher.publish_raw(&sent).expect("send"), 1);
    let mut taken = None;
    subscriber
        .try_receive_one(|msg| taken = Some((msg.header().sequence, msg.payload().to_vec())))
        .expect("receive");
    assert_eq!(
        taken,
        Some((7, vec![0xDE, 0xAD, 0xBE, 0xEF, 0x01, 0x02, 0x03, 0x04]))
    );
}

/// The injector counts the subscribers its publisher is connected to, and counts
/// none for an injector that holds no data service.
#[test]
#[serial]
fn an_injector_counts_the_subscribers_it_is_connected_to() {
    let transport = transport("injector");
    let topic = unique("injector");
    let injector = transport
        .create_ingress_injector_with(&topic, TOPIC_HASH, SLICE, FullQueueSend::Discard)
        .expect("injector");
    assert_eq!(injector.subscriber_count(), Some(0));
    let subscriber = transport.create_subscriber(&topic).expect("subscriber");
    assert_eq!(injector.subscriber_count(), Some(1));
    assert_eq!(
        injector.reinject_raw(&frame(1, [9; 8])),
        ReinjectOutcome::Injected { recipients: 1 }
    );
    drop(subscriber);
    assert_eq!(injector.subscriber_count(), Some(0));
    let plain = transport
        .create_ingress_injector(&unique("plain"), TOPIC_HASH, SLICE)
        .expect("injector without a data service");
    assert_eq!(plain.subscriber_count(), None);
}

/// A service client counts the servers a request reaches: none, one, two, one,
/// none as servers come and go, and the request sent once a server is counted
/// reaches it with the bytes that were sent.
#[test]
#[serial]
fn a_service_client_counts_the_servers_a_request_reaches() {
    let transport = transport("availability");
    let service = unique("availability");
    let guid = derive_client_guid("connected_subscribers", &service, 0);
    let mut client = transport
        .create_service_client(&service, guid, SLICE, REQUEST_HASH, RESPONSE_HASH)
        .expect("client");
    let serve = || {
        transport
            .create_service_server(&service, SLICE, REQUEST_HASH, RESPONSE_HASH)
            .expect("server")
    };
    assert_eq!(
        (client.server_available(), client.server_count()),
        (false, 0)
    );
    let mut first = serve();
    assert_eq!(
        (client.server_available(), client.server_count()),
        (true, 1)
    );
    let second = serve();
    assert_eq!(
        (client.server_available(), client.server_count()),
        (true, 2)
    );
    drop(second);
    assert_eq!(
        (client.server_available(), client.server_count()),
        (true, 1)
    );

    let (_sequence, reached) = client.send_request_counted(b"hello server").expect("send");
    assert_eq!(reached, 1);
    let mut taken = None;
    first
        .try_take_one_request(|_envelope, body| taken = Some(body.to_vec()))
        .expect("take");
    assert_eq!(taken.as_deref(), Some(b"hello server".as_slice()));

    drop(first);
    assert_eq!(
        (client.server_available(), client.server_count()),
        (false, 0)
    );
}

/// The count read delivers a TRANSIENT_LOCAL publisher's history to a new
/// subscriber at once, and the wake that tells the subscriber to drain it still
/// follows: reading the count must not use up the `SentHistory` notify.
#[test]
#[serial]
fn reading_the_count_delivers_history_early_and_the_history_wake_still_fires() {
    let transport = transport("history");
    let topic = unique("history");
    let mut publisher = transport
        .create_publisher(&topic, SLICE, 3)
        .expect("publisher");
    for seq in 1..=3u32 {
        publisher
            .publish_raw(&frame(seq, [seq as u8; 8]))
            .expect("retained frame");
    }
    let late = transport.create_subscriber(&topic).expect("late joiner");
    let _ = late.test_drain_events();

    assert_eq!(publisher.connected_subscribers().expect("count"), 1);

    let mut delivered = Vec::new();
    while late
        .try_receive_one(|msg| delivered.push(msg.header().sequence))
        .expect("receive")
    {}
    assert_eq!(
        delivered,
        [1, 2, 3],
        "the read delivered the retained frames before any send"
    );
    assert!(
        !late.test_drain_events().contains(&PubSubEvent::SentHistory),
        "the read itself sends no history wake"
    );

    publisher.check_subscriber_events();
    assert!(
        late.test_drain_events().contains(&PubSubEvent::SentHistory),
        "the next event drain still wakes the late joiner"
    );
}
