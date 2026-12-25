// SPDX-License-Identifier: AGPL-3.0-only
//! `topic pub` waits for a subscriber and then publishes once, so the frame
//! must reach the subscriber the wait counted.
//!
//! The wait reads the count a send goes by (the injection publisher's
//! connections), not the number the topic's data service has registered: a
//! subscriber claims its slot in the service a moment before an existing
//! publisher can send to it, and a send in that gap reaches nobody. The load
//! test below builds the shape `cerulion topic pub` has, a fresh publisher per
//! round and a subscriber that appears while it waits, with the subscriber
//! created on a lowest-priority thread (what a busy host does to it), and asks
//! that no round loses its frame. The gap is microseconds wide and the wait
//! checks every 20 ms, so on a quiet machine the load test passes with either
//! count; it pins the contract, and the other tests pin what the verb reports.
//!
//! Every payload is written by hand: `std_msgs/Int64` is one 8-byte
//! little-endian integer after the wire header.

use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::time::{Duration, Instant};

use cerulion_core::codegen::FrameWalker;
use cerulion_core::{CerulionSubscriber, TransportManager};
use cerulion_msgio::publish::{publish_message, publish_message_gated, PubReport, PubRequest};
use cerulion_msgio::text::{VerbError, EXIT_ENCODE, EXIT_USAGE};
use serial_test::serial;

/// How long a frame may take to arrive before the test fails the round. Never
/// reached in a passing run.
const ROUND_BOUND: Duration = Duration::from_secs(10);

/// Rounds of the load test.
const ROUNDS: u64 = 500;

const TYPE: &str = "std_msgs/Int64";

fn walker() -> FrameWalker {
    cerulion_msgio::checked_walker(cerulion_msgio::builtin_schemas()).expect("builtin walker")
}

fn unique(tag: &str) -> String {
    use std::sync::atomic::AtomicU64;
    static N: AtomicU64 = AtomicU64::new(0);
    format!(
        "/c1417_msgio/{tag}/{}/{}",
        std::process::id(),
        N.fetch_add(1, Ordering::Relaxed)
    )
}

fn request<'a>(topic: &'a str, message: &'a str, times: u64, wait: Duration) -> PubRequest<'a> {
    PubRequest {
        topic,
        message,
        times,
        rate_hz: Some(50.0),
        wait_subscribers: wait,
    }
}

/// One frame published with no linger. `on_open` runs once the publisher is
/// open, so the topic's service exists. A frame leaves its subscriber's queue
/// when the publisher that sent it drops, so `after_send` runs right after the
/// send, while the publisher is still open, and reads what arrived; then the
/// gate clears `running`, which ends the half second the publisher stays open
/// after its last frame.
fn publish_one(
    topic: &str,
    message: &str,
    wait: Duration,
    walker: &FrameWalker,
    on_open: impl FnOnce(),
    mut after_send: impl FnMut(),
) -> Result<PubReport, VerbError> {
    let running = AtomicBool::new(true);
    publish_message_gated(
        &request(topic, message, 1, wait),
        walker,
        TYPE,
        &running,
        |_hash| on_open(),
        |send| {
            send();
            after_send();
            running.store(false, Ordering::Relaxed);
        },
    )
}

/// What a subscriber took: sequence, schema hash and payload of each frame.
type Seen = Vec<(u32, u64, Vec<u8>)>;

fn take_all(subscriber: &CerulionSubscriber) -> Seen {
    let mut seen = Seen::new();
    while subscriber
        .try_receive_one(|msg| {
            seen.push((
                msg.header().sequence,
                msg.header().schema_hash,
                msg.payload().to_vec(),
            ))
        })
        .expect("receive")
    {}
    seen
}

/// Polls until a frame arrives, then sets `got`. Once `done` says the publisher
/// is gone the frame is either in the queue already or was never sent, so a
/// short grace ends the wait on a frame that never came instead of the full
/// [`ROUND_BOUND`].
fn poll_for_frames(subscriber: &CerulionSubscriber, got: &AtomicBool, done: &AtomicBool) -> Seen {
    let deadline = Instant::now() + ROUND_BOUND;
    let mut done_seen = None;
    while Instant::now() < deadline {
        let seen = take_all(subscriber);
        if !seen.is_empty() {
            got.store(true, Ordering::Release);
            return seen;
        }
        if done.load(Ordering::Acquire) {
            let at = *done_seen.get_or_insert_with(Instant::now);
            if at.elapsed() > Duration::from_millis(100) {
                break;
            }
        }
        std::thread::yield_now();
    }
    Seen::new()
}

/// Holds the publisher open until `got` is set, up to a grace long enough for a
/// subscriber that was sent the frame to take it.
fn hold_open_until(got: &AtomicBool) {
    let until = Instant::now() + Duration::from_secs(3);
    while !got.load(Ordering::Acquire) && Instant::now() < until {
        std::thread::yield_now();
    }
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

/// A subscriber attached before the publish gets its frame once, with the bytes
/// the message text encodes, and the report says so.
#[test]
#[serial]
fn a_subscriber_attached_early_gets_the_frame_once() {
    let walker = walker();
    let topic = unique("happy");
    let transport = TransportManager::get_or_init().expect("transport");
    let subscriber = transport.create_subscriber(&topic).expect("subscriber");
    let mut seen = Seen::new();
    let report = publish_one(
        &topic,
        "data: 1417",
        Duration::from_secs(5),
        &walker,
        || {},
        || seen = take_all(&subscriber),
    )
    .expect("pub");
    assert_eq!(
        report.line(),
        format!("published: topic={topic} type=std_msgs/Int64 frames=1 subscribers=1")
    );
    let hash = walker.schema_hash_for(TYPE).expect("hash");
    assert_eq!(seen, vec![(1, hash, vec![0x89, 0x05, 0, 0, 0, 0, 0, 0])]);
}

/// The shape `cerulion topic pub` has: a fresh publisher per round waits for a
/// subscriber that another thread creates, and sends once. No round may lose its
/// frame, and each send reaches a subscriber and skips none.
#[test]
#[serial]
fn a_fresh_publisher_loses_no_frame_to_a_subscriber_that_attaches_while_it_waits() {
    let walker = walker();
    let hash = walker.schema_hash_for(TYPE).expect("hash");
    let transport = TransportManager::get_or_init().expect("transport");
    let mut lost = Vec::new();
    for round in 0..ROUNDS {
        // A topic of its own per round: no service outlives its round, so a round
        // never meets the subscriber of an earlier one.
        let topic = unique("load");
        let value = round as i64 + 1;
        let got = AtomicBool::new(false);
        let done = AtomicBool::new(false);
        let (report, seen) = std::thread::scope(|s| {
            let mut subscriber_thread = None;
            // Ends the subscriber thread's poll when this closure ends, a panic in
            // the publish included.
            let done_guard = SetOnDrop(&done);
            let report = publish_one(
                &topic,
                &format!("data: {value}"),
                ROUND_BOUND,
                &walker,
                // The subscriber appears once the publisher is open and waiting: two
                // threads of one process that create the same service at once trip
                // an iceoryx2 registry check that two processes never meet.
                || {
                    subscriber_thread = Some(s.spawn(|| {
                        // Created on a lowest-priority thread, which is where a busy
                        // host makes the gap between a subscriber's slot and its
                        // connection wide, and read from this one: a thread at the
                        // lowest priority can go seconds without running on a
                        // loaded machine.
                        let subscriber = std::thread::scope(|create| {
                            create
                                .spawn(|| {
                                    deprioritize_this_thread();
                                    transport.create_subscriber(&topic).expect("subscriber")
                                })
                                .join()
                                .expect("subscriber creation")
                        });
                        poll_for_frames(&subscriber, &got, &done)
                    }));
                },
                || hold_open_until(&got),
            );
            drop(done_guard);
            let seen = subscriber_thread
                .map(|thread| thread.join().expect("subscriber thread"))
                .unwrap_or_default();
            (report, seen)
        });
        let report = report.expect("publish");
        let want = vec![(1u32, hash, value.to_le_bytes().to_vec())];
        if seen != want || report.subscribers == 0 || report.skipped != 0 {
            lost.push(format!(
                "round {round}: received {seen:?}, subscribers={}, skipped={}",
                report.subscribers, report.skipped
            ));
            if lost.len() >= 5 {
                break;
            }
        }
    }
    assert_eq!(lost, Vec::<String>::new(), "rounds that lost their frame");
}

/// What [`scripted_membership`] saw.
#[derive(Debug, PartialEq, Eq)]
struct Membership {
    line: String,
    frames: u64,
    subscribers: usize,
    skipped: u64,
    first: Seen,
    second: Seen,
}

/// Three frames, each sent from the publisher's own thread after the gate has
/// changed who is subscribed: frame 1 reaches the first subscriber, a second
/// one attaches before frame 2, and the first one leaves before frame 3.
fn scripted_membership(walker: &FrameWalker) -> Membership {
    let topic = unique("membership");
    let transport = TransportManager::get_or_init().expect("transport");
    let mut first = Some(transport.create_subscriber(&topic).expect("first"));
    let mut first_seen = Seen::new();
    let mut second_seen = Seen::new();
    let mut second = None;
    let mut frame = 0;
    let running = AtomicBool::new(true);
    let report = publish_message_gated(
        &request(&topic, "data: 7", 3, Duration::from_secs(5)),
        walker,
        TYPE,
        &running,
        |_hash| (),
        |send| {
            frame += 1;
            match frame {
                2 => second = Some(transport.create_subscriber(&topic).expect("second")),
                3 => drop(first.take()),
                _ => {}
            }
            send();
            // Read while the publisher is open: its frames leave with it.
            if let Some(subscriber) = first.as_ref() {
                first_seen.extend(take_all(subscriber));
            }
            if let Some(subscriber) = second.as_ref() {
                second_seen.extend(take_all(subscriber));
            }
            if frame == 3 {
                running.store(false, Ordering::Relaxed);
            }
        },
    )
    .expect("publish");
    Membership {
        line: report.line(),
        frames: report.frames,
        subscribers: report.subscribers,
        skipped: report.skipped,
        first: first_seen,
        second: second_seen,
    }
}

/// A subscriber that attaches between frames is reached by the next one, and one
/// that leaves is not reported as skipped: its absence is not a full queue.
#[test]
#[serial]
fn a_subscriber_that_joins_or_leaves_between_frames_is_not_a_skipped_delivery() {
    let walker = walker();
    let hash = walker.schema_hash_for(TYPE).expect("hash");
    let seven = vec![7, 0, 0, 0, 0, 0, 0, 0];
    let got = scripted_membership(&walker);
    assert_eq!(got.frames, 3);
    // The last frame reached the second subscriber alone: the first had left.
    assert_eq!((got.subscribers, got.skipped), (1, 0));
    assert!(
        got.line
            .ends_with("type=std_msgs/Int64 frames=3 subscribers=1"),
        "{}",
        got.line
    );
    // Frame 1 went to the first subscriber only, frame 2 to both, frame 3 to the
    // second only; each keeps the sequence the publisher gave the frame.
    assert_eq!(
        got.first,
        vec![(1, hash, seven.clone()), (2, hash, seven.clone())]
    );
    assert_eq!(got.second, vec![(2, hash, seven.clone()), (3, hash, seven)]);
}

/// Two runs of the same script give the same line, counts and frames.
#[test]
#[serial]
fn the_same_script_gives_the_same_report_and_frames_on_every_run() {
    let walker = walker();
    let first = scripted_membership(&walker);
    let second = scripted_membership(&walker);
    // The topic name differs per run, so compare the line without it.
    let tail = |m: &Membership| m.line.split_once(" type=").map(|(_, t)| t.to_string());
    assert_eq!(tail(&first), tail(&second));
    assert_eq!(
        (
            first.frames,
            first.subscribers,
            first.skipped,
            &first.first,
            &first.second
        ),
        (
            second.frames,
            second.subscribers,
            second.skipped,
            &second.first,
            &second.second
        )
    );
}

/// Two subscribers on the topic are both counted and both get the frame.
#[test]
#[serial]
fn every_subscriber_on_the_topic_is_counted_and_reached() {
    let walker = walker();
    let hash = walker.schema_hash_for(TYPE).expect("hash");
    let topic = unique("two");
    let transport = TransportManager::get_or_init().expect("transport");
    let a = transport.create_subscriber(&topic).expect("a");
    let b = transport.create_subscriber(&topic).expect("b");
    let (mut seen_a, mut seen_b) = (Seen::new(), Seen::new());
    let report = publish_one(
        &topic,
        "data: -2",
        Duration::from_secs(5),
        &walker,
        || {},
        || {
            seen_a = take_all(&a);
            seen_b = take_all(&b);
        },
    )
    .expect("pub");
    assert_eq!(
        (report.frames, report.subscribers, report.skipped),
        (1, 2, 0)
    );
    let minus_two = vec![(
        1,
        hash,
        vec![0xFE, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF],
    )];
    assert_eq!(seen_a, minus_two);
    assert_eq!(seen_b, minus_two);
}

/// With no subscriber in the wait the frame is still published and the report
/// says nobody received it; the wait is the one the caller asked for.
///
/// The iceoryx2 service registry is host-wide, so a process of another session
/// that attaches to a topic it did not create would be a subscriber this test
/// never made. A round in which the topic reads a subscriber while the publisher
/// is open is not this scenario and is retried on a fresh topic; the round
/// that stands asserts the full report.
#[test]
#[serial]
fn no_subscriber_in_the_wait_publishes_anyway_after_the_wait() {
    const ATTEMPTS: usize = 10;
    let walker = walker();
    let transport = TransportManager::get_or_init().expect("transport");
    let wait = Duration::from_millis(300);
    // A machine that pauses for seconds makes one round late. A wait that runs
    // over makes three late.
    let mut late = Vec::new();
    for _ in 0..ATTEMPTS {
        let topic = unique("nobody");
        let mut stranger = 0;
        let began = Instant::now();
        let report = publish_one(
            &topic,
            "data: 1",
            wait,
            &walker,
            || {},
            || {
                stranger = transport.topic_subscriber_count(&topic);
            },
        )
        .expect("pub");
        let took = began.elapsed();
        if stranger != 0 {
            continue;
        }
        assert_eq!(
            report.line(),
            format!("published: topic={topic} type=std_msgs/Int64 frames=1 subscribers=0")
        );
        assert!(
            took >= wait,
            "returned after {took:?}, before the {wait:?} wait"
        );
        if took < wait + Duration::from_secs(3) {
            return;
        }
        late.push(took);
        assert!(late.len() < 3, "three waits of {wait:?} took {late:?}");
    }
    panic!(
        "a subscriber this test did not create attached to every one of {ATTEMPTS} fresh topics"
    );
}

/// Sets its flag when dropped, so a panic in the code it guards still stops the
/// thread that polls the flag.
struct SetOnDrop<'a>(&'a AtomicBool);

impl Drop for SetOnDrop<'_> {
    fn drop(&mut self) {
        self.0.store(true, Ordering::Release);
    }
}

/// Runs `act` with a subscriber on `topic` that a thread of its own drains for
/// as long as `act` runs, and returns what `act` returned with every frame the
/// subscriber took. A frame leaves its subscriber's queue when the publisher that
/// sent it drops, so a check made after `act` returns would find an empty queue
/// whether or not a frame was sent: only a drain that runs during `act` sees one.
fn watched<T>(topic: &str, act: impl FnOnce() -> T) -> (T, Seen) {
    let transport = TransportManager::get_or_init().expect("transport");
    let ready = AtomicBool::new(false);
    let stop = AtomicBool::new(false);
    std::thread::scope(|s| {
        let watcher = s.spawn(|| {
            let subscriber = transport.create_subscriber(topic).expect("subscriber");
            ready.store(true, Ordering::Release);
            let mut seen = Seen::new();
            while !stop.load(Ordering::Acquire) {
                seen.extend(take_all(&subscriber));
                std::thread::sleep(Duration::from_millis(1)); // ALLOW: drains a subscriber for the frames a refused publish must not send
            }
            seen.extend(take_all(&subscriber));
            seen
        });
        let guard = SetOnDrop(&stop);
        let until = Instant::now() + ROUND_BOUND;
        while !ready.load(Ordering::Acquire) {
            assert!(
                !watcher.is_finished() && Instant::now() < until,
                "the watching subscriber never came up"
            );
            std::thread::sleep(Duration::from_millis(1)); // ALLOW: waits for the watching subscriber to exist
        }
        let out = act();
        drop(guard);
        (out, watcher.join().expect("watcher thread"))
    })
}

/// A publish with a cleared `running`, or a gate that never runs the send, is an
/// error that names the topic. The publisher opened and no frame went out: the
/// subscriber that was there the whole time took nothing.
#[test]
#[serial]
fn a_publish_stopped_before_its_first_frame_is_an_error_naming_the_topic() {
    let walker = walker();
    let topic = unique("stopped");
    let want = format!("interrupted before any frame was published on '{topic}'");
    let opened = AtomicUsize::new(0);

    let ((first, second), seen) = watched(&topic, || {
        let stopped = AtomicBool::new(false);
        let first = publish_message(
            &request(&topic, "data: 1", 1, Duration::from_secs(5)),
            &walker,
            TYPE,
            &stopped,
            |_hash| {
                opened.fetch_add(1, Ordering::Relaxed);
            },
        )
        .unwrap_err();

        let running = AtomicBool::new(true);
        let second = publish_message_gated(
            &request(&topic, "data: 1", 1, Duration::from_secs(5)),
            &walker,
            TYPE,
            &running,
            |_hash| {
                opened.fetch_add(1, Ordering::Relaxed);
            },
            |_send| {},
        )
        .unwrap_err();
        (first, second)
    });
    assert_eq!((first.exit_code(), first.to_string()), (1, want.clone()));
    assert_eq!((second.exit_code(), second.to_string()), (1, want));
    // Each call opened its publisher, then stopped before a frame.
    assert_eq!(opened.load(Ordering::Relaxed), 2);
    assert_eq!(seen, Seen::new());
}

/// A message that cannot be encoded fails before the publisher opens: no wait,
/// no publisher, no frame, the exit class of the error.
#[test]
#[serial]
fn an_unknown_type_a_bad_value_and_zero_times_fail_before_anything_is_sent() {
    let walker = walker();
    let topic = unique("refused");
    let running = AtomicBool::new(true);
    let wait = Duration::from_secs(5);
    let opened = AtomicUsize::new(0);
    let on_open = |_hash: u64| {
        opened.fetch_add(1, Ordering::Relaxed);
    };

    let ((unknown, bad, zero), seen) = watched(&topic, || {
        let unknown = publish_message(
            &request(&topic, "data: 1", 1, wait),
            &walker,
            "std_msgs/NoSuchType",
            &running,
            on_open,
        )
        .unwrap_err();
        let bad = publish_message(
            &request(&topic, r#"data: "fast""#, 1, wait),
            &walker,
            TYPE,
            &running,
            on_open,
        )
        .unwrap_err();
        let zero = publish_message(
            &request(&topic, "data: 1", 0, wait),
            &walker,
            TYPE,
            &running,
            on_open,
        )
        .unwrap_err();
        (unknown, bad, zero)
    });

    assert_eq!(unknown.exit_code(), EXIT_USAGE);
    assert!(
        unknown.to_string().contains("std_msgs/NoSuchType"),
        "{unknown}"
    );
    assert_eq!(bad.exit_code(), EXIT_ENCODE);
    assert_eq!(zero.exit_code(), EXIT_USAGE);
    assert!(
        zero.to_string().contains("--times must be at least 1"),
        "{zero}"
    );
    // No publisher was opened for any of the three, so none waited for a
    // subscriber, and the subscriber that was there the whole time took no
    // frame.
    assert_eq!(opened.load(Ordering::Relaxed), 0);
    assert_eq!(seen, Seen::new());
}
