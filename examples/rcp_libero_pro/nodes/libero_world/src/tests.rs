//! Hand-written protocol oracles and delivery over an isolated test transport.

use std::io::{ErrorKind, Read, Write};
use std::os::unix::net::UnixStream;
use std::sync::Arc;

use super::*;
use crate::proto::WorldError;
// Test-only isolated transport; node code uses the public prelude.
use cerulion_core::testing::TestTransport;

const F_0_5: [u8; 8] = [0, 0, 0, 0, 0, 0, 0xe0, 0x3f];
const F_NEG_1: [u8; 8] = [0, 0, 0, 0, 0, 0, 0xf0, 0xbf];
const F_2: [u8; 8] = [0, 0, 0, 0, 0, 0, 0x00, 0x40];
const PNG_SIG: [u8; 8] = [0x89, b'P', b'N', b'G', b'\r', b'\n', 0x1a, b'\n'];
const T_10MS: [u8; 8] = [0x80, 0x96, 0x98, 0, 0, 0, 0, 0];
const T_20MS: [u8; 8] = [0x00, 0x2d, 0x31, 0x01, 0, 0, 0, 0];

fn framed(kind: u8, body: &[u8]) -> Vec<u8> {
    [&((body.len() + 1) as u32).to_le_bytes()[..], &[kind], body].concat()
}

/// A hello naming joints `a` and `bc`.
fn hello() -> Vec<u8> {
    framed(b'H', &[2, 0, 2, 1, b'a', 2, b'b', b'c'])
}

/// A joint state at `t` with `a` = (0.5, -1.0, 2.0) and `bc` = (2.0, 0.5, -1.0).
fn joints(t: [u8; 8]) -> Vec<u8> {
    let s: [&[u8]; 8] = [&t, &[2], &F_0_5, &F_NEG_1, &F_2, &F_2, &F_0_5, &F_NEG_1];
    framed(b'J', &s.concat())
}

fn png(tail: u8) -> Vec<u8> {
    [&PNG_SIG[..], &[tail]].concat()
}

fn image(t: [u8; 8], camera: u8, rgb: u8, depth: u8) -> Vec<u8> {
    framed(
        b'I',
        &[&t[..], &[camera, 9, 0, 0, 0], &png(rgb), &png(depth)].concat(),
    )
}

/// A JointState `name` field.
fn names(list: &[&str]) -> Vec<u8> {
    let mut out = (list.len() as u32).to_le_bytes().to_vec();
    for n in list {
        out.extend_from_slice(&(n.len() as u32).to_le_bytes());
        out.extend_from_slice(n.as_bytes());
    }
    out
}

#[test]
fn a_scan_reads_the_hello_then_keeps_the_newest_frame_of_each_kind() {
    let truth = framed(b'T', br#"{"sim_time_ns":0}"#);
    let mut buf = [
        hello(),
        joints(T_10MS),
        truth,
        joints(T_20MS),
        image(T_20MS, 0, 1, 0x11),
        image(T_20MS, 1, 2, 0x22),
        image(T_20MS, 0, 3, 0x33),
    ]
    .concat();
    let held = buf.len();
    buf.extend(&joints(T_10MS)[..7]); // a frame still arriving
    let mut stream = Stream::default();
    let scan = stream.scan(&buf).unwrap();
    assert_eq!(
        stream.joints(),
        Some(&["a".to_owned(), "bc".to_owned()][..])
    );
    assert_eq!(
        (scan.consumed, scan.hello, scan.bye, scan.superseded),
        (held, true, false, 2)
    );
    let (t, samples) = scan.joints.clone().unwrap();
    assert_eq!(t, 20_000_000);
    assert_eq!(
        proto::joint_sample(&buf[samples.clone()], 0),
        [0.5, -1.0, 2.0]
    );
    assert_eq!(proto::joint_sample(&buf[samples], 1), [2.0, 0.5, -1.0]);
    for (slot, rgb, depth) in [(0, 3, 0x33), (1, 2, 0x22)] {
        let pair = scan.images[slot].as_ref().unwrap();
        assert_eq!(pair.sim_time_ns, 20_000_000);
        assert_eq!(&buf[pair.rgb.clone()], png(rgb).as_slice());
        assert_eq!(&buf[pair.depth.clone()], png(depth).as_slice());
    }
    assert_eq!(&buf[scan.truth.clone().unwrap()], br#"{"sim_time_ns":0}"#);
    // Determinism: a second stream fed the same bytes finds the same frames.
    assert_eq!(Stream::default().scan(&buf).unwrap(), scan);
    let bye = Stream::default()
        .scan(&[hello(), framed(b'B', &[])].concat())
        .unwrap();
    assert!(bye.bye);
}

#[test]
fn a_scan_preserves_joint_state_paired_with_a_camera_frame() {
    let buf = [
        hello(),
        joints(T_10MS),
        image(T_10MS, 0, 1, 0x11),
        image(T_10MS, 1, 2, 0x22),
        joints(T_20MS),
    ]
    .concat();
    let mut stream = Stream::default();
    let first = stream.scan(&buf).unwrap();
    assert_eq!(first.joints.as_ref().unwrap().0, 10_000_000);
    assert_eq!(first.images[0].as_ref().unwrap().sim_time_ns, 10_000_000);
    assert_eq!(first.images[1].as_ref().unwrap().sim_time_ns, 10_000_000);
    assert!(first.consumed < buf.len());
    let second = stream.scan(&buf[first.consumed..]).unwrap();
    assert_eq!(second.joints.as_ref().unwrap().0, 20_000_000);
    assert_eq!(first.consumed + second.consumed, buf.len());

    // A frame after bye is still rejected even if a paired camera preceded bye.
    let after_bye = [
        hello(),
        joints(T_10MS),
        image(T_10MS, 0, 1, 0x11),
        framed(b'B', &[]),
        joints(T_20MS),
    ]
    .concat();
    assert_eq!(
        Stream::default().scan(&after_bye),
        Err(WorldError::Order("a frame after the bye"))
    );
}

#[test]
fn a_paired_camera_step_leaves_later_frames_readable_on_the_socket() {
    for frames in [
        vec![
            hello(),
            joints(T_10MS),
            image(T_10MS, 0, 1, 0x11),
            image(T_10MS, 1, 2, 0x22),
            joints(T_20MS),
        ],
        vec![
            hello(),
            joints(T_10MS),
            image(T_10MS, 0, 1, 0x11),
            joints(T_20MS),
        ],
    ] {
        let mut rig = rig();
        let has_second_camera = frames.len() == 5;
        // Write the whole burst once; no further writes occur while ticks run.
        rig.worker.write_all(&frames.concat()).unwrap();

        rig.entry.tick().unwrap();
        // Zero complete later frames may sit buffered in `rx`: the socket stays
        // readable so `ExternalSource::Fd` fires the next tick without another write.
        assert_eq!(rig.entry.inner.link.as_ref().unwrap().filled, 0);
        let first_joints = rig.outputs[0]
            .try_view::<JointState, _>(|v| v.header_bytes().to_vec())
            .unwrap();
        assert_eq!(first_joints, Some(header(0, 10_000_000, "")));
        assert_eq!(
            camera(&mut rig.outputs[1]),
            Some((header(0, 10_000_000, "agentview"), "png".to_owned(), png(1)))
        );
        assert_eq!(
            camera(&mut rig.outputs[3]),
            Some((
                header(0, 10_000_000, "agentview"),
                "16UC1; png compressed".to_owned(),
                png(0x11)
            ))
        );
        assert!(!rig.any_delivered());

        // Second tick reads the remaining frames directly from the socket.
        rig.entry.tick().unwrap();
        assert_eq!(rig.entry.inner.link.as_ref().unwrap().filled, 0);
        let next_joints = rig.outputs[0]
            .try_view::<JointState, _>(|v| v.header_bytes().to_vec())
            .unwrap();
        assert_eq!(next_joints, Some(header(0, 20_000_000, "")));
        if has_second_camera {
            assert_eq!(
                camera(&mut rig.outputs[2]),
                Some((header(0, 10_000_000, "wrist"), "png".to_owned(), png(2)))
            );
            assert_eq!(
                camera(&mut rig.outputs[4]),
                Some((
                    header(0, 10_000_000, "wrist"),
                    "16UC1; png compressed".to_owned(),
                    png(0x22)
                ))
            );
        }
        assert!(!rig.any_delivered());
    }
}

#[test]
fn a_nearly_full_receive_buffer_breaks_before_reading_the_next_header() {
    let mut rig = rig();
    let h = hello();
    let j1 = joints(T_10MS);
    let j2 = joints(T_20MS);
    // Shrink the receive buffer so fewer than four bytes remain after `h + j1`.
    rig.entry.inner.link.as_mut().unwrap().rx = vec![0u8; h.len() + j1.len() + 2];
    rig.worker.write_all(&[h, j1, j2].concat()).unwrap();

    rig.entry.tick().unwrap();
    assert_eq!(rig.entry.inner.link.as_ref().unwrap().filled, 0);
    let first = rig.outputs[0]
        .try_view::<JointState, _>(|v| v.header_bytes().to_vec())
        .unwrap();
    assert_eq!(first, Some(header(0, 10_000_000, "")));

    // The unread second frame remains on the socket and delivers on the next tick.
    rig.entry.tick().unwrap();
    assert_eq!(rig.entry.inner.link.as_ref().unwrap().filled, 0);
    let second = rig.outputs[0]
        .try_view::<JointState, _>(|v| v.header_bytes().to_vec())
        .unwrap();
    assert_eq!(second, Some(header(0, 20_000_000, "")));
}

/// `hello()` followed by one frame.
fn after_hello(kind: u8, body: &[u8]) -> Vec<u8> {
    [hello(), framed(kind, body)].concat()
}

#[test]
fn every_broken_frame_is_refused() {
    use WorldError as E;
    let t = T_10MS;
    let cases = [
        (vec![0, 0, 0, 0], E::FrameLen(0)),
        (vec![1, 0, 0x80, 0], E::FrameLen(MAX_FRAME_LEN + 1)),
        (after_hello(b'X', &[]), E::UnknownKind(b'X')),
        (framed(b'H', &[1, 0, 0]), E::BadVersion(1)),
        (framed(b'H', &[2, 0]), E::BadLength('H')),
        (framed(b'H', &[2, 0, 1, 2, b'a']), E::BadLength('H')), // name past the frame
        (framed(b'H', &[2, 0, 0, 9]), E::BadLength('H')),       // trailing byte
        (framed(b'H', &[2, 0, 33]), E::BadLength('H')),         // too many joints
        (framed(b'H', &[2, 0, 1, 0]), E::BadName),
        (framed(b'H', &[2, 0, 1, 1, 0xff]), E::BadName),
        (framed(b'H', &[2, 0, 2, 1, b'a', 1, b'a']), E::BadName),
        (
            after_hello(b'J', &[&t[..], &[1], &[0; 48]].concat()),
            E::BadLength('J'),
        ),
        (
            after_hello(b'J', &[&t[..], &[2], &[0; 24]].concat()),
            E::BadLength('J'),
        ),
        (after_hello(b'I', &t), E::BadLength('I')),
        (
            after_hello(b'I', &[&t[..], &[0, 9, 0, 0, 0], &PNG_SIG].concat()),
            E::BadLength('I'),
        ),
        ([hello(), image(t, 2, 0, 0)].concat(), E::UnknownCamera(2)),
        (
            after_hello(
                b'I',
                &[&t[..], &[0, 6, 0, 0, 0], b"GIF89a", &PNG_SIG].concat(),
            ),
            E::NotPng,
        ),
        (
            after_hello(
                b'I',
                &[&t[..], &[0, 8, 0, 0, 0], &PNG_SIG, b"GIF89a"].concat(),
            ),
            E::NotPng,
        ),
        (after_hello(b'T', &[0xc3]), E::NotUtf8),
        (after_hello(b'B', &[1]), E::BadLength('B')),
        (joints(t), E::Order("a frame before the hello")),
        ([hello(), hello()].concat(), E::Order("a second hello")),
        (
            [after_hello(b'B', &[]), joints(t)].concat(),
            E::Order("a frame after the bye"),
        ),
    ];
    for (bytes, expected) in cases {
        assert_eq!(
            Stream::default().scan(&bytes),
            Err(expected.clone()),
            "{expected:?}"
        );
    }
}

#[test]
fn setpoints_encode_the_pending_joints_in_index_order() {
    let mut out = [0u8; SETPOINT_FRAME_MAX];
    let n = proto::encode_setpoints(&[None, Some(0.5), None, Some(-1.0)], &mut out);
    assert_eq!(
        out[..n],
        [&[0x14, 0, 0, 0, b'S', 2, 1][..], &F_0_5, &[3], &F_NEG_1].concat()
    );
    let n = proto::encode_setpoints(&[None; 4], &mut out);
    assert_eq!(out[..n], [2, 0, 0, 0, b'S', 0]);
    let n = proto::encode_setpoints(&[Some(0.5); MAX_JOINTS], &mut out);
    let mut full = vec![0x22, 0x01, 0, 0, b'S', 32]; // 290 bytes after the length
    for joint in 0..32u8 {
        full.push(joint);
        full.extend_from_slice(&F_0_5);
    }
    assert_eq!(out[..n], full[..]);
    assert_eq!(
        proto::encode_names(&["a".into(), "bc".into()]),
        names(&["a", "bc"])
    );
}

#[test]
fn a_target_sets_each_named_joint_and_a_refused_one_changes_nothing() {
    use WorldError as R;
    let joints = ["a".to_owned(), "bc".to_owned(), "d".to_owned()];
    let before = [None, Some(9.0), None];
    let mut pending = before;
    assert_eq!(
        proto::apply_target(None, &names(&["a"]), &[1.0], &mut pending),
        Err(R::NotReady)
    );
    assert_eq!(pending, before);
    let not_utf8 = [&1u32.to_le_bytes()[..], &1u32.to_le_bytes(), &[0xff]].concat();
    let cases = [
        (names(&["d", "a"]), vec![0.5, -1.0], Ok(())),
        (names(&[]), vec![], Ok(())),
        (names(&["x"]), vec![0.5], Err(R::UnknownJoint("x"))),
        (
            names(&["a", "a"]),
            vec![0.5, 0.5],
            Err(R::DuplicateJoint("a")),
        ),
        (
            names(&["a", "d"]),
            vec![0.5, f64::NAN],
            Err(R::NonFinite("d")),
        ),
        (names(&["a"]), vec![0.5, 0.5], Err(R::LengthMismatch)),
        (names(&["a", "d"]), vec![0.5], Err(R::LengthMismatch)),
        (names(&["a"])[..6].to_vec(), vec![0.5], Err(R::BadNames)),
        (
            [&names(&["a"])[..], &[0]].concat(),
            vec![0.5],
            Err(R::BadNames),
        ),
        (not_utf8, vec![0.5], Err(R::BadNames)),
        (vec![], vec![], Err(R::BadNames)),
    ];
    for (name_field, positions, expected) in cases {
        let mut pending = before;
        let got = proto::apply_target(Some(&joints), &name_field, &positions, &mut pending);
        assert_eq!(got, expected, "{positions:?}");
        let set = got.is_ok() && !positions.is_empty();
        let after = if set {
            [Some(-1.0), Some(9.0), Some(0.5)]
        } else {
            before
        };
        assert_eq!(pending, after, "{positions:?}");
    }
    let panda = [
        "panda_joint1".to_owned(),
        "panda_finger_joint1".to_owned(),
        "panda_finger_joint2".to_owned(),
    ];
    let mut pending = [Some(0.1), Some(0.04), None];
    // Conflicting pair refuses atomically without mutating arm or finger pending state.
    assert_eq!(
        proto::apply_target(
            Some(&panda),
            &names(&["panda_joint1", "panda_finger_joint1", "panda_finger_joint2"]),
            &[0.5, 0.0, 0.04],
            &mut pending,
        ),
        Err(R::ConflictingFingers)
    );
    assert_eq!(pending, [Some(0.1), Some(0.04), None]);
    // Updating only finger2 clears the stale pending setpoint on finger1.
    assert_eq!(
        proto::apply_target(
            Some(&panda),
            &names(&["panda_finger_joint2"]),
            &[0.0],
            &mut pending,
        ),
        Ok(())
    );
    assert_eq!(pending, [Some(0.1), None, Some(0.0)]);
    // Matching pair updates both cleanly.
    assert_eq!(
        proto::apply_target(
            Some(&panda),
            &names(&["panda_finger_joint1", "panda_finger_joint2"]),
            &[0.02, 0.02],
            &mut pending,
        ),
        Ok(())
    );
    assert_eq!(pending, [Some(0.1), Some(0.02), Some(0.02)]);
}

/// A link and the test end of its socket, with the hello sent and read.
fn linked() -> (Link, UnixStream) {
    let (ours, mut worker) = UnixStream::pair().unwrap();
    ours.set_nonblocking(true).unwrap();
    worker
        .set_read_timeout(Some(Duration::from_secs(5)))
        .unwrap();
    let mut link = Link::new(ours);
    worker.write_all(&hello()).unwrap();
    assert!(!tick(&mut link).unwrap());
    assert!(link.stream.joints().is_some());
    (link, worker)
}

fn target(link: &mut Link, list: &[&str], positions: &[f64]) {
    let name_field = names(list);
    link.take_target(&name_field, positions);
}

/// One node tick on the link alone: read, then finish; true on a bye.
fn tick(link: &mut Link) -> Result<bool, NodeError> {
    let scan = link.receive()?;
    link.finish(&scan)
}

fn read_exactly(worker: &mut UnixStream, n: usize) -> Vec<u8> {
    let mut out = vec![0; n];
    worker.read_exact(&mut out).unwrap();
    out
}

#[test]
fn a_joint_target_becomes_the_exact_setpoint_bytes_on_the_socket() {
    let (mut link, mut worker) = linked();
    target(&mut link, &["bc"], &[0.5]);
    // Two frames in one tick: one setpoint per joint, the newer one wins.
    target(&mut link, &["a", "bc"], &[2.0, -1.0]);
    assert!(!tick(&mut link).unwrap());
    let sent = read_exactly(&mut worker, 4 + 1 + 1 + 18);
    assert_eq!(
        sent,
        [&[0x14, 0, 0, 0, b'S', 2, 0][..], &F_2, &[1], &F_NEG_1].concat()
    );
}

#[test]
fn nothing_is_published_or_sent_before_the_hello() {
    let (ours, mut worker) = UnixStream::pair().unwrap();
    ours.set_nonblocking(true).unwrap();
    worker.set_nonblocking(true).unwrap();
    let mut link = Link::new(ours);
    worker.write_all(&hello()[..5]).unwrap(); // half a hello
    let scan = link.receive().unwrap();
    assert_eq!(scan, Scan::default());
    target(&mut link, &["a"], &[0.5]);
    assert_eq!(link.pending, [None; MAX_JOINTS]);
    assert_eq!(link.refused.total_failures(), 1);
    assert!(!link.finish(&scan).unwrap());
    assert_eq!(
        worker.read(&mut [0; 8]).map_err(|e| e.kind()),
        Err(ErrorKind::WouldBlock)
    );
}

// Simulation times past one second, so a stamp splits into `sec` and `nanosec`.
const T_1_2S: [u8; 8] = [0x00, 0x8c, 0x86, 0x47, 0, 0, 0, 0];
const T_1_4S: [u8; 8] = [0x00, 0x4e, 0x72, 0x53, 0, 0, 0, 0];
const T_1_49S: [u8; 8] = [0x80, 0x98, 0xcf, 0x58, 0, 0, 0, 0];
const T_1_5S: [u8; 8] = [0x00, 0x2f, 0x68, 0x59, 0, 0, 0, 0];

/// A delivered `std_msgs/Header` (nested, variable): `i32 sec`, `u32 nanosec`,
/// one offset-table row for `frame_id` (`u32` offset from the entry's start,
/// `u32` length), then the `frame_id` bytes.
fn header(sec: i32, nanosec: u32, frame_id: &str) -> Vec<u8> {
    let row = [16u32.to_le_bytes(), (frame_id.len() as u32).to_le_bytes()].concat();
    [
        &sec.to_le_bytes()[..],
        &nanosec.to_le_bytes(),
        &row,
        frame_id.as_bytes(),
    ]
    .concat()
}

const OUTPUTS: [&str; 6] = [
    "joint_state",
    "agentview",
    "wrist",
    "agentview_depth",
    "wrist_depth",
    "truth",
];

/// A node entry whose worker is the test thread: the link `external_source()`
/// would make, on one end of a socket pair. One subscriber per output, in
/// `OUTPUTS` order, and the run's shutdown signal.
struct Rig {
    entry: LiberoWorldEntry,
    worker: UnixStream,
    outputs: [CerulionSubscriber; OUTPUTS.len()],
    shutdown: ShutdownSignal,
    _transport: TestTransport,
}

fn rig() -> Rig {
    let transport = TestTransport::with_buffer_size(4);
    let publisher =
        |o: &str| AnyPublisher::Ipc(transport.publisher(o, MaxSliceLen::const_new(4096), 0));
    let publishers = OUTPUTS
        .iter()
        .map(|o| (o.to_string(), publisher(o)))
        .collect();
    let outputs = OUTPUTS.map(|o| transport.subscriber(o));
    let input = AnySubscriber::Ipc(transport.subscriber("joint_target"));
    let shutdown = ShutdownSignal::new();
    let ctx = NodeContext::with_runtime_env(
        publishers,
        [("joint_target".to_owned(), input)].into_iter().collect(),
        Arc::new(cerulion_core::RealClock),
        shutdown.clone(),
        Arc::default(),
    );
    let mut entry = LiberoWorldEntry::new();
    entry.init(ctx).unwrap();
    let (ours, worker) = UnixStream::pair().unwrap();
    ours.set_nonblocking(true).unwrap();
    entry.inner.link = Some(Link::new(ours));
    entry.inner.depth_enabled = true;
    Rig {
        entry,
        worker,
        outputs,
        shutdown,
        _transport: transport,
    }
}

impl Rig {
    /// Whether any output holds a message nobody read.
    fn any_delivered(&mut self) -> bool {
        (self.outputs.iter_mut()).any(|o| o.try_view_raw(|b| b.len()).unwrap().is_some())
    }
}

fn camera(sub: &mut CerulionSubscriber) -> Option<(Vec<u8>, String, Vec<u8>)> {
    sub.try_view::<CompressedImage, _>(|v| {
        let format = v.format().unwrap().to_owned();
        (v.header_bytes().to_vec(), format, v.data().to_vec())
    })
    .unwrap()
}

#[test]
fn each_output_delivers_the_newest_frame_and_camera_pairs_keep_their_stamp() {
    let mut rig = rig();
    let truth = br#"{"sim_time_ns":1500000000,"objects":{"mug":{"pos":[0.1,0.2,0.3],"quat":[1.0,0.0,0.0,0.0]}}}"#;
    let frames = [
        hello(),
        joints(T_1_49S), // superseded by the newer joint state below
        image(T_1_2S, 1, 7, 0x77),
        image(T_1_2S, 0, 8, 0x88), // both images superseded by the next pair
        image(T_1_4S, 0, 9, 0x99),
        framed(b'T', truth),
        joints(T_1_5S),
    ];
    rig.worker.write_all(&frames.concat()).unwrap();
    rig.entry.tick().unwrap();

    let [joint_state, front, wrist, front_depth, wrist_depth, truth_out] = &mut rig.outputs;
    let got = joint_state
        .try_view::<JointState, _>(|v| {
            let values = (v.position(), v.velocity(), v.effort());
            let values = [values.0, values.1, values.2].map(<[f64]>::to_vec);
            (v.header_bytes().to_vec(), v.name_bytes().to_vec(), values)
        })
        .unwrap();
    let expected_values = [vec![0.5, 2.0], vec![-1.0, 0.5], vec![2.0, -1.0]];
    assert_eq!(
        got,
        Some((
            header(1, 500_000_000, ""),
            names(&["a", "bc"]),
            expected_values
        ))
    );
    assert_eq!(
        camera(front),
        Some((
            header(1, 400_000_000, "agentview"),
            "png".to_owned(),
            png(9)
        ))
    );
    assert_eq!(
        camera(wrist),
        Some((header(1, 200_000_000, "wrist"), "png".to_owned(), png(7)))
    );
    assert_eq!(
        camera(front_depth),
        Some((
            header(1, 400_000_000, "agentview"),
            "16UC1; png compressed".to_owned(),
            png(0x99)
        ))
    );
    assert_eq!(
        camera(wrist_depth),
        Some((
            header(1, 200_000_000, "wrist"),
            "16UC1; png compressed".to_owned(),
            png(0x77)
        ))
    );
    let got = truth_out
        .try_view::<RosString, _>(|v| v.data().unwrap().as_bytes().to_vec())
        .unwrap();
    assert_eq!(got.as_deref(), Some(&truth[..]));
    // One message per output for the tick; the superseded frame is not one.
    assert!(!rig.any_delivered());
    assert!(!rig.shutdown.is_requested());
}

#[test]
fn an_incomplete_camera_pair_delivers_neither_image_until_the_rest_arrives() {
    let mut rig = rig();
    let pair = image(T_1_2S, 0, 7, 0x77);
    let split = pair.len() - 1;
    rig.worker
        .write_all(&[&hello()[..], &pair[..split]].concat())
        .unwrap();
    rig.entry.tick().unwrap();
    assert!(!rig.any_delivered());
    rig.worker.write_all(&pair[split..]).unwrap();
    rig.entry.tick().unwrap();
    assert_eq!(
        camera(&mut rig.outputs[1]),
        Some((
            header(1, 200_000_000, "agentview"),
            "png".to_owned(),
            png(7)
        ))
    );
    assert_eq!(
        camera(&mut rig.outputs[3]),
        Some((
            header(1, 200_000_000, "agentview"),
            "16UC1; png compressed".to_owned(),
            png(0x77)
        ))
    );
    assert!(!rig.any_delivered());
}

#[test]
fn a_broken_worker_stream_stops_the_run() {
    for bytes in [vec![], vec![0, 0, 0, 0]] {
        let mut rig = rig();
        rig.worker.write_all(&bytes).unwrap();
        rig.worker.shutdown(std::net::Shutdown::Both).unwrap();
        assert!(matches!(
            rig.entry.tick(),
            Err(TransportError::NodeFailed { kind, .. }) if kind.is_fatal()
        ));
        assert!(rig.shutdown.is_requested());
        assert!(!rig.any_delivered());
    }
}

#[test]
fn the_worker_starts_isolated_and_writes_no_bytecode() {
    let cmd = worker::command("py", &[("--cells", "cells.json")], true, "");
    let args: Vec<_> = cmd.get_args().map(|a| a.to_str().unwrap()).collect();
    let script = "nodes/libero_world/worker/world.py";
    assert_eq!(
        cmd.get_envs()
            .find(|(key, _)| *key == "PYTHONDONTWRITEBYTECODE")
            .and_then(|(_, value)| value)
            .and_then(|value| value.to_str()),
        Some("1")
    );
    assert_eq!(
        args,
        ["-B", "-I", script, "--cells", "cells.json", "--depth"]
    );
}

#[test]
fn rgb_only_frames_deliver_both_cameras_without_depth() {
    let mut rig = rig();
    let frames = [
        hello(),
        framed(b'I', &[&T_1_2S[..], &[0, 9, 0, 0, 0], &png(7)].concat()),
        framed(b'I', &[&T_1_2S[..], &[1, 9, 0, 0, 0], &png(8)].concat()),
    ];
    rig.worker.write_all(&frames.concat()).unwrap();
    rig.entry.tick().unwrap();
    assert_eq!(
        camera(&mut rig.outputs[1]),
        Some((
            header(1, 200_000_000, "agentview"),
            "png".to_owned(),
            png(7)
        ))
    );
    assert_eq!(
        camera(&mut rig.outputs[2]),
        Some((header(1, 200_000_000, "wrist"), "png".to_owned(), png(8)))
    );
    assert!(!rig.any_delivered());
}

#[test]
fn depth_setting_overrides_the_param_and_disabled_depth_is_not_delivered() {
    for value in ["1", "true"] {
        assert!(worker::depth_enabled(value, false));
    }
    for value in ["0", "false"] {
        assert!(!worker::depth_enabled(value, true));
    }
    assert!(worker::depth_enabled("", true));
    assert!(!worker::depth_enabled("invalid", false));

    let mut rig = rig();
    rig.entry.inner.depth_enabled = false;
    rig.worker
        .write_all(&[hello(), image(T_1_2S, 0, 7, 0x77)].concat())
        .unwrap();
    rig.entry.tick().unwrap();
    assert!(camera(&mut rig.outputs[1]).is_some());
    assert!(!rig.any_delivered());
}
