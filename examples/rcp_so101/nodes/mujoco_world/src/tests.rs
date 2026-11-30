//! Oracle tests: every expected byte is written by hand from the layouts in
//! `proto.rs`; `worker/test_wire.py` checks the Python side against the same
//! vectors. The link tests run the node's real socket code against a fake
//! worker: the test thread holding the other end of a `UnixStream::pair()`.

use std::io::{ErrorKind, Read, Write};
use std::os::unix::net::UnixStream;
use std::sync::Arc;

use super::*;
use crate::proto::{ProtoError, Refusal};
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
        image(T_10MS, 0, 1, 0x11),
        image(T_20MS, 1, 2, 0x22),
    ]
    .concat();
    buf.extend([truth, joints(T_20MS), image(T_20MS, 0, 3, 0x33)].concat());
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

/// `hello()` followed by one frame.
fn after_hello(kind: u8, body: &[u8]) -> Vec<u8> {
    [hello(), framed(kind, body)].concat()
}

#[test]
fn every_broken_frame_is_refused() {
    use ProtoError as E;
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
    use Refusal as R;
    let joints = ["a".to_owned(), "bc".to_owned(), "d".to_owned()];
    let before = [None, Some(9.0), None];
    let not_utf8 = [&1u32.to_le_bytes()[..], &1u32.to_le_bytes(), &[0xff]].concat();
    let cases = [
        (names(&["d", "a"]), vec![0.5, -1.0], Ok(())),
        (names(&[]), vec![], Ok(())),
        (names(&["x"]), vec![0.5], Err(R::UnknownJoint("x".into()))),
        (
            names(&["a", "a"]),
            vec![0.5, 0.5],
            Err(R::DuplicateJoint("a".into())),
        ),
        (
            names(&["a", "d"]),
            vec![0.5, f64::NAN],
            Err(R::NonFinite("d".into())),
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
        let got = proto::apply_target(&joints, &name_field, &positions, &mut pending);
        assert_eq!(got, expected, "{positions:?}");
        let set = got.is_ok() && !positions.is_empty();
        let after = if set {
            [Some(-1.0), Some(9.0), Some(0.5)]
        } else {
            before
        };
        assert_eq!(pending, after, "{positions:?}");
    }
}

/// A link and the fake worker's end of its socket, with the hello sent and read.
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
fn a_setpoint_frame_that_would_block_goes_out_whole_once_the_worker_reads() {
    let (mut link, mut worker) = linked();
    let mut filler = 0;
    for chunk in [4096, 1] {
        while let Ok(n) = link.sock.write(&vec![0xaa; chunk]) {
            filler += n;
        }
    }
    target(&mut link, &["a"], &[0.5]);
    assert!(!tick(&mut link).unwrap());
    assert!(link.out_sent < link.out_len);
    assert_eq!(link.stalled.total_failures(), 1);
    target(&mut link, &["bc"], &[-1.0]); // waits behind the stalled frame
    assert_eq!(read_exactly(&mut worker, filler), vec![0xaa; filler]);
    for _ in 0..2 {
        assert!(!tick(&mut link).unwrap());
    }
    assert_eq!(
        read_exactly(&mut worker, 15),
        [&[0x0b, 0, 0, 0, b'S', 1, 0][..], &F_0_5].concat()
    );
    assert_eq!(
        read_exactly(&mut worker, 15),
        [&[0x0b, 0, 0, 0, b'S', 1, 1][..], &F_NEG_1].concat()
    );
}

/// A writer that takes `room` more bytes, then would block.
struct Trickle {
    room: usize,
    got: Vec<u8>,
}

impl Write for Trickle {
    fn write(&mut self, buf: &[u8]) -> std::io::Result<usize> {
        let n = buf.len().min(self.room).min(4);
        if n == 0 {
            return Err(ErrorKind::WouldBlock.into());
        }
        self.room -= n;
        self.got.extend_from_slice(&buf[..n]);
        Ok(n)
    }

    fn flush(&mut self) -> std::io::Result<()> {
        Ok(())
    }
}

#[test]
fn a_partial_write_continues_where_it_stopped() {
    let frame: Vec<u8> = (0..15).collect();
    let mut w = Trickle {
        room: 6,
        got: vec![],
    };
    assert_eq!(write_some(&mut w, &frame).unwrap(), 6);
    w.room = 100;
    assert_eq!(write_some(&mut w, &frame[6..]).unwrap(), 9);
    assert_eq!(w.got, frame);
}

#[test]
fn a_bye_stops_the_run_and_end_of_file_without_one_is_fatal() {
    let (mut link, mut worker) = linked();
    worker.write_all(&framed(b'B', &[])).unwrap();
    assert!(tick(&mut link).unwrap());
    assert!(link.closing);

    let (mut link, worker) = linked();
    drop(worker);
    assert!(matches!(tick(&mut link), Err(NodeError::Fatal(_))));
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
    "front",
    "wrist",
    "front_depth",
    "wrist_depth",
    "truth",
];

/// A node entry whose worker is the test thread: the link `external_source()`
/// would make, on one end of a socket pair. One subscriber per output, in
/// `OUTPUTS` order, and the run's shutdown signal.
struct Rig {
    entry: MujocoWorldEntry,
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
    let mut entry = MujocoWorldEntry::new();
    entry.init(ctx).unwrap();
    let (ours, worker) = UnixStream::pair().unwrap();
    ours.set_nonblocking(true).unwrap();
    entry.inner.link = Some(Link::new(ours));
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
        Some((header(1, 400_000_000, "front"), "png".to_owned(), png(9)))
    );
    assert_eq!(
        camera(wrist),
        Some((header(1, 200_000_000, "wrist"), "png".to_owned(), png(7)))
    );
    assert_eq!(
        camera(front_depth),
        Some((
            header(1, 400_000_000, "front"),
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
        Some((header(1, 200_000_000, "front"), "png".to_owned(), png(7)))
    );
    assert_eq!(
        camera(&mut rig.outputs[3]),
        Some((
            header(1, 200_000_000, "front"),
            "16UC1; png compressed".to_owned(),
            png(0x77)
        ))
    );
    assert!(!rig.any_delivered());
}

#[test]
fn a_depth_payload_above_its_loan_budget_delivers_neither_image() {
    let mut rig = rig();
    let pair = framed(
        b'I',
        &[&T_1_2S[..], &[0, 9, 0, 0, 0], &png(7), &PNG_SIG, &[0; 4096]].concat(),
    );
    rig.worker.write_all(&[hello(), pair].concat()).unwrap();
    assert!(rig.entry.tick().is_err());
    assert!(!rig.any_delivered());
    assert!(!rig.shutdown.is_requested());
    rig.worker.write_all(&image(T_1_4S, 0, 9, 0x99)).unwrap();
    rig.entry.tick().unwrap();
    assert!(camera(&mut rig.outputs[1]).is_some());
    assert!(camera(&mut rig.outputs[3]).is_some());
}

#[test]
fn a_worker_that_ends_stops_the_run_and_only_a_bye_is_not_an_error() {
    // (the worker's last bytes, the tick fails fatally)
    let cases = [
        (framed(b'B', &[]), false),
        (vec![], true),           // end of input without a bye
        (vec![0, 0, 0, 0], true), // a frame that breaks the protocol
        (
            framed(
                b'I',
                &[&T_1_2S[..], &[0, 9, 0, 0, 0], &png(7), b"GIF89a"].concat(),
            ),
            true,
        ),
    ];
    for (last, fatal) in cases {
        let mut rig = rig();
        rig.worker
            .write_all(&[hello(), last.clone()].concat())
            .unwrap();
        if last.is_empty() {
            rig.worker.shutdown(std::net::Shutdown::Both).unwrap();
        }
        let result = rig.entry.tick();
        let failed_fatally = matches!(
            &result,
            Err(TransportError::NodeFailed { kind, .. }) if kind.is_fatal()
        );
        assert_eq!(result.is_ok(), !fatal, "{last:?}: {result:?}");
        assert_eq!(failed_fatally, fatal, "{last:?}: {result:?}");
        assert!(rig.shutdown.is_requested(), "{last:?}");
        assert!(!rig.any_delivered(), "{last:?}");
        rig.entry.shutdown().unwrap();
    }
}

#[test]
fn a_node_without_a_worker_publishes_nothing_and_starts_nothing() {
    let dir = std::env::temp_dir().join(format!("mujoco_world_resim_{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let (marker, python) = (dir.join("started"), dir.join("python"));
    std::fs::write(
        &python,
        format!("#!/bin/sh\ntouch '{}'\n", marker.display()),
    )
    .unwrap();
    std::fs::set_permissions(&python, std::os::unix::fs::PermissionsExt::from_mode(0o755)).unwrap();
    let transport = TestTransport::with_buffer_size(4);
    let outputs = OUTPUTS;
    let publisher =
        |o: &str| AnyPublisher::Ipc(transport.publisher(o, MaxSliceLen::const_new(4096), 0));
    let publishers = outputs
        .iter()
        .map(|o| (o.to_string(), publisher(o)))
        .collect();
    let mut subscribers = outputs.map(|o| transport.subscriber(o));
    let input = AnySubscriber::Ipc(transport.subscriber("joint_target"));
    let env = [(worker::PYTHON_ENV.to_owned(), python.display().to_string())];
    let mut entry = MujocoWorldEntry::new();
    let ctx = NodeContext::with_runtime_env(
        publishers,
        [("joint_target".to_owned(), input)].into_iter().collect(),
        Arc::new(cerulion_core::RealClock),
        ShutdownSignal::new(),
        Arc::new(env.into_iter().collect()),
    );
    entry.init(ctx).unwrap();
    for _ in 0..3 {
        entry.tick().unwrap();
    }
    for sub in &mut subscribers {
        assert_eq!(sub.try_view_raw(|b| b.len()).unwrap(), None);
    }
    entry.shutdown().unwrap();
    assert!(!marker.exists());
    std::fs::remove_dir_all(&dir).unwrap();
}

#[test]
fn the_worker_starts_isolated_and_writes_no_bytecode() {
    let cmd = worker::command("py", &[("--scene", "s.xml")], true, "");
    let args: Vec<_> = cmd.get_args().map(|a| a.to_str().unwrap()).collect();
    let script = "nodes/mujoco_world/worker/world.py";
    assert_eq!(args, ["-B", "-I", script, "--scene", "s.xml", "--headless"]);
}

#[test]
fn the_graph_scene_and_lock_agree_with_the_node() {
    // The public surface has no graph reader; the runtime's parser reads it.
    let yaml = include_str!("../../../graphs/sim.yaml");
    let graph = cerulion_core::graph::parse_graph_raw(yaml).unwrap();
    let node = (graph.nodes.iter())
        .find(|n| n.id == NODE)
        .expect("the World node");
    assert_eq!((node.id.as_str(), node.node_type.as_str()), (NODE, NODE));
    let ports: Vec<_> = (node.outputs.iter())
        .map(|o| {
            format!(
                "{} {} {}",
                o.name,
                o.schema,
                o.topic.as_deref().unwrap_or("")
            )
        })
        .chain(
            node.inputs
                .iter()
                .map(|i| format!("{} {}", i.name, i.source)),
        )
        .collect();
    assert_eq!(
        ports,
        [
            "joint_state sensor_msgs/JointState /so101/world/joint_state",
            "front sensor_msgs/CompressedImage /so101/cameras/front",
            "wrist sensor_msgs/CompressedImage /so101/cameras/wrist",
            "front_depth sensor_msgs/CompressedImage /so101/cameras/front/depth",
            "wrist_depth sensor_msgs/CompressedImage /so101/cameras/wrist/depth",
            "truth std_msgs/String /world/truth",
            "joint_target /so101/world/joint_target",
        ]
    );
    for output in &node.outputs[1..5] {
        assert_eq!(output.max_slice_len, Some(4_194_304), "{}", output.name);
    }
    let params: Vec<_> = ["scene", "urdf", "front_camera", "wrist_camera"]
        .map(|k| format!("{:?}", node.params[k]))
        .into();
    let expected = ["scene/kitchen.xml", "body/robot.urdf", "front", "wrist_cam"];
    assert_eq!(params, expected.map(|v| format!("Str({v:?})")));
    let scene = include_str!("../../../scene/kitchen.xml");
    assert!(scene.contains(r#"<camera name="front""#));
    let menagerie = "robotstudio_so101/so101.xml";
    assert!(scene.contains(&format!(
        r#"<include file="../assets/mujoco_menagerie/{menagerie}"/>"#
    )));
    // `wrist_cam` is the Menagerie model's own camera, in the file the lock pins.
    let lock: serde_json::Value =
        serde_json::from_str(include_str!("../../../assets.lock")).unwrap();
    assert!(lock["sources"][0]["files"][menagerie].is_string());
}
