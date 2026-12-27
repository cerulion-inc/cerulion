#![cfg(unix)]

use std::ffi::CString;
use std::fs::{self, File};

use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::ptr::null_mut;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::time::{Duration, Instant};

use cerulion_core::testing::IsolatedRoot;
use rmw_cerulion::ffi::{self, RMW_RET_OK, RMW_RET_TIMEOUT};
use rmw_cerulion::*;
use serde_json::Value;
use serial_test::serial;

const CASE: &str = "CER_RMW_EDIT_XPROC";
const RECORD: &str = "CERULION_RMW_DELIVERY_LOG";
const REPLAY: &str = "CERULION_RMW_REPLAY";
const MODE: &str = "CERULION_RMW_REPLAY_MODE";
const INPUT_BAG: &str = "CERULION_RMW_REPLAY_INPUT_BAG";
const RECORD_OUT: &str = "CERULION_RMW_REPLAY_RECORD_OUT";
static INTERRUPTED: AtomicBool = AtomicBool::new(false);

extern "C" fn on_sigint(_: libc::c_int) {
    INTERRUPTED.store(true, Ordering::Relaxed);
}

struct Run(Child);

impl Drop for Run {
    fn drop(&mut self) {
        if self.0.try_wait().is_ok_and(|s| s.is_none()) {
            let _ = self.0.kill();
        }
        let _ = self.0.wait();
    }
}

struct Fixture {
    path: PathBuf,
    _root: IsolatedRoot,
    count: AtomicU32,
}

impl Fixture {
    fn new() -> Self {
        static NEXT: AtomicU32 = AtomicU32::new(0);
        let path = std::env::temp_dir().join(format!(
            "rmw-edit-{}-{}",
            std::process::id(),
            NEXT.fetch_add(1, Ordering::Relaxed)
        ));
        fs::create_dir(&path).unwrap();
        let root = IsolatedRoot::mint("red");
        fs::create_dir(path.join("config")).unwrap();
        fs::write(
            path.join("config/iceoryx2.toml"),
            format!(
                "[global]\nroot-path = {:?}\nprefix = {:?}\n",
                root.root, root.prefix
            ),
        )
        .unwrap();
        Self {
            path,
            _root: root,
            count: AtomicU32::new(0),
        }
    }

    fn run(&self, case: &str, env: &[(&str, &Path)]) {
        let i = self.count.fetch_add(1, Ordering::Relaxed);
        let stdout = self.path.join(format!("child-{i}.out"));
        let stderr = self.path.join(format!("child-{i}.err"));
        let argv = if case.starts_with("record") {
            "--test-threads=1"
        } else {
            "--test-threads=2"
        };
        let mut cmd = Command::new(std::env::current_exe().unwrap());
        cmd.args([
            "--exact",
            "child_rmw_process",
            "--ignored",
            "--nocapture",
            argv,
        ])
        .current_dir(&self.path)
        .env(CASE, case)
        .env_remove(RECORD)
        .env_remove(REPLAY)
        .env_remove(MODE)
        .env_remove(INPUT_BAG)
        .env_remove(RECORD_OUT)
        .stdout(Stdio::from(File::create(&stdout).unwrap()))
        .stderr(Stdio::from(File::create(&stderr).unwrap()));
        cmd.envs(env.iter().copied());
        let mut child = Run(cmd.spawn().unwrap());
        let deadline = Instant::now() + Duration::from_secs(12);
        loop {
            let status = child.0.try_wait().unwrap();
            if status.is_some_and(|s| s.success()) {
                break;
            }
            assert!(
                status.is_none() && Instant::now() < deadline,
                "{case}: {status:?}\nstdout:\n{}\nstderr:\n{}",
                fs::read_to_string(stdout).unwrap(),
                fs::read_to_string(stderr).unwrap()
            );
            std::thread::sleep(Duration::from_millis(5));
        }
    }

    fn record(&self, case: &str) -> PathBuf {
        let dir = self.path.join("logs");
        self.run(case, &[(RECORD, &dir)]);
        let logs: Vec<_> = fs::read_dir(dir)
            .unwrap()
            .map(|entry| entry.unwrap().path())
            .filter(|path| path.as_os_str().as_encoded_bytes().ends_with(b".rdl.mcap"))
            .collect();
        assert_eq!(logs.len(), 1);
        logs.into_iter().next().unwrap()
    }
}

impl Drop for Fixture {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.path);
    }
}

fn append(path: &Path, suffix: &str) -> PathBuf {
    let mut name = path.as_os_str().to_os_string();
    name.push(suffix);
    name.into()
}

fn report(log: &Path) -> Value {
    assert!(!append(log, ".verdict.json").exists());
    serde_json::from_reader(File::open(append(log, ".edit.json")).unwrap()).unwrap()
}

fn deviation(report: &Value, kind: &str, name: Option<&str>) -> Value {
    report["deviations"]
        .as_array()
        .unwrap()
        .iter()
        .find(|d| d["kind"] == kind && name.is_none_or(|name| d["name"] == name))
        .unwrap_or_else(|| panic!("missing {kind} {name:?} in {report}"))
        .clone()
}

fn qos() -> ffi::rmw_qos_profile_t {
    ffi::rmw_qos_profile_t {
        history: ffi::RMW_QOS_POLICY_HISTORY_KEEP_LAST,
        depth: 8,
        reliability: ffi::RMW_QOS_POLICY_RELIABILITY_RELIABLE,
        durability: ffi::RMW_QOS_POLICY_DURABILITY_VOLATILE,
        deadline: ffi::rmw_time_t { sec: 0, nsec: 0 },
        lifespan: ffi::rmw_time_t { sec: 0, nsec: 0 },
        liveliness: ffi::RMW_QOS_POLICY_LIVELINESS_AUTOMATIC,
        liveliness_lease_duration: ffi::rmw_time_t { sec: 0, nsec: 0 },
        avoid_ros_namespace_conventions: false,
    }
}

fn ts(name: &'static std::ffi::CStr) -> *const ffi::rosidl_message_type_support_t {
    let member = Box::leak(Box::new(
        ffi::rosidl_typesupport_introspection_c__MessageMember {
            name_: c"value".as_ptr(),
            type_id_: 2,
            offset_: 0,
            ..Default::default()
        },
    ));
    let metadata = Box::leak(Box::new(
        ffi::rosidl_typesupport_introspection_c__MessageMembers {
            message_namespace_: c"rmw_edit__msg".as_ptr(),
            message_name_: name.as_ptr(),
            member_count_: 1,
            size_of_: 8,
            members_: member,
            ..Default::default()
        },
    ));
    Box::leak(Box::new(ffi::rosidl_message_type_support_t {
        typesupport_identifier: c"rosidl_typesupport_introspection_c".as_ptr(),
        data: std::ptr::from_ref(metadata).cast(),
        ..Default::default()
    }))
}

type Node = *mut ffi::rmw_node_t;
type Sub = *mut ffi::rmw_subscription_t;
type Pub = *mut ffi::rmw_publisher_t;
type Guard = *const ffi::rmw_guard_condition_t;

struct Rmw {
    options: Box<ffi::rmw_init_options_t>,
    context: Box<ffi::rmw_context_t>,
    wait_set: *mut ffi::rmw_wait_set_t,
    point: *const ffi::rosidl_message_type_support_t,
}

impl Rmw {
    unsafe fn start() -> Self {
        let mut options = Box::new(std::mem::zeroed());
        let mut context = Box::new(std::mem::zeroed());
        assert_eq!(
            rmw_init_options_init(&mut *options, std::mem::zeroed()),
            RMW_RET_OK
        );
        assert_eq!(rmw_init(&*options, &mut *context), RMW_RET_OK);
        let wait_set = rmw_create_wait_set(&mut *context, 32);
        assert!(!wait_set.is_null());
        Self {
            options,
            context,
            wait_set,
            point: ts(c"Point"),
        }
    }

    unsafe fn finish(mut self) {
        assert_eq!(rmw_destroy_wait_set(self.wait_set), RMW_RET_OK);
        assert_eq!(rmw_shutdown(&mut *self.context), RMW_RET_OK);
        assert_eq!(rmw_context_fini(&mut *self.context), RMW_RET_OK);
        assert_eq!(rmw_init_options_fini(&mut *self.options), RMW_RET_OK);
    }

    unsafe fn node(&mut self, name: &str, ns: &std::ffi::CStr) -> Node {
        let node = rmw_create_node(
            &mut *self.context,
            CString::new(name).unwrap().as_ptr(),
            ns.as_ptr(),
        );
        assert!(!node.is_null(), "create node {name}");
        node
    }

    unsafe fn guard(&mut self) -> Guard {
        let g = rmw_create_guard_condition(&mut *self.context);
        assert!(!g.is_null());
        g
    }

    unsafe fn sub(&self, node: Node, topic: &std::ffi::CStr) -> Sub {
        let p = rmw_create_subscription(
            node,
            self.point,
            topic.as_ptr(),
            &qos(),
            &std::mem::zeroed(),
        );
        assert!(!p.is_null(), "create subscription {topic:?}");
        p
    }

    unsafe fn publisher(&self, node: Node, topic: &std::ffi::CStr) -> Pub {
        let p = rmw_create_publisher(
            node,
            self.point,
            topic.as_ptr(),
            &qos(),
            &std::mem::zeroed(),
        );
        assert!(!p.is_null(), "create publisher {topic:?}");
        p
    }

    unsafe fn wait(&self, subs: &[Sub], guards: &[Guard]) -> (Vec<bool>, Vec<bool>) {
        let mut sub = subs.iter().map(|p| (**p).data).collect::<Vec<_>>();
        let mut guard = guards.iter().map(|p| (**p).data).collect::<Vec<_>>();
        let mut subscriptions = ffi::rmw_subscriptions_t {
            subscriber_count: sub.len(),
            subscribers: sub.as_mut_ptr(),
        };
        let mut guards = ffi::rmw_guard_conditions_t {
            guard_condition_count: guard.len(),
            guard_conditions: guard.as_mut_ptr(),
        };
        let timeout = ffi::rmw_time_t {
            sec: 0,
            nsec: 250_000_000,
        };
        let ret = rmw_wait(
            &mut subscriptions,
            &mut guards,
            null_mut(),
            null_mut(),
            null_mut(),
            self.wait_set,
            &timeout,
        );
        assert!(
            ret == RMW_RET_OK || ret == RMW_RET_TIMEOUT,
            "wait returned {ret}"
        );
        (
            sub.into_iter().map(|p| !p.is_null()).collect(),
            guard.into_iter().map(|p| !p.is_null()).collect(),
        )
    }
}

unsafe fn publish(p: Pub, val: f64) {
    assert_eq!(
        rmw_publish(p, std::ptr::from_ref(&val).cast(), null_mut()),
        RMW_RET_OK
    );
}

unsafe fn take(sub: Sub) -> Option<f64> {
    let mut result = f64::NAN;
    let mut taken = false;
    assert_eq!(
        rmw_take(
            sub,
            std::ptr::from_mut(&mut result).cast(),
            &mut taken,
            null_mut()
        ),
        RMW_RET_OK
    );
    taken.then_some(result)
}

unsafe fn count_pubs(node: Node, topic: &std::ffi::CStr) -> usize {
    let mut count = usize::MAX;
    assert_eq!(
        rmw_count_publishers(node, topic.as_ptr(), &mut count),
        RMW_RET_OK
    );
    count
}

unsafe fn record_topology(rmw: &mut Rmw) {
    let main = rmw.node("main", c"/room");
    let gone = rmw.node("gone", c"/room");
    let source = rmw.node("source", c"/lab");
    let left = rmw.sub(main, c"/left");
    let right = rmw.sub(main, c"/right");
    let removed = rmw.sub(gone, c"/removed");
    let skipped = rmw.sub(main, c"/skipped");
    let a = rmw.publisher(source, c"/left");
    let b = rmw.publisher(source, c"/right");
    let c = rmw.publisher(source, c"/removed");
    let d = rmw.publisher(source, c"/skipped");
    let graph = rmw_node_get_graph_guard_condition(main);
    let g = rmw.guard();
    assert_eq!(rmw_trigger_guard_condition(g), RMW_RET_OK);
    assert_eq!(count_pubs(main, c"/witness"), 0);
    for (p, val) in [(a, 11.0), (b, 21.0), (c, 31.0), (d, 41.0)] {
        publish(p, val);
    }
    assert_eq!(
        rmw.wait(&[left, right, removed, skipped], &[graph, g]),
        (vec![true; 4], vec![true; 2])
    );
    for (s, val) in [
        (left, 11.0),
        (right, 21.0),
        (removed, 31.0),
        (skipped, 41.0),
    ] {
        assert_eq!(take(s), Some(val));
    }
    let witness = rmw.publisher(source, c"/witness");
    assert_eq!(count_pubs(main, c"/witness"), 1);
    publish(a, 12.0);
    assert_eq!(
        rmw.wait(&[left, right, removed, skipped], &[graph, g]),
        (vec![true, false, false, false], vec![true, false])
    );
    assert_eq!(take(left), Some(12.0));
    for (n, s) in [
        (main, left),
        (main, right),
        (gone, removed),
        (main, skipped),
    ] {
        assert_eq!(rmw_destroy_subscription(n, s), RMW_RET_OK);
    }
    for p in [a, b, c, d, witness] {
        assert_eq!(rmw_destroy_publisher(source, p), RMW_RET_OK);
    }
    assert_eq!(rmw_destroy_guard_condition(g.cast_mut()), RMW_RET_OK);
    for n in [main, gone, source] {
        assert_eq!(rmw_destroy_node(n), RMW_RET_OK);
    }
}

unsafe fn edit_topology(rmw: &mut Rmw) {
    let dummy = rmw.guard();
    let source = rmw.node("source", c"/lab");
    let extra = rmw.node("extra", c"/lab");
    let main = rmw.node("main", c"/room");
    let g = rmw.guard();
    let spare = rmw.sub(extra, c"/spare");
    let skipped = rmw.sub(main, c"/skipped");
    let right = rmw.sub(main, c"/right");
    let left = rmw.sub(main, c"/left");
    let graph = rmw_node_get_graph_guard_condition(main);
    let subs = [right, left, spare, skipped];
    let guards = [dummy, graph, g];
    assert_eq!(take(left), None);
    assert_eq!(
        [count_pubs(main, c"/witness"), count_pubs(main, c"/witness")],
        [0, 0]
    );
    assert_eq!(rmw_trigger_guard_condition(g), RMW_RET_OK);
    assert_eq!(
        rmw.wait(&subs, &guards),
        (vec![false; 4], vec![false, true, true])
    );
    // A liveness bound: the loop ends as soon as the barrier clears.
    let deadline = Instant::now() + Duration::from_secs(30);
    loop {
        let (ready, g) = rmw.wait(&subs, &guards);
        assert!(
            !g[0] && !g[2],
            "historical anonymous guard became live: {g:?}"
        );
        if ready[0] {
            assert_eq!(ready, [true, true, false, true]);
            break;
        }
        assert!(
            Instant::now() < deadline,
            "the removed endpoint stalled the start barrier"
        );
    }
    assert_eq!(take(right), Some(21.0));
    assert_eq!(take(left), Some(11.0));
    assert_eq!(take(left), None);
    assert_eq!(take(spare), None);
    assert_eq!(
        [count_pubs(main, c"/witness"), count_pubs(main, c"/witness")],
        [1, 1]
    );
    assert_eq!(
        rmw.wait(&subs, &guards),
        (vec![false, true, false, true], vec![false, true, false])
    );
    assert_eq!(take(left), Some(12.0));
    assert_eq!(
        [count_pubs(main, c"/witness"), count_pubs(main, c"/witness")],
        [1, 1]
    );
    while !INTERRUPTED.load(Ordering::Relaxed) {
        rmw.wait(&subs, &guards);
    }
    for (n, s) in [(main, left), (main, right), (main, skipped), (extra, spare)] {
        assert_eq!(rmw_destroy_subscription(n, s), RMW_RET_OK);
    }
    for g in [dummy, g] {
        assert_eq!(rmw_destroy_guard_condition(g.cast_mut()), RMW_RET_OK);
    }
    for n in [main, extra, source] {
        assert_eq!(rmw_destroy_node(n), RMW_RET_OK);
    }
}

#[test]
#[ignore]
fn child_rmw_process() {
    let Ok(case) = std::env::var(CASE) else {
        return;
    };
    unsafe {
        assert_ne!(
            libc::signal(libc::SIGINT, on_sigint as *const () as libc::sighandler_t),
            libc::SIG_ERR
        );
        if case == "edit-refused-init" {
            let mut options = std::mem::zeroed();
            assert_eq!(
                rmw_init_options_init(&mut options, std::mem::zeroed()),
                RMW_RET_OK
            );
            let mut context = std::mem::zeroed();
            assert_eq!(rmw_init(&options, &mut context), ffi::RMW_RET_ERROR);
            assert_eq!(rmw_init_options_fini(&mut options), RMW_RET_OK);
            return;
        }
        let mut rmw = Rmw::start();
        match case.as_str() {
            "record-topology" => record_topology(&mut rmw),
            "edit-topology" => edit_topology(&mut rmw),
            "record-feed" => record_feed(&mut rmw),
            "edit-feed" => edit_feed(&mut rmw, true),
            "edit-no-feed" => edit_feed(&mut rmw, false),
            "record-rpc" => rpc(&mut rmw, false),
            "edit-rpc" => rpc(&mut rmw, true),
            "record-rpc-no-response" => rpc_no_response(&mut rmw, false),
            "edit-rpc-no-response" => rpc_no_response(&mut rmw, true),
            "record-clock-threads" => clock_threads(&mut rmw, false),
            "edit-clock-threads" => clock_threads(&mut rmw, true),
            "record-two-executors" => two_executors(&mut rmw, false),
            "edit-two-executors" => two_executors(&mut rmw, true),
            "record-two-clocks" => two_clock_nodes(&mut rmw, false),
            "edit-two-clocks" => two_clock_nodes(&mut rmw, true),
            "edit-stop-early" => stop_early(&mut rmw),
            "edit-duplicate" => refuse_live_edit(&mut rmw, true),
            "edit-serialized" => refuse_live_edit(&mut rmw, false),
            _ => panic!("unknown case {case}"),
        }
        rmw.finish();
    }
}

#[test]
#[serial]
fn structural_edits_keep_delivery_order_per_endpoint_and_finish_without_an_external_interrupt() {
    let f = Fixture::new();
    let log = f.record("record-topology");
    f.run(
        "edit-topology",
        &[(REPLAY, &log), (MODE, Path::new("edit"))],
    );
    let r = report(&log);
    assert_eq!(r["status"], "complete");
    deviation(&r, "command_line", None);
    deviation(&r, "node_added", Some("/lab/extra"));
    deviation(&r, "node_missing", Some("/room/gone"));
    deviation(&r, "unfed", Some("/lab/extra sub:/spare"));
    assert_eq!(
        deviation(&r, "entity_missing", Some("/room/gone sub:/removed"))["inputs_dropped"],
        1
    );
    assert_eq!(
        deviation(&r, "inputs_skipped", Some("/room/main sub:/skipped"))["inputs_dropped"],
        1
    );
}

const POINT_HASH: u64 = 0x420b_4e0e_1f35_2bee;

fn point_frame(hash: u64, sequence: u32, stamp: u64, value: f64) -> [u8; 48] {
    let mut bytes = [0; 48];
    bytes[..8].copy_from_slice(&hash.to_le_bytes());
    bytes[8..12].copy_from_slice(&48_u32.to_le_bytes());
    bytes[12..16].copy_from_slice(&8_u32.to_le_bytes());
    bytes[20..24].copy_from_slice(&sequence.to_le_bytes());
    bytes[24..32].copy_from_slice(&stamp.to_le_bytes());
    bytes[40..].copy_from_slice(&value.to_le_bytes());
    bytes
}

fn write_feed(name: &str, rows: &[(&str, u64, u32, u64, f64)]) {
    use cerulion_bag::{BagWriter, BagWriterConfig, ChannelProvisioning, TopicSchema};
    let topics: std::collections::BTreeMap<_, _> = rows
        .iter()
        .map(|&(topic, hash, ..)| {
            (
                topic,
                TopicSchema {
                    topic: topic.into(),
                    schema_name: "rmw_edit/Point".into(),
                    schema_hash: hash,
                    wire_fixed_size: 8,
                },
            )
        })
        .collect();
    let schemas: Vec<_> = topics.into_values().collect();
    let mut conf = BagWriterConfig::default();
    conf.provisioning.insert(
        "/latched".into(),
        ChannelProvisioning {
            latched: Some(true),
            ..Default::default()
        },
    );
    let mut writer = BagWriter::create(name, conf, &schemas).unwrap();
    for &(topic, hash, sequence, stamp, val) in rows {
        writer
            .write_message(
                topic,
                sequence,
                9191,
                8181,
                &[&point_frame(hash, sequence, stamp, val)],
            )
            .unwrap();
    }
    writer.finalize().unwrap();
}

unsafe fn take_stamped(sub: Sub, expected: f64) -> u64 {
    let mut value = f64::NAN;
    let mut taken = false;
    let mut info = std::mem::zeroed();
    assert_eq!(
        rmw_take_with_info(
            sub,
            std::ptr::from_mut(&mut value).cast(),
            &mut taken,
            &mut info,
            null_mut()
        ),
        RMW_RET_OK
    );
    assert!(taken);
    assert_eq!(value, expected);
    u64::try_from(info.source_timestamp).unwrap()
}

unsafe fn record_feed(rmw: &mut Rmw) {
    let node = rmw.node("mixer", c"/");
    let source = rmw.node("source", c"/");
    let clock = rmw.sub(node, c"/clock");
    let input = rmw.publisher(source, c"/clock");
    let output = rmw.publisher(node, c"/out");
    publish(input, 1.0);
    assert_eq!(rmw.wait(&[clock], &[]).0, [true]);
    let first = take_stamped(clock, 1.0);
    publish(output, 11.0);
    publish(output, 99.0);
    publish(input, 2.0);
    assert_eq!(rmw.wait(&[clock], &[]).0, [true]);
    let last = take_stamped(clock, 2.0);
    assert!(last > first + 1);
    let middle = first + (last - first) / 2;
    fs::write("stimuli.txt", format!("{first} {middle} {last}")).unwrap();
    let a = ("/clock", POINT_HASH, 0, first, 1.0);
    let b = ("/clock", POINT_HASH, 1, last, 2.0);
    let added = ("/added", POINT_HASH, 9, middle, 77.0);
    let wrong = ("/wrong", POINT_HASH ^ 1, 0, middle, 66.0);
    let old = ("/latched", POINT_HASH, 0, first - 1, 55.0);
    write_feed("anchored.mcap", &[old, a, added, wrong, b]);
    write_feed("source.mcap", &[old, added, wrong]);
    write_feed("ambiguous.mcap", &[a, a, added, b]);
    write_feed("far.mcap", &[("/added", POINT_HASH, 0, last + 1, 1.0)]);
    let whole = fs::read("anchored.mcap").unwrap();
    fs::write("torn.mcap", &whole[..whole.len() - 8]).unwrap();
    assert_eq!(rmw_destroy_subscription(node, clock), RMW_RET_OK);
    assert_eq!(rmw_destroy_publisher(source, input), RMW_RET_OK);
    assert_eq!(rmw_destroy_publisher(node, output), RMW_RET_OK);
    assert_eq!(rmw_destroy_node(source), RMW_RET_OK);
    assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
}

unsafe fn publish_serialized(p: Pub, hash: u64, val: f64) -> i32 {
    let mut bytes = point_frame(hash, 123, 456, val);
    let mut msg: ffi::rmw_serialized_message_t = std::mem::zeroed();
    msg.buffer = bytes.as_mut_ptr();
    msg.buffer_length = bytes.len();
    msg.buffer_capacity = bytes.len();
    rmw_publish_serialized_message(p, &msg, null_mut())
}

unsafe fn edit_feed(rmw: &mut Rmw, injected: bool) {
    let node = rmw.node("mixer", c"/");
    let clock = rmw.sub(node, c"/clock");
    let added = rmw.sub(node, c"/added");
    let wrong = rmw.sub(node, c"/wrong");
    let out = rmw.publisher(node, c"/out");
    let subs = [clock, added, wrong];
    assert_eq!(count_pubs(node, c"/added"), usize::from(injected));
    assert_eq!(take(added), None);
    assert_eq!(rmw.wait(&subs, &[]).0, [true, false, false]);
    assert_eq!(take(clock), Some(1.0));
    if injected {
        publish(out, 11.0);
        let mut loan = null_mut();
        assert_eq!(
            rmw_borrow_loaned_message(out, rmw.point, &mut loan),
            RMW_RET_OK
        );
        loan.cast::<f64>().write(12.0);
        assert_eq!(
            rmw_publish_loaned_message(out, loan, null_mut()),
            RMW_RET_OK
        );
        assert_eq!(
            publish_serialized(out, POINT_HASH ^ 1, 404.0),
            ffi::RMW_RET_INVALID_ARGUMENT
        );
    }
    assert_eq!(rmw.wait(&subs, &[]).0, [false; 3]);
    let mut latched = null_mut();
    if injected {
        assert_eq!(rmw.wait(&subs, &[]).0, [false, true, false]);
        assert_eq!(take(added), Some(77.0));
        assert_eq!(take(added), None);
        assert_eq!(take(wrong), None);
        assert_eq!(publish_serialized(out, POINT_HASH, 13.0), RMW_RET_OK);
        let mut durable = qos();
        durable.durability = ffi::RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL;
        latched = rmw_create_subscription(
            node,
            rmw.point,
            c"/latched".as_ptr(),
            &durable,
            &std::mem::zeroed(),
        );
        assert!(!latched.is_null());
        assert_eq!(take(latched), Some(55.0));
        assert_eq!(take(latched), None);
    }
    assert_eq!(rmw.wait(&subs, &[]).0, [true, false, false]);
    assert_eq!(take(clock), Some(2.0));
    assert_eq!(rmw.wait(&subs, &[]).0, [false; 3]);
    assert!(
        !INTERRUPTED.load(Ordering::Relaxed),
        "last clock tick must get a timer check before shutdown"
    );
    if injected {
        publish(out, 14.0);
    }
    while !INTERRUPTED.load(Ordering::Relaxed) {
        assert_eq!(rmw.wait(&subs, &[]).0, [false; 3]);
        assert_eq!(
            take(clock),
            None,
            "companion data reached a recorded subscription"
        );
    }
    for sub in subs
        .into_iter()
        .chain((!latched.is_null()).then_some(latched))
    {
        assert_eq!(rmw_destroy_subscription(node, sub), RMW_RET_OK);
    }
    assert_eq!(rmw_destroy_publisher(node, out), RMW_RET_OK);
    assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
}

#[test]
#[serial]
fn companion_frames_align_by_clock_and_output_bags_match_independent_wire_oracles() {
    use cerulion_bag::{BagCompleteness, BagReader};
    let fixture = Fixture::new();
    let log = fixture.record("record-feed");
    let a = fixture.path.join("a.mcap");
    let b = fixture.path.join("b.mcap");
    let input = fixture.path.join("anchored.mcap");
    for out in [&a, &b] {
        fixture.run(
            "edit-feed",
            &[
                (REPLAY, &log),
                (MODE, Path::new("edit")),
                (INPUT_BAG, &input),
                (RECORD_OUT, out),
            ],
        );
        let r = report(&log);
        assert_eq!(r["status"], "complete");
        assert_eq!(r["feed_alignment"], "anchored");
        assert_eq!(
            r["output_bag"],
            serde_json::json!({"status": "finalized", "messages": 4})
        );
        assert_eq!(
            r["publisher_diff"]["/mixer pub:/out"],
            serde_json::json!({"same": 1, "changed": 1, "extra": 2, "missing": 0})
        );
        assert_eq!(r["publisher_diff"]["/source pub:/clock"]["missing"], 2);
        deviation(&r, "graph_inferred", Some("/added"));
        assert_eq!(
            deviation(&r, "feed_refused", Some("/mixer sub:/wrong"))["refusal"]["cause"],
            "schema_mismatch"
        );
    }
    let raw = fs::read_to_string(fixture.path.join("stimuli.txt")).unwrap();
    let stamps: Vec<u64> = raw.split_whitespace().map(|s| s.parse().unwrap()).collect();
    let reader = BagReader::open(&a).unwrap();
    let channels = reader.channels().unwrap();
    let channel = channels.iter().find(|c| c.topic == "/out").unwrap();
    assert_eq!(channel.schema_name, "rmw_edit/Point");
    let schema = channel.descriptor.as_ref().unwrap();
    assert_eq!(
        (schema.schema_hash, schema.wire_fixed_size),
        (POINT_HASH, 8)
    );
    let (frames, ending) = reader.recover_messages().unwrap();
    assert!(matches!(ending, BagCompleteness::Finalized));
    assert_eq!(frames.len(), 4);
    for (msg, (seq, stamp, val)) in frames.iter().zip([
        (0, stamps[0], 11.0),
        (1, stamps[0], 12.0),
        (2, stamps[1], 13.0),
        (3, stamps[2], 14.0),
    ]) {
        assert_eq!(msg.topic, "/out");
        assert_eq!(
            (msg.sequence, msg.log_time, msg.publish_time),
            (seq, stamp, stamp)
        );
        assert_eq!(msg.data, point_frame(POINT_HASH, seq, stamp, val));
    }
    assert_eq!(fs::read(a).unwrap(), fs::read(b).unwrap());
}

#[test]
#[serial]
fn companion_fallback_uses_an_overlapping_source_hull_and_rejects_unusable_bags() {
    let fixture = Fixture::new();
    let log = fixture.record("record-feed");
    let mode = Path::new("edit");
    let source = fixture.path.join("source.mcap");
    fixture.run(
        "edit-feed",
        &[(REPLAY, &log), (MODE, mode), (INPUT_BAG, &source)],
    );
    assert_eq!(report(&log)["feed_alignment"], "source_stamp");
    let legacy = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../cerulion_bag/tests/fixtures/legacy_v1_six_message_roundtrip.mcap");
    fs::copy(legacy, fixture.path.join("legacy.mcap")).unwrap();
    for (file, reason) in [
        ("legacy.mcap", "legacy_header"),
        ("ambiguous.mcap", "ambiguous_anchors"),
        ("far.mcap", "no_overlap"),
        ("torn.mcap", "unfinalized"),
        ("absent.mcap", "unreadable"),
    ] {
        fixture.run(
            "edit-no-feed",
            &[
                (REPLAY, &log),
                (MODE, mode),
                (INPUT_BAG, &fixture.path.join(file)),
            ],
        );
        let r = report(&log);
        assert_eq!(r["status"], "complete");
        assert!(r["feed_alignment"].is_null());
        assert_eq!(
            deviation(&r, "feed_refused", Some("companion bag"))["refusal"]["cause"],
            reason
        );
    }
}

#[test]
#[serial]
fn record_out_refuses_existing_files_and_input_aliases_without_writing_to_them() {
    let fixture = Fixture::new();
    let log = fixture.record("record-feed");
    let input = fixture.path.join("anchored.mcap");
    let existing = fixture.path.join("existing.mcap");
    fs::write(&existing, b"do not replace").unwrap();
    let link = fixture.path.join("input-link.mcap");
    fs::hard_link(&input, &link).unwrap();
    for target in [&log, &input, &link, &existing] {
        let original = fs::read(target).unwrap();
        fixture.run(
            "edit-refused-init",
            &[
                (REPLAY, &log),
                (MODE, Path::new("edit")),
                (INPUT_BAG, &input),
                (RECORD_OUT, target),
            ],
        );
        let r = report(&log);
        assert_eq!(r["status"], "refused");
        let why = r["reason"].as_str().unwrap();
        assert!(
            why.contains(if target == &existing {
                "cannot create output bag"
            } else {
                "aliases an input file"
            }),
            "{why}"
        );
        assert_eq!(fs::read(target).unwrap(), original);
    }
}

fn service_ts() -> *const ffi::rosidl_service_type_support_t {
    let request = ts(c"Add_Request");
    let response = ts(c"Add_Response");
    let members = Box::leak(Box::new(
        ffi::rosidl_typesupport_introspection_c__ServiceMembers {
            service_namespace_: c"rmw_edit__srv".as_ptr(),
            service_name_: c"Add".as_ptr(),
            request_members_: unsafe { (*request).data.cast() },
            response_members_: unsafe { (*response).data.cast() },
            ..Default::default()
        },
    ));
    Box::leak(Box::new(ffi::rosidl_service_type_support_t {
        typesupport_identifier: c"rosidl_typesupport_introspection_c".as_ptr(),
        data: std::ptr::from_ref(members).cast(),
        ..Default::default()
    }))
}

unsafe fn send(client: *const ffi::rmw_client_t, value: f64) -> i64 {
    let mut seq = -1;
    assert_eq!(
        rmw_send_request(client, std::ptr::from_ref(&value).cast(), &mut seq),
        RMW_RET_OK
    );
    seq
}

unsafe fn response(client: *const ffi::rmw_client_t) -> Option<(i64, f64)> {
    let mut header: ffi::rmw_service_info_t = std::mem::zeroed();
    let mut value = f64::NAN;
    let mut taken = false;
    assert_eq!(
        rmw_take_response(
            client,
            &mut header,
            std::ptr::from_mut(&mut value).cast(),
            &mut taken
        ),
        RMW_RET_OK
    );
    taken.then_some((header.request_id.sequence_number, value))
}

unsafe fn reply(service: *const ffi::rmw_service_t, want: f64, seq: i64) {
    let mut header: ffi::rmw_service_info_t = std::mem::zeroed();
    let mut value = f64::NAN;
    let mut taken = false;
    assert_eq!(
        rmw_take_request(
            service,
            &mut header,
            std::ptr::from_mut(&mut value).cast(),
            &mut taken
        ),
        RMW_RET_OK
    );
    assert!(taken);
    assert_eq!((header.request_id.sequence_number, value), (seq, want));
    assert_eq!(
        rmw_send_response(
            service,
            &mut header.request_id,
            std::ptr::from_mut(&mut (value + 10.0)).cast()
        ),
        RMW_RET_OK
    );
}

unsafe fn wait_rpc(
    rmw: &Rmw,
    service: *mut ffi::rmw_service_t,
    client: *mut ffi::rmw_client_t,
) -> (bool, bool) {
    let mut service = (*service).data;
    let mut client = (*client).data;
    let mut services = ffi::rmw_services_t {
        service_count: 1,
        services: &mut service,
    };
    let mut clients = ffi::rmw_clients_t {
        client_count: 1,
        clients: &mut client,
    };
    let timeout = ffi::rmw_time_t {
        sec: 0,
        nsec: 250_000_000,
    };
    let ret = rmw_wait(
        null_mut(),
        null_mut(),
        &mut services,
        &mut clients,
        null_mut(),
        rmw.wait_set,
        &timeout,
    );
    assert!(
        ret == RMW_RET_OK || ret == RMW_RET_TIMEOUT,
        "RPC wait returned {ret}"
    );
    (!service.is_null(), !client.is_null())
}

unsafe fn rpc(rmw: &mut Rmw, editing: bool) {
    let node = rmw.node("rpc", c"/cell");
    let ts = service_ts();
    let service = rmw_create_service(node, ts, c"/sum".as_ptr(), &qos());
    let client = rmw_create_client(node, ts, c"/sum".as_ptr(), &qos());
    assert!(!service.is_null() && !client.is_null());
    if editing {
        let new = rmw.node("early", c"/cell");
        let added = rmw_create_client(new, ts, c"/sum".as_ptr(), &qos());
        assert!(!added.is_null());
        assert_eq!(send(added, 5.0), 1);
        assert_eq!(send(client, 99.0), 1);
        assert_eq!(send(client, 8.0), 2);
        assert_eq!(response(client), None);
        assert_eq!(wait_rpc(rmw, service, client), (true, false));
        reply(service, 5.0, 1);
        assert_eq!(wait_rpc(rmw, service, client), (true, false));
        reply(service, 8.0, 2);
        assert_eq!(wait_rpc(rmw, service, client), (false, true));
        assert_eq!(response(client), Some((2, 18.0)));
        assert_eq!(response(client), None);
        assert_eq!(response(added), None);
        while !INTERRUPTED.load(Ordering::Relaxed) {
            assert_eq!(wait_rpc(rmw, service, client), (false, false));
        }
        assert_eq!(rmw_destroy_client(new, added), RMW_RET_OK);
        assert_eq!(rmw_destroy_node(new), RMW_RET_OK);
    } else {
        for (seq, value) in [(1, 5.0), (2, 8.0)] {
            assert_eq!(send(client, value), seq);
            assert_eq!(wait_rpc(rmw, service, client), (true, false));
            reply(service, value, seq);
            assert_eq!(wait_rpc(rmw, service, client), (false, true));
            assert_eq!(response(client), Some((seq, value + 10.0)));
        }
    }
    assert_eq!(rmw_destroy_client(node, client), RMW_RET_OK);
    assert_eq!(rmw_destroy_service(node, service), RMW_RET_OK);
    assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
}

#[test]
#[serial]
fn rpc_responses_require_a_matching_live_request_and_capture_the_rpc_envelope() {
    let fixture = Fixture::new();
    let log = fixture.record("record-rpc");
    let out = fixture.path.join("rpc.mcap");
    let repeated = fixture.path.join("repeated.mcap");
    for bag in [&out, &repeated] {
        fixture.run(
            "edit-rpc",
            &[(REPLAY, &log), (MODE, Path::new("edit")), (RECORD_OUT, bag)],
        );
        let r = report(&log);
        assert_eq!(r["status"], "complete");
        assert_eq!(r["output_bag"]["messages"], 5);
        assert_eq!(
            deviation(&r, "request_unanswered", Some("/cell/rpc cli:/sum"))["sequence"],
            1
        );
        assert_eq!(
            deviation(&r, "request_unanswered", Some("/cell/early cli:/sum"))["sequence"],
            1
        );
    }
    assert_eq!(fs::read(&out).unwrap(), fs::read(&repeated).unwrap());
    let reader = cerulion_bag::BagReader::open(out).unwrap();
    let channel_hashes: std::collections::BTreeMap<String, u64> = reader
        .channels()
        .unwrap()
        .into_iter()
        .map(|c| (c.topic, c.descriptor.unwrap().schema_hash))
        .collect();
    let (frames, ending) = reader.recover_messages().unwrap();
    assert!(matches!(ending, cerulion_bag::BagCompleteness::Finalized));
    assert_eq!(frames.len(), 5);
    let expected_early_guid =
        cerulion_core::transport::service::derive_client_guid("/cell/early", "/sum", 0);
    let expected_rpc_guid =
        cerulion_core::transport::service::derive_client_guid("/cell/rpc", "/sum", 0);
    assert_ne!(expected_early_guid, expected_rpc_guid);
    let hex: String = expected_rpc_guid
        .iter()
        .map(|b| format!("{b:02x}"))
        .collect();
    for (i, (message, (sequence, value))) in frames
        .iter()
        .zip([(1_i64, 5.0_f64), (1, 99.0), (2, 8.0), (1, 15.0), (2, 18.0)])
        .enumerate()
    {
        let topic = if i < 3 {
            "svc/sum/request".to_string()
        } else {
            format!("svc/sum/reply/{hex}")
        };
        let header = cerulion_core::wire::WireHeader::read_from_buf(&message.data)
            .expect("valid 40-byte wire header");
        assert_ne!(header.schema_hash, 0);
        assert_eq!(header.schema_hash, channel_hashes[&topic]);
        assert_eq!(header.total_size, 72);
        assert_eq!(header.timestamp_ns, 0);
        assert_eq!(message.topic, topic);
        assert_eq!(message.data.len(), 72);
        let want_guid = if i == 0 {
            &expected_early_guid
        } else {
            &expected_rpc_guid
        };
        assert_eq!(&message.data[40..56], want_guid);
        assert_eq!(&message.data[56..64], &sequence.to_le_bytes());
        assert_eq!(&message.data[64..72], &value.to_le_bytes());
        assert_eq!(message.log_time, 0);
    }
}

unsafe fn rpc_no_response(rmw: &mut Rmw, editing: bool) {
    let node = rmw.node("rpc", c"/cell");
    let ts = service_ts();
    let service = rmw_create_service(node, ts, c"/sum".as_ptr(), &qos());
    let client = rmw_create_client(node, ts, c"/sum".as_ptr(), &qos());
    assert!(!service.is_null() && !client.is_null());
    assert_eq!(send(client, 5.0), 1);
    assert_eq!(wait_rpc(rmw, service, client), (true, false));
    reply(service, 5.0, 1);
    if editing {
        while !INTERRUPTED.load(Ordering::Relaxed) {
            assert_eq!(wait_rpc(rmw, service, client), (false, false));
        }
    }
    assert_eq!(rmw_destroy_client(node, client), RMW_RET_OK);
    assert_eq!(rmw_destroy_service(node, service), RMW_RET_OK);
    assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
}

#[test]
#[serial]
fn rpc_capture_pairs_request_and_reply_when_recorded_client_never_took_a_response() {
    let fixture = Fixture::new();
    let log = fixture.record("record-rpc-no-response");
    let out = fixture.path.join("rpc-no-resp.mcap");
    fixture.run(
        "edit-rpc-no-response",
        &[
            (REPLAY, &log),
            (MODE, Path::new("edit")),
            (RECORD_OUT, &out),
        ],
    );
    let r = report(&log);
    assert_eq!(r["status"], "complete");
    assert_eq!(r["output_bag"]["messages"], 2);
    let reader = cerulion_bag::BagReader::open(&out).unwrap();
    let (frames, ending) = reader.recover_messages().unwrap();
    assert!(matches!(ending, cerulion_bag::BagCompleteness::Finalized));
    assert_eq!(frames.len(), 2);
    let expected_guid =
        cerulion_core::transport::service::derive_client_guid("/cell/rpc", "/sum", 0);
    let hex: String = expected_guid.iter().map(|b| format!("{b:02x}")).collect();
    assert_eq!(frames[0].topic, "svc/sum/request");
    assert_eq!(frames[1].topic, format!("svc/sum/reply/{hex}"));
    assert_eq!(&frames[0].data[40..56], &expected_guid);
    assert_eq!(&frames[1].data[40..56], &expected_guid);
    assert_eq!(&frames[0].data[56..64], &1_i64.to_le_bytes());
    assert_eq!(&frames[1].data[56..64], &1_i64.to_le_bytes());
    assert_eq!(&frames[0].data[64..72], &5.0_f64.to_le_bytes());
    assert_eq!(&frames[1].data[64..72], &15.0_f64.to_le_bytes());
}

fn strip_client_guid_records(src: &Path, dst: &Path) -> usize {
    const PROCESS_CHANNEL: &str = "rdl/process";
    const TAG_CLIENT_GUID: u8 = 8;

    let reader = cerulion_bag::BagReader::open(src).unwrap();
    let (msgs, ending) = reader.recover_messages().unwrap();
    assert!(matches!(ending, cerulion_bag::BagCompleteness::Finalized));
    let topics: Vec<cerulion_bag::TopicSchema> = reader
        .channels()
        .unwrap()
        .into_iter()
        .filter(|c| !c.topic.starts_with("__cerulion/"))
        .map(|c| cerulion_bag::TopicSchema {
            topic: c.topic,
            schema_name: c.schema_name,
            schema_hash: 0,
            wire_fixed_size: 0,
        })
        .collect();
    let mut writer =
        cerulion_bag::BagWriter::create(dst, cerulion_bag::BagWriterConfig::default(), &topics)
            .unwrap();
    let mut stripped = 0usize;
    for m in msgs {
        if m.topic == PROCESS_CHANNEL && m.data.get(1) == Some(&TAG_CLIENT_GUID) {
            stripped += 1;
            continue;
        }
        let ch = writer.channel_id(&m.topic).unwrap();
        writer
            .write_message(ch, m.sequence, m.log_time, m.publish_time, &[&m.data])
            .unwrap();
    }
    writer.finalize().unwrap();
    stripped
}

#[test]
#[serial]
fn rpc_capture_fails_closed_on_legacy_log_missing_local_client_guid() {
    let fixture = Fixture::new();
    let log = fixture.record("record-rpc-no-response");
    let legacy_log = fixture.path.join("legacy-no-guid.rdl.mcap");
    assert_eq!(
        strip_client_guid_records(&log, &legacy_log),
        1,
        "expected one ClientGuid record to strip"
    );

    let out = fixture.path.join("legacy-out.mcap");
    fixture.run(
        "edit-rpc-no-response",
        &[
            (REPLAY, &legacy_log),
            (MODE, Path::new("edit")),
            (RECORD_OUT, &out),
        ],
    );
    let r = report(&legacy_log);
    assert_eq!(r["status"], "capture_failed");
    assert_eq!(r["output_bag"]["status"], "failed");
    assert!(
        r["output_bag"]["reason"]
            .as_str()
            .unwrap()
            .contains("cannot pair captured reply"),
        "{r}"
    );
}

unsafe fn wait_clock_thread(clock: Sub, wait_set: *mut ffi::rmw_wait_set_t) -> bool {
    let mut data = (*clock).data;
    let mut sub = ffi::rmw_subscriptions_t {
        subscriber_count: 1,
        subscribers: &mut data,
    };
    let timeout = ffi::rmw_time_t {
        sec: 0,
        nsec: 250_000_000,
    };
    let ret = rmw_wait(
        &mut sub,
        null_mut(),
        null_mut(),
        null_mut(),
        null_mut(),
        wait_set,
        &timeout,
    );
    assert!(
        ret == RMW_RET_OK || ret == RMW_RET_TIMEOUT,
        "clock wait returned {ret}"
    );
    !data.is_null()
}

unsafe fn clock_threads(rmw: &mut Rmw, editing: bool) {
    let node = rmw.node("clocked", c"/");
    let clock = rmw.sub(node, c"/clock");
    let ws = rmw_create_wait_set(&mut *rmw.context, 1);
    assert!(!ws.is_null());
    let live_tick = AtomicU32::new(0);
    std::thread::scope(|scope| {
        let (next, taken) = std::sync::mpsc::sync_channel(2);
        let addr = (clock as usize, ws as usize);
        let tick = &live_tick;
        let driver = scope.spawn(move || {
            let (clock, ws) = (addr.0 as Sub, addr.1 as *mut ffi::rmw_wait_set_t);
            while !(editing && INTERRUPTED.load(Ordering::Relaxed)
                || !editing && tick.load(Ordering::Relaxed) == 2)
            {
                if wait_clock_thread(clock, ws) {
                    if let Some(value) = take(clock) {
                        tick.store(value as u32, Ordering::Release);
                        if !editing {
                            next.send(value).unwrap();
                        }
                    }
                }
            }
        });
        if editing {
            let mut seen = Vec::new();
            while !INTERRUPTED.load(Ordering::Relaxed) {
                rmw.wait(&[], &[]);
                let now = live_tick.load(Ordering::Acquire);
                if now != 0 && seen.last().copied() != Some(now) {
                    seen.push(now);
                }
            }
            assert_eq!(
                seen,
                [1, 2],
                "the executor must check timers between ticks and after the last tick"
            );
        } else {
            let publisher = rmw.publisher(node, c"/clock");
            rmw.wait(&[], &[]);
            for value in [1.0, 2.0] {
                publish(publisher, value);
                // A liveness bound: the sample is taken as soon as the replay worker
                // has run, however long a stalled runner delays it.
                assert_eq!(taken.recv_timeout(Duration::from_secs(30)).unwrap(), value);
                rmw.wait(&[], &[]);
            }
            assert_eq!(rmw_destroy_publisher(node, publisher), RMW_RET_OK);
        }
        driver.join().unwrap();
    });
    assert_eq!(rmw_destroy_wait_set(ws), RMW_RET_OK);
    assert_eq!(rmw_destroy_subscription(node, clock), RMW_RET_OK);
    assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
}

#[test]
#[serial]
fn the_clock_thread_cannot_advance_past_an_executor_timer_check_even_on_the_last_tick() {
    let fixture = Fixture::new();
    let log = fixture.record("record-clock-threads");
    fixture.run(
        "edit-clock-threads",
        &[(REPLAY, &log), (MODE, Path::new("edit"))],
    );
    assert_eq!(report(&log)["status"], "complete");
}

unsafe fn refuse_live_edit(rmw: &mut Rmw, duplicate: bool) {
    let node = rmw.node("mixer", c"/");
    let sub = rmw.sub(node, c"/clock");
    if duplicate {
        let second = rmw_create_subscription(
            node,
            rmw.point,
            c"/clock".as_ptr(),
            &qos(),
            &std::mem::zeroed(),
        );
        assert!(second.is_null());
    } else {
        let mut message = std::mem::zeroed();
        let mut taken = true;
        assert_eq!(
            rmw_take_serialized_message(sub, &mut message, &mut taken, null_mut()),
            ffi::RMW_RET_UNSUPPORTED
        );
        assert!(!taken);
        assert!(message.buffer.is_null());
    }
    assert_eq!(rmw_destroy_subscription(node, sub), RMW_RET_OK);
    assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
}

#[test]
#[serial]
fn duplicate_endpoints_and_serialized_takes_refuse_edit_without_creating_a_verdict() {
    let fixture = Fixture::new();
    let log = fixture.record("record-feed");
    for (case, reason) in [
        ("edit-duplicate", "ambiguous live endpoint"),
        ("edit-serialized", "serialized takes are not supported"),
    ] {
        fixture.run(case, &[(REPLAY, &log), (MODE, Path::new("edit"))]);
        let report = report(&log);
        assert_eq!(report["status"], "refused");
        assert!(report["reason"].as_str().unwrap().contains(reason));
    }
}

unsafe fn two_executors(rmw: &mut Rmw, editing: bool) {
    const COUNT: usize = 80;
    let node = rmw.node("dual", c"/");
    let sub_a = rmw.sub(node, c"/a");
    let sub_b = rmw.sub(node, c"/b");
    let ws_b = rmw_create_wait_set(&mut *rmw.context, 1);
    assert!(!ws_b.is_null());
    let got_b = std::sync::Mutex::new(Vec::<f64>::new());
    let done_b = AtomicBool::new(false);
    std::thread::scope(|scope| {
        let (ack_b_tx, ack_b_rx) = std::sync::mpsc::sync_channel(4);
        let b_addr = (sub_b as usize, ws_b as usize);
        let got_b_ref = &got_b;
        let done_b_ref = &done_b;
        let worker = scope.spawn(move || {
            let (sub_b, ws_b) = (b_addr.0 as Sub, b_addr.1 as *mut ffi::rmw_wait_set_t);
            while !(editing && INTERRUPTED.load(Ordering::Relaxed)
                || !editing && done_b_ref.load(Ordering::Acquire))
            {
                if wait_clock_thread(sub_b, ws_b) {
                    while let Some(v) = take(sub_b) {
                        got_b_ref.lock().unwrap().push(v);
                        if !editing {
                            ack_b_tx.send(v).unwrap();
                        }
                    }
                }
            }
        });
        if editing {
            let mut got_a = Vec::new();
            while !INTERRUPTED.load(Ordering::Relaxed) {
                let (subs, _) = rmw.wait(&[sub_a], &[]);
                if subs[0] {
                    while let Some(v) = take(sub_a) {
                        got_a.push(v);
                    }
                }
            }
            worker.join().unwrap();
            let want_a: Vec<f64> = (1..=COUNT).map(|i| i as f64).collect();
            let want_b: Vec<f64> = (1..=COUNT).map(|i| (i * 10) as f64).collect();
            assert_eq!(got_a, want_a);
            assert_eq!(*got_b.lock().unwrap(), want_b);
        } else {
            let pub_a = rmw.publisher(node, c"/a");
            let pub_b = rmw.publisher(node, c"/b");
            for i in 1..=COUNT {
                publish(pub_a, i as f64);
                loop {
                    let (subs, _) = rmw.wait(&[sub_a], &[]);
                    if subs[0] && take(sub_a) == Some(i as f64) {
                        break;
                    }
                }
                publish(pub_b, (i * 10) as f64);
                assert_eq!(
                    ack_b_rx.recv_timeout(Duration::from_secs(30)).unwrap(),
                    (i * 10) as f64
                );
            }
            done_b.store(true, Ordering::Release);
            worker.join().unwrap();
            assert_eq!(rmw_destroy_publisher(node, pub_b), RMW_RET_OK);
            assert_eq!(rmw_destroy_publisher(node, pub_a), RMW_RET_OK);
        }
    });
    assert_eq!(rmw_destroy_wait_set(ws_b), RMW_RET_OK);
    assert_eq!(rmw_destroy_subscription(node, sub_b), RMW_RET_OK);
    assert_eq!(rmw_destroy_subscription(node, sub_a), RMW_RET_OK);
    assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
}

#[test]
#[serial]
fn two_executor_threads_receive_all_interleaved_inputs_without_starvation() {
    let fixture = Fixture::new();
    let log = fixture.record("record-two-executors");
    fixture.run(
        "edit-two-executors",
        &[(REPLAY, &log), (MODE, Path::new("edit"))],
    );
    let r = report(&log);
    assert_eq!(r["status"], "complete");
    assert!(
        r["deviations"]
            .as_array()
            .unwrap()
            .iter()
            .all(|d| d["kind"] != "inputs_skipped"),
        "expected zero skipped inputs across both executors: {r}"
    );
}

unsafe fn two_clock_nodes(rmw: &mut Rmw, editing: bool) {
    let a = rmw.node("alpha", c"/");
    let b = rmw.node("beta", c"/");
    let clk_a = rmw.sub(a, c"/clock");
    let clk_b = rmw.sub(b, c"/clock");
    if editing {
        let extra = rmw.sub(a, c"/odom");
        let mut odom = Vec::new();
        let mut clocks = 0usize;
        while !INTERRUPTED.load(Ordering::Relaxed) {
            let (subs, _) = rmw.wait(&[clk_a, clk_b, extra], &[]);
            if subs[0] && take(clk_a).is_some() {
                clocks += 1;
            }
            if subs[1] && take(clk_b).is_some() {
                clocks += 1;
            }
            if subs[2] {
                while let Some(v) = take(extra) {
                    odom.push(v);
                }
            }
        }
        assert_eq!(clocks, 4);
        assert_eq!(odom, [77.0]);
        assert_eq!(rmw_destroy_subscription(a, extra), RMW_RET_OK);
    } else {
        let p = rmw.publisher(a, c"/clock");
        let mut stamps = Vec::new();
        for (i, tick) in [1.0, 2.0].into_iter().enumerate() {
            publish(p, tick);
            let mut got = [false, false];
            let mut stamp = 0u64;
            while !(got[0] && got[1]) {
                let (subs, _) = rmw.wait(&[clk_a, clk_b], &[]);
                if subs[0] && !got[0] {
                    stamp = take_stamped(clk_a, tick);
                    got[0] = true;
                }
                if subs[1] && !got[1] {
                    let _ = take_stamped(clk_b, tick);
                    got[1] = true;
                }
            }
            stamps.push((i as u32, stamp, tick));
            if i == 0 {
                std::thread::sleep(Duration::from_millis(5));
            }
        }
        let mid = stamps[0].1 + (stamps[1].1 - stamps[0].1) / 2;
        write_feed(
            "two-clocks.mcap",
            &[
                ("/clock", POINT_HASH, stamps[0].0, stamps[0].1, stamps[0].2),
                ("/odom", POINT_HASH, 1, mid, 77.0),
                ("/clock", POINT_HASH, stamps[1].0, stamps[1].1, stamps[1].2),
            ],
        );
        assert_eq!(rmw_destroy_publisher(a, p), RMW_RET_OK);
    }
    assert_eq!(rmw_destroy_subscription(b, clk_b), RMW_RET_OK);
    assert_eq!(rmw_destroy_subscription(a, clk_a), RMW_RET_OK);
    assert_eq!(rmw_destroy_node(b), RMW_RET_OK);
    assert_eq!(rmw_destroy_node(a), RMW_RET_OK);
}

#[test]
#[serial]
fn two_nodes_subscribing_to_clock_still_align_a_companion_bag() {
    let fixture = Fixture::new();
    let log = fixture.record("record-two-clocks");
    let bag = fixture.path.join("two-clocks.mcap");
    fixture.run(
        "edit-two-clocks",
        &[(REPLAY, &log), (MODE, Path::new("edit")), (INPUT_BAG, &bag)],
    );
    let r = report(&log);
    assert_eq!(r["status"], "complete");
    assert_eq!(r["feed_alignment"], "anchored");
}

unsafe fn stop_early(rmw: &mut Rmw) {
    let node = rmw.node("mixer", c"/");
    let sub = rmw.sub(node, c"/clock");
    assert_eq!(rmw_destroy_subscription(node, sub), RMW_RET_OK);
    assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
}

#[test]
#[serial]
fn exiting_before_the_timeline_ends_records_stopped_status() {
    let fixture = Fixture::new();
    let log = fixture.record("record-feed");
    fixture.run(
        "edit-stop-early",
        &[(REPLAY, &log), (MODE, Path::new("edit"))],
    );
    assert_eq!(report(&log)["status"], "stopped");
}
