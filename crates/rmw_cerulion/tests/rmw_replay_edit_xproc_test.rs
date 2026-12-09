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
    assert_eq!(rmw_trigger_guard_condition(g), RMW_RET_OK);
    assert_eq!(
        rmw.wait(&subs, &guards),
        (vec![false; 4], vec![false, true, true])
    );
    let deadline = Instant::now() + Duration::from_secs(1);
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
        [0, 0]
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
        let mut rmw = Rmw::start();
        match case.as_str() {
            "record-topology" => record_topology(&mut rmw),
            "edit-topology" => edit_topology(&mut rmw),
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
