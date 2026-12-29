#![cfg(unix)]

use std::ffi::{c_void, CStr};
use std::path::{Path, PathBuf};
use std::process::Command;
use std::ptr::{null, null_mut};
use std::{env, fs};

use cerulion_core::state::StateShape;
use cerulion_core::testing::{cdylib_file_name, IsolatedRoot};
use cerulion_core::wire::MaxSliceLen;
use rmw_cerulion::{
    ffi,
    type_bridge::{ros_type, BridgedMessage},
    *,
};
use serde_json::Value;

type Ts = ffi::rosidl_message_type_support_t;
type Member = ffi::rosidl_typesupport_introspection_c__MessageMember;

fn field(name: &'static CStr, kind: u8, offset: u32, nested: *const Ts) -> Member {
    Member {
        name_: name.as_ptr(),
        type_id_: kind,
        offset_: offset,
        members_: nested,
        ..Default::default()
    }
}
fn message(ns: &'static CStr, name: &'static CStr, fields: Vec<Member>) -> &'static Ts {
    let data = Box::leak(Box::new(
        ffi::rosidl_typesupport_introspection_c__MessageMembers {
            message_namespace_: ns.as_ptr(),
            message_name_: name.as_ptr(),
            member_count_: fields.len() as u32,
            size_of_: 8,
            members_: Box::leak(fields.into_boxed_slice()).as_ptr(),
            ..Default::default()
        },
    ));
    Box::leak(Box::new(Ts {
        typesupport_identifier: c"rosidl_typesupport_introspection_c".as_ptr(),
        data: std::ptr::from_ref(data).cast(),
        ..Default::default()
    }))
}

#[derive(Default)]
struct Accumulator {
    sum: i64,
    restores: u32,
    until: i64,
    drift: bool,
}

/// # Safety
/// `ctx` must point to a live `Accumulator` and `out` must be writable for `cap` bytes when non-null.
unsafe extern "C" fn snapshot(ctx: *mut c_void, out: *mut u8, cap: usize) -> isize {
    if !out.is_null() && cap == 8 {
        std::ptr::copy_nonoverlapping(
            (*ctx.cast::<Accumulator>()).sum.to_le_bytes().as_ptr(),
            out,
            8,
        );
    }
    8
}

/// # Safety
/// `ctx` must point to a live `Accumulator`; `src` and `phases` must be readable for `n` and `timers`.
unsafe extern "C" fn restore(
    ctx: *mut c_void,
    src: *const u8,
    n: usize,
    phases: *const TimerPhase,
    timers: usize,
) -> bool {
    if n != 8 || timers != 1 {
        return false;
    }
    let s = &mut *ctx.cast::<Accumulator>();
    s.sum = i64::from_le_bytes(*src.cast::<[u8; 8]>());
    s.until = (*phases).until_next_ns + i64::from(s.drift);
    s.restores += 1;
    true
}

/// # Safety
/// `ctx` must point to a live `Accumulator` and `out` must be writable for `cap` elements when non-null.
unsafe extern "C" fn timers(ctx: *mut c_void, out: *mut TimerPhase, cap: usize) -> isize {
    if !out.is_null() && cap == 1 {
        out.write(TimerPhase {
            period_ns: 100,
            until_next_ns: (*ctx.cast::<Accumulator>()).until,
        });
    }
    1
}

const ACTOR: &str = "flashback_process";
const SCENARIO: &str = "CERULION_FLASHBACK_TEST_CASE";
const RECORD: &str = "CERULION_RMW_DELIVERY_LOG";
const REPLAY: &str = "CERULION_RMW_REPLAY";
const RESUME: &str = "CERULION_RMW_RESUME_AT";

#[test]
#[ignore = "spawned per recording and replay"]
fn flashback_process() {
    let Ok(case) = env::var(SCENARIO) else {
        return;
    };
    // SAFETY: `execute` runs in an isolated child process owning all RMW handles it allocates.
    unsafe { execute(&case) }
}

/// # Safety
/// Calls the `rmw_cerulion` C ABI directly; caller must run inside the isolated child fixture process.
unsafe fn execute(case: &str) {
    let recording = env::var_os(RECORD).is_some();
    let time = message(
        c"builtin_interfaces__msg",
        c"Time",
        vec![
            field(c"sec", ros_type::INT32, 0, null()),
            field(c"nanosec", ros_type::UINT32, 4, null()),
        ],
    );
    let clock = message(
        c"rosgraph_msgs__msg",
        c"Clock",
        vec![field(c"clock", ros_type::MESSAGE, 0, time)],
    );
    let number = message(
        c"std_msgs__msg",
        c"Int64",
        vec![field(c"data", ros_type::INT64, 0, null())],
    );
    let types = [clock, number];
    let mut options: ffi::rmw_init_options_t = std::mem::zeroed();
    let mut context: ffi::rmw_context_t = std::mem::zeroed();
    assert_eq!(rmw_init_options_init(&mut options, std::mem::zeroed()), 0);
    assert_eq!(rmw_init(&options, &mut context), 0);
    let node = rmw_create_node(&mut context, c"observer".as_ptr(), c"/".as_ptr());
    assert!(!node.is_null());
    let peer = case.ends_with("-pair").then(|| {
        let node = rmw_create_node(&mut context, c"z_sensor".as_ptr(), c"/".as_ptr());
        assert!(!node.is_null());
        node
    });
    let qos = ffi::rmw_qos_profile_t {
        history: ffi::RMW_QOS_POLICY_HISTORY_KEEP_LAST,
        depth: 4,
        reliability: ffi::RMW_QOS_POLICY_RELIABILITY_RELIABLE,
        durability: ffi::RMW_QOS_POLICY_DURABILITY_VOLATILE,
        ..Default::default()
    };
    let topics = [c"/clock", c"/in"];
    let subs = std::array::from_fn::<_, 2, _>(|i| {
        rmw_create_subscription(
            node,
            types[i],
            topics[i].as_ptr(),
            &qos,
            &std::mem::zeroed(),
        )
    });
    let publisher = rmw_create_publisher(node, number, c"/out".as_ptr(), &qos, &std::mem::zeroed());
    let check_available = |expected| {
        let mut count = usize::MAX;
        assert_eq!(
            rmw_count_publishers(node, c"/available".as_ptr(), &mut count),
            0
        );
        assert_eq!(count, expected);
    };
    let mut availability = (case == "graph").then(|| {
        check_available(0);
        let p = rmw_create_publisher(
            node,
            number,
            c"/available".as_ptr(),
            &qos,
            &std::mem::zeroed(),
        );
        assert!(!p.is_null());
        check_available(1);
        p
    });
    let wait_set = rmw_create_wait_set(&mut context, 2);
    assert!(subs.iter().all(|s| !s.is_null()) && !publisher.is_null() && !wait_set.is_null());
    let rt = runtime::runtime().unwrap();
    let sink = rt.transport.create_subscriber("/out").unwrap();
    let mut feed = (recording && case != "two-executors").then(|| {
        topics
            .iter()
            .zip(types)
            .map(|(topic, t)| {
                (
                    rt.transport
                        .create_publisher(topic.to_str().unwrap(), MaxSliceLen::const_new(4096), 0)
                        .unwrap(),
                    BridgedMessage::new(t.data.cast()).unwrap(),
                )
            })
            .collect::<Vec<_>>()
    });
    let mut state = Accumulator {
        drift: case == "timer",
        ..Default::default()
    };
    let hooks = case.starts_with("hook")
        || ["gain", "shape", "shape-pair", "timer", "drain", "settle"].contains(&case);
    let shape = StateShape::of("Accumulator")
        .field(
            if case == "shape" { "total" } else { "sum" },
            StateShape::of("i64").finish(),
        )
        .finish();
    if hooks {
        assert!(cerulion_rmw_register_state_hooks(
            c"/observer".as_ptr(),
            &StateHooks {
                version: 1,
                shape,
                context: std::ptr::from_mut(&mut state).cast(),
                capture: Some(snapshot),
                restore: Some(restore),
                timers: Some(timers)
            }
        ));
    }
    let mut peer_state = Accumulator::default();
    if peer.is_some() {
        assert!(cerulion_rmw_register_state_hooks(
            c"/z_sensor".as_ptr(),
            &StateHooks {
                version: 1,
                shape: StateShape::of(if case == "shape-pair" { "u64" } else { "i64" }).finish(),
                context: std::ptr::from_mut(&mut peer_state).cast(),
                capture: Some(snapshot),
                restore: Some(restore),
                timers: Some(timers),
            }
        ));
    }
    let mut actual = Vec::new();
    let mut previous = 0;
    let mut polls = 0;
    let mut last_clock = 0;
    let mut timeouts = 0;
    let steps = if case == "two-executors" {
        state.restores = two_executors(&mut context, publisher, recording);
        sink.try_receive(|m| actual.push(i64::from_le_bytes(m.payload().try_into().unwrap())))
            .unwrap();
        actual.sort_unstable();
        0
    } else {
        64
    };
    for step in 0..steps {
        if let Some(feed) = &mut feed {
            if step == 24 {
                break;
            }
            let kind = step % 2;
            let value = (step / 2 + 1) as i64;
            let (port, bridge) = &mut feed[kind];
            let frame = bridge
                .flatten(
                    std::ptr::from_ref(&value).cast(),
                    value as u32,
                    value as u64,
                )
                .unwrap();
            assert_eq!(port.publish_raw(&frame).unwrap(), 1);
        }
        let mut slots = subs.map(|s| (*s).data);
        let mut array = ffi::rmw_subscriptions_t {
            subscriber_count: 2,
            subscribers: slots.as_mut_ptr(),
        };
        let zero = (case == "drain" || case == "settle" && polls < 8) && last_clock >= 5;
        let timeout = ffi::rmw_time_t {
            sec: if zero { 0 } else { 1 },
            nsec: 0,
        };
        let ret = rmw_wait(
            &mut array,
            null_mut(),
            null_mut(),
            null_mut(),
            null_mut(),
            wait_set,
            &timeout,
        );
        if ret == ffi::RMW_RET_ERROR {
            assert!(["drain", "shape", "shape-pair", "timer"].contains(&case));
            assert_eq!(
                rmw_publish(publisher, std::ptr::from_ref(&0i64).cast(), null_mut()),
                ffi::RMW_RET_ERROR
            );
            break;
        }
        if ret == ffi::RMW_RET_TIMEOUT {
            assert!(!recording);
            if zero {
                polls += 1;
                continue;
            }
            timeouts += 1;
            break;
        }
        assert_eq!(ret, 0);
        for (i, slot) in slots.iter().enumerate() {
            if slot.is_null() {
                continue;
            }
            let mut value = 0i64;
            let mut taken = false;
            assert_eq!(
                rmw_take(
                    subs[i],
                    std::ptr::from_mut(&mut value).cast(),
                    &mut taken,
                    null_mut()
                ),
                0
            );
            assert!(taken);
            if i == 0 {
                last_clock = value;
                if case == "graph" {
                    if value == 9 {
                        assert_eq!(rmw_destroy_publisher(node, availability.take().unwrap()), 0);
                    }
                    for _ in 0..if !recording && value < 9 { 4 } else { 1 } {
                        check_available(usize::from(value < 9));
                    }
                }
                continue;
            }
            state.until = 100 - value;
            if case == "reset" && value == 9 {
                state.sum = 0;
            }
            state.sum = if case == "hook-refactor" {
                [state.sum, value].into_iter().sum()
            } else {
                state.sum + value
            };
            let out = if matches!(case, "sliding" | "graph") {
                value + previous
            } else if case == "gain" {
                state.sum * 2
            } else {
                state.sum
            };
            previous = value;
            if case != "silent" {
                assert_eq!(
                    rmw_publish(publisher, std::ptr::from_ref(&out).cast(), null_mut()),
                    0
                );
            }
        }
        sink.try_receive(|m| actual.push(i64::from_le_bytes(m.payload().try_into().unwrap())))
            .unwrap();
    }
    assert_eq!(
        sink.try_receive(|_| panic!("unexpected /out after refusal"))
            .unwrap(),
        0
    );
    if !recording && !["drain", "shape", "shape-pair", "timer", "two-executors"].contains(&case) {
        assert_eq!(timeouts, 1);
    }
    fs::write(
        "observed.json",
        serde_json::to_vec(&(actual, state.restores + peer_state.restores, polls)).unwrap(),
    )
    .unwrap();
    if hooks {
        assert!(cerulion_rmw_unregister_state_hooks(c"/observer".as_ptr()));
    }
    if let Some(peer) = peer {
        assert!(cerulion_rmw_unregister_state_hooks(c"/z_sensor".as_ptr()));
        assert_eq!(rmw_destroy_node(peer), 0);
    }
    drop(feed);
    drop(sink);
    for s in subs {
        assert_eq!(rmw_destroy_subscription(node, s), 0);
    }
    assert_eq!(rmw_destroy_publisher(node, publisher), 0);
    assert_eq!(rmw_destroy_wait_set(wait_set), 0);
    assert_eq!(rmw_destroy_node(node), 0);
    assert_eq!(rmw_shutdown(&mut context), 0);
    assert_eq!(rmw_context_fini(&mut context), 0);
    assert_eq!(rmw_init_options_fini(&mut options), 0);
}

/// # Safety
/// `context` and `publisher` must be live RMW handles from the active fixture session.
unsafe fn two_executors(
    context: &mut ffi::rmw_context_t,
    publisher: *mut ffi::rmw_publisher_t,
    recording: bool,
) -> u32 {
    use std::sync::{
        atomic::{AtomicU32, Ordering},
        mpsc, Barrier,
    };
    struct State {
        captured: mpsc::SyncSender<()>,
        restores: AtomicU32,
    }
    /// # Safety
    /// `ctx` must point to a live `State` and `dst` must be writable when `n == 1`.
    unsafe extern "C" fn capture(ctx: *mut c_void, dst: *mut u8, n: usize) -> isize {
        if n == 1 {
            dst.write(73);
            if (*ctx.cast::<State>()).captured.try_send(()).is_err() {
                return -1;
            }
        }
        1
    }
    /// # Safety
    /// `ctx` must point to a live `State` and `src` must be readable for `n` bytes.
    unsafe extern "C" fn restore(
        ctx: *mut c_void,
        src: *const u8,
        n: usize,
        _: *const TimerPhase,
        _: usize,
    ) -> bool {
        n == 1
            && src.read() == 73
            && (*ctx.cast::<State>())
                .restores
                .fetch_add(1, Ordering::SeqCst)
                == 0
    }
    let (captured, signal) = mpsc::sync_channel(1);
    let mut state = State {
        captured,
        restores: AtomicU32::new(0),
    };
    let handles = [17i64, 23].map(|value| {
        let gc = rmw_create_guard_condition(context);
        let set = rmw_create_wait_set(context, 1);
        assert!(!gc.is_null() && !set.is_null());
        (gc as usize, set as usize, value)
    });
    assert!(cerulion_rmw_register_state_hooks(
        c"/observer".as_ptr(),
        &StateHooks {
            version: 1,
            shape: StateShape::of("u8").finish(),
            context: std::ptr::from_mut(&mut state).cast(),
            capture: Some(capture),
            restore: Some(restore),
            timers: None,
        }
    ));
    let publisher = publisher as usize;
    let first_waits = Barrier::new(2);
    std::thread::scope(|scope| {
        if recording {
            scope.spawn(move || {
                signal
                    .recv_timeout(std::time::Duration::from_secs(8))
                    .unwrap();
                for (gc, _, _) in handles {
                    assert_eq!(rmw_trigger_guard_condition(gc as *const _), 0);
                }
            });
        }
        for (gc, set, value) in handles {
            let first_waits = &first_waits;
            let restores = &state.restores;
            scope.spawn(move || {
                let wait = |sec| {
                    let mut slot = (*(gc as *const ffi::rmw_guard_condition_t)).data;
                    let mut guards = ffi::rmw_guard_conditions_t {
                        guard_condition_count: 1,
                        guard_conditions: &mut slot,
                    };
                    rmw_wait(
                        null_mut(),
                        &mut guards,
                        null_mut(),
                        null_mut(),
                        null_mut(),
                        set as *mut _,
                        &ffi::rmw_time_t { sec, nsec: 0 },
                    )
                };
                let first = wait(0);
                first_waits.wait();
                assert_eq!(first, ffi::RMW_RET_TIMEOUT);
                assert_eq!(wait(10), 0);
                assert_eq!(restores.load(Ordering::SeqCst), u32::from(!recording));
                assert_eq!(
                    rmw_publish(
                        publisher as *const _,
                        std::ptr::from_ref(&value).cast(),
                        null_mut()
                    ),
                    0
                );
                if !recording {
                    assert_eq!(wait(0), ffi::RMW_RET_TIMEOUT);
                }
            });
        }
    });
    assert!(cerulion_rmw_unregister_state_hooks(c"/observer".as_ptr()));
    for (gc, set, _) in handles {
        assert_eq!(rmw_destroy_guard_condition(gc as *mut _), 0);
        assert_eq!(rmw_destroy_wait_set(set as *mut _), 0);
    }
    state.restores.into_inner()
}

struct Run {
    _root: IsolatedRoot,
    dir: PathBuf,
    log: PathBuf,
}

impl Run {
    fn record(case: &str, expected: &[i64]) -> Self {
        let root = IsolatedRoot::mint("cflash");
        let dir = PathBuf::from(&root.root);
        fs::create_dir(dir.join("config")).unwrap();
        fs::write(
            dir.join("config/iceoryx2.toml"),
            format!(
                "[global]\nroot-path = \"{}\"\nprefix = \"{}\"\n",
                root.root, root.prefix
            ),
        )
        .unwrap();
        let mut r = Self {
            _root: root,
            dir,
            log: PathBuf::new(),
        };
        let (actual, restores, _) = r.child(case, None, true);
        assert_eq!(actual, expected);
        assert_eq!(restores, 0);
        r.log = fs::read_dir(&r.dir)
            .unwrap()
            .filter_map(|e| e.ok().map(|e| e.path()))
            .find(|p| p.extension().is_some_and(|e| e == "mcap"))
            .unwrap();
        r
    }
    fn child(&self, case: &str, target: Option<&str>, record: bool) -> (Vec<i64>, u32, u32) {
        let mut c = Command::new(env::current_exe().unwrap());
        c.args([
            "--exact",
            ACTOR,
            "--ignored",
            "--nocapture",
            "--test-threads=1",
        ])
        .current_dir(&self.dir)
        .env_remove(RECORD)
        .env_remove(REPLAY)
        .env_remove(RESUME)
        .env_remove("CERULION_RMW_RESUME_PREROLL")
        .env("CERULION_RMW_ANCHOR_EVERY", "4")
        .env(SCENARIO, case);
        if record {
            c.env(RECORD, &self.dir);
        } else {
            c.env(REPLAY, &self.log);
        }
        if let Some(target) = target {
            c.env(RESUME, target);
            c.env("CERULION_RMW_RESUME_PREROLL", "4");
        }
        let out = c.output().unwrap();
        assert!(
            out.status.success(),
            "{case}: {}\n{}",
            String::from_utf8_lossy(&out.stdout),
            String::from_utf8_lossy(&out.stderr)
        );
        serde_json::from_slice(&fs::read(self.dir.join("observed.json")).unwrap()).unwrap()
    }
    fn replay(&self, case: &str, target: Option<&str>) -> (Value, Vec<i64>, u32, u32) {
        let (out, restores, polls) = self.child(case, target, false);
        let verdict = serde_json::from_slice(
            &fs::read(format!("{}.verdict.json", self.log.display())).unwrap(),
        )
        .unwrap();
        (verdict, out, restores, polls)
    }
}
const SUM: &[i64] = &[1, 3, 6, 10, 15, 21, 28, 36, 45, 55, 66, 78];
const SLIDING: &[i64] = &[1, 3, 5, 7, 9, 11, 13, 15, 17, 19, 21, 23];

#[test]
fn a_sliding_window_converges_before_open_and_keeps_a_scoped_verdict() {
    let r = Run::record("sliding", SLIDING);
    let (v, out, _, _) = r.replay("sliding", None);
    assert_eq!(out, SLIDING);
    assert_eq!(v["verdict"], "identical");
    assert!(v.get("resume").is_none());
    let (v, out, _, _) = r.replay("sliding", Some("9"));
    assert_eq!(out, [5, 11, 13, 15, 17, 19, 21, 23]);
    assert_eq!(v["verdict"], "identical", "{v}");
    assert_eq!(v["resume"]["warmup"]["grade"], "converged_identical");
    assert_eq!(v["resume"]["warmup"]["outputs"], 2);
    assert_eq!(v["outputs_compared"], 4);
}

#[test]
fn an_integrator_and_a_silent_node_do_not_pass_warmup() {
    let r = Run::record("sum", SUM);
    let (v, out, _, _) = r.replay("sum", Some("9"));
    assert_eq!(out, [5, 11, 18, 26, 35, 45, 56, 68]);
    assert_eq!(v["verdict"], "warmup_unconverged", "{v}");
    assert_eq!(v["resume"]["warmup"]["grade"], "unconverged");
    let r = Run::record("silent", &[]);
    let (v, out, _, _) = r.replay("silent", Some("9"));
    assert!(out.is_empty());
    assert_eq!(v["verdict"], "warmup_unobserved", "{v}");
}

#[test]
fn a_matching_suffix_does_not_erase_a_warmup_mismatch() {
    let r = Run::record("reset", &[1, 3, 6, 10, 15, 21, 28, 36, 9, 19, 30, 42]);
    let (v, out, _, _) = r.replay("reset", Some("9"));
    assert_eq!(out, [5, 11, 18, 26, 9, 19, 30, 42]);
    assert_eq!(v["verdict"], "warmup_unconverged", "{v}");
    assert_eq!(v["segments_divergent"], 0);
    assert_eq!(v["outputs_compared"], 4);
    let resume = &v["resume"];
    assert!(
        (resume["verify_from_k"].as_u64().unwrap()..resume["open_k"].as_u64().unwrap())
            .contains(&resume["warmup"]["first_mismatch_k"].as_u64().unwrap())
    );
}

#[test]
fn repeated_prime_graph_queries_preserve_construction_answers_and_the_open_fifo() {
    let r = Run::record("graph", SLIDING);
    let (v, out, _, _) = r.replay("graph", Some("9"));
    assert_eq!(out, [5, 11, 13, 15, 17, 19, 21, 23]);
    assert_eq!(v["verdict"], "identical", "{v}");
    assert!(v["input_mismatch"].is_null());
}

#[test]
fn a_later_nodes_shape_drift_prevents_both_restores() {
    let r = Run::record("hook-pair", SUM);
    let (v, out, n, _) = r.replay("hook-pair", Some("anchor:2"));
    assert_eq!(v["verdict"], "identical", "{v}");
    assert_eq!(out, &SUM[4..]);
    assert_eq!(n, 2);
    let (v, out, n, _) = r.replay("shape-pair", Some("anchor:2"));
    assert_eq!(v["verdict"], "refused", "{v}");
    let refusal = v["refused"].as_str().unwrap();
    assert!(
        refusal.contains("ShapeDrift") && refusal.contains("/z_sensor"),
        "{refusal}"
    );
    assert_eq!(n, 0);
    assert!(out.is_empty());
}

#[test]
fn two_executors_park_before_capture_and_restore_once_before_either_suffix() {
    let r = Run::record("two-executors", &[17, 23]);
    let (v, out, n, _) = r.replay("two-executors", Some("anchor:0"));
    assert_eq!((out.as_slice(), n), ([17, 23].as_slice(), 1));
    assert_eq!(v["verdict"], "identical", "{v}");
    assert_eq!(v["outputs_compared"], 2);
}

#[test]
fn restoring_an_anchor_distinguishes_a_refactor_from_a_gain_edit() {
    let r = Run::record("hook", SUM);
    let (v, out, n, _) = r.replay("hook-refactor", Some("anchor:2"));
    assert_eq!(n, 1);
    assert_eq!(out, &SUM[4..]);
    assert_eq!(v["verdict"], "identical", "{v}");
    assert_eq!(v["resume"]["mode"], "state_hooks");
    let (v, out, n, _) = r.replay("gain", Some("anchor:2"));
    assert_eq!(n, 1);
    assert_eq!(out, [30, 42, 56, 72, 90, 110, 132, 156]);
    assert_eq!(v["verdict"], "diverged", "{v}");
    assert_eq!(v["culprit"]["window"], 9);
    assert_eq!(v["culprit"]["topic"], "/out");
    let (v, out, n, _) = r.replay("hook-refactor", Some("8"));
    assert_eq!(n, 1);
    assert_eq!(out, &SUM[4..]);
    assert_eq!(v["outputs_compared"], 5);
}

#[test]
fn shape_timer_and_unsettled_drain_refuse_before_any_suffix_publish() {
    let r = Run::record("hook", SUM);
    for (case, reason, restores) in [
        ("shape", "ShapeDrift", 0),
        ("timer", "TimerPhaseDrift", 1),
        ("drain", "DrainDidNotSettle", 0),
    ] {
        let (v, out, n, polls) = r.replay(case, Some("anchor:2"));
        assert_eq!(v["verdict"], "refused", "{v}");
        assert!(v["refused"].as_str().unwrap().contains(reason), "{v}");
        assert_eq!(n, restores);
        assert!(out.is_empty(), "{out:?}");
        if case == "drain" {
            assert_eq!(polls, 8);
        }
    }
    let (v, out, n, polls) = r.replay("settle", Some("anchor:2"));
    assert_eq!((n, polls), (1, 8));
    assert_eq!(out, &SUM[4..]);
    assert_eq!(v["verdict"], "identical");
}

/// The library cargo built for this test run. Before cargo 1.100 it sits beside
/// the test binary in `deps/`. Cargo 1.100 gives each build unit its own
/// `build/rmw_cerulion/<hash>/out/`, one per feature set, so take the last one
/// written, which is also what the single file in `deps/` holds.
fn cdylib() -> PathBuf {
    let file = cdylib_file_name("rmw_cerulion");
    let exe = env::current_exe().unwrap();
    let out = exe.parent().unwrap();
    let beside = out.join(&file);
    if beside.exists() {
        return beside;
    }
    let units = out.ancestors().nth(2).unwrap();
    fs::read_dir(units)
        .unwrap()
        .map(|unit| unit.unwrap().path().join("out").join(&file))
        .filter(|path| path.exists())
        .max_by_key(|path| fs::metadata(path).unwrap().modified().unwrap())
        .unwrap_or_else(|| {
            panic!(
                "no {file} beside {} or under {}",
                exe.display(),
                units.display()
            )
        })
}
fn checked(cmd: &mut Command) -> String {
    let result = cmd.output().unwrap();
    assert!(
        result.status.success(),
        "{cmd:?}: {}",
        String::from_utf8_lossy(&result.stderr)
    );
    String::from_utf8(result.stdout).unwrap()
}
fn probe(cmd: &mut Command) {
    checked(
        cmd.env_remove("LD_LIBRARY_PATH")
            .env_remove("DYLD_LIBRARY_PATH")
            .env_remove("DYLD_FALLBACK_LIBRARY_PATH"),
    );
}
fn shape_vector() -> String {
    let expected = 0x92fd_1e45_d967_1af7;
    assert_eq!(
        StateShape::of("Café")
            .field("sum", StateShape::of("i64").finish())
            .element(0x0102030405060708)
            .count(4)
            .finish(),
        expected
    );
    expected.to_string()
}

#[test]
fn cpp17_header_resolves_a_local_library_and_has_no_undefined_cerulion_symbols() {
    let root = IsolatedRoot::mint("chpp");
    let dir = Path::new(&root.root);
    let src = dir.join("observer.cpp");
    fs::write(&src,r#"
#include "cerulion_ros2_state.hpp"
#include <cassert>
#include <cstdlib>
using namespace cerulion_ros2_state;
int main(int argc, char** argv) {
    constexpr auto shape = StateShape::of("Café").field("sum", StateShape::of("i64").finish()).element(UINT64_C(0x0102030405060708)).count(4).finish();
    assert(shape == std::strtoull(argv[1], nullptr, 10));
    StateHooks h{1,shape,nullptr,[](void*,std::uint8_t*,std::size_t)->std::ptrdiff_t{return 0;},
        [](void*,const std::uint8_t*,std::size_t,const TimerPhase*,std::size_t){return true;},nullptr};
    assert(!Registration("/observer",h).active());
    if (argc < 3) return 0;
    auto lib = dlopen(argv[2], RTLD_LAZY | RTLD_LOCAL);
    assert(lib);
#ifdef __linux__
    assert(!dlsym(RTLD_DEFAULT,"cerulion_rmw_register_state_hooks"));
#endif
    { Registration first("/observer",h); assert(first.active()); assert(!Registration("/observer",h).active()); }
    assert(Registration("/observer",h).active());
    dlclose(lib);
}
"#).unwrap();
    let exe = dir.join("observer");
    let mut cc = Command::new("clang++");
    cc.args(["-std=c++17", "-Wall", "-Wextra", "-Werror"])
        .arg("-I")
        .arg(Path::new(env!("CARGO_MANIFEST_DIR")).join("include"))
        .arg(src)
        .arg("-o")
        .arg(&exe);
    if cfg!(target_os = "linux") {
        cc.arg("-ldl");
    }
    checked(&mut cc);
    assert!(!checked(Command::new("nm").arg("-u").arg(&exe)).contains("cerulion"));
    probe(Command::new(&exe).arg(shape_vector()));
    probe(Command::new(&exe).arg(shape_vector()).arg(cdylib()));
}

#[test]
fn python_ctypes_registration_survives_a_local_load_and_releases_its_callbacks() {
    let script = r#"
import ctypes as C, gc, os, sys, weakref
from cerulion_ros2_state import Registration, StateShape, TimerPhase
shape = StateShape.of("Café").field("sum", StateShape.of("i64").finish()).element(0x0102030405060708).count(4).finish()
assert shape == int(sys.argv[1])
calls = []
def register():
    return Registration("/observer", shape, lambda: b"\x00\xff",
                        lambda data, timers: calls.append((data, timers)) is None,
                        lambda: [(100, -2)])
assert not register().active
lib = C.CDLL(sys.argv[2], mode=os.RTLD_LOCAL | os.RTLD_LAZY)
if sys.platform.startswith("linux"):
    assert not hasattr(C.CDLL(None), "cerulion_rmw_register_state_hooks")
with register() as r:
    assert r.active and not register().active
    buf = (C.c_ubyte * 2)()
    timers = (TimerPhase * 1)()
    assert r._hooks.capture(None, None, 0) == 2
    assert r._hooks.capture(None, buf, 2) == 2 and bytes(buf) == b"\x00\xff"
    assert r._hooks.timers(None, timers, 1) == 1
    assert r._hooks.restore(None, buf, 2, timers, 1)
    assert calls == [(b"\x00\xff", [(100, -2)])]
with register() as r: assert r.active
class Capture:
    def __call__(self): return b""
callback = Capture()
reference = weakref.ref(callback)
registration = Registration("/lifetime", shape, callback, lambda *_: True)
assert registration.active
del callback
gc.collect()
assert reference() is not None
registration.close()
gc.collect()
assert reference() is None
"#;
    probe(
        Command::new("python3")
            .args(["-B", "-c", script])
            .arg(shape_vector())
            .arg(cdylib())
            .env(
                "PYTHONPATH",
                Path::new(env!("CARGO_MANIFEST_DIR")).join("python"),
            ),
    );
}
