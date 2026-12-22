// SPDX-License-Identifier: AGPL-3.0-only
//! Regression test: creating a realistic set of large-message rmw publishers
//! inside a child process bounded to a 39-bit virtual address space (512 GiB
//! via `RLIMIT_AS`) must not exhaust virtual address space.
//!
//! Each arm re-execs this test binary as a child whose soft `RLIMIT_AS` is set
//! to 512 GiB before `exec`. The child initializes the real `rmw_cerulion`
//! runtime and creates 30 `sensor_msgs/Image` publishers on distinct topics.
//! With uncapped 128 MiB slice defaults (~19.75 GiB per publisher), 26+
//! publishers exceed 512 GiB of virtual address space and fail `mmap` with
//! `ENOMEM`.
#![cfg(target_os = "linux")]

use std::ffi::CString;
use std::os::raw::{c_char, c_void};
use std::os::unix::process::CommandExt;
use std::process::Command;

use rmw_cerulion::ffi::{self, RMW_RET_OK};
use rmw_cerulion::*;

const CHILD: &str = "child_creates_large_message_publishers_under_39bit_rlimit_as";
const CHILD_ENV: &str = "CER_TEST_RMW_ADDRESS_SPACE_LIMIT_CHILD";

// 39-bit user virtual address space: 512 GiB.
const LIMIT_AS_39BIT_BYTES: u64 = 1u64 << 39;

// 30 large-message publishers (e.g. a multi-camera perception stack).
// At uncapped 128 MiB defaults (~19.75 GiB/publisher), 30 publishers need
// ~592.5 GiB of virtual address space and exceed 512 GiB around publisher 26.
const LARGE_PUBLISHER_COUNT: usize = 30;

const ROS_TYPE_DOUBLE: u8 = 2;
const ROS_TYPE_STRING: u8 = 16;

fn rlimit_as() -> (u64, u64) {
    let mut rl = libc::rlimit {
        rlim_cur: 0,
        rlim_max: 0,
    };
    // SAFETY: `getrlimit` writes into `rl`, a local this function owns.
    let rc = unsafe { libc::getrlimit(libc::RLIMIT_AS, &mut rl) };
    assert_eq!(rc, 0, "getrlimit(RLIMIT_AS)");
    (to_u64(rl.rlim_cur), to_u64(rl.rlim_max))
}

#[allow(clippy::useless_conversion)]
fn to_u64(value: libc::rlim_t) -> u64 {
    if value == libc::RLIM_INFINITY {
        u64::MAX
    } else {
        u64::from(value)
    }
}

#[allow(clippy::useless_conversion, clippy::unnecessary_fallible_conversions)]
fn to_rlim(value: u64) -> libc::rlim_t {
    if value == u64::MAX {
        libc::RLIM_INFINITY
    } else {
        libc::rlim_t::try_from(value).expect("limit fits rlim_t")
    }
}

fn cstr(s: &str) -> *const c_char {
    CString::new(s).expect("cstr").into_raw()
}

fn member(
    name: &str,
    type_id: u8,
    offset: u32,
) -> ffi::rosidl_typesupport_introspection_c__MessageMember {
    ffi::rosidl_typesupport_introspection_c__MessageMember {
        name_: cstr(name),
        type_id_: type_id,
        offset_: offset,
        ..Default::default()
    }
}

#[repr(C)]
struct CRosString {
    data: *mut u8,
    size: usize,
    capacity: usize,
}

#[repr(C)]
struct CVariableMsg {
    id: f64,
    label: CRosString,
}

fn image_ts() -> *const ffi::rosidl_message_type_support_t {
    let members = Box::leak(
        vec![
            member("id", ROS_TYPE_DOUBLE, 0),
            member("label", ROS_TYPE_STRING, 8),
        ]
        .into_boxed_slice(),
    );
    let mm = Box::leak(Box::new(
        ffi::rosidl_typesupport_introspection_c__MessageMembers {
            message_namespace_: cstr("sensor_msgs__msg"),
            message_name_: cstr("Image"),
            member_count_: members.len() as u32,
            size_of_: std::mem::size_of::<CVariableMsg>(),
            members_: members.as_ptr(),
            ..Default::default()
        },
    ));
    let ts = ffi::rosidl_message_type_support_t {
        typesupport_identifier: cstr("rosidl_typesupport_introspection_c"),
        data: mm as *const _ as *const c_void,
        ..Default::default()
    };
    Box::leak(Box::new(ts))
}

fn default_qos() -> ffi::rmw_qos_profile_t {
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

fn unique_suffix() -> u64 {
    std::time::SystemTime::now()
        .duration_since(std::time::SystemTime::UNIX_EPOCH)
        .expect("clock")
        .as_nanos() as u64
}

#[test]
fn large_message_publishers_do_not_exhaust_39bit_address_space() {
    let (_, hard) = rlimit_as();
    assert!(
        hard >= LIMIT_AS_39BIT_BYTES,
        "test requires RLIMIT_AS hard limit >= 512 GiB, host has {hard}"
    );

    let exe = std::env::current_exe().expect("current_exe");
    let mut cmd = Command::new(exe);
    cmd.args(["--exact", CHILD, "--ignored", "--nocapture"])
        .env(CHILD_ENV, "1");

    let rl = libc::rlimit {
        rlim_cur: to_rlim(LIMIT_AS_39BIT_BYTES),
        rlim_max: to_rlim(hard),
    };
    // SAFETY: runs in the forked child before exec and calls only setrlimit
    // (async-signal-safe) on a copied local.
    unsafe {
        cmd.pre_exec(move || {
            if libc::setrlimit(libc::RLIMIT_AS, &rl) != 0 {
                return Err(std::io::Error::last_os_error());
            }
            Ok(())
        });
    }

    let out = cmd.output().expect("spawn child process");
    let stdout = String::from_utf8_lossy(&out.stdout);
    let stderr = String::from_utf8_lossy(&out.stderr);
    assert!(
        out.status.success(),
        "child failed under 512 GiB RLIMIT_AS: {}\nstdout:\n{stdout}\nstderr:\n{stderr}",
        out.status,
    );
    assert!(
        stdout.contains(&format!("CREATED {LARGE_PUBLISHER_COUNT}")),
        "child did not report creating all {LARGE_PUBLISHER_COUNT} publishers\nstdout:\n{stdout}\nstderr:\n{stderr}"
    );
}

/// Child half: inert unless spawned by the parent test above.
#[test]
#[ignore = "child process of large_message_publishers_do_not_exhaust_39bit_address_space"]
fn child_creates_large_message_publishers_under_39bit_rlimit_as() {
    if std::env::var_os(CHILD_ENV).is_none() {
        return;
    }

    let (soft, _) = rlimit_as();
    assert_eq!(
        soft, LIMIT_AS_39BIT_BYTES,
        "child must start with 512 GiB RLIMIT_AS"
    );

    let suffix = unique_suffix();
    let mut publishers = Vec::with_capacity(LARGE_PUBLISHER_COUNT);

    unsafe {
        let mut options: Box<ffi::rmw_init_options_t> = Box::new(std::mem::zeroed());
        let allocator: ffi::rcutils_allocator_t = std::mem::zeroed();
        assert_eq!(
            rmw_init_options_init(&mut *options, allocator),
            RMW_RET_OK,
            "rmw_init_options_init failed during setup"
        );
        let context: *mut ffi::rmw_context_t = Box::leak(Box::new(std::mem::zeroed()));
        assert_eq!(
            rmw_init(&*options, context),
            RMW_RET_OK,
            "rmw_init failed during setup"
        );
        let node = rmw_create_node(context, cstr(&format!("as_limit_node_{suffix}")), cstr("/"));
        assert!(!node.is_null(), "rmw_create_node failed during setup");

        let ts = image_ts();
        let qos = default_qos();
        let pub_opts: ffi::rmw_publisher_options_t = std::mem::zeroed();

        for i in 0..LARGE_PUBLISHER_COUNT {
            let topic =
                CString::new(format!("/as_limit_{suffix}/cam_{i}/image_raw")).expect("topic");
            let publisher = rmw_create_publisher(node, ts, topic.as_ptr(), &qos, &pub_opts);
            if publisher.is_null() {
                // Clean up already-created publishers before failing so SHM
                // segments are unlinked cleanly.
                for p in publishers.drain(..) {
                    let _ = rmw_destroy_publisher(node, p);
                }
                let _ = rmw_destroy_node(node);
                let _ = rmw_shutdown(context);
                panic!(
                    "rmw_create_publisher returned null at publisher {i}/{LARGE_PUBLISHER_COUNT}                      under 512 GiB RLIMIT_AS"
                );
            }
            publishers.push(publisher);
        }

        println!("CREATED {}", publishers.len());

        for p in publishers {
            assert_eq!(rmw_destroy_publisher(node, p), RMW_RET_OK);
        }
        assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
        assert_eq!(rmw_shutdown(context), RMW_RET_OK);
    }
}
