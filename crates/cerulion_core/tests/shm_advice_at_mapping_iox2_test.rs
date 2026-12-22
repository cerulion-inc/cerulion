//! Shared memory advice applied at mapping time, checked through the kernel's
//! own view (`VmFlags:` in `/proc/self/smaps`: `nh` is `MADV_NOHUGEPAGE`, `dc`
//! is `MADV_DONTFORK`) and through real `fork` children.
//!
//! Built against the iceoryx2 fork that advises each shared memory block as it
//! is mapped, no create-time scan runs, so a block is covered only if the fork
//! advised it. Built against the released iceoryx2, the scan covers blocks that
//! exist when a port is created. The tests that check blocks mapped at port
//! creation hold either way. The late-mapping test does not: see its own note.
//! Address reuse is covered by a deterministic test in the fork.
//!
//! Linux only: `/proc/self/smaps` and both advice values are Linux.

#![cfg(target_os = "linux")]

use std::sync::Arc;

use cerulion_core::testing::IsolatedRoot;
use cerulion_core::transport::{TransportConfig, TransportManager};
use cerulion_core::wire::MaxSliceLen;

#[derive(Debug)]
struct Block {
    start: usize,
    end: usize,
    shared: bool,
    path: String,
    flags: Vec<String>,
}

impl Block {
    fn has(&self, flag: &str) -> bool {
        self.flags.iter().any(|f| f == flag)
    }

    /// A shared mapping of an iceoryx2 object under `prefix`.
    fn is_pool_of(&self, prefix: &str) -> bool {
        self.shared && self.path.contains("/dev/shm/") && self.path.contains(prefix)
    }
}

fn smaps() -> Vec<Block> {
    let text = std::fs::read_to_string("/proc/self/smaps").expect("/proc/self/smaps readable");
    let mut blocks: Vec<Block> = Vec::new();
    for line in text.lines() {
        let mut fields = line.split_whitespace();
        let first = fields.next().unwrap_or("");
        let is_header = first.contains('-') && !first.contains(':');
        if is_header {
            let (s, e) = first.split_once('-').unwrap();
            let perms = fields.next().unwrap_or("");
            let path = fields.skip(3).collect::<Vec<_>>().join(" ");
            blocks.push(Block {
                start: usize::from_str_radix(s, 16).unwrap(),
                end: usize::from_str_radix(e, 16).unwrap(),
                shared: perms.ends_with('s'),
                path,
                flags: Vec::new(),
            });
        } else if let Some(rest) = line.strip_prefix("VmFlags:") {
            if let Some(b) = blocks.last_mut() {
                b.flags = rest.split_whitespace().map(str::to_string).collect();
            }
        }
    }
    blocks
}

fn pools(prefix: &str) -> Vec<Block> {
    smaps()
        .into_iter()
        .filter(|b| b.is_pool_of(prefix))
        .collect()
}

fn manager(root: &IsolatedRoot, tag: &str) -> Arc<TransportManager> {
    TransportManager::init_for_test(
        TransportConfig {
            node_name: format!("{tag}{}", std::process::id()),
            ..Default::default()
        },
        root.config(),
    )
    .expect("isolated transport manager")
}

fn assert_all_advised(blocks: &[Block], what: &str) {
    assert!(
        !blocks.is_empty(),
        "{what}: no iceoryx2 shared memory block found"
    );
    for b in blocks {
        assert!(b.has("nh"), "{what}: {} lacks nh: {:?}", b.path, b.flags);
        assert!(b.has("dc"), "{what}: {} lacks dc: {:?}", b.path, b.flags);
    }
}

/// Whether a real `fork` child can read the first byte at `addr`.
/// `Some(true)`: read and exited. `Some(false)`: died on a signal.
fn child_can_read(addr: usize) -> bool {
    let pid = unsafe { libc::fork() };
    assert!(pid >= 0, "fork: {}", std::io::Error::last_os_error());
    if pid == 0 {
        unsafe {
            core::ptr::read_volatile(addr as *const u8);
            libc::_exit(0);
        }
    }
    let mut status: libc::c_int = 0;
    loop {
        let r = unsafe { libc::waitpid(pid, &mut status, 0) };
        if r == pid {
            break;
        }
        assert_eq!(
            std::io::Error::last_os_error().raw_os_error(),
            Some(libc::EINTR),
            "waitpid"
        );
    }
    libc::WIFEXITED(status) && libc::WEXITSTATUS(status) == 0
}

fn assert_child_cannot_read(blocks: &[Block], what: &str) {
    assert!(!blocks.is_empty(), "{what}: no block to probe");
    for b in blocks {
        assert!(
            !child_can_read(b.start),
            "{what}: a fork child read {} at {:x}",
            b.path,
            b.start
        );
    }
}

#[test]
fn publisher_blocks_are_advised_and_anonymous_memory_is_not() {
    let root = IsolatedRoot::mint("shmadvpub");
    let mgr = manager(&root, "shmadvpub");
    let _publisher = mgr
        .create_publisher_simple("/shm_advice_pub", MaxSliceLen::const_new(4 * 1024 * 1024))
        .expect("publisher");
    assert_all_advised(&pools(&root.prefix), "publisher");

    // Negative control: a shared anonymous mapping this test makes is not an
    // iceoryx2 block and must not be excluded from fork inheritance.
    let len = 8192;
    let p = unsafe {
        libc::mmap(
            std::ptr::null_mut(),
            len,
            libc::PROT_READ | libc::PROT_WRITE,
            libc::MAP_SHARED | libc::MAP_ANONYMOUS,
            -1,
            0,
        )
    };
    assert_ne!(p, libc::MAP_FAILED);
    unsafe { (p as *mut u8).write_volatile(1) };
    let anon = smaps()
        .into_iter()
        .find(|b| b.start == p as usize)
        .expect("the anonymous mapping is listed");
    assert!(
        !anon.has("dc"),
        "anonymous mapping excluded: {:?}",
        anon.flags
    );
    assert!(
        child_can_read(p as usize),
        "child lost an anonymous mapping"
    );
    unsafe { libc::munmap(p, len) };
}

#[test]
fn custom_prefix_blocks_are_advised() {
    let root = IsolatedRoot::mint("shmadvcustom");
    assert!(!root.prefix.contains("iox2_"));
    let mgr = manager(&root, "shmadvcustom");
    let _publisher = mgr
        .create_publisher_simple("/shm_advice_custom", MaxSliceLen::const_new(1024 * 1024))
        .expect("publisher");
    let found = pools(&root.prefix);
    assert_all_advised(&found, "custom prefix");
    assert_child_cannot_read(&found, "custom prefix");
}

/// A subscriber created before its publisher maps the publisher's pool on its
/// first receive, after every create hook has run. The test proves the block
/// was mapped late by finding a range that is new since just before that
/// receive, then checks that range.
///
/// This holds with the iceoryx2 fork, which advises the block as it is mapped.
/// With the released iceoryx2 the scan runs only at port creation, so the late
/// block is not advised and this test is expected to FAIL there. That is the
/// gap the fork closes.
#[test]
fn a_block_a_subscriber_maps_after_its_creation_is_advised() {
    let root = IsolatedRoot::mint("shmadvlate");
    let mgr = manager(&root, "shmadvlate");
    let topic = "/shm_advice_late";
    // Subscriber first: nothing of this topic's data pool is mapped yet.
    let subscriber = mgr.create_subscriber(topic).expect("subscriber");
    let mut publisher = mgr
        .create_publisher_simple(topic, MaxSliceLen::const_new(1024 * 1024))
        .expect("publisher");
    let total = cerulion_core::wire::WireHeader::SIZE + 8;
    let mut header = cerulion_core::wire::WireHeader::new(0x889, 1, 1_000);
    header.total_size = total as u32;
    let mut frame = vec![7u8; total];
    header.write_to_buf(&mut frame[..cerulion_core::wire::WireHeader::SIZE]);
    publisher.publish_raw(&frame).expect("publish");

    let before: Vec<usize> = pools(&root.prefix).iter().map(|b| b.start).collect();
    assert!(!before.is_empty(), "the publisher's own blocks are mapped");

    // The subscriber maps the publisher's pool on this receive.
    let mut got = 0usize;
    subscriber.try_receive(|_| got += 1).expect("receive");
    assert_eq!(got, 1, "the subscriber received the sample");

    let after = pools(&root.prefix);
    let late: Vec<Block> = after
        .iter()
        .filter(|b| !before.contains(&b.start))
        .map(|b| Block {
            start: b.start,
            end: b.end,
            shared: b.shared,
            path: b.path.clone(),
            flags: b.flags.clone(),
        })
        .collect();
    assert!(
        !late.is_empty(),
        "the first receive must map a new iceoryx2 block; ranges before: {before:x?}"
    );
    assert_all_advised(&late, "late subscriber mapping");
    assert_child_cannot_read(&late, "late subscriber mapping");
}

#[test]
#[cfg(iceoryx2_shm_advice_at_mapping)]
fn dontfork_outcomes_from_the_mapping_reach_the_arm_time_sweep() {
    use cerulion_core::state_carrier::sweep_birth_exclusions_at_arm;
    let root = IsolatedRoot::mint("shmadvledger");
    let mgr = manager(&root, "shmadvledger");
    let before = sweep_birth_exclusions_at_arm();
    let fork_before = iceoryx2_bb_posix::memory_mapping::shared_memory_dontfork_outcomes();
    let _publisher = mgr
        .create_publisher_simple("/shm_advice_ledger", MaxSliceLen::const_new(1024 * 1024))
        .expect("publisher");
    let fork_after = iceoryx2_bb_posix::memory_mapping::shared_memory_dontfork_outcomes();
    let after = sweep_birth_exclusions_at_arm();
    assert!(
        fork_after.excluded > fork_before.excluded,
        "mapping a publisher's blocks records DONTFORK outcomes in the fork"
    );
    assert!(
        after.excluded >= before.excluded + (fork_after.excluded - fork_before.excluded),
        "the arm-time sweep includes the fork's outcomes: {before:?} -> {after:?}"
    );
}

#[test]
#[cfg(iceoryx2_shm_advice_at_mapping)]
fn cdylib_mapped_block_dontfork_failure_is_reported_at_arm() {
    use cerulion_core::state_carrier::sweep_birth_exclusions_at_arm;

    const ENV_CHILD: &str = "CER_SHM_ADVICE_CDYLIB_CHILD";

    if std::env::var_os(ENV_CHILD).is_some() {
        #[repr(C)]
        struct SockFilter {
            code: u16,
            jt: u8,
            jf: u8,
            k: u32,
        }
        #[repr(C)]
        struct SockFprog {
            len: u16,
            filter: *const SockFilter,
        }

        const BPF_LD_W_ABS: u16 = 0x20;
        const BPF_JMP_JEQ_K: u16 = 0x15;
        const BPF_RET_K: u16 = 0x06;
        const SECCOMP_RET_ALLOW: u32 = 0x7fff_0000;
        const SECCOMP_RET_ERRNO: u32 = 0x0005_0000;

        // Fail every madvise(..., MADV_DONTFORK) in this child with EPERM so
        // the cdylib's mapping-time call and the main process's arm-time pass
        // both hit a real kernel error without any release-build hook.
        let filter = [
            SockFilter {
                code: BPF_LD_W_ABS,
                jt: 0,
                jf: 0,
                k: 0,
            },
            SockFilter {
                code: BPF_JMP_JEQ_K,
                jt: 0,
                jf: 3,
                k: libc::SYS_madvise as u32,
            },
            SockFilter {
                code: BPF_LD_W_ABS,
                jt: 0,
                jf: 0,
                k: 32,
            },
            SockFilter {
                code: BPF_JMP_JEQ_K,
                jt: 0,
                jf: 1,
                k: libc::MADV_DONTFORK as u32,
            },
            SockFilter {
                code: BPF_RET_K,
                jt: 0,
                jf: 0,
                k: SECCOMP_RET_ERRNO | (libc::EPERM as u32),
            },
            SockFilter {
                code: BPF_RET_K,
                jt: 0,
                jf: 0,
                k: SECCOMP_RET_ALLOW,
            },
        ];
        let prog = SockFprog {
            len: filter.len() as u16,
            filter: filter.as_ptr(),
        };

        let cdylib_path = cerulion_core::testing::find_fixture_cdylib("test_node_cdylib");
        // SAFETY: test_node_cdylib is a workspace cdylib built against this repo.
        let lib = unsafe { libloading::Library::new(&cdylib_path) }.expect("load test_node_cdylib");
        type MapFn = unsafe extern "C" fn(*mut u8, usize, *mut usize) -> *mut std::ffi::c_void;
        type DropFn = unsafe extern "C" fn(*mut std::ffi::c_void);
        // SAFETY: symbols are exported by test_node_cdylib with matching signatures.
        let map_fn: libloading::Symbol<'_, MapFn> =
            unsafe { lib.get(b"cerulion_test_map_iox2_publisher\0") }.expect("map symbol");
        let drop_fn: libloading::Symbol<'_, DropFn> =
            unsafe { lib.get(b"cerulion_test_drop_iox2_publisher\0") }.expect("drop symbol");

        // SAFETY: PR_SET_NO_NEW_PRIVS + SECCOMP_MODE_FILTER apply only to this child.
        assert_eq!(
            unsafe { libc::prctl(libc::PR_SET_NO_NEW_PRIVS, 1, 0, 0, 0) },
            0,
            "PR_SET_NO_NEW_PRIVS failed: {}",
            std::io::Error::last_os_error()
        );
        assert_eq!(
            unsafe {
                libc::prctl(
                    libc::PR_SET_SECCOMP,
                    libc::SECCOMP_MODE_FILTER,
                    &prog as *const SockFprog,
                    0,
                    0,
                )
            },
            0,
            "PR_SET_SECCOMP failed: {}",
            std::io::Error::last_os_error()
        );

        let mut prefix_buf = [0u8; 128];
        let mut prefix_len = 0usize;
        // SAFETY: valid writable buffer; handle is dropped below.
        let handle = unsafe { map_fn(prefix_buf.as_mut_ptr(), prefix_buf.len(), &mut prefix_len) };
        assert!(
            !handle.is_null(),
            "cdylib must map an iceoryx2 publisher even when MADV_DONTFORK fails"
        );
        let cdylib_prefix = std::str::from_utf8(&prefix_buf[..prefix_len]).expect("utf8 prefix");
        assert!(
            !pools(cdylib_prefix).is_empty(),
            "cdylib-mapped iceoryx2 blocks must appear in /proc/self/maps"
        );

        let sweep = sweep_birth_exclusions_at_arm();
        // SAFETY: handle was returned by map_fn above.
        unsafe { drop_fn(handle) };

        assert!(
            sweep.failed >= 1,
            "main process arm-time sweep must report cdylib MADV_DONTFORK failure, got {sweep:?}"
        );
        assert_eq!(
            sweep.last_errno,
            libc::EPERM,
            "arm-time sweep must surface the EPERM from MADV_DONTFORK, got {sweep:?}"
        );
        assert!(
            !sweep.every_attempt_succeeded(),
            "every_attempt_succeeded must be false when a cdylib block fails, got {sweep:?}"
        );
        return;
    }

    let exe = std::env::current_exe().expect("current_exe");
    let out = std::process::Command::new(exe)
        .arg("--exact")
        .arg("cdylib_mapped_block_dontfork_failure_is_reported_at_arm")
        .arg("--nocapture")
        .env(ENV_CHILD, "1")
        .output()
        .expect("spawn child");
    assert!(
        out.status.success(),
        "cdylib child failed (status={}):\nstdout:\n{}\nstderr:\n{}",
        out.status,
        String::from_utf8_lossy(&out.stdout),
        String::from_utf8_lossy(&out.stderr),
    );
}

/// Measure the arm-time `/proc/self/maps` pass at ~11,000 VMAs.
/// Ignored in default PR CI so it does not add runtime; run explicitly with
/// `-- --ignored --exact measure_arm_time_pass_at_11000_mappings --nocapture`.
#[test]
#[ignore]
#[cfg(iceoryx2_shm_advice_at_mapping)]
fn measure_arm_time_pass_at_11000_mappings() {
    use cerulion_core::state_carrier::sweep_birth_exclusions_at_arm;
    use std::time::Instant;

    let root = IsolatedRoot::mint("shmadvbench");
    let mgr = manager(&root, "shmadvbench");
    let _pub = mgr
        .create_publisher_simple("/shm_advice_bench", MaxSliceLen::const_new(64 * 1024))
        .expect("publisher");

    // Create 11,000 distinct non-mergeable VMAs by alternating protections.
    let page_size = unsafe { libc::sysconf(libc::_SC_PAGESIZE) } as usize;
    let target_vmas = 11_000usize;
    let mut maps: Vec<*mut libc::c_void> = Vec::with_capacity(target_vmas);
    for i in 0..target_vmas {
        let prot = if i % 2 == 0 {
            libc::PROT_READ
        } else {
            libc::PROT_READ | libc::PROT_WRITE
        };
        let p = unsafe {
            libc::mmap(
                std::ptr::null_mut(),
                page_size,
                prot,
                libc::MAP_PRIVATE | libc::MAP_ANONYMOUS,
                -1,
                0,
            )
        };
        assert_ne!(p, libc::MAP_FAILED, "mmap failed at {i}");
        maps.push(p);
    }

    let vma_count = std::fs::read_to_string("/proc/self/maps")
        .expect("read /proc/self/maps")
        .lines()
        .count();
    assert!(
        vma_count >= target_vmas,
        "expected >= {target_vmas} VMAs, got {vma_count}"
    );

    // Warm up 2 passes, then measure 25 samples.
    for _ in 0..2 {
        let _ = sweep_birth_exclusions_at_arm();
    }
    let samples = 25usize;
    let mut durations_us = Vec::with_capacity(samples);
    for _ in 0..samples {
        let t0 = Instant::now();
        let sweep = sweep_birth_exclusions_at_arm();
        let dt_us = t0.elapsed().as_micros();
        assert!(sweep.excluded > 0, "must exclude iceoryx2 blocks");
        durations_us.push(dt_us);
    }

    for p in maps {
        unsafe {
            libc::munmap(p, page_size);
        }
    }

    durations_us.sort_unstable();
    let median_us = durations_us[samples / 2];
    let worst_us = *durations_us.last().unwrap();
    let min_us = *durations_us.first().unwrap();
    println!(
        "ARM_SWEEP_BENCH vma_count={vma_count} samples={samples} min_us={min_us} median_us={median_us} worst_us={worst_us}"
    );
}
