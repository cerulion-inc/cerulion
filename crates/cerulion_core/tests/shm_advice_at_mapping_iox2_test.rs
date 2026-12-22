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
    publisher.publish_raw(&[7u8; 64]).expect("publish");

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
