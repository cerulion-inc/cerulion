//! SHM footprint: Linux-only proof that the MADV_NOHUGEPAGE
//! mitigation actually applies to our iceoryx2 SHM pool VMAs.
//!
//! The pure `shm_vma_ranges` parser and the detect-and-warn half are covered
//! by in-crate unit tests that run everywhere. THIS test closes the loop: it
//! creates a real, oversized iceoryx2 publisher (firing the publisher-create
//! hook `shm_guard::advise_shm_pools_no_hugepage`), then inspects
//! `/proc/self/smaps` and asserts every one of our `iox2_` pool mappings now
//! carries the `nh` (no-hugepage) VmFlag that `MADV_NOHUGEPAGE` sets.
//!
//! It requires a real Linux kernel with `/proc/self/smaps` (macOS has none),
//! so it is `#[ignore]`d and Linux-only. Run it on a Linux host with:
//!
//! ```bash
//! cargo test -p cerulion_core --test shm_guard_madvise_iox2_test \
//!   -- --ignored --nocapture --test-threads=1
//! ```

use cerulion_core::transport::TransportManager;
use cerulion_core::wire::MaxSliceLen;
use serial_test::serial;

/// One `/proc/self/smaps` mapping: whether its header names an iceoryx2 pool
/// (a SHARED mapping whose pathname contains `iox2_`), plus the raw `VmFlags:`
/// value line if present.
struct SmapsBlock {
    is_iox2: bool,
    vmflags: Option<String>,
}

/// Parse `/proc/self/smaps` into per-mapping blocks. A block starts with a
/// header line whose FIRST token is a `START-END` hex range (smaps `Key:`
/// lines never contain `-`), followed by `Key: value` detail lines including a
/// `VmFlags:` line. smaps headers share the `range perms offset dev inode
/// pathname` shape of `/proc/self/maps`. We only need, per block, whether the
/// header names one of OUR SHARED `iox2_` pools and what its `VmFlags:` line
/// says.
fn parse_smaps_blocks(smaps: &str) -> Vec<SmapsBlock> {
    let mut blocks: Vec<SmapsBlock> = Vec::new();
    for line in smaps.lines() {
        let is_header = line
            .split_whitespace()
            .next()
            .is_some_and(|first| first.contains('-'));
        if is_header {
            // Scope to SHARED mappings: the header's perms token (2nd
            // whitespace field, e.g. `rw-s`) ends in `'s'`. Our real iceoryx2
            // SHM pool segments are MAP_SHARED; the test binary's OWN executable
            // (whose path contains `iox2_`) is a PRIVATE (`..p`) mapping that
            // /proc/self/smaps always lists — without the shared scope it would
            // misclassify as a pool block and break the every-block-has-`nh`
            // assertion below.
            let is_shared = line
                .split_whitespace()
                .nth(1)
                .is_some_and(|perms| perms.ends_with('s'));
            blocks.push(SmapsBlock {
                is_iox2: line.contains("iox2_") && is_shared,
                vmflags: None,
            });
        } else if let Some(rest) = line.strip_prefix("VmFlags:") {
            if let Some(current) = blocks.last_mut() {
                current.vmflags = Some(rest.trim().to_string());
            }
        }
    }
    blocks
}

/// Returns true iff `vmflags` (a space-separated token list) contains the
/// exact `nh` token (not a substring of some other flag).
fn vmflags_has_nh(vmflags: &str) -> bool {
    vmflags.split_whitespace().any(|tok| tok == "nh")
}

#[test]
#[ignore = "box-only: needs a real Linux /proc/self/smaps"]
#[serial]
fn advise_sets_nh_flag_on_our_iox2_pool_vmas() {
    let manager = TransportManager::get_or_init().expect("transport init");

    // A UNIQUE, oversized (128 MiB) topic. Oversized so the pool reservation is
    // large enough to be a THP candidate; unique so this test's mappings do not
    // collide with a concurrently-run graph. Creating it fires the
    // publisher-create hook (`shm_guard::advise_shm_pools_no_hugepage` with
    // `PoolAdviseSite::Publisher`, which DOES warn on an empty scan). Bind
    // (underscore-prefixed) to keep the mapping alive across the smaps read.
    let topic = format!("/madvise_{}", std::process::id());
    let _publisher = manager
        .create_publisher_simple(&topic, MaxSliceLen::const_new(128 * 1024 * 1024))
        .expect("create oversized publisher (fires the madvise hook)");

    let smaps = std::fs::read_to_string("/proc/self/smaps")
        .expect("Linux-only test: /proc/self/smaps must be readable on Linux");
    let blocks = parse_smaps_blocks(&smaps);

    let iox2_blocks: Vec<&SmapsBlock> = blocks.iter().filter(|b| b.is_iox2).collect();

    // (a) Anti-tautology: the scan/hook actually found our pool mappings. If
    // this is empty the assertion below would vacuously pass, so guard it.
    assert!(
        !iox2_blocks.is_empty(),
        "expected at least one iox2_ SHM pool mapping in /proc/self/smaps after \
         creating an oversized publisher — the hook or the scan did not run"
    );

    // (b) EVERY iox2_ pool mapping carries the `nh` VmFlag, proving
    // MADV_NOHUGEPAGE was actually applied to each of our pool VMAs.
    for block in &iox2_blocks {
        let vmflags = block
            .vmflags
            .as_deref()
            .expect("every smaps mapping block has a VmFlags: line");
        assert!(
            vmflags_has_nh(vmflags),
            "an iox2_ pool mapping is missing the `nh` (no-hugepage) VmFlag \
             (VmFlags: {vmflags}) — MADV_NOHUGEPAGE did not apply"
        );
    }

    // (c) NEGATIVE CONTROL: `nh` is SELECTIVE — set by OUR per-VMA madvise, not
    // ambient. Assert that at least one NON-iox2 mapping that HAS a `VmFlags:`
    // line does NOT carry the `nh` token. On a host where EVERY mapping carries
    // `nh` (e.g. a process-wide THP-disable), the primary (b) assertion would
    // be tautological; this control proves our per-VMA MADV_NOHUGEPAGE is the
    // thing setting `nh` on our pools.
    assert!(
        blocks
            .iter()
            .any(|b| !b.is_iox2 && b.vmflags.as_deref().is_some_and(|f| !vmflags_has_nh(f))),
        "expected at least one non-iox2 mapping WITHOUT the `nh` VmFlag — if EVERY \
         mapping carries `nh` (e.g. the host runs a process-wide THP-disable) the \
         primary per-VMA assertion above would be tautological rather than proving \
         our madvise is load-bearing"
    );
}

/// CI counterpart to the `#[ignore]`d `advise_sets_nh_flag_on_our_iox2_pool_vmas`
/// above. That test needs `/proc/self/smaps` (run by hand, `#[ignore]`d). THIS one
/// needs only `/proc/self/maps`, present on every Linux host INCLUDING CI, so it
/// is NOT `#[ignore]`d — it runs in the ordinary Linux CI suite (the whole
/// cerulion_core suite runs serially in CI). It guards the load-bearing
/// assumption that iceoryx2's real segment pathnames carry the `iox2_` prefix
/// that `shm_vma_ranges` (and thus the madvise mitigation) matches on: an
/// upstream segment-name rename fails THIS assertion in Linux CI, not only the
/// hand-run `smaps` test. macOS: cfg'd out (no `/proc`, no user-shm THP).
#[cfg(target_os = "linux")]
#[test]
#[serial]
fn iox2_marker_present_in_real_pool_maps_ci() {
    let manager = TransportManager::get_or_init().expect("transport init");

    // Unique + oversized (128 MiB) so the pool reservation is real and this
    // test's mappings do not collide with a concurrently-run graph. Creating it
    // maps a real iceoryx2 pool (and fires the madvise create-hook).
    let topic = format!("/marker_{}", std::process::id());
    let _publisher = manager
        .create_publisher_simple(&topic, MaxSliceLen::const_new(128 * 1024 * 1024))
        .expect("create oversized publisher (maps a real iox2_ pool)");

    let maps = std::fs::read_to_string("/proc/self/maps")
        .expect("Linux CI: /proc/self/maps must be readable");
    // A bare `maps.contains("iox2_")` is a TAUTOLOGY: the test binary's OWN path
    // (`…/deps/shm_guard_madvise_iox2_test-<hash>`) contains `iox2_` and is
    // always listed in /proc/self/maps as a PRIVATE (`..p`) mapping, so it would
    // pass even with no SHM pool mapped. Require a SHARED mapping (perms end in
    // `s`) instead — the exe is private, so this demands a real iceoryx2 SHM
    // segment, and an upstream segment-name prefix rename actually fails here.
    assert!(
        maps.lines().any(|l| l.contains("iox2_")
            && l.split_whitespace()
                .nth(1)
                .is_some_and(|perms| perms.ends_with('s'))),
        "expected a SHARED `iox2_` segment pathname in /proc/self/maps after \
         creating a real iceoryx2 pool — an upstream segment-name rename would \
         silently break the `shm_vma_ranges` scan the MADV_NOHUGEPAGE mitigation \
         depends on"
    );
}

/// Behavioral regression pin: creating a
/// SUBSCRIBER first (no publisher on the topic yet) must NOT emit the
/// MADV_NOHUGEPAGE scan-anomaly warn. The subscriber-create hook
/// `advise_shm_pools_no_hugepage(PoolAdviseSite::Subscriber)` runs here; because
/// a subscriber maps producer pools LAZILY, an empty `iox2_` scan at the
/// subscriber site is legitimate, so the anomaly warn is suppressed there
/// unconditionally. Without that suppression it spuriously fires AND burns
/// the one-shot `SHM_MITIGATION_ANOMALY_WARNED` token (masking every genuine
/// future broken-scan warn). A FULL revert of the gate (subscriber site warns on
/// an empty scan) re-emits the warn on this path and fails this test.
///
/// NON-FLAKY but a CONDITIONAL discriminator — read this before trusting it as a
/// mutation guard. On correct code the assertion holds regardless of the scan
/// count (the subscriber site structurally never reaches the warn), so it never
/// false-fails. Its power to ALSO catch the narrower mutation "subscriber site
/// re-wired to `Publisher`" depends on the scan being EMPTY here — and
/// `shm_vma_ranges` scans `/proc/self/maps` PROCESS-WIDE, not this one topic. A
/// sibling test's leftover publisher pool VMA (tests share this binary + the
/// `TransportManager` singleton) or a persistent iceoryx2 management/config
/// `iox2_` SHARED segment can leave `found > 0`, under which even the mis-wired
/// `Publisher` variant would not warn (`found != 0`) and this test passes
/// vacuously. The UNCONDITIONAL, hermetic guard for the gate DECISION is the
/// in-crate oracle-vector unit test `scan_anomaly_warns_only_for_publisher_
/// empty_scan`; THIS test adds real-subscriber-hook integration coverage plus a
/// full-revert behavioral pin.
///
/// Runs in Linux CI (NOT `#[ignore]`d — like `iox2_marker_present_..._ci`). The
/// actual subscriber-site `found` count is
/// recorded (see the `--nocapture` debug line) to confirm whether the mutation
/// discriminator is live on a given host. macOS: cfg'd out (the warn path is
/// Linux-only).
#[cfg(target_os = "linux")]
#[test]
#[serial]
#[tracing_test::traced_test]
fn subscriber_before_publisher_emits_no_scan_anomaly_warn_ci() {
    let manager = TransportManager::get_or_init().expect("transport init");

    // SUBSCRIBER FIRST: a unique topic with no publisher. `create_subscriber`
    // uses the open-or-create path, so it succeeds with no producer and fires
    // the subscriber-create madvise hook with (at most) an empty pool scan.
    let topic = format!("/sub_first_{}", std::process::id());
    let _subscriber = manager
        .create_subscriber(&topic)
        .expect("create subscriber-first (fires the subscriber madvise hook)");

    // The scan-anomaly warn carries the distinctive "scan is broken" phrase; it
    // must NOT have fired from the subscriber site. `logs_contain` is injected by
    // `#[traced_test]` and sees this test's captured tracing events.
    assert!(
        !logs_contain("scan is broken"),
        "subscriber-before-publisher must NOT emit the MADV_NOHUGEPAGE \
         scan-anomaly warn — an empty scan is legitimate at the subscriber site \
         (producer pools map lazily). Firing it here is the regression \
         that also burns the one-shot anomaly token, disabling all future \
         genuine broken-scan warns."
    );
}

/// The first service request and reply create and connect ports on first use,
/// and the server creates the per-client reply publisher lazily. With
/// per-mapping shared-memory advice, sending and taking the first request and
/// sending and taking the first reply must perform zero `/proc/self/maps`
/// scans.
/// Published iceoryx2 has no per-mapping advice and keeps the scan.
#[cfg(all(target_os = "linux", iceoryx2_shm_advice_at_mapping))]
#[test]
#[serial]
fn first_service_reply_performs_zero_maps_scans() {
    use cerulion_core::testing::IsolatedRoot;
    use cerulion_core::transport::service::{derive_client_guid, ServiceEnvelope};
    use cerulion_core::transport::shm_pool_advice_scans_run;
    use cerulion_core::transport::TransportConfig;
    use cerulion_core::wire::fnv1a_hash;

    let root = IsolatedRoot::mint("fr_scan");
    let manager = TransportManager::init_for_test(
        TransportConfig {
            node_name: format!("fr_{}", std::process::id()),
            ..Default::default()
        },
        root.config(),
    )
    .expect("isolated transport manager");

    let service = "/fr_scan";
    let slice = MaxSliceLen::const_new(64 * 1024);
    let req_hash = fnv1a_hash(b"first_reply_zero_scan_req");
    let resp_hash = fnv1a_hash(b"first_reply_zero_scan_resp");

    let mut server = manager
        .create_service_server(service, slice, req_hash, resp_hash)
        .expect("create service server");
    let guid = derive_client_guid("first_reply_zero_scan_client", service, 0);
    let mut client = manager
        .create_service_client(service, guid, slice, req_hash, resp_hash)
        .expect("create service client");

    let scans_before = shm_pool_advice_scans_run();

    let seq = client.send_request(b"first-request").expect("send request");

    let mut got_envelope: Option<ServiceEnvelope> = None;
    let mut got_req = Vec::new();
    let taken = server
        .try_take_one_request(|envelope, payload| {
            got_envelope = Some(envelope);
            got_req.extend_from_slice(payload);
        })
        .expect("take request");
    assert!(taken, "server must receive and serve the first request");
    let envelope = got_envelope.expect("request envelope must be present");
    assert_eq!(envelope.sequence, seq);
    assert_eq!(got_req, b"first-request");

    server
        .send_response(&envelope, b"first-reply")
        .expect("send first reply");

    let mut got_resp_seq: Option<i64> = None;
    let mut got_resp = Vec::new();
    let got_reply = client
        .try_take_one_response(|rseq, payload| {
            got_resp_seq = Some(rseq);
            got_resp.extend_from_slice(payload);
        })
        .expect("take first reply");
    assert!(got_reply, "client must receive the first reply");
    assert_eq!(got_resp_seq, Some(seq));
    assert_eq!(got_resp, b"first-reply");

    let scans_after = shm_pool_advice_scans_run();
    assert_eq!(
        scans_after - scans_before,
        0,
        "first service request and reply must not scan /proc/self/maps (scans before={scans_before}, after={scans_after})"
    );
}

/// Shared memory advice applied at mapping time, checked through the kernel's
/// own view (`VmFlags:` in `/proc/self/smaps`: `nh` is `MADV_NOHUGEPAGE`, `dc`
/// is `MADV_DONTFORK`) and through real `fork` children.
///
/// Built against the iceoryx2 fork that advises each shared memory block as it
/// is mapped, no create-time scan runs, so a block is covered only if the fork
/// advised it. Built against the released iceoryx2, the scan covers blocks that
/// exist when a port is created. The tests that check blocks mapped at port
/// creation hold either way. The late-mapping test does not: see its own note.
/// Address reuse is covered by a deterministic test in the fork.
///
/// Linux only: `/proc/self/smaps` and both advice values are Linux.
#[cfg(target_os = "linux")]
mod advice_at_mapping {
    use std::sync::Arc;

    use cerulion_core::testing::IsolatedRoot;
    use cerulion_core::transport::{TransportConfig, TransportManager};
    use cerulion_core::wire::MaxSliceLen;
    use serial_test::serial;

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
    #[serial]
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
    #[serial]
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
    #[serial]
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
    #[serial]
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
    #[serial]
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
            let lib =
                unsafe { libloading::Library::new(&cdylib_path) }.expect("load test_node_cdylib");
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
            let handle =
                unsafe { map_fn(prefix_buf.as_mut_ptr(), prefix_buf.len(), &mut prefix_len) };
            assert!(
                !handle.is_null(),
                "cdylib must map an iceoryx2 publisher even when MADV_DONTFORK fails"
            );
            let cdylib_prefix =
                std::str::from_utf8(&prefix_buf[..prefix_len]).expect("utf8 prefix");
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
            .arg("advice_at_mapping::cdylib_mapped_block_dontfork_failure_is_reported_at_arm")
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
    /// `-- --ignored --exact advice_at_mapping::measure_arm_time_pass_at_11000_mappings --nocapture`.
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
}
