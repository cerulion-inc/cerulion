// SPDX-License-Identifier: AGPL-3.0-only
//! Per-topic SHM cache-line "doorbell": a process-shared page the producer RINGS
//! after each publish and the consumer WAITS on, so the live loop wakes the instant
//! a producer rings and not only on the timer. Where the CPU carries a monitor-wait
//! primitive ([`crate::monitor_wait`]) the consumer arms it on the ring counter's
//! line; elsewhere the page carries a kernel wake word beside that counter (a
//! shared futex on Linux and Android, the os_sync word on macOS) and the consumer
//! blocks on it instead.
//!
//! # Why
//!
//! [`crate::monitor_wait`] parks the inter-step idle in a SHALLOW optimized CPU
//! state (no deep cpuidle C-state, hence no cold-wake), but on its own only the
//! TSC/event-stream timer wakes it — so it re-polls the iceoryx2 listener every
//! `recheck` (~100µs). To wake on DATA the instant it arrives, every
//! data-trigger topic gets one cache-line-aligned page that producer and consumer
//! both map: the producer `ring()`s on each publish, and the consumer waits on that
//! exact line, with `UMONITOR`/`MONITORX`/`WFE` where the CPU has them and with a kernel block
//! on the page's wake word where it does not, so a ring wakes the park with no
//! timer round-trip.
//!
//! # Mechanism (Linux and Android)
//!
//! `shm_open(O_CREAT|O_RDWR, <name>)` + `ftruncate(64)` + `mmap(MAP_SHARED)` → the
//! page head: the `AtomicU64` ring counter at offset 0, the 4-byte futex wake word
//! at offset 8 and the 4-byte `parked` claim count at offset 12, the macOS layout.
//! Two processes opening the SAME name map the SAME physical page (POSIX named
//! SHM), so a store in the publisher is observed in the consumer. 64 bytes = one
//! cache line, so the doorbell never false-shares with an adjacent topic. The seq is a RELATIVE counter: the consumer snapshots
//! it on attach and reads deltas, so a stale absolute value from a reused object
//! is harmless.
//!
//! # Naming (namespaced — kills cross-tenant collisions)
//!
//! `<ns>` is a caller-supplied namespace (a graph name or `$USER`) and it
//! partitions the name space, so two tenants never collide on a topic-hash even
//! if their FNV-64 hashes were to clash. The SHAPE is per-OS, because macOS caps
//! a POSIX SHM name at 31 characters: `/cer_db_<ns>_<fnv1a64(topic):016x>` on
//! Linux and Android, where the raw `<ns>` in the backing name names the deployment,
//! and `/cer_db_<fnv1a64(ns 0x1f topic):016x>` elsewhere, which folds both
//! components into one fixed-width token. The pure derivation lives in
//! `doorbell_shm_name`, hermetically testable on any OS, and both shapes are
//! pinned there on every OS.
//!
//! # Ownership / lifecycle (producer-owned RAII)
//!
//! The PRODUCER calls [`Doorbell::open_owned`]: it `O_CREAT`s the page, OWNS the
//! name (`owns_name == true`), rings it, and on `Drop` `shm_unlink`s the name
//! (best-effort) AND `munmap`s its mapping. A CONSUMER calls
//! [`Doorbell::open_unowned`]: it ALSO opens with `O_CREAT` (so it works even
//! when the producer is not up yet), but does NOT own the name — on `Drop` it
//! `munmap`s only, never unlinking. [`DoorbellRegistry`] holds one unowned
//! doorbell per data-trigger topic.
//!
//! # Crash / restart robustness
//!
//! A producer crash leaves an orphan `cer_db_*` POSIX SHM object, one per topic
//! (`/dev/shm/cer_db_*` on Linux, files under `CERULION_SHM_DIR` on Android,
//! and macOS exposes no such path). The object carries the 64-byte structure,
//! and on macOS it COSTS A PAGE: that target
//! reports a POSIX SHM object's size rounded up to a page, and this module's
//! measured note records an `ftruncate` to one byte short of the structure
//! reading back as 16384. `an_unsized_doorbell_object_is_sized_in_place` asserts
//! the other half, that an object left UNSIZED is sized in place and then reads
//! back at no less than the structure. A page per orphaned topic is the bound a
//! reader needs when deciding between a restart and a reboot.
//!
//! This is self-healing: the next producer's `O_CREAT` REUSES the
//! orphan, and because the counter is RELATIVE (consumers snapshot on attach and
//! read deltas) a stale absolute value is harmless. If a producer restarts and
//! re-creates a FRESH object (new inode) the consumer's old mapping points at
//! the orphan; [`DoorbellRegistry::reopen`] is the re-map seam for that case,
//! which the live loop does not call. Full restart-race
//! correctness is the runtime's timer-recheck backstop; this
//! module only guarantees it does not make that worse.
//!
//! On macOS a POSIX SHM object has no filesystem path, so an orphan there is
//! neither listable nor removable by hand the way a `/dev/shm` entry is. It is
//! REUSED in place by the next `O_CREAT` under the same name, and the page it
//! holds is freed only by an owner's `shm_unlink` or a reboot.
//!
//! A CONSUMER-ONLY topic (an absolute external `source:` / cross-process
//! producer with NO in-process [`Doorbell::open_owned`] producer to
//! `shm_unlink` the object) INTENTIONALLY leaves the same kind of orphan after
//! exit: [`Doorbell::open_unowned`] `O_CREAT`s the `cer_db_*` object but
//! never owns it, so on `Drop` it only `munmap`s. This orphan is BOUNDED (the
//! same one object per topic, a page of it on macOS) and SELF-HEALING: the next
//! `O_CREAT` (consumer or producer) reuses it, and the RELATIVE counter makes any
//! stale value harmless, the same property a producer-crash orphan has, so it
//! requires no extra cleanup.
//!
//! # Determinism firewall (NON-NEGOTIABLE)
//!
//! The doorbell seq is a WAKE SIGNAL ONLY — it changes only WHEN the live loop
//! wakes, NEVER what fires. The actual message is still read by
//! `step()`/`drain_level` from the iceoryx2 SHM queue; the doorbell value is
//! never consumed as data. See the firewall comment in
//! [`crate::graph::GraphRuntime`] and [`crate::monitor_wait`].
//!
//! # Targets
//!
//! - Linux: real POSIX named SHM (`shm_open`/`mmap`/`shm_unlink` via `libc`),
//!   rung by one `SeqCst` increment of the ring counter and one load of the
//!   page's `parked` count, heard by the CPU monitor-wait primitive
//!   (`UMONITOR`/`MONITORX`/`WFE`) armed on the same line where the CPU carries one. A
//!   consumer without one claims `parked` and blocks with `FUTEX_WAIT` on the
//!   page's wake word, bounded by its park slice; only while such a claim is
//!   held does a ring bump the word and issue one shared `FUTEX_WAKE`.
//! - Android: named shared-memory objects are files under `CERULION_SHM_DIR`,
//!   with the Linux page, ring and futex wake word. The park has no CPU
//!   monitor-wait primitive there, so a consumer always blocks on the word.
//! - `macos`: real POSIX named SHM too, plus a KERNEL WAKE WORD. There is no CPU
//!   monitor-wait primitive on this target, so a plain store is heard by nobody
//!   and a parked consumer would only re-poll at its pacing chunk. The page
//!   therefore carries a 4-byte wake epoch beside the ring counter: the producer
//!   bumps it and, only while a consumer holds the page's `parked` gate, issues
//!   `os_sync_wake_by_address_all`; the consumer blocks on it with
//!   `os_sync_wait_on_address_with_timeout`, bounded by the same park slice the
//!   pacing nap would have used. Same mechanism, same shared backend and same
//!   one-latch degradation as the barrier's step-start wake word and the credit
//!   word's producer wake. See [`wake_word_block_primitive_available`].
//! - everything else: a no-op stub over a boxed scratch word so the code
//!   COMPILES. `ring()`/`seq()` are no-ops; `addr()` returns a stable scratch
//!   address (so [`crate::monitor_wait`]'s no-op fallback has a valid pointer to
//!   ignore).
//!
//! # Why the open is FIRST-WINS, and never unlink-first
//!
//! Either side may arrive first and both must end up on the SAME physical page,
//! so neither side may unlink a name it did not just create. That is why this
//! module keeps its own open sequence rather than calling the crate's
//! unlink-first `create_exclusive` mechanic: unlinking would hand a late producer
//! a FRESH object while the consumer kept its mapping of the orphan, and a ring
//! on the new page would be heard by nobody.
//!
//! # Who a ring serves
//!
//! A kernel wake reaches a consumer only while that consumer is blocked, and a
//! consumer can be blocked while a publish happens only when the two run on
//! different live loops: two processes, or two executor units of one process.
//! Inside one live loop the publish runs in a step the parking thread itself
//! drives. The two sides are gated separately, and only one of them asks who the
//! peer is. A PRODUCER arms a doorbell for EVERY topic it publishes
//! while the policy permits one, because the consumers a ring can reach are not
//! knowable from the publishing graph: a graph running beside another one, an
//! `rmw_cerulion` wait set and a tool that subscribes are all blocked readers
//! this build never hears about. A CONSUMER opens a page only when one of its
//! declared trigger or sync-input topics admits a writer outside the graph its
//! live loop runs (its process's graph, or its executor unit's cut of it;
//! [`crate::graph`]'s `rung_topics`), which it reads off its own declarations.
//!
//! What a producer pays for a page nobody blocks on is one atomic on the ring
//! counter per publish, plus one load of the page's `parked` count on Linux and
//! Android and one cached backend read on macOS. The kernel wake stays behind
//! the page's `parked` claim, so a topic with no blocked consumer reaches no
//! syscall at all; `wake_syscall_counts` is where an operator reads how many
//! wakes were issued and how many found nobody.
//!
//! The plan's own statement of which outputs a sibling group reads
//! (`cerulion_cli_engine::multiprocess::WorkerPlan::sibling_consumed_topics`) is
//! still carried and still reported, beside the armed count on the live loop's
//! wait policy line. It is an observation of the planned cross-process edges, not
//! a gate: a consumer no plan named is woken by the ring like any other.
//!
//! An `rmw_cerulion` PUBLISHER arms its own bell at `rmw_create_publisher`,
//! independent of this gate, so an rmw to rmw hop wakes on the ring whatever the
//! policy here decides.

use std::io;
use std::sync::atomic::AtomicU64;
// The park slice the guard's kernel block is bounded by, on the targets where
// this module owns a wait.
#[cfg(any(target_os = "macos", target_os = "linux", target_os = "android"))]
use std::time::Duration;

/// Derive the POSIX SHM object name for `(ns, topic)`.
///
/// Per-OS shape, for the reason the credit word's name carries the same split:
/// - **Linux and Android**, [`doorbell_shm_name_verbose`]: `/cer_db_<ns>_<fnv1a64(topic):016x>`.
///   The raw `<ns>` in the Linux `/dev/shm` filename and Android backing-file
///   name is a deliberate debuggability aid.
/// - **macOS**, [`doorbell_shm_name_compact`]:
///   `/cer_db_<fnv1a64(ns 0x1f topic):016x>`, 24 chars. macOS caps POSIX SHM
///   names at 31 chars (`PSHMNAMLEN`, the leading slash included), and the
///   verbose form is `25 + len(ns)` chars, so it overruns that cap at a
///   seven-character `$USER`. BOTH components are therefore hashed into one
///   fixed-width token.
///
/// Either shape preserves the tenant partition (a different `ns` gives a
/// different name; the compact form separates `ns` from `topic` with a 0x1F unit
/// separator so `("ab","c")` and `("a","bc")` can never alias). Pure (no I/O), so
/// both are hermetically testable on every OS. Stable across processes, so the
/// producer and consumer of the same `(ns, topic)` derive the same name → map
/// the same page. This is also the registry's dedup key.
///
/// Gated to the targets that MAP a page plus `test`: the no-op stub derives no
/// name at all, so compiling this there is dead code the workspace lint denies.
#[cfg(any(target_os = "linux", target_os = "android", target_os = "macos", test))]
fn doorbell_shm_name(ns: &str, topic: &str) -> String {
    #[cfg(any(target_os = "linux", target_os = "android"))]
    {
        doorbell_shm_name_verbose(ns, topic)
    }
    #[cfg(not(any(target_os = "linux", target_os = "android")))]
    {
        doorbell_shm_name_compact(ns, topic)
    }
}

/// Test seam: does the named shared memory object for `(ns, topic)` EXIST, without
/// creating one?
///
/// `shm_open` without `O_CREAT`, so a miss leaves the namespace as it found it.
/// The mode argument is passed because the Linux and Android bindings declare it
/// as a fixed parameter (`libc`'s Apple declaration is variadic); it is ignored
/// without `O_CREAT`.
///
/// This is the oracle for "this graph mapped no doorbell page": a registry object
/// count cannot tell an absent page from a page some other process created, and
/// this can. It answers for ONE name, not for the namespace, so a multi-topic
/// graph needs one call per topic.
///
/// A `false` means ENOENT and nothing else: any other errno PANICS, because an
/// `EACCES` or an `EMFILE` reported as "absent" would make a negative assertion
/// pass on a run that did create the page.
///
/// `false` on a target with no real page, where nothing is ever created.
#[cfg(any(test, feature = "test-helpers"))]
pub fn shm_object_exists_for_test(ns: &str, topic: &str) -> bool {
    #[cfg(any(target_os = "linux", target_os = "android", target_os = "macos"))]
    {
        let name = doorbell_shm_name(ns, topic);
        let c = std::ffi::CString::new(name.as_str()).expect("a derived name holds no NUL");
        // SAFETY: `c` is a NUL-terminated C string that outlives the call; the
        // flags carry no `O_CREAT`, so the call creates nothing and the only
        // outcomes are a descriptor or an errno. The mode is required by the
        // Linux binding's fixed arity and ignored by the kernel without `O_CREAT`.
        let fd = unsafe { crate::posix_shm::shm_open(c.as_ptr(), libc::O_RDONLY, 0) };
        if fd >= 0 {
            // SAFETY: `fd` is a descriptor this call just obtained.
            unsafe { libc::close(fd) };
            return true;
        }
        let errno = io::Error::last_os_error().raw_os_error().unwrap_or(0);
        assert_eq!(
            errno,
            libc::ENOENT,
            "the existence probe for {name:?} failed with errno {errno}, which is \
             not ENOENT, so a false here would report a page as absent that this \
             call simply could not open"
        );
        false
    }
    #[cfg(not(any(target_os = "linux", target_os = "android", target_os = "macos")))]
    {
        let _ = (ns, topic);
        false
    }
}

/// The Linux and Android name shape: `ns` verbatim (deployment-visible in its backing name),
/// `topic` hashed. See [`doorbell_shm_name`].
///
/// The hash is the crate's shared FNV-1a-64 rather than a second copy of the
/// constants; it is the same function the inline copy computed, so every name
/// this has ever produced is byte-identical (pinned by
/// `the_linux_name_shape_is_byte_stable`).
#[cfg(any(target_os = "linux", target_os = "android", test))]
fn doorbell_shm_name_verbose(ns: &str, topic: &str) -> String {
    let h = crate::shm_map::fnv1a64(topic.as_bytes());
    format!("/cer_db_{ns}_{h:016x}")
}

/// The macOS POSIX SHM name cap, `PSHMNAMLEN`, the leading slash included. Not
/// exposed by `libc`, so it is spelled here once and the compact shape is
/// measured against it rather than against a number typed into a test.
#[cfg(any(target_os = "macos", test))]
const PSHM_NAME_MAX: usize = 31;

/// The macOS-safe name shape: fixed width, under [`PSHM_NAME_MAX`] for ANY
/// `(ns, topic)`. The 0x1F unit separator keeps the split unambiguous. See
/// [`doorbell_shm_name`].
///
/// Gated to the targets that DERIVE a name plus `test`: a target with neither a
/// real page nor a wake word maps nothing and never asks for one, so compiling
/// it there is dead code the workspace lint denies.
#[cfg(any(target_os = "macos", test))]
fn doorbell_shm_name_compact(ns: &str, topic: &str) -> String {
    // hot-path-alloc-ok: name derivation runs only at create/open (cold path).
    let mut key = Vec::with_capacity(ns.len() + 1 + topic.len());
    key.extend_from_slice(ns.as_bytes());
    key.push(0x1f);
    key.extend_from_slice(topic.as_bytes());
    let h = crate::shm_map::fnv1a64(&key);
    let name = format!("/cer_db_{h:016x}");
    debug_assert!(
        name.len() <= PSHM_NAME_MAX,
        "the compact shape is fixed-width and must fit the {PSHM_NAME_MAX}-char \
         cap for every input: {name}"
    );
    name
}

/// Deduplicate `topics` preserving the order given: the registry maps one
/// doorbell per UNIQUE topic, and the order it is handed is the order
/// `slot_of` and a baseline taken from `snapshot_all` both read.
///
/// Pure (no I/O / no SHM), so the order/dedup contract is testable without
/// mapping anything.
fn dedup_topics(topics: &[String]) -> Vec<String> {
    let mut seen = std::collections::HashSet::new();
    let mut out = Vec::with_capacity(topics.len());
    for t in topics {
        if seen.insert(t.as_str()) {
            out.push(t.clone());
        }
    }
    out
}

/// The default SHM doorbell namespace for this process: `$USER`, or the literal
/// `"cerulion"` when `USER` is unset/empty (containers, systemd units). Both a
/// producer ([`Doorbell::open_owned`]) and a consumer ([`DoorbellRegistry`]) in
/// the same process derive the SAME value, so they agree on the object name
/// `doorbell_shm_name` derives and map the same page. `$USER`-based (not
/// graph-name-based) so it is also stable across a single user's processes —
/// forward-compatible with the p4 cross-process doorbell. A different `$USER`
/// gives a different name under either shape, which kills cross-tenant
/// collisions: the Linux and Android shape carries it as a literal segment, the compact
/// shape folds it into the hashed key behind a unit separator.
pub fn default_namespace() -> String {
    namespace_from(std::env::var("USER").ok().as_deref())
}

/// Pure core of [`default_namespace`] (no env read) — `user` when present and
/// non-empty, else the `"cerulion"` fallback. Factored out so the fallback is
/// hermetically testable without mutating the process environment.
fn namespace_from(user: Option<&str>) -> String {
    user.filter(|s| !s.is_empty())
        .map(str::to_string)
        .unwrap_or_else(|| "cerulion".to_string())
}

#[cfg(any(target_os = "linux", target_os = "android"))]
mod imp {
    use super::doorbell_shm_name;
    use std::ffi::CString;
    use std::io;
    use std::os::raw::c_void;
    use std::sync::atomic::{AtomicU32, AtomicU64, Ordering};
    use std::time::Duration;

    /// 64 bytes, one cache line, so a topic's doorbell never false-shares with
    /// an adjacent topic's. The leading [`DoorbellShared`] uses the first 16.
    const DOORBELL_BYTES: usize = 64;

    /// The mapped doorbell page's head, laid out exactly as the macOS page.
    ///
    /// `seq` is the ring counter the CPU monitor-wait park arms on (offset 0, the
    /// address [`Doorbell::addr`] hands out). `wake_seq` is the kernel wait/wake
    /// word a consumer with no CPU monitor-wait primitive blocks on with
    /// `FUTEX_WAIT`, and `parked` counts the consumers holding a claim on that
    /// word right now. The ringer reads `parked` after every ring counter bump and
    /// bumps `wake_seq` and issues `FUTEX_WAKE` only when it is non-zero. A
    /// consumer that parks in hardware never takes a claim, so on a host whose CPU
    /// carries a monitor-wait primitive a ring is one increment and one load.
    ///
    /// A page rung by a build that never bumps `wake_seq` leaves a blocked
    /// consumer to its bounded cap, which is the recheck it would have run anyway.
    ///
    /// A consumer SIGKILLed inside its block never runs its guard's `Drop` and
    /// leaks its claim. The cost is latency only: every later ring on the page
    /// pays the word bump and one `FUTEX_WAKE` that finds nobody, which
    /// [`super::wake_syscall_counts`] reports as wakes with no waiter. The claim
    /// clears only when a producer creates a FRESH page; an orphan reused after a
    /// crash is attached with its stale claim intact, and on a consumer-only
    /// topic, which no owner ever unlinks, the claims of successive crashed
    /// consumers add up until the machine reboots.
    #[repr(C)]
    struct DoorbellShared {
        seq: AtomicU64,
        wake_seq: AtomicU32,
        parked: AtomicU32,
    }

    const _: () = assert!(
        core::mem::size_of::<DoorbellShared>() <= DOORBELL_BYTES,
        "DoorbellShared must fit the cache line the page maps"
    );
    const _: () = assert!(
        core::mem::offset_of!(DoorbellShared, seq) == 0,
        "seq must sit at offset 0, the address the CPU monitor-wait park arms on"
    );
    const _: () = assert!(
        core::mem::offset_of!(DoorbellShared, wake_seq) == 8,
        "wake_seq must sit at offset 8 (4-byte aligned) as the futex word"
    );
    const _: () = assert!(
        core::mem::offset_of!(DoorbellShared, parked) == 12,
        "parked must sit at offset 12, in the same cache line as the word it gates"
    );

    /// A process-shared SHM doorbell: one cache-line page holding the ring
    /// counter and its futex wake word (`DoorbellShared`).
    ///
    /// Construct via [`Doorbell::open_owned`] (producer — owns + `shm_unlink`s
    /// the name on drop) or [`Doorbell::open_unowned`] (consumer — maps only).
    #[must_use = "the doorbell is unmapped (and, if owned, shm_unlink'd) on drop — bind it to a named local for the desired scope"]
    pub struct Doorbell {
        /// Base of the `MAP_SHARED` page, read as a [`DoorbellShared`].
        ptr: *mut DoorbellShared,
        /// The POSIX SHM object name — retained so an OWNED doorbell can
        /// `shm_unlink` it on drop.
        name: CString,
        /// The topic this doorbell belongs to, the key every failure event on
        /// this page carries: the object name hashes the topic, so it names
        /// nothing an operator can look up.
        topic: String,
        /// `true` for a producer-created doorbell that owns the name and must
        /// `shm_unlink` it on drop; `false` for a consumer mapping (munmap only).
        owns_name: bool,
    }

    // SAFETY: the doorbell is a `DoorbellShared` in a shared page. Every access
    // to the page goes through its atomics or through a futex syscall on its
    // 4-byte wake word, so it is sound to send/share the handle across threads
    // (the OS keeps the page coherent across mappings; the atomics give the
    // intra-process ordering). `name`/`topic`/`owns_name` are plain Send+Sync
    // data.
    unsafe impl Send for Doorbell {}
    unsafe impl Sync for Doorbell {}

    impl Doorbell {
        /// Open (or create) the doorbell for `(ns, topic)` as the OWNER (the
        /// producer). `O_CREAT`s the page and takes ownership of the name, so
        /// drop `shm_unlink`s it.
        pub fn open_owned(ns: &str, topic: &str) -> io::Result<Self> {
            Self::open(ns, topic, true)
        }

        /// Open (or create) the doorbell for `(ns, topic)` as a CONSUMER. Also
        /// `O_CREAT`s (works before the producer is up), but does NOT own the
        /// name — drop `munmap`s only, never unlinking.
        pub fn open_unowned(ns: &str, topic: &str) -> io::Result<Self> {
            Self::open(ns, topic, false)
        }

        /// Shared open path. Producer (`owns_name`) and consumer of the same
        /// `(ns, topic)` map the SAME physical page.
        fn open(ns: &str, topic: &str, owns_name: bool) -> io::Result<Self> {
            let name = CString::new(doorbell_shm_name(ns, topic))
                .map_err(|e| io::Error::new(io::ErrorKind::InvalidInput, e))?;
            // SAFETY: FFI to POSIX named SHM. `name` is a valid C string; mode
            // 0o600 restricts the object to the owner.
            let fd = unsafe {
                crate::posix_shm::shm_open(
                    name.as_ptr(),
                    libc::O_CREAT | libc::O_RDWR,
                    0o600 as libc::mode_t,
                )
            };
            if fd < 0 {
                return Err(io::Error::last_os_error());
            }
            // SAFETY: size the (possibly freshly-created) object to one cache
            // line. Idempotent if another process already created+sized it.
            if unsafe { libc::ftruncate(fd, DOORBELL_BYTES as libc::off_t) } < 0 {
                let err = io::Error::last_os_error();
                // SAFETY: fd is the descriptor we just opened.
                unsafe { libc::close(fd) };
                return Err(err);
            }
            // SAFETY: map the shared page read/write. `MAP_SHARED` is what makes
            // a producer store visible to the consumer's mapping.
            let addr = unsafe {
                libc::mmap(
                    std::ptr::null_mut(),
                    DOORBELL_BYTES,
                    libc::PROT_READ | libc::PROT_WRITE,
                    libc::MAP_SHARED,
                    fd,
                    0,
                )
            };
            // The fd can be closed once mapped — the mapping keeps the object
            // alive.
            // SAFETY: fd is the descriptor we just opened (and have now mapped).
            unsafe { libc::close(fd) };
            if addr == libc::MAP_FAILED {
                return Err(io::Error::last_os_error());
            }
            Ok(Self {
                ptr: addr as *mut DoorbellShared,
                name,
                topic: topic.to_string(),
                owns_name,
            })
        }

        fn shared(&self) -> &DoorbellShared {
            // SAFETY: `ptr` is a live, page-aligned mapping of DOORBELL_BYTES, and
            // DoorbellShared fits it (asserted above); every field is an atomic.
            unsafe { &*self.ptr }
        }

        /// Ring the doorbell: bump `seq`, which wakes a consumer parked with
        /// `UMONITOR`/`MONITORX`/`WFE` on this line, then read `parked`. Only while a
        /// consumer holds a claim on the futex word does the ring bump the word
        /// and issue one shared `FUTEX_WAKE`.
        ///
        /// # Cost on the publish path
        ///
        /// With no claim on the page: one locked increment and one load from the
        /// cache line that increment holds (`lock xadd` and a plain `mov` on
        /// x86_64, `ldaddal` and `ldar` on aarch64). That is the whole cost on a
        /// host whose consumers park in hardware, because they never claim the
        /// word. With a claim: a second increment into the same line and one
        /// `FUTEX_WAKE`.
        ///
        /// # Ordering
        ///
        /// The `seq` increment and the `parked` load are both `SeqCst`, and they
        /// pair with the parker's claim, its `SeqCst` fence and its re-read of
        /// `seq` (`park_enter`, then the caller's ring delta re-derive): in the
        /// single total order either this load sees the claim or the parker's
        /// re-read sees this increment, so a parker never blocks on a ring this
        /// ringer passed by. The word bump comes after the increment with
        /// `Release`, so a parker whose word snapshot already reads it also reads
        /// the increment at its re-derive and does not block.
        pub fn ring(&self) {
            let s = self.shared();
            s.seq.fetch_add(1, Ordering::SeqCst);
            if s.parked.load(Ordering::SeqCst) == 0 {
                return;
            }
            s.wake_seq.fetch_add(1, Ordering::Release);
            self.futex_wake();
        }

        /// One shared `FUTEX_WAKE` on the wake word, waking every consumer
        /// blocked on it (each re-derives its own ring delta).
        ///
        /// The rc is classified rather than discarded: a positive count closes an
        /// open failure regime, zero is a wake that found nobody (the leaked claim
        /// reading `wake_syscall_counts` reports), and `-1` goes through the wake
        /// side's flood latch, because a host whose wake fails leaves every
        /// blocked consumer to its cap and the producer is the only process that
        /// sees the errno.
        #[inline]
        fn futex_wake(&self) {
            // SAFETY: `wake_seq` is a live, 4-byte-aligned u32 in this MAP_SHARED
            // mapping. FUTEX_WAKE without FUTEX_PRIVATE_FLAG keys on the shared
            // page, so a waiter in another process or on another mapping of it
            // is woken; it reads no memory beyond the word.
            let rc = unsafe {
                libc::syscall(
                    libc::SYS_futex,
                    &self.shared().wake_seq as *const AtomicU32,
                    libc::FUTEX_WAKE,
                    i32::MAX,
                    std::ptr::null::<libc::timespec>(),
                    std::ptr::null::<u32>(),
                    0u32,
                )
            };
            super::note_wake_syscall();
            if rc >= 0 {
                if rc == 0 {
                    super::note_wake_found_nobody();
                }
                // Gated on a relaxed load, never on the lock: this is the arm every
                // publish to a claimed page takes.
                if super::wake_regime_is_open() {
                    super::note_wake_recovered();
                }
                return;
            }
            let errno = io::Error::last_os_error().raw_os_error().unwrap_or(0);
            use crate::transport::failure_regime_latch::RegimeDecision;
            match super::note_wake_errno() {
                RegimeDecision::Loud => tracing::warn!(
                    topic = %self.topic,
                    errno,
                    "doorbell wake word FUTEX_WAKE failed; a consumer blocked on this topic \
                     waits out its park slice instead of being woken by this publish"
                ),
                RegimeDecision::Suppressed { suppressed } => tracing::debug!(
                    topic = %self.topic,
                    errno,
                    suppressed,
                    "doorbell wake word FUTEX_WAKE failed; a consumer blocked on this topic \
                     waits out its park slice instead of being woken by this publish"
                ),
                RegimeDecision::StillFailing { total, suppressed } => tracing::warn!(
                    topic = %self.topic,
                    errno,
                    total_failures = total,
                    suppressed,
                    "doorbell wake word FUTEX_WAKE failed; a consumer blocked on this topic \
                     waits out its park slice instead of being woken by this publish"
                ),
            }
        }

        /// Current ring count (`Acquire` load). The consumer snapshots this
        /// before parking and re-checks it after, to detect a ring. RELATIVE:
        /// compare against a snapshot, never an absolute baseline.
        pub fn seq(&self) -> u64 {
            self.shared().seq.load(Ordering::Acquire)
        }

        /// The watched address for `UMONITOR`/`MONITORX`/`WFE` (the ring counter's location).
        pub fn addr(&self) -> *const AtomicU64 {
            &self.shared().seq as *const AtomicU64
        }

        #[cfg(test)]
        pub fn parked_for_test(&self) -> u32 {
            self.shared().parked.load(Ordering::Acquire)
        }

        pub(super) fn wake_seq_snapshot(&self) -> u32 {
            self.shared().wake_seq.load(Ordering::Acquire)
        }

        /// Claim a blocked consumer on this page. The `SeqCst` fence after the
        /// claim is the parker's half of the pairing [`Self::ring`] describes: it
        /// orders the claim before the caller's word snapshot and its re-read of
        /// `seq`.
        pub(super) fn park_enter(&self) {
            self.shared().parked.fetch_add(1, Ordering::AcqRel);
            core::sync::atomic::fence(Ordering::SeqCst);
        }

        /// Release the claim [`Self::park_enter`] took, never below zero.
        pub(super) fn park_exit(&self) {
            let parked = &self.shared().parked;
            let mut cur = parked.load(Ordering::Acquire);
            loop {
                debug_assert!(cur != 0, "park_exit without a matching park_enter");
                let Some(next) = super::parked_decrement(cur) else {
                    // Unreachable through the guard, so reaching it means the
                    // shared count was written by something else; the note is the
                    // only evidence a release build leaves.
                    super::note_parked_gate_underflow();
                    return;
                };
                match parked.compare_exchange_weak(cur, next, Ordering::AcqRel, Ordering::Acquire) {
                    Ok(_) => return,
                    Err(seen) => cur = seen,
                }
            }
        }

        /// Block on the futex word until a ring moves it from `snapshot` or `cap`
        /// elapses. `RingPending` when the word already moved (no block), `Parked`
        /// after a completed wait (woken, timed out or interrupted), and
        /// `Unavailable` for a zero cap or a failed wait, so the caller paces with
        /// its own nap. A failed wait goes through the wait side's flood latch
        /// with its errno and the topic: the first of a regime is a warn, repeats
        /// are downgraded and re-announced at each decade, and the next wait that
        /// runs closes the regime. Record-only: it changes only WHEN the park
        /// returns, never what the step reads.
        pub(super) fn park_wait_ring(
            &self,
            snapshot: u32,
            cap: Duration,
        ) -> crate::monitor_wait::AddrParkOutcome {
            use crate::monitor_wait::AddrParkOutcome;
            if cap.is_zero() {
                return AddrParkOutcome::Unavailable;
            }
            let word = &self.shared().wake_seq;
            if word.load(Ordering::Acquire) != snapshot {
                return AddrParkOutcome::RingPending;
            }
            let timeout = libc::timespec {
                tv_sec: cap.as_secs() as libc::time_t,
                tv_nsec: libc::c_long::from(cap.subsec_nanos()),
            };
            // SAFETY: `word` is a live, 4-byte-aligned u32 in this MAP_SHARED
            // mapping; `timeout` is a valid relative timespec on this frame. A
            // shared FUTEX_WAIT returns at once with EAGAIN when the word no longer
            // equals `snapshot`.
            let rc = unsafe {
                libc::syscall(
                    libc::SYS_futex,
                    word as *const AtomicU32,
                    libc::FUTEX_WAIT,
                    snapshot,
                    &timeout as *const libc::timespec,
                    std::ptr::null::<u32>(),
                    0u32,
                )
            };
            let errno = if rc == 0 {
                0
            } else {
                io::Error::last_os_error().raw_os_error().unwrap_or(0)
            };
            if let Some(outcome) = futex_wait_outcome(rc, errno) {
                super::note_wait_recovered();
                return outcome;
            }
            use crate::transport::failure_regime_latch::RegimeDecision;
            match super::note_wait_errno() {
                RegimeDecision::Loud => tracing::warn!(
                    topic = %self.topic,
                    errno,
                    "doorbell wake word FUTEX_WAIT failed; this park takes its bounded \
                     recheck nap instead of the kernel block for as long as the errno \
                     persists"
                ),
                RegimeDecision::Suppressed { suppressed } => tracing::debug!(
                    topic = %self.topic,
                    errno,
                    suppressed,
                    "doorbell wake word FUTEX_WAIT failed; this park takes its bounded \
                     recheck nap instead of the kernel block for as long as the errno \
                     persists"
                ),
                RegimeDecision::StillFailing { total, suppressed } => tracing::warn!(
                    topic = %self.topic,
                    errno,
                    total_failures = total,
                    suppressed,
                    "doorbell wake word FUTEX_WAIT failed; this park takes its bounded \
                     recheck nap instead of the kernel block for as long as the errno \
                     persists"
                ),
            }
            AddrParkOutcome::Unavailable
        }
    }

    /// What one shared `FUTEX_WAIT` on the wake word ended as, from its rc and
    /// errno: a return of `0` (a wake), `ETIMEDOUT` (the cap) and `EINTR` (a
    /// signal) are a wait that ran, `EAGAIN` is the word having moved before the
    /// kernel compared it, and every other errno is `None`, a failed wait the
    /// caller reports.
    pub(super) fn futex_wait_outcome(
        rc: libc::c_long,
        errno: i32,
    ) -> Option<crate::monitor_wait::AddrParkOutcome> {
        use crate::monitor_wait::AddrParkOutcome;
        if rc == 0 {
            return Some(AddrParkOutcome::Parked);
        }
        match errno {
            libc::EAGAIN => Some(AddrParkOutcome::RingPending),
            libc::ETIMEDOUT | libc::EINTR => Some(AddrParkOutcome::Parked),
            _ => None,
        }
    }

    impl Drop for Doorbell {
        fn drop(&mut self) {
            // SAFETY: unmap the page we mapped in `open`.
            unsafe {
                libc::munmap(self.ptr as *mut c_void, DOORBELL_BYTES);
            }
            if self.owns_name {
                // SAFETY: best-effort unlink of the name THIS doorbell created
                // and owns. Ignoring the result is intentional — a concurrent
                // unlink (or already-gone name) is benign. Existing consumer
                // mappings keep the inode alive until they unmap.
                unsafe {
                    crate::posix_shm::shm_unlink(self.name.as_ptr());
                }
            }
        }
    }
}

#[cfg(target_os = "macos")]
mod imp {
    use super::doorbell_shm_name;
    use super::OpenAttemptKind as OpenAttempt;
    // The os_sync operand size the barrier and the credit word already wait and
    // wake on: 4 bytes. Imported rather than re-declared, because an operand
    // size the kernel refuses latches the whole os_sync family off for the
    // process, so the three wake words share one width or they degrade apart.
    use crate::barrier::OS_SYNC_WORD_SIZE;
    use crate::os_sync::{
        os_sync_backend, os_sync_errno_is_benign, os_sync_errno_is_unrecoverable,
    };
    use std::ffi::CString;
    use std::io;
    use std::os::raw::c_void;
    use std::sync::atomic::{AtomicU32, AtomicU64, Ordering};
    use std::time::Duration;

    /// 64 bytes, one cache line, exactly as the Linux and Android page: a topic's doorbell
    /// never false-shares with an adjacent topic's. The leading
    /// [`DoorbellShared`] uses the first 16.
    const DOORBELL_BYTES: usize = 64;

    /// The page size the open path measures an object against, so a test's
    /// fixture is DERIVED from the bound rather than typed beside it.
    #[cfg(all(test, target_os = "macos"))]
    pub(super) fn page_bytes() -> usize {
        DOORBELL_BYTES
    }

    /// The mapped doorbell page's head.
    ///
    /// `seq` is the RELATIVE ring counter, byte-for-byte the contract the Linux and Android
    /// page carries (consumers snapshot it and read deltas). `wake_seq` and
    /// `parked` are the kernel wake word, laid out exactly as the barrier's and
    /// the credit word's: the ringer bumps the epoch and issues the wake syscall
    /// only when somebody holds a parked bit, so a ring with nobody blocked stays
    /// atomics-only.
    #[repr(C)]
    struct DoorbellShared {
        /// Ring count. `Release`-bumped by the producer on every publish;
        /// `Acquire`-read by the consumer's poll-all delta.
        seq: AtomicU64,
        /// The kernel wait/wake compare word. Bumped alongside `seq`, read as the
        /// parker's snapshot, never consumed as data.
        wake_seq: AtomicU32,
        /// How many consumers are kernel-blocked on `wake_seq` right now. Read
        /// by the ringer as a SYSCALL GATE: zero means nobody is waiting and the
        /// ring stays atomics-only.
        ///
        /// A COUNT, not the rank bitmask the barrier and the credit word use. A
        /// doorbell page belongs to ONE topic and the park blocks the ONE
        /// live-loop thread of a consuming process, so there is no rank to index
        /// and no ceiling to run out of; several processes consuming one topic
        /// simply add up, and the wake is wake-all, so the ringer never needs to
        /// know which of them is waiting.
        ///
        /// A consumer SIGKILLed inside its block never runs its guard's `Drop`
        /// and leaks its claim. The cost is latency only: every later ring pays
        /// one wake syscall for a waiter that is not there. Correctness is
        /// untouched, because the claim only ever gates a wake. The barrier's
        /// equivalent stale bit is swept by the supervisor, which knows the dead
        /// rank; there is no rank to name here, so there is no sweep. The claim
        /// clears only when a producer creates a FRESH page, which needs the
        /// previous owner's `Drop` to have unlinked the name first: an orphan
        /// reused after a crash is attached with its stale claim intact, and on
        /// a consumer-only topic, which no owner ever unlinks, the claims of
        /// successive crashed consumers add up for the life of the machine.
        parked: AtomicU32,
    }

    const _: () = assert!(
        core::mem::size_of::<DoorbellShared>() <= DOORBELL_BYTES,
        "DoorbellShared must fit the cache line the page maps"
    );
    const _: () = assert!(
        core::mem::offset_of!(DoorbellShared, seq) == 0,
        "seq must sit at offset 0 so addr() keeps the Linux and Android page contract"
    );
    const _: () = assert!(
        core::mem::offset_of!(DoorbellShared, wake_seq) == 8,
        "wake_seq must sit at offset 8 (4-byte aligned) as the kernel wait/wake address"
    );
    const _: () = assert!(
        core::mem::offset_of!(DoorbellShared, parked) == 12,
        "parked must sit at offset 12, in the same cache line as the epoch it gates"
    );

    /// A process-shared SHM doorbell with a kernel wake word.
    ///
    /// Construct via [`Doorbell::open_owned`] (producer, unlinks the name on
    /// drop) or [`Doorbell::open_unowned`] (consumer, unmaps only).
    #[must_use = "the doorbell is unmapped (and, if owned, shm_unlink'd) on drop - bind it to a named local for the desired scope"]
    pub struct Doorbell {
        /// Base of the `MAP_SHARED` page, read as a [`DoorbellShared`].
        ptr: *mut DoorbellShared,
        /// The POSIX SHM object name, retained so an OWNED doorbell can unlink it.
        name: CString,
        /// The topic this doorbell belongs to, retained as the SITE KEY every
        /// flood-suppressed event on this page carries. The object name is no
        /// substitute: the macOS shape is a bare hash of namespace and topic, so a
        /// log line naming it tells an operator nothing they can look up.
        topic: String,
        /// `true` for a producer-created doorbell that owns the name.
        owns_name: bool,
    }

    // SAFETY: every access goes through the atomics in the shared page. The OS
    // keeps the page coherent across mappings; the atomics give the intra-process
    // ordering. `name`/`owns_name` are plain Send+Sync data.
    unsafe impl Send for Doorbell {}
    unsafe impl Sync for Doorbell {}

    impl Doorbell {
        /// Open (or create) the doorbell for `(ns, topic)` as the OWNER (the
        /// producer): drop unlinks the name.
        pub fn open_owned(ns: &str, topic: &str) -> io::Result<Self> {
            Self::open(ns, topic, true)
        }

        /// Open (or create) the doorbell for `(ns, topic)` as a CONSUMER: drop
        /// unmaps only, never unlinking.
        pub fn open_unowned(ns: &str, topic: &str) -> io::Result<Self> {
            Self::open(ns, topic, false)
        }

        /// Shared open path: FIRST-WINS, never unlink-first.
        ///
        /// Either side may arrive first and both must end up on the SAME physical
        /// page, so this deliberately does not use the crate's unlink-first
        /// `create_exclusive` mechanic: unlinking would hand a late producer a
        /// FRESH object while the consumer kept its mapping of the orphan, and a
        /// ring on the new page would be heard by nobody.
        ///
        /// macOS `EINVAL`s a re-`ftruncate` of a POSIX SHM object (Linux does
        /// not), so the size is asked for on BOTH branches and the rc is read off
        /// the object's size rather than off the call: whichever side gets there
        /// first wins, and the loser's `EINVAL` is the outcome this wants.
        ///
        /// ONE first-wins race is recoverable and is retried rather than reported:
        /// the name is claimed when this call sees `EEXIST` and unlinked by its
        /// owner's `Drop` before the attach, so the attach reports `ENOENT`. It is
        /// ordinary at a graph's startup and otherwise costs the whole run its
        /// data-wake path, because the registry returns the first error for every
        /// topic and a publisher that fails here never arms its bell again.
        ///
        /// An object left UNSIZED by a creator killed between its two syscalls is
        /// not a race at all: whichever side gets there next sizes it in place.
        /// See the sizing step in [`Doorbell::open_once`], which is why no opener
        /// ever has to decide whether to delete a name a live peer may hold.
        fn open(ns: &str, topic: &str, owns_name: bool) -> io::Result<Self> {
            let name = CString::new(doorbell_shm_name(ns, topic))
                .map_err(|e| io::Error::new(io::ErrorKind::InvalidInput, e))?;
            super::retry_lost_name_race(|| Self::open_once(&name, topic, owns_name))
        }

        /// One pass of the first-wins open sequence. See [`Doorbell::open`] for the
        /// one recoverable shape it reports.
        fn open_once(name: &CString, topic: &str, owns_name: bool) -> Result<Self, OpenAttempt> {
            let mut created = false;
            // SAFETY: FFI to POSIX named SHM. `name` is a valid C string; mode
            // 0o600 restricts the object to the owner. `mode_t` is `u16` on macOS
            // and integer promotion forbids passing it to a variadic fn, so the
            // mode is widened to `c_uint` (the same widening `shm_map` documents).
            let mut fd = unsafe {
                crate::posix_shm::shm_open(
                    name.as_ptr(),
                    libc::O_CREAT | libc::O_RDWR | libc::O_EXCL,
                    0o600 as libc::c_uint,
                )
            };
            if fd >= 0 {
                created = true;
            } else {
                let err = io::Error::last_os_error();
                if err.raw_os_error() != Some(libc::EEXIST) {
                    return Err(OpenAttempt::Fatal(err));
                }
                // Somebody else owns the name: attach to THEIR page.
                // SAFETY: FFI open of an existing named SHM object.
                fd = unsafe { crate::posix_shm::shm_open(name.as_ptr(), libc::O_RDWR, 0) };
                if fd < 0 {
                    let err = io::Error::last_os_error();
                    if err.raw_os_error() == Some(libc::ENOENT) {
                        // The owner unlinked between our EEXIST and this open:
                        // the name is free again, so the next attempt creates it.
                        return Err(OpenAttempt::RaceLostName);
                    }
                    return Err(OpenAttempt::Fatal(err));
                }
            }

            // Size the object, whether this call created it or attached to it.
            //
            // MEASURED on macOS: a POSIX SHM object accepts its FIRST `ftruncate`
            // from ANY descriptor, and refuses every later one with `EINVAL`. So
            // both sides can ask, exactly one wins, and both end on the same page.
            // That is what makes a creator killed between its `shm_open` and its
            // `ftruncate` harmless: nothing else would ever size the object it
            // left, and the next opener sizes it in place rather than having to
            // decide whether to delete a name a live peer may still be holding.
            // A wait-and-see loop was the alternative and it cannot work, because
            // `fstat` on a POSIX SHM object reports every timestamp as zero on this
            // target, so a dead orphan and a descheduled creator are
            // indistinguishable.
            //
            // `EINVAL` here means somebody sized it first, which is the outcome
            // this wants, so the verdict below reads the SIZE rather than the rc.
            // The errno is kept all the same: on the branch that CREATED the object
            // there is no peer, so a failure here is this process's own and its
            // errno is the only thing an operator can act on.
            // SAFETY: FFI ftruncate on the descriptor this call holds.
            let size_rc = unsafe { libc::ftruncate(fd, DOORBELL_BYTES as libc::off_t) };
            let size_errno = if size_rc < 0 {
                io::Error::last_os_error().raw_os_error().unwrap_or(0)
            } else {
                0
            };
            // SAFETY: `st` is zeroed first so a failed `fstat` leaves no
            // uninitialised read; `fstat` fills it on success.
            let mut st: libc::stat = unsafe { std::mem::zeroed() };
            // SAFETY: FFI fstat on the descriptor this call holds.
            if unsafe { libc::fstat(fd, &mut st) } < 0 {
                let err = io::Error::last_os_error();
                // SAFETY: `fd` is the descriptor we opened.
                unsafe { libc::close(fd) };
                // NOT unlinked, even on the branch that created the name: the sizing
                // step has run, so a peer that met `EEXIST` may already have sized and
                // mapped it, and removing the name would send the next opener to a
                // fresh page while that peer rings this one. An object nobody maps is
                // the bounded orphan this module documents as reused in place.
                return Err(OpenAttempt::Fatal(err));
            }
            if st.st_size < DOORBELL_BYTES as libc::off_t {
                // Neither side could size it. Mapping a short object is refused
                // with an errno that names nothing, so the refusal is made here
                // where it can say what it found; the caller warns and the park
                // keeps its recheck timer.
                // SAFETY: `fd` is the descriptor we opened.
                unsafe { libc::close(fd) };
                // Left in place for the reason above: an unsized object is sized by
                // the next opener, so it wedges nothing.
                let why = if created {
                    format!(
                        "this process created it and its own ftruncate failed with errno \
                         {size_errno}"
                    )
                } else {
                    "neither this process nor the peer that created it could size it".to_string()
                };
                return Err(OpenAttempt::Fatal(io::Error::new(
                    io::ErrorKind::InvalidData,
                    format!(
                        "the object under doorbell name {name:?} is {} bytes, short of the \
                         one cache line the page needs: {why}",
                        st.st_size
                    ),
                )));
            }

            // SAFETY: map the shared page read/write. `MAP_SHARED` is what makes a
            // producer store visible in the consumer's mapping.
            let addr = unsafe {
                libc::mmap(
                    std::ptr::null_mut(),
                    DOORBELL_BYTES,
                    libc::PROT_READ | libc::PROT_WRITE,
                    libc::MAP_SHARED,
                    fd,
                    0,
                )
            };
            // Capture the mmap errno BEFORE the close: errno after a SUCCESSFUL
            // call is unspecified, so a close landing in between could leave the
            // reported failure reading "Success".
            let mmap_err = if addr == libc::MAP_FAILED {
                Some(io::Error::last_os_error())
            } else {
                None
            };
            // The descriptor can go once mapped; the mapping keeps the object
            // alive.
            // SAFETY: `fd` is the descriptor we opened (and have now mapped).
            unsafe { libc::close(fd) };
            if let Some(err) = mmap_err {
                // Left in place for the reason above: the object is sized by now, so
                // a peer may hold it, and the name is the only thing that keeps the
                // two of us on one page.
                return Err(OpenAttempt::Fatal(err));
            }
            Ok(Self {
                ptr: addr as *mut DoorbellShared,
                name: name.clone(),
                topic: topic.to_string(),
                owns_name,
            })
        }

        /// The mapped page.
        #[inline]
        fn shared(&self) -> &DoorbellShared {
            // SAFETY: `ptr` is a valid, page-aligned `MAP_SHARED` mapping of
            // `DOORBELL_BYTES`, alive for this handle's lifetime.
            unsafe { &*self.ptr }
        }

        /// Ring the doorbell: bump the ring counter, bump the wake epoch, and
        /// kernel-wake a consumer that is blocked on it right now.
        ///
        /// # Cost on the publish path
        ///
        /// One `Release` increment of the ring counter, then one cached backend
        /// read. Where the os_sync family resolved: a second `Release` increment
        /// into the same cache line, a `SeqCst` fence, and a `Relaxed` load of
        /// `parked`. Where it did not, the ring ends at the first increment,
        /// since no peer on the host can block on the word.
        /// On the arm where the wake syscall itself fails
        /// with something unexpected, add an errno read, a mutex acquisition and
        /// one log event; the errnos a healthy run produces return before any of
        /// that. The fence is a store-buffer drain (`dmb ish` on this
        /// target) and it is the
        /// RINGER's half of the store-buffer litmus pair: ringer = {bump the
        /// epoch; load `parked`}, parker = {claim `parked`; re-derive the ring
        /// delta}, each with a `SeqCst` fence between its store and its load.
        /// Without both fences the model permits the both-see-stale outcome,
        /// where the ringer skips the syscall AND the parker blocked on a stale
        /// predicate. The
        /// UNCONDITIONAL epoch bump keeps even that bounded (the parker's kernel
        /// compare value already differs, so the worst case is one park slice),
        /// but the fence makes it correct rather than merely likely. The syscall
        /// itself is gated on `parked`, so a topic nobody is blocked on pays no
        /// syscall at all.
        pub fn ring(&self) {
            let s = self.shared();
            s.seq.fetch_add(1, Ordering::Release);
            if os_sync_backend().is_none() {
                // No resolved backend anywhere in this process, so no peer on this
                // host can block on the word either: the epoch bump, the fence and
                // the gate read would buy nothing. The RING counter still advances,
                // because the consumer's poll-all reads it. Gated on backend
                // PRESENCE only, never on this process's latch or kill switch: those
                // are ours, and a peer's ability to block is its own.
                return;
            }
            s.wake_seq.fetch_add(1, Ordering::Release);
            core::sync::atomic::fence(Ordering::SeqCst);
            if s.parked.load(Ordering::Relaxed) != 0 {
                self.wake_word_wake();
            }
        }

        /// The kernel wake syscall on the wake word: wake ALL blocked consumers
        /// (each re-derives its own ring delta; a spurious wake is a bounded no-op
        /// re-park).
        ///
        /// Gated on backend PRESENCE, deliberately not on this process's own
        /// activity gate. The parker is BY DEFINITION in another process (that is
        /// what the shared page is for) and its ability to be woken is decided by
        /// ITS latch and ITS kill switch, not ours. A wake issued while we are
        /// locally latched costs one syscall; a wake SKIPPED costs the peer a
        /// full park slice on every publish. The same asymmetry the credit word
        /// prices the same way.
        ///
        /// The rc is CLASSIFIED rather than discarded. A host whose wake is
        /// refused while its wait works leaves every consumer blocked for the
        /// whole cap and woken by nothing, and the producer is the only process
        /// that can see the errno, so the ones that say something are logged and
        /// the ones the gate's own race produces are not.
        ///
        /// MEASURED with a probe rather than read off the header, which lists it
        /// for the `_any` variant alone: `ENOENT` from `os_sync_wake_by_address_all`
        /// means no waiter was found, which is the ORDINARY outcome of a
        /// `parked`-gated wake rather than a fault. A claim is set before its
        /// thread reaches the kernel, it is held across a block the parker skips,
        /// and a consumer killed inside its block leaves it set for good, so a
        /// healthy run reaches the kernel with nobody there many times a second.
        /// Logging it would put a line on the publish path of a working run. It is
        /// the ONLY errno treated that way; everything else, the header's transient
        /// `ENOMEM` and `EFAULT` included, reaches the flood latch, because a
        /// transient fault that persists is exactly what an operator needs told.
        ///
        /// An unrecoverable errno does NOT latch the shared os_sync family from
        /// here. The family latch means "this kernel primitive is unusable", and
        /// the WAIT side is where that is established; the wake side's `EINVAL` is
        /// documented as flags, size, address, or kernel state inconsistent at
        /// THIS address, so latching from here would disable the barrier's
        /// step-start wake, the credit park and the park nap over one page.
        #[inline]
        fn wake_word_wake(&self) {
            let Some(backend) = os_sync_backend() else {
                return;
            };
            // SAFETY: `wake_word_addr()` is the live 4-byte `wake_seq` in the
            // mapping this handle owns; `os_sync_wake_by_address_all` reads no
            // user memory beyond keying on address + size. `backend.wake` is
            // the dlsym-resolved, signature-checked fn pointer.
            let rc = unsafe {
                (backend.wake)(
                    self.wake_word_addr(),
                    OS_SYNC_WORD_SIZE,
                    libc::OS_SYNC_WAKE_BY_ADDRESS_SHARED,
                )
            };
            super::note_wake_syscall();
            if rc >= 0 {
                // A wake that reached a waiter closes an OPEN regime, so the latch
                // can report what it suppressed instead of staying open for the
                // life of the process. Gated on a relaxed load, never on the lock:
                // this is the arm every publish to a parked topic takes, and taking
                // a process-global mutex here would serialize a producer's
                // publishes across every topic it owns.
                if super::wake_regime_is_open() {
                    super::note_wake_recovered();
                }
                return;
            }
            let errno = io::Error::last_os_error().raw_os_error().unwrap_or(0);
            if crate::os_sync::os_sync_wake_errno_is_expected(errno) {
                super::note_wake_found_nobody();
                return;
            }
            use crate::transport::failure_regime_latch::RegimeDecision;
            match super::note_wake_errno() {
                RegimeDecision::Loud => tracing::warn!(
                    topic = %self.topic,
                    errno,
                    "doorbell wake word os_sync_wake_by_address failed; a consumer blocked on \
                     this topic waits out its park slice instead of being woken by this publish"
                ),
                RegimeDecision::Suppressed { suppressed } => tracing::debug!(
                    topic = %self.topic,
                    errno,
                    suppressed,
                    "doorbell wake word os_sync_wake_by_address failed; a consumer blocked on \
                     this topic waits out its park slice instead of being woken by this publish"
                ),
                RegimeDecision::StillFailing { total, suppressed } => tracing::warn!(
                    topic = %self.topic,
                    errno,
                    total_failures = total,
                    suppressed,
                    "doorbell wake word os_sync_wake_by_address failed; a consumer blocked on \
                     this topic waits out its park slice instead of being woken by this publish"
                ),
            }
        }

        /// The wake word's kernel wait/wake ADDRESS: the 4-byte `wake_seq`. ONE
        /// recipe shared by the wake side and the wait side.
        #[inline]
        fn wake_word_addr(&self) -> *mut c_void {
            &self.shared().wake_seq as *const AtomicU32 as *mut c_void
        }

        /// Current ring count (`Acquire`). RELATIVE: compare against a snapshot,
        /// never an absolute baseline.
        pub fn seq(&self) -> u64 {
            self.shared().seq.load(Ordering::Acquire)
        }

        /// Test seam: the page's `parked` claim count, read through THIS
        /// mapping. Exists so the RAII contract can be asserted through a
        /// SECOND mapping of the same page (which also proves the gate is
        /// shared state, not a process-local flag). Never read in production.
        #[cfg(test)]
        pub fn parked_for_test(&self) -> u32 {
            self.shared().parked.load(Ordering::Acquire)
        }

        /// The watched address for a CPU monitor-wait primitive (the ring
        /// counter's location). No such primitive exists on this target; the
        /// address is kept valid because the caller's contract says it is.
        pub fn addr(&self) -> *const AtomicU64 {
            &self.shared().seq as *const AtomicU64
        }

        /// The parker's kernel compare value, taken BEFORE its final ring-delta
        /// re-derive: any bump landing after the snapshot fails the compare, so a
        /// ring can never be lost inside the snapshot-to-block window.
        ///
        /// `pub(super)`, reachable only through [`ParkedDoorbellGuard`]: a
        /// snapshot taken before the claim is set does not pair with the
        /// store-buffer fence, and the guard is what makes the order
        /// unwritable-wrong.
        pub(super) fn wake_seq_snapshot(&self) -> u32 {
            self.shared().wake_seq.load(Ordering::Acquire)
        }

        /// Mark this doorbell as kernel-blocked-on RIGHT NOW (the syscall gate the
        /// ringer reads). `pub(super)`: the only caller is
        /// [`ParkedDoorbellGuard`], so the claim is released on every exit path
        /// including an unwind, and an unpaired call cannot be written.
        ///
        /// The `SeqCst` fence after the claim is taken is the parker's half of the
        /// store-buffer litmus pair described on [`Doorbell::ring`].
        pub(super) fn park_enter(&self) {
            self.shared().parked.fetch_add(1, Ordering::AcqRel);
            core::sync::atomic::fence(Ordering::SeqCst);
        }

        /// Clear this process's parked claim (park exit). `pub(super)`: paired
        /// with `park_enter` by [`ParkedDoorbellGuard`] alone.
        ///
        /// SATURATING, not `fetch_sub`. The claim lives in a page every peer
        /// maps, so a decrement below zero wraps to `u32::MAX` and the ringer's
        /// gate then reads "somebody is parked" forever, or reads zero after the
        /// next claim wraps it and a real waiter is never woken. A wrap is
        /// unreachable through the guard, which is why it is also a
        /// `debug_assert`; the saturation is what keeps a corrupted page from
        /// turning into a missed wake on a peer that did nothing wrong.
        pub(super) fn park_exit(&self) {
            let parked = &self.shared().parked;
            let mut cur = parked.load(Ordering::Acquire);
            loop {
                debug_assert!(cur != 0, "park_exit without a matching park_enter");
                let Some(next) = super::parked_decrement(cur) else {
                    // Unreachable through the guard, so reaching it means the
                    // shared count was written by something else. Saying nothing
                    // would leave a peer's missed wake with no evidence at all in
                    // a release build, where the assertion above is compiled out.
                    super::note_parked_gate_underflow();
                    return;
                };
                match parked.compare_exchange_weak(cur, next, Ordering::AcqRel, Ordering::Acquire) {
                    Ok(_) => return,
                    Err(seen) => cur = seen,
                }
            }
        }

        /// Kernel-block on the wake word until a ring bumps the epoch past
        /// `snapshot` or `cap` expires.
        ///
        /// [`Parked`](crate::monitor_wait::AddrParkOutcome::Parked) when a real
        /// block ran, so the caller skips its pacing nap and counts a completed
        /// wait; [`RingPending`](crate::monitor_wait::AddrParkOutcome::RingPending)
        /// when the epoch had already moved off `snapshot`, so the caller skips
        /// the block AND the nap and counts NOTHING;
        /// [`Unavailable`](crate::monitor_wait::AddrParkOutcome::Unavailable)
        /// when nothing blocked at all, so the caller naps.
        ///
        /// The three-way vocabulary is the same one the hardware address park
        /// returns, and for the same reason: a `bool` cannot separate "skipped"
        /// from "waited", and the slice telemetry keys on that difference. The
        /// epoch re-read just before the syscall is the analogue of that park's
        /// arm-time recheck; without it, the kernel's own value compare returns a
        /// NON-NEGATIVE rc that is indistinguishable from a wake, and a
        /// zero-length call is counted as a completed park slice.
        ///
        /// No arm sleeps here. An unexpected errno returns `Unavailable` and the
        /// caller paces with the nap it already owns, bounded by the same window,
        /// counted as the nap it is.
        ///
        /// Record-only (Principle 7): this changes only WHEN the park returns. The
        /// caller's own ring-delta re-derive after every wake stays the sole
        /// correctness, and the message itself is still read from the iceoryx2 SHM
        /// queue by the step.
        pub(super) fn park_wait_ring(
            &self,
            snapshot: u32,
            cap: Duration,
        ) -> crate::monitor_wait::AddrParkOutcome {
            use crate::monitor_wait::AddrParkOutcome;
            if cap.is_zero() {
                // Nothing to block for; a zero-timeout kernel call risks EINVAL
                // for no benefit.
                return AddrParkOutcome::Unavailable;
            }
            if !super::doorbell_os_sync_tier_active() {
                return AddrParkOutcome::Unavailable;
            }
            let Some(backend) = os_sync_backend() else {
                return AddrParkOutcome::Unavailable;
            };
            if self.shared().wake_seq.load(Ordering::Acquire) != snapshot {
                // A ring landed between the caller's snapshot and here: the
                // kernel would return at once with a rc no wake can be told from.
                return AddrParkOutcome::RingPending;
            }
            // Relative ns; `cap` is a bounded park slice, far inside u64.
            let timeout_ns = cap.as_nanos() as u64;
            // SAFETY: `wake_word_addr()` is the live 4-byte `wake_seq` in this
            // handle's mapping; `backend.wait` is the dlsym-resolved,
            // signature-checked `os_sync_wait_on_address_with_timeout`. SHARED
            // keys on the physical page (cross-process); a value mismatch returns
            // a non-negative rc immediately, reading no memory beyond addr+size.
            let rc = unsafe {
                (backend.wait)(
                    self.wake_word_addr(),
                    u64::from(snapshot),
                    OS_SYNC_WORD_SIZE,
                    libc::OS_SYNC_WAIT_ON_ADDRESS_SHARED,
                    libc::OS_CLOCK_MACH_ABSOLUTE_TIME,
                    timeout_ns,
                )
            };
            if rc >= 0 {
                super::note_wait_recovered();
                return AddrParkOutcome::Parked;
            }
            let errno = io::Error::last_os_error().raw_os_error().unwrap_or(0);
            if os_sync_errno_is_unrecoverable(errno) {
                // One latch for the whole os_sync family: an EINVAL/ENOTSUP
                // means the primitive is unusable, not one call shape.
                if crate::os_sync::latch_os_sync_disabled() {
                    tracing::warn!(
                        topic = %self.topic,
                        errno,
                        "doorbell wake word os_sync_wait_on_address returned an \
                         unrecoverable errno (EINVAL/ENOTSUP); disabling the os_sync tier \
                         process-wide, so the data-wake park falls back to sleep-recheck \
                         pacing"
                    );
                }
                return AddrParkOutcome::Unavailable;
            }
            if os_sync_errno_is_benign(errno) {
                // ETIMEDOUT or EINTR: the slice really ran, so a regime opened by an
                // earlier errno has recovered.
                super::note_wait_recovered();
                return AddrParkOutcome::Parked;
            }
            use crate::transport::failure_regime_latch::RegimeDecision;
            match super::note_wait_errno() {
                RegimeDecision::Loud => tracing::warn!(
                    topic = %self.topic,
                    errno,
                    "doorbell wake word os_sync_wait_on_address failed; this park takes its \
                     bounded recheck nap instead of the kernel block for as long as the errno \
                     persists"
                ),
                RegimeDecision::Suppressed { suppressed } => tracing::debug!(
                    topic = %self.topic,
                    errno,
                    suppressed,
                    "doorbell wake word os_sync_wait_on_address failed; this park takes its \
                     bounded recheck nap instead of the kernel block for as long as the errno \
                     persists"
                ),
                RegimeDecision::StillFailing { total, suppressed } => tracing::warn!(
                    topic = %self.topic,
                    errno,
                    total_failures = total,
                    suppressed,
                    "doorbell wake word os_sync_wait_on_address failed; this park takes its \
                     bounded recheck nap instead of the kernel block for as long as the errno \
                     persists"
                ),
            }
            AddrParkOutcome::Unavailable
        }
    }

    impl Drop for Doorbell {
        fn drop(&mut self) {
            // SAFETY: unmap the page we mapped in `open`.
            unsafe {
                libc::munmap(self.ptr as *mut c_void, DOORBELL_BYTES);
            }
            if self.owns_name {
                // SAFETY: best-effort unlink of the name THIS doorbell created
                // and owns. Ignoring the result is intentional: a concurrent
                // unlink (or an already-gone name) is benign, and unlink removes
                // only the NAME - existing mappings, including a peer PARKED on
                // the page, stay memory-backed until the last unmap.
                unsafe {
                    crate::posix_shm::shm_unlink(self.name.as_ptr());
                }
            }
        }
    }
}

#[cfg(not(any(target_os = "linux", target_os = "android", target_os = "macos")))]
mod imp {
    use std::io;
    use std::sync::atomic::AtomicU64;

    /// No-op doorbell stub so the code COMPILES on a target with neither a CPU
    /// monitor-wait primitive nor a kernel wake word.
    /// `ring()`/`seq()` are no-ops; `addr()` returns a stable scratch address
    /// (the boxed word) so [`crate::monitor_wait`]'s no-op fallback has a valid
    /// pointer to ignore. Each handle owns a DISTINCT scratch word, so per-topic
    /// addresses still differ (the registry order/dedup invariants hold here).
    #[must_use = "the doorbell is unmapped (and, if owned, shm_unlink'd) on drop — bind it to a named local for the desired scope"]
    pub struct Doorbell {
        scratch: Box<AtomicU64>,
    }

    impl Doorbell {
        /// Producer constructor — a no-op on this target.
        pub fn open_owned(ns: &str, topic: &str) -> io::Result<Self> {
            Self::open(ns, topic, true)
        }

        /// Consumer constructor — a no-op on this target.
        pub fn open_unowned(ns: &str, topic: &str) -> io::Result<Self> {
            Self::open(ns, topic, false)
        }

        fn open(_ns: &str, _topic: &str, _owns_name: bool) -> io::Result<Self> {
            Ok(Self {
                scratch: Box::new(AtomicU64::new(0)),
            })
        }

        /// No-op on this target.
        pub fn ring(&self) {}

        /// Always `0` on this target.
        pub fn seq(&self) -> u64 {
            0
        }

        /// A stable scratch address (the boxed word) — distinct per handle.
        pub fn addr(&self) -> *const AtomicU64 {
            &*self.scratch as *const AtomicU64
        }
    }
}

pub use imp::Doorbell;

/// Kill switch for the doorbell's macOS kernel wake word: `=0` disables the
/// block and the wake, leaving the park on its bounded sleep-recheck pacing.
///
/// Its OWN switch, not the barrier's, the credit word's or the park nap's, for
/// the reason those three are separate from each other: the env names are
/// consumer-facing surface, and one switch silently disabling an unrelated tier
/// is the misleading-name class this repo rejects. The credit plane's coupling to
/// the barrier's switch shipped once, which is why this one carries an
/// independence test of its own. All of them still ride ONE backend and ONE
/// unrecoverable-errno latch, so the FACT is read from one place while the
/// DECISION stays per consumer.
pub const DOORBELL_OS_SYNC_ENV: &str = "CERULION_DOORBELL_OS_SYNC";

/// Resolve [`DOORBELL_OS_SYNC_ENV`] to "disabled?", once per process.
#[cfg(target_os = "macos")]
fn doorbell_os_sync_kill_switch() -> bool {
    static DISABLED: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *DISABLED.get_or_init(|| {
        resolve_doorbell_os_sync_disabled(std::env::var(DOORBELL_OS_SYNC_ENV).ok().as_deref())
    })
}

/// The pure half of [`doorbell_os_sync_kill_switch`], split out so the loud
/// garbage warn is pinnable without env or `OnceLock` games.
#[cfg(any(target_os = "macos", test))]
fn resolve_doorbell_os_sync_disabled(raw: Option<&str>) -> bool {
    let (disabled, was_garbage) = crate::kill_switch::parse_kill_switch(raw);
    if was_garbage {
        tracing::warn!(
            env = DOORBELL_OS_SYNC_ENV,
            got = %raw.unwrap_or(""),
            "CERULION_DOORBELL_OS_SYNC is set but not `0` (disable) or `1`/unset (enable); \
             keeping the doorbell wake word ON (`0` is the explicit kill switch)"
        );
    }
    disabled
}

/// Is the doorbell's macOS os_sync tier active: the shared BACKEND fact
/// (resolved and not latched) AND this plane's own kill switch?
#[cfg(target_os = "macos")]
fn doorbell_os_sync_tier_active() -> bool {
    wake_word_active_from(
        crate::os_sync::os_sync_backend_usable(),
        doorbell_os_sync_kill_switch(),
    )
}

/// The pure combination rule of [`doorbell_os_sync_tier_active`], over an
/// INJECTED pair, so the truth table is pinned on every OS rather than against
/// whatever this host happens to answer.
///
/// Both sides are load-bearing in opposite directions: dropping the backend
/// term blocks on an unresolved symbol, dropping the kill-switch term ships an
/// operator switch that does nothing.
#[cfg(any(target_os = "macos", test))]
fn wake_word_active_from(backend_usable: bool, killed: bool) -> bool {
    backend_usable && !killed
}

/// Can a consumer KERNEL-BLOCK on a doorbell's wake word on this host?
///
/// `true` on Linux and Android, where the page's wake word is a shared futex,
/// and on macOS with the os_sync family resolved, unlatched and not killed by
/// [`DOORBELL_OS_SYNC_ENV`]. A park whose slice the CPU monitor-wait primitive
/// performs (`UMONITOR`/`MONITORX`/`WFE` on the ring counter) never reaches this rung; a
/// park without one blocks on the wake word instead of pacing its recheck nap.
/// Other targets have no wake word.
pub fn wake_word_block_primitive_available() -> bool {
    #[cfg(any(target_os = "linux", target_os = "android"))]
    {
        true
    }
    #[cfg(target_os = "macos")]
    {
        doorbell_os_sync_tier_active()
    }
    #[cfg(not(any(target_os = "linux", target_os = "android", target_os = "macos")))]
    {
        false
    }
}

/// The wake side's flood regime. One latch per condition, which is the latch
/// module's own rule: a failing wait and a failing wake have different remedies,
/// and a shared regime would report whichever failed second at `debug` while the
/// operator's only loud line named the other.
#[cfg(any(target_os = "macos", target_os = "linux", target_os = "android"))]
fn wake_latch(
) -> &'static std::sync::Mutex<crate::transport::failure_regime_latch::FailureRegimeLatch> {
    use crate::transport::failure_regime_latch::FailureRegimeLatch;
    static LATCH: std::sync::Mutex<FailureRegimeLatch> =
        std::sync::Mutex::new(FailureRegimeLatch::new());
    &LATCH
}

/// Close the wake regime after a wake that reached a waiter, and log what it
/// suppressed rather than leaving the regime open for the life of the process.
///
/// Called only when [`wake_regime_is_open`] says there is a regime to close, so
/// the lock stays off the healthy publish path.
#[cfg(any(target_os = "macos", target_os = "linux", target_os = "android"))]
fn note_wake_recovered() {
    use crate::transport::failure_regime_latch::lock_regime_latch;
    let suppressed = lock_regime_latch(wake_latch()).on_success();
    WAKE_REGIME_OPEN.store(false, std::sync::atomic::Ordering::Relaxed);
    if let Some(suppressed) = suppressed {
        tracing::warn!(
            suppressed,
            "doorbell wake word kernel wake is succeeding again"
        );
    }
}

/// The wait side's own regime; see [`wake_latch`] for why the two are not
/// shared.
#[cfg(any(target_os = "macos", target_os = "linux", target_os = "android"))]
fn wait_latch(
) -> &'static std::sync::Mutex<crate::transport::failure_regime_latch::FailureRegimeLatch> {
    use crate::transport::failure_regime_latch::FailureRegimeLatch;
    static LATCH: std::sync::Mutex<FailureRegimeLatch> =
        std::sync::Mutex::new(FailureRegimeLatch::new());
    &LATCH
}

/// Whether the wait regime is open. Read on the park path, which can afford the
/// lock, but kept symmetric with the wake side so both regimes close the same way.
#[cfg(any(target_os = "macos", target_os = "linux", target_os = "android"))]
static WAIT_REGIME_OPEN: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);

/// Record one failing wake-word WAIT and say how the caller should log it: a
/// loud head per regime, downgraded repeats, and a loud re-announcement each
/// decade of the running total.
///
/// The crate's shared flood latch, never a hand-rolled errno compare, so this
/// site cannot drift from the discipline every other flood site in the crate
/// keeps. The DECISION comes back rather than a formatted line, because the
/// message is the caller's.
#[cfg(any(target_os = "macos", target_os = "linux", target_os = "android"))]
fn note_wait_errno() -> crate::transport::failure_regime_latch::RegimeDecision {
    use crate::transport::failure_regime_latch::lock_regime_latch;
    WAIT_REGIME_OPEN.store(true, std::sync::atomic::Ordering::Relaxed);
    lock_regime_latch(wait_latch()).on_failure()
}

/// Close the wait regime after a wait that really ran, and log what it suppressed.
///
/// Without it the first unexpected errno is loud and every LATER regime resolves to
/// a downgraded repeat, so a park that degrades a second time says nothing at the
/// level an operator reads.
#[cfg(any(target_os = "macos", target_os = "linux", target_os = "android"))]
fn note_wait_recovered() {
    use crate::transport::failure_regime_latch::lock_regime_latch;
    if !WAIT_REGIME_OPEN.load(std::sync::atomic::Ordering::Relaxed) {
        return;
    }
    let suppressed = lock_regime_latch(wait_latch()).on_success();
    WAIT_REGIME_OPEN.store(false, std::sync::atomic::Ordering::Relaxed);
    if let Some(suppressed) = suppressed {
        tracing::warn!(
            suppressed,
            "doorbell wake word kernel wait is succeeding again"
        );
    }
}

/// How one pass of the first-wins open sequence ended. The ONE non-fatal shape is
/// the name race [`retry_lost_name_race`] retries; everything else is the caller's
/// error.
///
/// At module level so the retry loop can be driven over an injected attempt on
/// every OS: the race is another process unlinking a name between this one's
/// `EEXIST` and its attach, which no test can arrange against the real syscalls.
#[cfg(any(target_os = "macos", test))]
enum OpenAttemptKind {
    /// Report this to the caller.
    Fatal(io::Error),
    /// The name was claimed at `shm_open(O_EXCL)` and gone by the attach: its owner
    /// unlinked in between, so the name is free to create.
    RaceLostName,
}

/// Two retries for the name race, plus the attempt that meets it: drive `attempt`
/// until it succeeds, reports a fatal error, or runs out of tries.
///
/// Bounded so a pathological peer reports rather than spins; the only non-fatal
/// shape is the lost name race, so the bound is also the count the exhaustion
/// message carries.
///
/// Takes the attempt as a closure so both arms are reachable without a peer: the
/// race is driven by another process unlinking a name between this one's `EEXIST`
/// and its attach, which no test can arrange, and the exhaustion arm needs it to
/// happen three times running.
#[cfg(any(target_os = "macos", test))]
fn retry_lost_name_race<T>(
    mut attempt: impl FnMut() -> Result<T, OpenAttemptKind>,
) -> io::Result<T> {
    const OPEN_ATTEMPTS: u32 = 3;
    for _ in 0..OPEN_ATTEMPTS {
        match attempt() {
            Ok(v) => return Ok(v),
            Err(OpenAttemptKind::Fatal(e)) => return Err(e),
            Err(OpenAttemptKind::RaceLostName) => continue,
        }
    }
    Err(io::Error::new(
        io::ErrorKind::WouldBlock,
        format!(
            "doorbell open lost the first-wins name race on all {OPEN_ATTEMPTS} attempts, so a \
             peer is creating and unlinking this name in a loop"
        ),
    ))
}

/// What a park exit does with the claim count it observed: one fewer, or `None`
/// when the count was already zero and a decrement would wrap it.
///
/// Pure and split out because the arm it decides is unreachable through the guard,
/// so the `debug_assert` beside it can never fire in a test build, and the warn it
/// guards is the only evidence a release build would leave.
#[cfg(any(target_os = "macos", target_os = "linux", target_os = "android", test))]
fn parked_decrement(cur: u32) -> Option<u32> {
    cur.checked_sub(1)
}

/// Report that a doorbell page's `parked` count was already zero at park exit,
/// through its own flood latch: the first is a warn, repeats are downgraded and
/// re-announced at each decade of the running total.
///
/// Unreachable through [`ParkedDoorbellGuard`], so reaching it means the count in
/// a page every peer maps was written by something else. The consequence lands on
/// a PEER (its ringer's gate reads the wrong value and a real waiter is never
/// woken), so the process that sees it is the only one that can report it. No
/// success closes this regime: a count that went wrong once stays suspect.
#[cfg(any(target_os = "macos", target_os = "linux", target_os = "android"))]
fn note_parked_gate_underflow() {
    use crate::transport::failure_regime_latch::{
        lock_regime_latch, FailureRegimeLatch, RegimeDecision,
    };
    static LATCH: std::sync::Mutex<FailureRegimeLatch> =
        std::sync::Mutex::new(FailureRegimeLatch::new());
    match lock_regime_latch(&LATCH).on_failure() {
        RegimeDecision::Loud => tracing::warn!(
            "a doorbell page's parked count was already zero at park exit: the count is shared \
             with every peer that maps the topic, so a ringer may now read it wrong and leave a \
             blocked consumer unwoken for its whole park slice"
        ),
        RegimeDecision::Suppressed { suppressed } => tracing::debug!(
            suppressed,
            "a doorbell page's parked count was already zero at park exit: the count is shared \
             with every peer that maps the topic, so a ringer may now read it wrong and leave a \
             blocked consumer unwoken for its whole park slice"
        ),
        RegimeDecision::StillFailing { total, suppressed } => tracing::warn!(
            total_failures = total,
            suppressed,
            "a doorbell page's parked count was already zero at park exit: the count is shared \
             with every peer that maps the topic, so a ringer may now read it wrong and leave a \
             blocked consumer unwoken for its whole park slice"
        ),
    }
}

/// Whether the wake regime is open, as a relaxed load the publish path can afford.
///
/// The recovery call takes the flood latch's mutex, and a producer publishing to a
/// parked topic reaches it on EVERY publish, so the lock cannot be the thing that
/// decides there is nothing to recover from. A stale read costs at most one late
/// recovery line.
#[cfg(any(target_os = "macos", target_os = "linux", target_os = "android"))]
static WAKE_REGIME_OPEN: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);

/// Is a wake regime open? Read on the publish path, so it is one relaxed load.
#[cfg(any(target_os = "macos", target_os = "linux", target_os = "android"))]
fn wake_regime_is_open() -> bool {
    WAKE_REGIME_OPEN.load(std::sync::atomic::Ordering::Relaxed)
}

/// Record one failing wake-word WAKE, in the wake side's own regime.
#[cfg(any(target_os = "macos", target_os = "linux", target_os = "android"))]
fn note_wake_errno() -> crate::transport::failure_regime_latch::RegimeDecision {
    use crate::transport::failure_regime_latch::lock_regime_latch;
    WAKE_REGIME_OPEN.store(true, std::sync::atomic::Ordering::Relaxed);
    lock_regime_latch(wake_latch()).on_failure()
}

/// The doorbell page size, for a test that builds a fixture object at and below
/// the bound the open path enforces.
#[cfg(all(test, target_os = "macos"))]
fn doorbell_page_bytes_for_test() -> usize {
    imp::page_bytes()
}

/// Wake syscalls this process issued on a doorbell wake word. Its pair,
/// [`WAKES_WITH_NO_WAITER`], counts how many found nobody; both are read together
/// through [`wake_syscall_counts`].
///
/// Shipped, not test-only. A consumer killed inside its block leaves its `parked`
/// claim set for good, and on a consumer-only topic the claims of successive
/// crashed consumers add up, so every later publish pays a syscall that returns at
/// once. That is accepted and bounded, but it is a permanent publish-path cost with
/// no log line by design, so the numbers are the only way an operator can answer
/// "my publish path got slower after a worker died" without a rebuild. A
/// relaxed counter on an arm that already paid for a syscall.
#[cfg(any(target_os = "macos", target_os = "linux", target_os = "android"))]
static WAKE_SYSCALLS: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);

/// Wake syscalls that found no waiter. See [`WAKE_SYSCALLS`].
#[cfg(any(target_os = "macos", target_os = "linux", target_os = "android"))]
static WAKES_WITH_NO_WAITER: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);

// The same pair as `WAKE_SYSCALLS` and `WAKES_WITH_NO_WAITER`, counted for THIS
// THREAD alone. A `//` block rather than a doc comment: rustdoc documents no
// item inside a macro invocation, so `///` here is an unused doc comment.
//
// Test-only, and the reason is the process-global pair's blind spot: an exact
// assertion on a process counter answers for every ring in the binary, so a sibling
// test holding a parked claim and ringing on its own thread moves the count
// between the two reads of a test that rang nothing, which fails for no
// behaviour. A thread-local count is written by the thread that issued the
// syscall and read by that same thread, so the gate under test is the only thing
// that can move it, and the assertion can be an equality.
#[cfg(all(
    test,
    any(target_os = "macos", target_os = "linux", target_os = "android")
))]
thread_local! {
    static THREAD_WAKE_SYSCALLS: std::cell::Cell<u64> = const { std::cell::Cell::new(0) };
    static THREAD_WAKES_WITH_NO_WAITER: std::cell::Cell<u64> = const { std::cell::Cell::new(0) };
}

/// This thread's issued count and how many of its wakes found no waiter, the
/// thread-local mirror of [`wake_syscall_counts`]. The comment above the two
/// cells says why they are per thread.
#[cfg(all(
    test,
    any(target_os = "macos", target_os = "linux", target_os = "android")
))]
fn thread_wake_counts() -> (u64, u64) {
    (
        THREAD_WAKE_SYSCALLS.with(std::cell::Cell::get),
        THREAD_WAKES_WITH_NO_WAITER.with(std::cell::Cell::get),
    )
}

/// Record one issued wake syscall.
#[cfg(any(target_os = "macos", target_os = "linux", target_os = "android"))]
fn note_wake_syscall() {
    WAKE_SYSCALLS.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
    #[cfg(test)]
    THREAD_WAKE_SYSCALLS.with(|issued| issued.set(issued.get() + 1));
}

/// Record one wake syscall that found no waiter.
#[cfg(any(target_os = "macos", target_os = "linux", target_os = "android"))]
fn note_wake_found_nobody() {
    WAKES_WITH_NO_WAITER.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
    #[cfg(test)]
    THREAD_WAKES_WITH_NO_WAITER.with(|found| found.set(found.get() + 1));
}

/// Wake syscalls issued so far in this process, and how many found no waiter.
///
/// A second number CLOSE TO the first is the leaked-claim reading: a claim left
/// set by a consumer that died inside its wait makes every later publish on that
/// topic issue a wake the kernel answers with no waiter, so the two counts climb
/// together. A second number far below the first is the healthy one, where the
/// wakes are reaching consumers that were really blocked.
#[cfg(any(target_os = "macos", target_os = "linux", target_os = "android"))]
pub fn wake_syscall_counts() -> (u64, u64) {
    (
        WAKE_SYSCALLS.load(std::sync::atomic::Ordering::Relaxed),
        WAKES_WITH_NO_WAITER.load(std::sync::atomic::Ordering::Relaxed),
    )
}

/// Say ONCE that the data-wake park stopped kernel-blocking for a reason this
/// plane did not choose.
///
/// The shared os_sync family latches off for the whole process the first time
/// ANY of its consumers meets an unrecoverable errno, so the barrier's or the
/// credit word's failure silences this one, and that peer's warn names its own
/// plane. Without this line the run's only statement about the wake word stays
/// the one it printed at startup, while every park paces. An operator who set
/// the kill switch asked for exactly this and is not told at all.
///
/// Called by the PARK, from the branch where its own gate declined on the
/// wake-word term with everything else in place: the gate is re-evaluated every
/// iteration, so by the time a wait could report it the wait is no longer
/// reached.
#[cfg(target_os = "macos")]
pub(crate) fn note_tier_inactive() {
    if doorbell_os_sync_kill_switch() {
        return;
    }
    static ANNOUNCED: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);
    if !ANNOUNCED.swap(true, std::sync::atomic::Ordering::Relaxed) {
        tracing::warn!(
            env = DOORBELL_OS_SYNC_ENV,
            "the doorbell data-wake block is OFF although it was not disabled here: the shared \
             os_sync family is unresolved or has latched after an unrecoverable errno, so this \
             park is pacing on its recheck timer for the rest of the run"
        );
    }
}

/// RAII claim on a doorbell's `parked` gate: set on `enter`, cleared on every exit
/// path THIS PROCESS runs, an unwind included, so no ringer pays for a waiter this
/// process stopped being of its own accord. A process killed without running `Drop`
/// leaves its claim set; the `parked` field states what that costs and why
/// correctness is untouched.
///
/// It is also the only route to the block from OUTSIDE this module: the claim,
/// the epoch read and the wait are all `pub(super)` on the handle, so a caller
/// elsewhere in the crate cannot block without the claim, and cannot hand the
/// block a compare value the claim did not precede. A caller that blocked without
/// the claim would never be woken by a ringer (the gate reads zero, so no wake
/// syscall is issued) and would wait out its whole cap in silence. Inside this
/// module the order is a convention the guard makes obvious, not one the compiler
/// checks.
#[cfg(any(target_os = "macos", target_os = "linux", target_os = "android"))]
#[must_use = "the parked claim is released on drop - bind the guard for the block's lifetime"]
pub struct ParkedDoorbellGuard<'a> {
    bell: &'a Doorbell,
    /// The kernel compare value, read AFTER the claim and its fence. Held here
    /// rather than passed in: a caller handing over a stale value gets an
    /// immediate kernel value-mismatch, which returns a non-negative rc that
    /// reads as a completed block, so the park would skip its nap and spin the
    /// window at full CPU.
    snapshot: u32,
}

#[cfg(any(target_os = "macos", target_os = "linux", target_os = "android"))]
impl<'a> ParkedDoorbellGuard<'a> {
    /// Claim the gate for the duration of one kernel block, and read the compare
    /// value the block will use.
    pub fn enter(bell: &'a Doorbell) -> Self {
        bell.park_enter();
        let snapshot = bell.wake_seq_snapshot();
        Self { bell, snapshot }
    }

    /// The compare value this guard read at [`enter`](Self::enter). Read-only:
    /// the block uses the stored value, never one a caller hands over.
    pub fn snapshot(&self) -> u32 {
        self.snapshot
    }

    /// Kernel-block on the wake word until a ring bumps the epoch past the value
    /// read at [`enter`](Self::enter), or `cap` expires. See
    /// `Doorbell::park_wait_ring` (private) for the three outcomes.
    pub fn wait(&self, cap: Duration) -> crate::monitor_wait::AddrParkOutcome {
        self.bell.park_wait_ring(self.snapshot, cap)
    }
}

#[cfg(any(target_os = "macos", target_os = "linux", target_os = "android"))]
impl Drop for ParkedDoorbellGuard<'_> {
    fn drop(&mut self) {
        self.bell.park_exit();
    }
}

/// A registry of unowned [`Doorbell`]s over a set of (consumer-side)
/// data-trigger topics.
///
/// Opens and dedups exactly one doorbell per UNIQUE topic (the order it is
/// handed, preserved), RAII-owning them all (every one unowned: production producers
/// own + `shm_unlink` their own lines via [`Doorbell::open_owned`]). The runtime
/// uses [`snapshot_all`](DoorbellRegistry::snapshot_all) for the record-only
/// poll-all, and [`addr`](DoorbellRegistry::addr) with
/// [`slot_of`](DoorbellRegistry::slot_of) and [`bell`](DoorbellRegistry::bell) on
/// the one topic it chose to arm. [`reopen`](DoorbellRegistry::reopen) is the
/// re-map seam for a producer that re-created its object; see the
/// `doorbell_registry` field doc on `GraphRuntime` for why the live loop does
/// not call it.
#[must_use = "the registry unmaps all its doorbells on drop — bind it to a named local for the desired scope"]
pub struct DoorbellRegistry {
    /// Namespace passed at construction — retained so [`reopen`] can re-derive
    /// SHM names.
    ///
    /// [`reopen`]: DoorbellRegistry::reopen
    ns: String,
    /// Deduped topics in the order handed to `open`; parallel to `doorbells`.
    topics: Vec<String>,
    /// One unowned doorbell per topic, parallel to `topics`.
    doorbells: Vec<Doorbell>,
}

impl DoorbellRegistry {
    /// Open one unowned doorbell per UNIQUE topic in `topics` (the given
    /// order preserved) under namespace `ns`.
    ///
    /// Returns the first open error on a target with a real SHM page (linux,
    /// macos); on the no-op stub every open succeeds.
    pub fn open(ns: &str, topics: &[String]) -> io::Result<Self> {
        let topics = dedup_topics(topics);
        let mut doorbells = Vec::with_capacity(topics.len());
        for topic in &topics {
            // The registry is all or nothing, so the first failure costs the run its
            // whole data-wake path. The topic goes into the error, because the
            // caller's warn has the graph and nothing else, and on macOS the object
            // cannot be listed by hand to find out which one it was.
            doorbells.push(Doorbell::open_unowned(ns, topic).map_err(|e| {
                io::Error::new(
                    e.kind(),
                    format!("doorbell open failed for topic {topic:?}: {e}"),
                )
            })?);
        }
        Ok(Self {
            ns: ns.to_string(),
            topics,
            doorbells,
        })
    }

    /// Number of (deduped) doorbells held.
    pub fn len(&self) -> usize {
        self.doorbells.len()
    }

    /// `true` when the registry holds no doorbells.
    pub fn is_empty(&self) -> bool {
        self.doorbells.is_empty()
    }

    /// The deduped topics, in the order handed to [`open`](Self::open) (parallel
    /// to the doorbells).
    pub fn topics(&self) -> &[String] {
        &self.topics
    }

    /// Snapshot the current ring count of every doorbell, in topic order — the
    /// record-only poll-all the runtime reads after a monitor-wait wake.
    pub fn snapshot_all(&self) -> Vec<u64> {
        self.doorbells.iter().map(Doorbell::seq).collect()
    }

    /// [`snapshot_all`](Self::snapshot_all) into a caller's buffer: `out` is
    /// cleared and refilled in topic order, and once its capacity covers the
    /// registry the refill allocates nothing. The live loop's park entry takes
    /// its baseline through this.
    pub fn snapshot_into(&self, out: &mut Vec<u64>) {
        out.clear();
        out.extend(self.doorbells.iter().map(Doorbell::seq));
    }

    /// `true` iff ANY doorbell's ring count differs from the parallel `baseline`
    /// snapshot (a prior [`snapshot_all`](Self::snapshot_all)). The
    /// non-allocating poll-all the runtime's park loop uses to detect a ring on
    /// a NON-primary topic, and the re-derive the wake-word block runs
    /// between its claim and its kernel wait. Where the CPU carries a monitor-wait
    /// primitive the primary line is additionally hardware-armed; every other
    /// topic is caught only by this ≤100µs-recheck delta scan.
    /// RELATIVE counters ⇒ only the delta from
    /// `baseline` matters, so a stale absolute value is harmless. A `baseline`
    /// shorter than the doorbell set conservatively reports any extra as advanced.
    pub fn any_advanced_since(&self, baseline: &[u64]) -> bool {
        // The baseline must come from THIS registry's `snapshot_all()`, so it can
        // never be LONGER than the doorbell set — a longer baseline is an
        // unambiguous wrong-registry bug. A debug/test-only pin; a SHORTER baseline
        // stays a documented, supported input (the conservative `is_none_or` branch
        // below reports any extra topic as advanced — exercised by the any-OS unit
        // test, the only guard against a no-op edit on a no-primitive machine), so `<=` not `==`.
        debug_assert!(
            baseline.len() <= self.doorbells.len(),
            "any_advanced_since baseline must be a snapshot_all() of THIS registry \
             (got len {} > {} doorbells)",
            baseline.len(),
            self.doorbells.len()
        );
        self.doorbells
            .iter()
            .enumerate()
            .any(|(i, db)| baseline.get(i).is_none_or(|&b| db.seq() != b))
    }

    /// The doorbell line for a specific `topic`, or `None` if not registered.
    pub fn addr(&self, topic: &str) -> Option<*const AtomicU64> {
        self.index_of(topic).map(|i| self.doorbells[i].addr())
    }

    /// Re-map the doorbell for `topic` (a fresh `open_unowned`), dropping the old
    /// mapping. The seam the runtime calls on a producer-reconnect
    /// `LivelinessEvent`, when the producer may have re-created a fresh SHM
    /// object (new inode) the prior mapping no longer points at.
    ///
    /// Errors if `topic` is not registered, or if the re-open fails.
    pub fn reopen(&mut self, topic: &str) -> io::Result<()> {
        match self.index_of(topic) {
            Some(i) => {
                // Open the fresh mapping BEFORE dropping the old one so a failed
                // re-open leaves the prior (still-valid) mapping in place.
                let fresh = Doorbell::open_unowned(&self.ns, topic)?;
                self.doorbells[i] = fresh;
                Ok(())
            }
            None => Err(io::Error::new(
                io::ErrorKind::NotFound,
                format!("doorbell registry has no topic {topic:?}"),
            )),
        }
    }

    /// The doorbell handle for `topic`, or `None` if not registered.
    ///
    /// The wake-word park takes its handle here rather than positionally,
    /// so the handle it blocks on and the address the hardware plane arms come
    /// from the same topic.
    pub fn bell(&self, topic: &str) -> Option<&Doorbell> {
        self.index_of(topic).map(|i| &self.doorbells[i])
    }

    /// The slot `topic` occupies in this registry's order: the index of its ring
    /// counter in [`snapshot_all`](Self::snapshot_all), and so in any baseline
    /// taken from it.
    ///
    /// A caller arming a kernel wake takes the address and this slot from the one
    /// topic, which is what keeps the armed line and the value it is compared
    /// against from being derived two ways.
    pub fn slot_of(&self, topic: &str) -> Option<usize> {
        self.index_of(topic)
    }

    /// Index of `topic` in the deduped topic list, or `None`.
    fn index_of(&self, topic: &str) -> Option<usize> {
        self.topics.iter().position(|t| t.as_str() == topic)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Unique namespace per test run (pid-scoped) so concurrent test binaries
    /// and re-runs never collide on a POSIX SHM object.
    fn test_ns(tag: &str) -> String {
        format!("doorbell_{}_{tag}", std::process::id())
    }

    /// On a target with a real SHM page, `shm_unlink` every `(ns, topic)` an
    /// unowned-registry test created (unowned doorbells never unlink
    /// themselves). No-op where the doorbell is the stub.
    #[cfg(any(target_os = "linux", target_os = "android", target_os = "macos"))]
    fn cleanup(ns: &str, topics: &[&str]) {
        for topic in topics {
            if let Ok(name) = std::ffi::CString::new(doorbell_shm_name(ns, topic)) {
                // SAFETY: best-effort unlink of a name this test derived.
                unsafe {
                    crate::posix_shm::shm_unlink(name.as_ptr());
                }
            }
        }
    }
    #[cfg(not(any(target_os = "linux", target_os = "android", target_os = "macos")))]
    fn cleanup(_ns: &str, _topics: &[&str]) {}

    // ---- PURE name derivation (all OS) ----

    #[test]
    fn name_is_deterministic_and_carries_the_family_prefix() {
        let n1 = doorbell_shm_name("g", "a");
        let n2 = doorbell_shm_name("g", "a");
        assert_eq!(n1, n2, "same (ns,topic) → identical name (the dedup key)");
        assert!(
            n1.starts_with("/cer_db_"),
            "every shape carries the `/cer_db_` family prefix: {n1}"
        );
        #[cfg(any(target_os = "linux", target_os = "android"))]
        assert!(
            n1.starts_with("/cer_db_g_"),
            "on linux the ns appears as a literal prefix: {n1}"
        );
    }

    /// The LINUX name shape, against a hand oracle, and the reason it is pinned
    /// on every OS rather than behind a `cfg`: the derivation moved from an
    /// inline copy of the FNV constants to the crate's shared `fnv1a64`, and
    /// these three literals are the evidence that the swap changed no name any
    /// deployment has ever mapped.
    #[test]
    fn the_linux_name_shape_is_byte_stable() {
        // FNV-1a-64 hand-computed oracle (independent Python reference):
        //   fnv1a64("a")     = 0xaf63dc4c8601ec8c
        //   fnv1a64("b")     = 0xaf63df4c8601f1a5
        //   fnv1a64("topic") = 0x520c8b7d6934ac64
        assert_eq!(
            doorbell_shm_name_verbose("g", "a"),
            "/cer_db_g_af63dc4c8601ec8c"
        );
        assert_eq!(
            doorbell_shm_name_verbose("g", "b"),
            "/cer_db_g_af63df4c8601f1a5"
        );
        assert_eq!(
            doorbell_shm_name_verbose("g", "topic"),
            "/cer_db_g_520c8b7d6934ac64"
        );
    }

    /// The COMPACT shape, against a hand oracle. The BYTES are what has to stay
    /// stable, because a producer and a consumer built at different times must
    /// derive the same name and map the same page; a length assertion alone is
    /// a property `format!` guarantees for every input and would survive any
    /// change to the hashed key.
    ///
    /// The three literals come from the FNV-1a-64 values pinned independently in
    /// `shm_map`'s own oracle over the same unit-separated keys.
    #[test]
    fn the_compact_name_shape_is_byte_stable() {
        // Hand oracle, an independent Python FNV-1a-64 over the unit-separated
        // key. The first two are the values `shm_map`'s own oracle pins over the
        // same keys; the third is hand-computed here, since the bare separator is
        // not among them:
        //   fnv1a64(b"g\x1fa") = 0xd4c07218fa8dad0e
        //   fnv1a64(b"g\x1fb") = 0xd4c07118fa8dab5b
        //   fnv1a64(b"\x1f")   = 0xaf63d24c8601db8e
        assert_eq!(
            doorbell_shm_name_compact("g", "a"),
            "/cer_db_d4c07218fa8dad0e"
        );
        assert_eq!(
            doorbell_shm_name_compact("g", "b"),
            "/cer_db_d4c07118fa8dab5b"
        );
        assert_eq!(
            doorbell_shm_name_compact("", ""),
            "/cer_db_af63d24c8601db8e"
        );
    }

    /// The COMPACT shape fits the macOS name cap for ANY `(ns, topic)`. The cap
    /// is the reason the shape exists, so it is asserted against the constant
    /// the module states rather than a number typed here, and on the longest
    /// input a deployment can produce rather than a short one.
    #[test]
    fn the_compact_name_fits_the_macos_name_cap() {
        for (ns, topic) in [
            ("g", "a"),
            ("", ""),
            (
                "cerdep_a_very_long_graph_name_with_a_nonce_0123456789abcdef",
                "/an/absolute/topic/name/that/is/also/quite/long/indeed",
            ),
        ] {
            let n = doorbell_shm_name_compact(ns, topic);
            assert!(
                n.len() <= PSHM_NAME_MAX,
                "must fit the {PSHM_NAME_MAX}-char cap: {n} is {} chars",
                n.len()
            );
            assert!(n.starts_with("/cer_db_"), "family prefix: {n}");
        }
    }

    /// Both sides of the cap the compact shape exists to clear, with the boundary
    /// DERIVED from the constant rather than from the number in the module's prose,
    /// so the arithmetic that justifies the shape cannot drift from it.
    #[test]
    fn the_verbose_shape_overruns_the_macos_cap_one_character_past_the_longest_fit() {
        // "/cer_db_" (8) + ns + "_" (1) + 16 hex = 25 + len(ns).
        const FIXED: usize = 25;
        let longest_fit = "u".repeat(PSHM_NAME_MAX - FIXED);
        let one_more = "u".repeat(PSHM_NAME_MAX - FIXED + 1);
        assert_eq!(
            doorbell_shm_name_verbose(&longest_fit, "t").len(),
            PSHM_NAME_MAX,
            "the longest fitting namespace lands exactly on the cap"
        );
        assert!(
            doorbell_shm_name_verbose(&one_more, "t").len() > PSHM_NAME_MAX,
            "one character more overruns it, which is the whole reason the compact \
             shape hashes both components"
        );
        assert!(
            doorbell_shm_name_compact(&one_more, "t").len() <= PSHM_NAME_MAX,
            "and the compact shape clears the cap for that same namespace"
        );
    }

    /// The 0x1F unit separator is what makes the two-component hash
    /// unambiguous: without it `("ab","c")` and `("a","bc")` would hash the same
    /// key and two different tenants would share one page. Pinned as the two
    /// hand-oracle values rather than as an inequality, so a change that made
    /// both names wrong in the same way could not pass.
    #[test]
    fn the_compact_name_cannot_alias_across_the_ns_topic_split() {
        //   fnv1a64(b"ab\x1fc") = 0xfd86a083ef3eee44
        //   fnv1a64(b"a\x1fbc") = 0xe8bd15823051e636
        assert_eq!(
            doorbell_shm_name_compact("ab", "c"),
            "/cer_db_fd86a083ef3eee44"
        );
        assert_eq!(
            doorbell_shm_name_compact("a", "bc"),
            "/cer_db_e8bd15823051e636"
        );
    }

    #[test]
    fn name_different_topic_different_name() {
        assert_ne!(doorbell_shm_name("g", "a"), doorbell_shm_name("g", "b"));
    }

    #[test]
    fn name_different_ns_different_name() {
        // The whole point of namespacing: same topic, different tenant → no
        // collision.
        assert_ne!(doorbell_shm_name("g1", "a"), doorbell_shm_name("g2", "a"));
    }

    #[test]
    fn namespace_from_uses_present_user() {
        assert_eq!(namespace_from(Some("alice")), "alice");
    }

    #[test]
    fn namespace_from_falls_back_on_empty_or_unset() {
        assert_eq!(namespace_from(Some("")), "cerulion");
        assert_eq!(namespace_from(None), "cerulion");
    }

    #[test]
    fn default_namespace_is_nonempty_and_stable() {
        let a = default_namespace();
        let b = default_namespace();
        assert!(!a.is_empty());
        assert_eq!(a, b, "stable within a process");
    }

    // ---- PURE dedup / order (all OS) ----

    #[test]
    fn dedup_preserves_the_given_order_and_removes_dups() {
        let topics = ["a", "b", "a"].map(String::from);
        assert_eq!(
            dedup_topics(&topics),
            vec!["a".to_string(), "b".to_string()]
        );
    }

    #[test]
    fn dedup_keeps_first_occurrence_position() {
        // "b" first appears before its duplicate at the end → order is by FIRST
        // occurrence, not last.
        let topics = ["b", "a", "b", "c"].map(String::from);
        assert_eq!(
            dedup_topics(&topics),
            vec!["b".to_string(), "a".to_string(), "c".to_string()]
        );
    }

    #[test]
    fn dedup_empty_is_empty() {
        assert!(dedup_topics(&[]).is_empty());
    }

    // ---- registry dedup / order (all OS: real SHM where a page exists, stub elsewhere) ----

    #[test]
    fn registry_dedups_and_keeps_the_order_it_was_given() {
        let ns = test_ns("reg_dedup");
        let topics = ["a", "b", "a"].map(String::from);
        let reg = DoorbellRegistry::open(&ns, &topics).expect("registry open");

        assert_eq!(reg.len(), 2, "['a','b','a'] dedups to 2 doorbells");
        assert!(!reg.is_empty());
        assert_eq!(
            reg.topics(),
            &["a".to_string(), "b".to_string()],
            "the order handed to open is preserved"
        );
        // The slot is the index of a topic's ring counter in `snapshot_all`, and
        // so in any baseline taken from it: a caller arming a line takes the
        // address and the slot from the one topic, which is what keeps the two
        // from being derived separately.
        assert_eq!(
            reg.slot_of("a"),
            Some(0),
            "the first topic given owns slot 0"
        );
        assert_eq!(reg.slot_of("b"), Some(1), "the second owns slot 1");
        assert!(
            reg.slot_of("not-registered").is_none(),
            "an unregistered topic has no slot, so no baseline index can be read for it"
        );
        assert_ne!(
            reg.addr("a"),
            reg.addr("b"),
            "distinct topics → distinct lines"
        );
        assert_eq!(reg.snapshot_all().len(), 2);
        assert!(reg.addr("not-registered").is_none());

        drop(reg);
        cleanup(&ns, &["a", "b"]);
    }

    #[test]
    fn registry_empty_resolves_no_topic() {
        let reg = DoorbellRegistry::open(&test_ns("reg_empty"), &[]).expect("open empty");
        assert!(reg.is_empty());
        assert_eq!(reg.len(), 0);
        // Every by-name lookup declines, which is what the park reads to fall to
        // its timer-only path: an empty registry is present and armable by
        // nothing.
        assert!(reg.addr("a").is_none());
        assert!(reg.bell("a").is_none());
        assert!(reg.slot_of("a").is_none());
        assert!(reg.snapshot_all().is_empty());
        assert!(reg.topics().is_empty());
    }

    #[test]
    fn registry_reopen_known_topic_ok_unknown_errs() {
        let ns = test_ns("reg_reopen");
        let mut reg = DoorbellRegistry::open(&ns, &["a".to_string()]).expect("open");
        assert!(reg.reopen("missing").is_err(), "unknown topic → Err");
        assert!(reg.reopen("a").is_ok(), "registered topic re-maps");
        // Re-open leaves the topic registered (still resolvable).
        assert!(reg.addr("a").is_some());

        drop(reg);
        cleanup(&ns, &["a"]);
    }

    // ---- any_advanced_since (the load-bearing poll-all delta scan) ----

    #[test]
    fn any_advanced_since_shorter_baseline_and_equal_snapshot() {
        // Coverage for the conservative SHORTER-baseline branch + the equal-
        // snapshot no-advance branch — both run on any OS (the stub's seq()≡0 is
        // fine here; where a real page is mapped these are the no-ring
        // cases). Without this, a no-op
        // `any_advanced_since` impl would pass every other test.
        let ns = test_ns("any_adv_shorter");
        let topics = ["a", "b"].map(String::from);
        let reg = DoorbellRegistry::open(&ns, &topics).expect("registry open");

        // A baseline SHORTER than the doorbell set conservatively reports
        // advanced: `baseline.get(i)` is `None` → `is_none_or` → true.
        assert!(
            reg.any_advanced_since(&[]),
            "a baseline shorter than the doorbell set must conservatively report advanced"
        );

        // An EQUAL snapshot → no advance. On a target that maps a real page
        // this is the no-ring case; on the stub seq()≡0 holds it trivially.
        assert!(
            !reg.any_advanced_since(&reg.snapshot_all()),
            "an equal snapshot must report NO advance"
        );

        drop(reg);
        cleanup(&ns, &["a", "b"]);
    }

    /// The ONLY place the ring→advance path is exercised end-to-end, so it runs
    /// on every target that maps a real page and is skipped where the ring is the
    /// stub (seq()≡0 there, and there is no path to exercise). An OWNED producer doorbell
    /// and an `open_unowned` registry on the SAME `(ns, topic)` map the same page,
    /// so a producer `ring()` is observed by the consumer registry's poll-all.
    #[cfg(any(target_os = "linux", target_os = "android", target_os = "macos"))]
    #[test]
    fn any_advanced_since_detects_a_ring() {
        let ns = test_ns("any_adv_ring");
        let topic = "scan";

        let owner = Doorbell::open_owned(&ns, topic).expect("owner open_owned");
        let reg = DoorbellRegistry::open(&ns, &[topic.to_string()]).expect("registry open");

        // Snapshot the baseline BEFORE any ring: no advance yet.
        let baseline = reg.snapshot_all();
        assert!(
            !reg.any_advanced_since(&baseline),
            "no ring since the baseline → no advance"
        );

        // The producer rings its OWNED line (same physical page as the registry's
        // unowned mapping); the registry's poll-all now sees the delta.
        owner.ring();
        assert!(
            reg.any_advanced_since(&baseline),
            "a producer ring on the same page must be observed by the registry poll-all"
        );

        drop(reg);
        drop(owner);
        cleanup(&ns, &[topic]);
    }

    // ---- lifecycle (real SHM): create → ring → observe → drop-unlinks ----

    /// The park entry's baseline read: `snapshot_into` refills the caller's
    /// buffer with exactly what `snapshot_all` returns, stale content cleared,
    /// and a buffer already sized to the registry keeps its allocation.
    #[test]
    fn snapshot_into_refills_a_sized_buffer_in_place() {
        let ns = test_ns("snap_into");
        let topics = vec!["/a".to_string(), "/b".to_string()];
        let reg = DoorbellRegistry::open(&ns, &topics).expect("registry open");
        let ringer = Doorbell::open_unowned(&ns, "/b").expect("ringer open");
        ringer.ring();
        let mut out = Vec::with_capacity(reg.len());
        out.push(u64::MAX);
        let buffer = out.as_ptr();
        reg.snapshot_into(&mut out);
        assert_eq!(
            out,
            reg.snapshot_all(),
            "the same counters in the same order"
        );
        assert_eq!(
            out.as_ptr(),
            buffer,
            "a buffer sized to the registry is refilled in place, so the park entry \
             allocates nothing"
        );
        drop(ringer);
        drop(reg);
        cleanup(&ns, &["/a", "/b"]);
    }

    #[cfg(any(target_os = "linux", target_os = "android", target_os = "macos"))]
    #[test]
    fn owner_rings_consumer_observes_and_owner_drop_unlinks() {
        use std::ffi::CString;

        let ns = test_ns("lifecycle");
        let topic = "scan";

        let owner = Doorbell::open_owned(&ns, topic).expect("owner open_owned");
        // The counter is RELATIVE — snapshot a base so a (rare same-pid) orphan
        // is harmless.
        let base = owner.seq();
        for _ in 0..3 {
            owner.ring();
        }
        assert_eq!(owner.seq(), base + 3, "owner observes its own rings");

        // Consumer maps the SAME page (O_CREAT idempotent) and sees the count.
        let consumer = Doorbell::open_unowned(&ns, topic).expect("consumer open_unowned");
        assert_eq!(
            consumer.seq(),
            base + 3,
            "consumer observes the owner's rings (same physical page)"
        );
        owner.ring();
        owner.ring();
        assert_eq!(
            consumer.seq(),
            base + 5,
            "consumer observes subsequent rings"
        );
        // Distinct mappings → distinct virtual addresses (same physical page).
        assert_ne!(owner.addr(), consumer.addr());

        // The name exists while the owner is alive.
        let cname = CString::new(doorbell_shm_name(&ns, topic)).expect("cstring");
        // SAFETY: open-only probe of the name; mode is ignored without O_CREAT.
        let fd = unsafe { crate::posix_shm::shm_open(cname.as_ptr(), libc::O_RDONLY, 0) };
        assert!(fd >= 0, "shm object exists while owner is alive");
        // SAFETY: close the probe descriptor.
        unsafe {
            libc::close(fd);
        }

        // Dropping the OWNER shm_unlinks the name.
        drop(owner);
        // SAFETY: open-only probe — must now fail (name unlinked).
        let fd_after = unsafe { crate::posix_shm::shm_open(cname.as_ptr(), libc::O_RDONLY, 0) };
        assert!(
            fd_after < 0,
            "owner Drop shm_unlink'd the name (open-only now fails)"
        );

        // The consumer mapping is still valid memory (unlink ≠ unmap); it
        // munmaps WITHOUT unlinking on drop — no leak, the name is already gone.
        drop(consumer);
    }

    // ---- lifecycle (real SHM): which ownership a shared topic's producers take ----

    /// The arrangement the graph build arms for a topic that admits a publisher
    /// outside it: both producers map the page UNOWNED, and the first to exit
    /// leaves the name in place for the survivor. The negative control holds the
    /// arrangement that preceded it (the first producer OWNED), where the exit
    /// unlinks the name and the late consumer's `O_CREAT` lands on a fresh
    /// inode. Both halves are read off the ring counter, through the consumer's
    /// own mapping, against a snapshot taken on that mapping.
    #[cfg(any(target_os = "linux", target_os = "macos"))]
    #[test]
    fn a_late_consumer_observes_the_survivor_only_when_both_producers_opened_the_page_unowned() {
        use std::ffi::CString;

        let topic = "pose";

        // ---- the armed arrangement: both producers UNOWNED ----
        let shared_ns = test_ns("shared_producers");
        let first = Doorbell::open_unowned(&shared_ns, topic).expect("first producer open_unowned");
        let survivor =
            Doorbell::open_unowned(&shared_ns, topic).expect("surviving producer open_unowned");
        // The counter is RELATIVE: snapshot a base on this page first.
        let base = survivor.seq();
        first.ring();
        drop(first);

        let shared_name = CString::new(doorbell_shm_name(&shared_ns, topic)).expect("cstring");
        // SAFETY: open-only probe of the name; mode is ignored without O_CREAT.
        let shared_probe =
            unsafe { crate::posix_shm::shm_open(shared_name.as_ptr(), libc::O_RDONLY, 0) };
        assert!(
            shared_probe >= 0,
            "an unowned producer's Drop left the name in place (open-only still succeeds)"
        );
        // SAFETY: close the probe descriptor.
        unsafe {
            libc::close(shared_probe);
        }

        survivor.ring();
        let late = Doorbell::open_unowned(&shared_ns, topic).expect("late consumer open_unowned");
        assert_eq!(
            late.seq(),
            base + 2,
            "a consumer opened after the first producer's Drop maps the page both producers rang"
        );
        survivor.ring();
        assert_eq!(
            late.seq(),
            base + 3,
            "the counter advances on the surviving producer's later ring"
        );
        // Distinct mappings sit at distinct virtual addresses (one page).
        assert_ne!(survivor.addr(), late.addr());
        drop(late);
        drop(survivor);
        cleanup(&shared_ns, &[topic]);

        // ---- negative control: the first producer OWNED ----
        let owned_ns = test_ns("owned_first_producer");
        let owner = Doorbell::open_owned(&owned_ns, topic).expect("first producer open_owned");
        let peer =
            Doorbell::open_unowned(&owned_ns, topic).expect("surviving producer open_unowned");
        let peer_base = peer.seq();
        drop(owner);

        let owned_name = CString::new(doorbell_shm_name(&owned_ns, topic)).expect("cstring");
        // SAFETY: open-only probe of the name; must now fail (name unlinked).
        let owned_probe =
            unsafe { crate::posix_shm::shm_open(owned_name.as_ptr(), libc::O_RDONLY, 0) };
        assert!(
            owned_probe < 0,
            "the owning producer's Drop shm_unlink'd the name (open-only now fails)"
        );

        // The consumer's O_CREAT re-creates the name, landing on a DIFFERENT
        // inode from the one the survivor still holds.
        let stale = Doorbell::open_unowned(&owned_ns, topic).expect("late consumer open_unowned");
        let stale_base = stale.seq();
        peer.ring();
        peer.ring();
        assert_eq!(
            peer.seq(),
            peer_base + 2,
            "the surviving producer's own mapping records both rings"
        );
        assert_eq!(
            stale.seq(),
            stale_base,
            "the survivor's rings do not reach a consumer opened after the unlink"
        );
        drop(stale);
        drop(peer);
        cleanup(&owned_ns, &[topic]);
    }

    // ---- stub target: open/ring/seq/drop are no-ops that never panic ----

    #[cfg(not(any(target_os = "linux", target_os = "android", target_os = "macos")))]
    #[test]
    fn stub_is_a_noop_and_does_not_panic() {
        let owner = Doorbell::open_owned("ns", "t").expect("stub open_owned");
        owner.ring();
        assert_eq!(owner.seq(), 0, "stub seq is a no-op 0");

        let consumer = Doorbell::open_unowned("ns", "t").expect("stub open_unowned");
        assert_eq!(consumer.seq(), 0);
        assert!(!owner.addr().is_null(), "stub addr is a valid scratch word");
        assert_ne!(
            owner.addr(),
            consumer.addr(),
            "each stub handle owns a distinct scratch word"
        );

        drop(owner);
        drop(consumer);
    }

    // ---- the kill-switch grammar (pure, every OS) ----

    /// `0` disables, `1`/unset keeps the word on, and anything else is GARBAGE:
    /// kept on, with a loud warn. The grammar is the crate's shared one, so this
    /// pins the wiring rather than a second parser.
    #[test]
    #[tracing_test::traced_test]
    fn the_kill_switch_grammar_disables_only_on_zero() {
        assert!(resolve_doorbell_os_sync_disabled(Some("0")));
        assert!(!resolve_doorbell_os_sync_disabled(Some("1")));
        assert!(!resolve_doorbell_os_sync_disabled(None));
        assert!(
            !logs_contain("CERULION_DOORBELL_OS_SYNC is set but not"),
            "a value the grammar accepts must not warn"
        );
        assert!(
            !resolve_doorbell_os_sync_disabled(Some("yes")),
            "garbage keeps the wake word ON - `0` is the explicit kill switch"
        );
        // The split exists so this warn is pinnable without env or OnceLock
        // games, and it must name THIS variable: a diagnostic pointing at a
        // sibling switch sends the operator to a knob that changes nothing here.
        assert!(
            logs_contain("CERULION_DOORBELL_OS_SYNC is set but not"),
            "garbage must warn, naming this variable"
        );
    }

    /// On Linux and Android the wake word is a shared futex, which every host
    /// carries, so the availability gate answers `true` with no probe.
    #[cfg(any(target_os = "linux", target_os = "android"))]
    #[test]
    fn the_wake_word_is_available_on_linux_and_android() {
        assert!(wake_word_block_primitive_available());
    }

    /// A ring on the producer's mapping wakes a consumer blocked on the futex
    /// word through ITS OWN mapping of the same page, well inside the block's
    /// cap: two mappings in one process and two processes key the same shared
    /// futex. The claim is released once the block returns.
    ///
    /// The ringer waits until the consumer's claim shows through the
    /// PRODUCER's mapping, so the ring takes the wake arm, then sleeps a further
    /// 20 ms, which usually puts the consumer inside `FUTEX_WAIT` first. The
    /// ring's wakes are counted on the ringing thread, read before and after
    /// the ring, so no other arm of the binary moves them.
    ///
    /// An attempt whose ring did not land inside a kernel block is RETRIED
    /// rather than judged. A ring that reaches the word before the block returns
    /// `RingPending` and needs no wake at all; a wake the kernel answers with no
    /// waiter reached a consumer that was not blocked; and a block that returned
    /// before the ring was not ended by it. A consumer preempted between its
    /// claim and its wait for longer than the sleep opens the first two. Every
    /// other attempt is judged: the block must be a completed wait (`Parked`),
    /// it must return within 1 s of the ring against its 10 s cap, and the ring
    /// must have issued exactly one `FUTEX_WAKE` that the kernel did not answer
    /// with no waiter. A wake that is missing or fails with an errno leaves the
    /// block to run to its cap, so it is slow. A host that pauses makes one attempt
    /// slow, so a slow attempt is repeated, and the third slow one fails the arm.
    /// The arm also fails when none of its 16 attempts lands a ring inside a block.
    #[cfg(any(target_os = "linux", target_os = "android"))]
    #[test]
    fn a_ring_on_one_mapping_wakes_a_futex_park_on_another() {
        use crate::monitor_wait::AddrParkOutcome;
        use std::time::Instant;
        // The timeout the block is handed. A ring that ends the block returns at
        // once, so the long value costs a normal run nothing.
        const CAP: Duration = Duration::from_secs(10);
        // How soon after the ring a judged block must return.
        const WOKEN_WITHIN: Duration = Duration::from_secs(1);
        const MAX_SLOW: usize = 3;
        // Bounded so a claim that never shows fails the test rather than
        // hanging it.
        const GATE_WAIT: Duration = Duration::from_secs(5);
        // The ringer's sleep after the gate. It raises the share of attempts
        // whose ring lands inside the block; a miss is retried.
        const SETTLE: Duration = Duration::from_millis(20);
        const ATTEMPTS: u32 = 16;

        let ns = format!("dbfutex_{}", std::process::id());
        let producer = Doorbell::open_owned(&ns, "/futex/wake").expect("producer page");
        let consumer = Doorbell::open_unowned(&ns, "/futex/wake").expect("consumer page");

        let mut missed = 0u32;
        let mut slow = Vec::new();
        let mut judged = false;
        for _ in 0..ATTEMPTS {
            let (outcome, waited, returned_at, rang_at, issued, found_nobody) =
                std::thread::scope(|scope| {
                    let waiter = scope.spawn(|| {
                        let guard = ParkedDoorbellGuard::enter(&consumer);
                        let started = Instant::now();
                        let outcome = guard.wait(CAP);
                        let returned_at = Instant::now();
                        (outcome, returned_at - started, returned_at)
                    });
                    let spun_up = Instant::now();
                    while producer.parked_for_test() == 0 {
                        assert!(
                            spun_up.elapsed() < GATE_WAIT,
                            "the consumer's claim never reached the producer's mapping"
                        );
                        std::thread::yield_now();
                    }
                    std::thread::sleep(SETTLE);
                    let (issued_before, nobody_before) = thread_wake_counts();
                    let rang_at = Instant::now();
                    producer.ring();
                    let (issued_after, nobody_after) = thread_wake_counts();
                    let (outcome, waited, returned_at) =
                        waiter.join().expect("waiter thread panicked");
                    (
                        outcome,
                        waited,
                        returned_at,
                        rang_at,
                        issued_after - issued_before,
                        nobody_after - nobody_before,
                    )
                });
            assert_eq!(
                consumer.parked_for_test(),
                0,
                "the guard releases its claim when the block returns"
            );

            if outcome == AddrParkOutcome::RingPending || found_nobody != 0 || returned_at < rang_at
            {
                missed += 1;
                continue;
            }

            assert_eq!(
                outcome,
                AddrParkOutcome::Parked,
                "a block the ring landed inside must report a completed wait"
            );
            let since_ring = returned_at.saturating_duration_since(rang_at);
            assert_eq!(
                issued, 1,
                "the ring must issue exactly one FUTEX_WAKE while the consumer's claim is \
                 held, and the kernel found a waiter for it"
            );
            if since_ring >= WOKEN_WITHIN {
                slow.push((since_ring, waited));
                assert!(
                    slow.len() < MAX_SLOW,
                    "the ring must end the block, not its {CAP:?} cap: {MAX_SLOW} blocks \
                     returned late, as (time after the ring, whole wait) {slow:?}"
                );
                continue;
            }
            println!(
                "doorbell futex wake: {since_ring:?} from the ring to the block's return, \
                 inside a {CAP:?} cap ({missed} of {ATTEMPTS} attempts missed the block)"
            );
            judged = true;
            break;
        }

        assert!(
            judged,
            "{ATTEMPTS} attempts all missed the block, so the wake under test never ran: a \
             ring that reaches the word before the block, a wake that finds nobody and a \
             block that returns before the ring judge neither way"
        );
    }

    /// On Linux and Android a ring with no claim on the page moves the ring
    /// counter and nothing else. The futex word and the kernel sit behind the
    /// page's `parked` count, and a consumer that parks in hardware never claims
    /// it, so on a host whose CPU carries a monitor-wait primitive a publish costs
    /// one increment and one load. Read through the OTHER mapping of the page, so
    /// the word asserted on is the shared one. The positive control holds a claim
    /// across one ring and sees the word move by exactly one.
    #[cfg(any(target_os = "linux", target_os = "android"))]
    #[test]
    fn a_ring_with_nobody_parked_moves_only_the_ring_counter() {
        let ns = test_ns("hw_ring");
        let topic = "scan";
        let owner = Doorbell::open_owned(&ns, topic).expect("owner open_owned");
        let consumer = Doorbell::open_unowned(&ns, topic).expect("consumer open_unowned");

        let seq0 = consumer.seq();
        let word0 = consumer.wake_seq_snapshot();
        for _ in 0..3 {
            owner.ring();
        }
        assert_eq!(
            consumer.seq(),
            seq0 + 3,
            "every ring advances the ring counter by exactly one"
        );
        assert_eq!(
            consumer.wake_seq_snapshot(),
            word0,
            "with no claim on the page a ring must leave the futex word alone: a \
             consumer parked in hardware hears the ring counter, and nobody blocks on \
             the word"
        );

        let guard = ParkedDoorbellGuard::enter(&consumer);
        owner.ring();
        drop(guard);
        assert_eq!(
            consumer.seq(),
            seq0 + 4,
            "a ring with a claim held still advances the ring counter by exactly one"
        );
        assert_eq!(
            consumer.wake_seq_snapshot(),
            word0.wrapping_add(1),
            "with a claim held a ring must move the futex word by exactly one, or a \
             blocked consumer's kernel compare would still match and it would sleep \
             through the ring"
        );

        drop(consumer);
        drop(owner);
        cleanup(&ns, &[topic]);
    }

    /// Does a ring with a claim held reach a kernel wake on this host? Always on
    /// Linux and Android, where the wake is a futex; on macOS only with the
    /// os_sync backend resolved.
    #[cfg(any(target_os = "linux", target_os = "android", target_os = "macos"))]
    fn wake_backend_resolved() -> bool {
        #[cfg(target_os = "macos")]
        {
            crate::os_sync::os_sync_backend().is_some()
        }
        #[cfg(not(target_os = "macos"))]
        {
            true
        }
    }

    /// The futex wait's verdicts: a wake, the cap and a signal are a wait that
    /// ran, `EAGAIN` is a ring in hand, and any other errno is a failure the
    /// caller reports through the wait latch rather than a quiet fallback.
    #[cfg(any(target_os = "linux", target_os = "android"))]
    #[test]
    fn a_futex_wait_reports_every_errno_it_does_not_expect_as_a_failure() {
        use crate::monitor_wait::AddrParkOutcome;
        use imp::futex_wait_outcome;
        assert_eq!(futex_wait_outcome(0, 0), Some(AddrParkOutcome::Parked));
        assert_eq!(
            futex_wait_outcome(-1, libc::ETIMEDOUT),
            Some(AddrParkOutcome::Parked)
        );
        assert_eq!(
            futex_wait_outcome(-1, libc::EINTR),
            Some(AddrParkOutcome::Parked)
        );
        assert_eq!(
            futex_wait_outcome(-1, libc::EAGAIN),
            Some(AddrParkOutcome::RingPending)
        );
        for errno in [libc::EINVAL, libc::EFAULT, libc::ENOSYS, libc::EPERM, 0] {
            assert_eq!(
                futex_wait_outcome(-1, errno),
                None,
                "errno {errno} is not a wait that ran, so it must reach the latch"
            );
        }
    }

    /// A parked count already at zero at park exit is reported, at warn the first
    /// time, on every target that maps a page with a wake word.
    #[cfg(any(target_os = "linux", target_os = "android", target_os = "macos"))]
    #[test]
    #[serial_test::serial]
    #[tracing_test::traced_test]
    fn a_parked_count_underflow_is_reported() {
        note_parked_gate_underflow();
        assert!(
            logs_contain("parked count was already zero at park exit"),
            "the underflow must leave a line, the only evidence a release build has"
        );
    }

    // ---- the kernel wake word (real SHM, real syscalls) ----

    /// The availability rule's truth table, over an INJECTED pair rather than
    /// this host's answer: the tier is active only when the shared backend is
    /// usable AND this plane's kill switch is off. Runs on every OS.
    #[test]
    fn the_wake_word_is_active_only_with_a_backend_and_no_kill() {
        for (backend_usable, killed, expected) in [
            (true, false, true),
            (true, true, false),
            (false, false, false),
            (false, true, false),
        ] {
            assert_eq!(
                wake_word_active_from(backend_usable, killed),
                expected,
                "backend_usable={backend_usable} killed={killed} must give \
                 {expected}: dropping the backend term would block on an \
                 unresolved symbol, dropping the kill-switch term would ship an \
                 operator switch that does nothing"
            );
        }
    }

    /// The HEADLINE: a producer's ring WAKES a consumer kernel-blocked on the
    /// wake word, and the wake lands before the park's own recheck fires.
    ///
    /// The ringer waits on the page's OWN `parked` gate rather than on a sleep:
    /// the ring has to land while the consumer holds the claim, which is what
    /// makes the wake syscall fire, and a sleep only arranges that with high
    /// probability.
    ///
    /// The boundary is the RECHECK the block was handed, and the comparison
    /// against it recovers a distinction the outcome drops: `park_wait_ring`
    /// reads `Parked` both for a kernel return on the wake (rc >= 0) and for the
    /// block's own `ETIMEDOUT`, so a return inside the recheck is what separates
    /// a wake from a recheck expiry. The live loop hands this call its pacing
    /// chunk; the recheck here is seconds against a wake the two-process hop
    /// measures in microseconds, so contention moves the observed wake up inside
    /// the window, and only a wake lost for the whole recheck crosses it. No
    /// second constant inside the recheck is asserted, and no wall-clock floor
    /// is asserted; the measured wake is printed.
    ///
    /// An attempt whose ring did not land inside a kernel block is RETRIED
    /// rather than judged, because neither way of missing it is this arm's
    /// property: a ring that reaches the page before the block returns
    /// `RingPending`, which the lost-wake arm below pins by name, and a ring
    /// whose wake syscall found nobody reached a consumer holding the claim
    /// without being in the kernel. Preemption between the claim and the syscall
    /// opens both windows. A miss costs the handshake again and no block, since
    /// the kernel's own value compare returns at once. The found-nobody count is
    /// process-global, so a nonzero delta costs a retry and never a verdict.
    #[cfg(target_os = "macos")]
    #[test]
    fn a_ring_wakes_a_kernel_blocked_consumer_well_inside_the_cap() {
        use crate::monitor_wait::AddrParkOutcome;
        // The timeout the block is handed, which is the park's recheck.
        const RECHECK: Duration = Duration::from_secs(5);
        // Bounded so a gate that never appears fails the test rather than
        // hanging it.
        const GATE_WAIT: Duration = Duration::from_secs(10);
        // Swings at the handshake. A miss is a lost race rather than a verdict,
        // so the arm fails only when it never lands a ring inside a block.
        const ATTEMPTS: u32 = 16;

        let ns = test_ns("wake_ring");
        let topic = "scan";
        let owner = Doorbell::open_owned(&ns, topic).expect("owner open_owned");
        let consumer = Doorbell::open_unowned(&ns, topic).expect("consumer open_unowned");

        let mut missed = 0u32;
        let mut judged = false;
        for _ in 0..ATTEMPTS {
            let ringer = {
                let ns = ns.clone();
                std::thread::spawn(move || {
                    let db = Doorbell::open_unowned(&ns, topic).expect("ringer open_unowned");
                    let start = std::time::Instant::now();
                    while db.parked_for_test() == 0 {
                        assert!(
                            start.elapsed() < GATE_WAIT,
                            "the consumer never claimed the parked gate, so the ring \
                             under test could not have been the thing that woke it"
                        );
                        std::thread::yield_now();
                    }
                    let rang_at = std::time::Instant::now();
                    db.ring();
                    rang_at
                })
            };

            let nobody_before = wake_syscall_counts().1;
            let guard = ParkedDoorbellGuard::enter(&consumer);
            let t0 = std::time::Instant::now();
            let outcome = guard.wait(RECHECK);
            let waited = t0.elapsed();
            let rang_at = ringer.join().expect("ringer thread panicked");
            drop(guard);
            let found_nobody = wake_syscall_counts().1 != nobody_before;

            if outcome == AddrParkOutcome::Unavailable {
                // No tier (macOS before 14.4, or CERULION_DOORBELL_OS_SYNC=0 in
                // the invoking shell): the wait reports that NOTHING blocked, so
                // the caller naps instead of counting a wait it never got. Judged
                // against the live tier rather than skipped, so an `Unavailable`
                // from a tier that is up reds here.
                assert!(
                    !wake_word_block_primitive_available(),
                    "the wait reported that nothing blocked while the os_sync tier is \
                     available, so this park lost a kernel block it was owed"
                );
                judged = true;
                break;
            }
            if outcome == AddrParkOutcome::RingPending || found_nobody {
                missed += 1;
                continue;
            }

            // The two arms above judge `Unavailable` and retire `RingPending`,
            // so a third value is the kernel block's own return. Asserted rather
            // than assumed: a fourth outcome added later would otherwise be read
            // as a wake by a test that never blocked.
            assert_eq!(
                outcome,
                AddrParkOutcome::Parked,
                "the park outcome vocabulary is three-way, and the other two are \
                 judged above this line"
            );
            let since_ring = (t0 + waited).saturating_duration_since(rang_at);
            assert!(
                waited < RECHECK,
                "a ring must END the kernel block, not let it run to the park's \
                 recheck: waited {waited:?} against a {RECHECK:?} recheck, \
                 {since_ring:?} of it after the ring"
            );
            println!(
                "doorbell wake: {since_ring:?} from the ring to the block's return, \
                 inside a {RECHECK:?} recheck ({missed} of {ATTEMPTS} attempts missed \
                 the handshake)"
            );
            judged = true;
            break;
        }

        assert!(
            judged,
            "{ATTEMPTS} attempts all missed the handshake, so the wake under test \
             never ran: a ring that reaches the page before the block, or one whose \
             wake finds nobody, judges neither way"
        );

        drop(consumer);
        drop(owner);
        cleanup(&ns, &[topic]);
    }

    /// A ring with NOBODY parked issues no wake syscall: the `parked` gate is
    /// what keeps a publish atomics-only on a topic no one is blocked on, which
    /// is the cost claim on `Doorbell::ring`. Counted at the syscall itself, so
    /// removing the gate fails this rather than merely changing a comment.
    ///
    /// Counted on THIS THREAD. Both rings below are issued here, and the
    /// process-global counter is moved by every arm of the binary: a sibling arm
    /// that holds a parked claim and rings from its own thread can move it
    /// between two reads, which is a red with no behaviour behind it. A
    /// thread-local count is exact and needs no arm of this binary to run alone.
    #[cfg(any(target_os = "linux", target_os = "android", target_os = "macos"))]
    #[test]
    fn a_ring_with_nobody_parked_issues_no_wake_syscall() {
        let ns = test_ns("wake_gate");
        let topic = "scan";
        let owner = Doorbell::open_owned(&ns, topic).expect("owner open_owned");
        let consumer = Doorbell::open_unowned(&ns, topic).expect("consumer open_unowned");

        let before = thread_wake_counts().0;
        owner.ring();
        assert_eq!(
            thread_wake_counts().0,
            before,
            "a ring with nobody parked must not reach the kernel at all"
        );

        // The positive control: with the gate held the same ring DOES issue one
        // wherever the backend resolved, so the assertion above is about the gate
        // and not about a counter that can never move. Where it did not resolve
        // there is no syscall to count, which is judged rather than skipped.
        let guard = ParkedDoorbellGuard::enter(&consumer);
        owner.ring();
        if wake_backend_resolved() {
            assert_eq!(
                thread_wake_counts().0,
                before + 1,
                "a ring with a consumer parked must issue the wake syscall, and \
                 exactly one"
            );
        } else {
            assert_eq!(
                thread_wake_counts().0,
                before,
                "with no resolved backend there is no wake syscall to issue, so \
                 the count cannot move in either direction"
            );
        }
        drop(guard);

        drop(consumer);
        drop(owner);
        cleanup(&ns, &[topic]);
    }

    /// A gated wake that reaches the kernel and finds nobody is COUNTED as
    /// finding nobody: that half of the pair is what an operator reads against
    /// the issued half, and the two climbing together is the whole evidence that
    /// a claim on the page is stale.
    ///
    /// The claim is held and no thread blocks, which is the shape a consumer
    /// killed inside its wait leaves behind for good, so the wake reaches the
    /// kernel and is answered with no waiter. Counted on this thread for the
    /// equality; the process-wide pair is also read, with a bound rather than an
    /// equality, because a sibling arm can only add to it.
    #[cfg(any(target_os = "linux", target_os = "android", target_os = "macos"))]
    #[test]
    fn a_wake_that_finds_nobody_is_counted_as_finding_nobody() {
        let ns = test_ns("found_nobody");
        let topic = "scan";
        let owner = Doorbell::open_owned(&ns, topic).expect("owner open_owned");
        let consumer = Doorbell::open_unowned(&ns, topic).expect("consumer open_unowned");

        let (issued_before, nobody_before) = thread_wake_counts();
        let (global_issued_before, global_nobody_before) = wake_syscall_counts();
        let guard = ParkedDoorbellGuard::enter(&consumer);
        owner.ring();
        drop(guard);

        let (issued_after, nobody_after) = thread_wake_counts();
        if wake_backend_resolved() {
            assert_eq!(
                issued_after,
                issued_before + 1,
                "the claim is held, so the ring must reach the kernel exactly once"
            );
            assert_eq!(
                nobody_after,
                nobody_before + 1,
                "nothing was blocked behind the claim, so that one wake must be \
                 recorded as having found nobody; without it an operator reads a \
                 run leaking claims as a clean one"
            );
            let (global_issued_after, global_nobody_after) = wake_syscall_counts();
            assert!(
                global_issued_after > global_issued_before
                    && global_nobody_after > global_nobody_before,
                "the operator-facing pair reads the same two counters: this thread's \
                 one wake must have moved both, and a sibling test can only add to \
                 them, so the bound is one-sided"
            );
        } else {
            assert_eq!(
                (issued_after, nobody_after),
                (issued_before, nobody_before),
                "with no resolved backend no wake is issued, so neither half can move"
            );
        }

        drop(consumer);
        drop(owner);
        cleanup(&ns, &[topic]);
    }

    /// The lost-wake protocol: a ring landing AFTER the parker's snapshot and
    /// BEFORE its block must fail the kernel compare, so the block returns at
    /// once instead of sleeping through a wake nobody will repeat (Principle 6).
    #[cfg(any(target_os = "linux", target_os = "android", target_os = "macos"))]
    #[test]
    fn a_ring_after_the_snapshot_fails_the_compare_and_returns_at_once() {
        const CAP: Duration = Duration::from_secs(5);
        const CEILING: Duration = Duration::from_secs(2);

        let ns = test_ns("lost_wake");
        let topic = "scan";
        let owner = Doorbell::open_owned(&ns, topic).expect("owner open_owned");
        let consumer = Doorbell::open_unowned(&ns, topic).expect("consumer open_unowned");

        let guard = ParkedDoorbellGuard::enter(&consumer);
        // The ring lands after the guard read its compare value and before the
        // block. The guard is held, so a wake syscall IS issued; what this pins
        // is that the compare alone would have sufficed, because the call returns
        // without blocking.
        owner.ring();

        let t0 = std::time::Instant::now();
        let outcome = guard.wait(CAP);
        let waited = t0.elapsed();

        // Both arms are judged, as in the wake test above. RingPending, not
        // Parked: no wait ran, so the caller must not count a completed slice.
        if wake_word_block_primitive_available() {
            assert_eq!(
                outcome,
                crate::monitor_wait::AddrParkOutcome::RingPending,
                "a ring since the snapshot is a wake in flight, not a completed \
                 wait: counting it as a slice inflates the park telemetry by \
                 exactly the calls the feature makes most common"
            );
        } else {
            assert_eq!(
                outcome,
                crate::monitor_wait::AddrParkOutcome::Unavailable,
                "with no tier the call reports that nothing blocked"
            );
        }
        assert!(
            waited < CEILING,
            "a ring since the snapshot must return immediately - waited {waited:?} \
             against a {CAP:?} cap"
        );

        drop(guard);
        drop(consumer);
        drop(owner);
        cleanup(&ns, &[topic]);
    }

    /// A zero cap blocks for nothing rather than risking an EINVAL, and reports
    /// that no block ran so the caller takes its nap.
    ///
    /// The nonzero companion is the control: without it the zero-cap assertion
    /// also passes on a host with no tier, where the call returns the same
    /// verdict for a different reason, and deleting the `cap.is_zero()` guard
    /// would be invisible there.
    #[cfg(any(target_os = "linux", target_os = "android", target_os = "macos"))]
    #[test]
    fn a_zero_cap_runs_no_block() {
        use crate::monitor_wait::AddrParkOutcome;
        let ns = test_ns("zero_cap");
        let topic = "scan";
        let owner = Doorbell::open_owned(&ns, topic).expect("owner open_owned");
        let guard = ParkedDoorbellGuard::enter(&owner);
        assert_eq!(
            guard.wait(Duration::ZERO),
            AddrParkOutcome::Unavailable,
            "a zero cap has nothing to block for"
        );
        assert_eq!(
            guard.wait(Duration::from_micros(1)),
            if wake_word_block_primitive_available() {
                AddrParkOutcome::Parked
            } else {
                AddrParkOutcome::Unavailable
            },
            "one microsecond over zero is a real wait wherever the tier exists, \
             so the zero-cap verdict above is about the cap"
        );
        drop(guard);
        drop(owner);
        cleanup(&ns, &[topic]);
    }

    /// The parked gate is the ringer's SYSCALL gate, so it must be set for the
    /// block's lifetime and released on every exit path, the RAII contract.
    /// Read through the page the OTHER handle maps, which also proves the gate
    /// is cross-mapping shared state rather than a process-local flag.
    #[cfg(any(target_os = "linux", target_os = "android", target_os = "macos"))]
    #[test]
    fn the_parked_gate_is_claimed_for_the_block_and_released_on_drop() {
        let ns = test_ns("parked_gate");
        let topic = "scan";
        let owner = Doorbell::open_owned(&ns, topic).expect("owner open_owned");
        let consumer = Doorbell::open_unowned(&ns, topic).expect("consumer open_unowned");

        assert_eq!(owner.parked_for_test(), 0, "nobody parked yet");
        {
            let _guard = ParkedDoorbellGuard::enter(&consumer);
            assert_eq!(
                owner.parked_for_test(),
                1,
                "the claim must be visible through the OTHER mapping of the page"
            );
        }
        assert_eq!(owner.parked_for_test(), 0, "the guard releases on drop");

        // Several consumers of one topic add up, which is why the gate is a
        // count and not a bit: the ringer must keep waking while ANY of them is
        // blocked.
        {
            let _outer = ParkedDoorbellGuard::enter(&consumer);
            let inner = ParkedDoorbellGuard::enter(&consumer);
            assert_eq!(owner.parked_for_test(), 2, "two claims add up");
            drop(inner);
            assert_eq!(owner.parked_for_test(), 1, "one release leaves the other");
        }
        assert_eq!(owner.parked_for_test(), 0, "both releases land");

        // An UNWIND is the exit path a `return` cannot stand in for: a panic
        // inside the block leaves the claim set unless Drop runs, and the ringer
        // then pays a wake syscall on every publish for a waiter that is gone.
        let unwound = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            let _guard = ParkedDoorbellGuard::enter(&consumer);
            panic!("unwind with the claim held");
        }));
        assert!(unwound.is_err(), "the panic must really have unwound");
        assert_eq!(
            owner.parked_for_test(),
            0,
            "the claim must be released on an unwind, not only on a normal exit"
        );

        drop(consumer);
        drop(owner);
        cleanup(&ns, &[topic]);
    }

    /// A ring with a consumer's claim on the page bumps BOTH words in it: the
    /// relative ring counter the poll-all reads, and the wake epoch the kernel
    /// compares. Dropping either bump breaks a different half of the design, so
    /// both are pinned. The claim is held across the ring because the Linux and
    /// Android ring leaves the epoch alone when nobody holds one, which
    /// `a_ring_with_nobody_parked_moves_only_the_ring_counter` pins.
    #[cfg(any(target_os = "linux", target_os = "android", target_os = "macos"))]
    #[test]
    fn a_ring_bumps_both_the_ring_counter_and_the_wake_epoch() {
        let ns = test_ns("two_words");
        let topic = "scan";
        let owner = Doorbell::open_owned(&ns, topic).expect("owner open_owned");
        let consumer = Doorbell::open_unowned(&ns, topic).expect("consumer open_unowned");

        let seq0 = consumer.seq();
        let guard = ParkedDoorbellGuard::enter(&consumer);
        let epoch0 = guard.snapshot();
        owner.ring();
        drop(guard);
        // EXACTLY one, not merely different: a double bump would pass an
        // inequality and would make the consumer's ring delta count publishes
        // that never happened.
        assert_eq!(
            consumer.seq(),
            seq0 + 1,
            "one ring advances the ring counter by exactly one"
        );
        let guard = ParkedDoorbellGuard::enter(&consumer);
        assert_eq!(
            guard.snapshot(),
            epoch0.wrapping_add(1),
            "one ring advances the wake epoch by exactly one, or a parked peer's \
             kernel compare would succeed and it would sleep through the ring"
        );
        drop(guard);

        drop(consumer);
        drop(owner);
        cleanup(&ns, &[topic]);
    }

    /// A registry hands back the handle for the topic ASKED FOR, which is the
    /// line the kernel block watches. Proven by ringing each topic in turn and
    /// reading the asked-for topic's own counter, so a lookup that returned a
    /// neighbour's handle fails here: comparing two lookups in the same registry
    /// cannot catch that, because both would move together.
    #[cfg(any(target_os = "linux", target_os = "android", target_os = "macos"))]
    #[test]
    fn a_registry_hands_back_the_bell_of_the_topic_asked_for() {
        let ns = test_ns("named_bell");
        let topics = ["first", "second"].map(String::from);
        let reg = DoorbellRegistry::open(&ns, &topics).expect("registry open");
        let first = Doorbell::open_owned(&ns, "first").expect("owner first");
        let second = Doorbell::open_owned(&ns, "second").expect("owner second");

        let before = reg
            .bell("first")
            .expect("a registered topic has a bell")
            .seq();
        second.ring();
        assert_eq!(
            reg.bell("first").expect("bell first").seq(),
            before,
            "a ring on the OTHER topic must not move this topic's counter"
        );
        first.ring();
        assert_eq!(
            reg.bell("first").expect("bell first").seq(),
            before + 1,
            "a ring on the topic asked for moves exactly its own counter"
        );
        assert!(
            reg.bell("third").is_none(),
            "a topic the registry does not carry has no handle, so no park can \
             block on a line nothing opened"
        );

        drop(reg);
        drop(first);
        drop(second);
        cleanup(&ns, &["first", "second"]);
    }

    /// Claim a doorbell name and leave the object UNSIZED, exactly as a creator
    /// killed between its `shm_open` and its `ftruncate` does. Returns the
    /// descriptor, which the caller holds so the object stays alive and readable.
    #[cfg(target_os = "macos")]
    fn unsized_fixture(ns: &str, topic: &str) -> (std::ffi::CString, libc::c_int) {
        let name =
            std::ffi::CString::new(doorbell_shm_name(ns, topic)).expect("name has no interior nul");
        // SAFETY: claim a pid-scoped name and do NOT size it.
        let fd = unsafe {
            crate::posix_shm::shm_open(
                name.as_ptr(),
                libc::O_CREAT | libc::O_RDWR | libc::O_EXCL,
                0o600 as libc::c_uint,
            )
        };
        assert!(
            fd >= 0,
            "the fixture name must be free in this test's namespace"
        );
        // The premise: the kernel really reports this object as shorter than the
        // page, so the open path has something to judge.
        // SAFETY: `st` is zeroed first; `fstat` fills it on success.
        let mut st: libc::stat = unsafe { std::mem::zeroed() };
        // SAFETY: FFI fstat on the descriptor just opened.
        assert_eq!(unsafe { libc::fstat(fd, &mut st) }, 0, "fstat the fixture");
        assert!(
            (st.st_size as usize) < doorbell_page_bytes_for_test(),
            "precondition: an unsized object must fstat below the page, or the \
             tests below judge nothing"
        );
        (name, fd)
    }

    /// An UNSIZED object under a doorbell name is SIZED IN PLACE, so the topic is
    /// not wedged and no name is deleted: the opener and the peer that left it end
    /// on the SAME page.
    ///
    /// This is the shape a creator killed between its `shm_open` and its
    /// `ftruncate` leaves behind, and before the sizing step nothing else ever
    /// re-sized it, so every later open of that topic failed for the life of the
    /// machine.
    ///
    /// MEASURED, and why the fixture is unsized rather than one byte short: macOS
    /// reports a POSIX SHM object's size ROUNDED UP to a page, so an `ftruncate` to
    /// `page_bytes() - 1` fstats as 16384 and the open attaches to it correctly.
    /// Zero is the only short size the open path can observe on this target, and it
    /// is also the only one a crash produces.
    #[cfg(target_os = "macos")]
    #[test]
    fn an_unsized_doorbell_object_is_sized_in_place() {
        let ns = test_ns("unsized");
        let topic = "scan";
        let (name, dead) = unsized_fixture(&ns, topic);

        let bell = Doorbell::open_unowned(&ns, topic)
            .expect("an unsized object must be sized in place, not refused");
        assert_eq!(bell.seq(), 0, "a freshly sized page reads zero");

        // The SAME object, not a replacement: the descriptor this test still holds
        // on the object the fixture created now reports the page size, and the name
        // still resolves to it. Deleting the name instead would put a peer that was
        // merely descheduled on a different page from every consumer, with nothing
        // reported anywhere.
        // SAFETY: `st` is zeroed first; `fstat` fills it on success.
        let mut st: libc::stat = unsafe { std::mem::zeroed() };
        // SAFETY: FFI fstat on the descriptor this test opened.
        assert_eq!(
            unsafe { libc::fstat(dead, &mut st) },
            0,
            "fstat the fixture"
        );
        assert!(
            (st.st_size as usize) >= doorbell_page_bytes_for_test(),
            "the object the fixture created must itself have been sized, so the \
             peer that left it maps the same page"
        );
        // SAFETY: FFI open-only probe of the fixture name.
        let probe = unsafe { crate::posix_shm::shm_open(name.as_ptr(), libc::O_RDONLY, 0) };
        assert!(probe >= 0, "the name must not have been unlinked");
        // SAFETY: close the probe descriptor.
        unsafe { libc::close(probe) };

        // The SAME page, proven by a write THROUGH the fixture's own descriptor
        // showing up in the mapping this open made. This is what says no name was
        // deleted and no second object created, and it is the only way to say it:
        // MEASURED, `fstat` reports `(st_dev, st_ino)` as `(0, 0)` for every POSIX
        // shared-memory object on this target, so an inode comparison between two
        // descriptors is vacuous here.
        // SAFETY: map the fixture's own descriptor, which the sizing above made
        // mappable, and write the ring counter's first word through it.
        let mapped = unsafe {
            libc::mmap(
                std::ptr::null_mut(),
                doorbell_page_bytes_for_test(),
                libc::PROT_READ | libc::PROT_WRITE,
                libc::MAP_SHARED,
                dead,
                0,
            )
        };
        assert_ne!(
            mapped,
            libc::MAP_FAILED,
            "the object the fixture created must be mappable, which it is only \
             because the open sized it in place"
        );
        // SAFETY: `mapped` is a live MAP_SHARED mapping of at least 8 bytes, and
        // the doorbell's ring counter is an AtomicU64 at offset 0 of the same page.
        let ring_through_fixture = unsafe { &*(mapped as *const std::sync::atomic::AtomicU64) };
        ring_through_fixture.fetch_add(7, std::sync::atomic::Ordering::Release);
        assert_eq!(
            bell.seq(),
            7,
            "a store through the FIXTURE's own descriptor must show in the mapping \
             this open made, or the two are on different pages and a name was \
             replaced under a live peer"
        );
        // SAFETY: unmap the mapping this test made.
        unsafe { libc::munmap(mapped, doorbell_page_bytes_for_test()) };

        // SAFETY: close the descriptor this test opened.
        unsafe { libc::close(dead) };
        drop(bell);
        cleanup(&ns, &[topic]);
    }

    /// The two wake-word flood regimes are SEPARATE, and the wake one closes.
    ///
    /// A shared regime would give the loud head to whichever half failed first and
    /// downgrade the other's, so an operator chasing a failing WAKE would read a
    /// line about the WAIT and act on the wrong remedy. Driven directly, because
    /// both are module-private functions over pure latch state: no syscall, no env,
    /// no thread.
    #[cfg(any(target_os = "linux", target_os = "android", target_os = "macos"))]
    #[test]
    #[serial_test::serial]
    #[tracing_test::traced_test]
    fn the_wake_and_wait_regimes_are_separate_and_the_wake_one_closes() {
        use crate::transport::failure_regime_latch::RegimeDecision;
        // Each half opens its OWN regime, so each gets its own loud head.
        assert!(matches!(note_wake_errno(), RegimeDecision::Loud));
        assert!(matches!(note_wait_errno(), RegimeDecision::Loud));
        // A repeat on the wake side is downgraded, and the count it reports is the
        // wake side's alone.
        assert!(matches!(
            note_wake_errno(),
            RegimeDecision::Suppressed { suppressed: 1 }
        ));
        // The publish path's gate says there is something to close, which is what
        // keeps the lock off it while nothing is failing.
        assert!(wake_regime_is_open(), "a failing wake opens the regime");
        note_wake_recovered();
        assert!(
            !wake_regime_is_open(),
            "a recovery closes it, so the next publish takes one relaxed load"
        );
        assert!(
            logs_contain("doorbell wake word kernel wake is succeeding again"),
            "the recovery reports what it suppressed"
        );
        // The WAIT regime is untouched by the wake side's recovery: its next repeat
        // is still a repeat.
        assert!(matches!(
            note_wait_errno(),
            RegimeDecision::Suppressed { suppressed: 1 }
        ));
        // And the wake side's next failure is LOUD again, or its regime never
        // really closed.
        assert!(matches!(note_wake_errno(), RegimeDecision::Loud));
        note_wake_recovered();
    }

    /// Both arms of the open path's retry loop, driven over an injected attempt.
    ///
    /// Neither is reachable through the real syscalls from a test: the race is
    /// another process unlinking a name between this one's `EEXIST` and its attach,
    /// and the exhaustion arm needs that to happen on every attempt. Runs on every
    /// OS, so the bound is pinned where the loop itself is not built.
    #[test]
    fn the_open_retry_loop_retries_a_lost_name_race_and_then_reports() {
        // A race followed by a success: the retry is what turns a peer's unlink into
        // an opened doorbell rather than a run without its data-wake path.
        let mut seen = 0;
        let got = retry_lost_name_race(|| {
            seen += 1;
            if seen == 1 {
                Err(OpenAttemptKind::RaceLostName)
            } else {
                Ok("opened")
            }
        })
        .expect("a lost race must be retried, not reported");
        assert_eq!(got, "opened");
        assert_eq!(
            seen, 2,
            "exactly one retry was needed and exactly one was made"
        );

        // A fatal error stops at once: retrying it would multiply a real failure by
        // the bound.
        let mut seen = 0;
        let err = retry_lost_name_race::<()>(|| {
            seen += 1;
            Err(OpenAttemptKind::Fatal(io::Error::new(
                io::ErrorKind::PermissionDenied,
                "denied",
            )))
        })
        .expect_err("a fatal error is the caller's");
        assert_eq!(err.kind(), io::ErrorKind::PermissionDenied);
        assert_eq!(seen, 1, "a fatal error is never retried");

        // Losing every time is reported, bounded, and the message says what the loop
        // saw rather than guessing at a cause.
        let mut seen = 0;
        let err = retry_lost_name_race::<()>(|| {
            seen += 1;
            Err(OpenAttemptKind::RaceLostName)
        })
        .expect_err("an exhausted loop must report");
        assert_eq!(err.kind(), io::ErrorKind::WouldBlock);
        assert!(
            err.to_string().contains(&format!("all {seen} attempts")),
            "the message states the bound it actually spent: {err}"
        );
        assert_eq!(
            seen, 3,
            "the loop is bounded, so a hostile peer cannot spin it"
        );
    }

    /// The parked gate's underflow arm: the decision is pure, so both sides of it
    /// are pinned here rather than left to a `debug_assert` that is compiled out of
    /// every build where the warn is the only evidence.
    ///
    /// Runs on every OS, like the other pure decisions in this file. The function it
    /// calls compiles in every test build, so a macOS-only test would leave it with
    /// no user on Linux, and this crate denies dead code.
    #[test]
    fn a_parked_count_of_zero_at_exit_is_an_underflow() {
        assert_eq!(
            parked_decrement(0),
            None,
            "zero at exit means the shared count was written by something else, and \
             the peer whose wake it costs cannot see that"
        );
        assert_eq!(parked_decrement(1), Some(0));
        assert_eq!(parked_decrement(u32::MAX), Some(u32::MAX - 1));
    }

    /// An object at EXACTLY one cache line is ATTACHED, not replaced: the other
    /// side of the bound `an_unsized_doorbell_object_is_sized_in_place` pins, with
    /// the fixture derived from the same constant (and reported by the kernel as a
    /// whole page, per the note on that test).
    ///
    /// Attaching rather than replacing is the whole first-wins contract, so it is
    /// proven by a ring on a second handle showing through the page this open
    /// mapped, not merely by the open succeeding.
    #[cfg(target_os = "macos")]
    #[test]
    fn a_doorbell_object_at_exactly_one_cache_line_opens() {
        let ns = test_ns("exact_obj");
        let topic = "scan";
        let name = std::ffi::CString::new(doorbell_shm_name(&ns, topic))
            .expect("name has no interior nul");
        // SAFETY: create and size a fixture object under a pid-scoped name.
        let fd = unsafe {
            crate::posix_shm::shm_open(
                name.as_ptr(),
                libc::O_CREAT | libc::O_RDWR | libc::O_EXCL,
                0o600 as libc::c_uint,
            )
        };
        assert!(
            fd >= 0,
            "the fixture name must be free in this test's namespace"
        );
        // SAFETY: size the object we just created.
        assert_eq!(
            unsafe { libc::ftruncate(fd, doorbell_page_bytes_for_test() as libc::off_t) },
            0,
            "ftruncate the fixture"
        );
        // SAFETY: close the fixture descriptor; the name keeps the object alive.
        unsafe { libc::close(fd) };

        let bell = Doorbell::open_unowned(&ns, topic)
            .expect("an object at exactly one cache line must open");
        assert_eq!(bell.seq(), 0, "a fresh page reads zero");

        // ATTACHED, not replaced: a ring through a second handle on the same name
        // shows through this one. Had the open unlinked and re-created the object
        // at the limit, the two handles would sit on different pages and this
        // would read zero.
        let peer = Doorbell::open_owned(&ns, topic).expect("peer open_owned");
        peer.ring();
        assert_eq!(
            bell.seq(),
            1,
            "an object at exactly the bound must be ATTACHED, so a peer's ring \
             shows through the page this open mapped"
        );

        drop(peer);
        drop(bell);
        cleanup(&ns, &[topic]);
    }
}
