# rmw_cerulion - agent notes

ROS 2/MoveIt 2 on zero-copy SHM (cdylib + rlib); C ABI tests run in-process, only `rclpy_xproc_test` proves `.so`. CLI `ros2 run/launch` and graph `ros2:` stage `RMW_IMPLEMENTATION`.

## Invariants

- Every `extern "C"` uses `ffi::ffi_guard`; escaping panics abort host. `#[repr(C)]` on seam types; codecs zero padding.
- Allocate/free on SAME side with SAME allocator: rcl out-params via `rcutils_allocator_t`, bridge/rosidl containers via libc `malloc`/`free`.
- No `Box<dyn>`/`Arc<dyn>` across cdylib seam - dispatch via `AnyBridge`.
- Lock entity mutexes with `runtime::lock_unpoisoned` (poison wedges entity; torn SHM risks UAF); `unsafe impl Send` newtypes hold under theirs.
- Positive KEEP_LAST requires safe overflow on the opened service. Size and report each port independently of publisher history.
- Reject hostile/over-bound counts BEFORE resize/alloc in codecs. NEVER write a destination the build cannot fill: takes/`rmw_deserialize` read nested census first (`rmw_schema_mismatch_test`).
- Failure paths: unconditional counters + flood-latched logs + decade re-announcements.
- ROS names verbatim (`/chatter` ⇔ `/chatter/data`), relative refused, no alias. Eligible publishers register best-effort, never unregister. Claim excluded topic/service-family guards before ports; retain for process lifetime. Ingress = subs only; egress = pubs only.
- Count and info share marker rules (count builds no records). Drop markers for quarantined ports. No markers in replay.
- Windowed borrows: NEVER link `cerulion_heaphook` (2nd malloc interposer); dlsym per-symbol (`src/heaphook.rs`). Thread's FIRST borrow owns window; wrong-thread finish copies + HOLDS slot till thread borrows again (destroy/poison LEAKS slot + `PublisherData`); quarantine retires at slot REUSE. Every degrade = copy path, never failed publish.
- NEVER export an entry point whose types a distro lacks: cfg `extern "C"` fn out WHOLE, never stub (`rmw_absent_export_table_test`, lane `nm` audit).
- NEVER strip `ROS_DISTRO` around a fixture: Kilted+ `.so` refuses it (`every_ros_distro_strip_is_declared`).
- Delivery replay: structural edits live in `replay/edit`, never live transport; match endpoint ownership, align companions by wire stamps, and request shutdown only after closing capture and releasing locks. Resume plans keep original indices, check v2 schema hashes, grade pre-roll separately, run state hooks unlocked, validate all shapes before restore, verify timer phases, and keep full-replay identity strict.

## Testing

Default `-- --test-threads=1`: SHM singleton, global registries, one `#[traced_test]` slot (one installer per binary). Transport-free bridge/codec suites are parallel. `*_linux_test` (`LD_PRELOAD`) and `rclpy_xproc_test` (Jazzy) use `--ignored`. Put binary contracts/serial reasons/prereqs in `docs/internals/rmw.md`, not here.

## Gotchas

- build.rs: bindgen over ROS headers (`AMENT_PREFIX_PATH`/`CERULION_RMW_SYS_INCLUDE`), else vendored (headerless warns; SET prefix without headers ERRORS); `RMW_RET_*` consts shadow bindgen's. Era gate: `wrapper.h`, `cerulion_has_*` cfgs + claim derive from SELECTED bindings; `era_check.rs` FAILS build on mismatch or reserved marker; init exports refuse first.
- `install_tracing()` installs stderr subscriber (`rmw_cerulion=warn,cerulion_core=warn`), never a 2nd.
- Element-body framing has NO wire version signal: publisher + desk walker deploy TOGETHER; skew degrades nested arrays to opaque text, never wrong decode.
- Forged take's shadow aims container headers INTO held SHM sample - un-forge before release/`fini`. Only compiled C++: `shim/cppstring_shim.cpp`. `rmw_deserialize`: only refusal arm pinned.
- Adopt-take is NOT armed below service borrow ceiling 2 (one held, one received): below it a reusing caller wedges; copying take instead.
- Accepted residual: adopted take racing FINAL `rmw_shutdown` can return a sample whose release callback is gone (ONE borrow + pool slot per take, shutdown-only, bounded; rcl stops executors first; pin `the_lost_registration_window_is_shutdown_only_and_bounded`).

Deep reference: `docs/internals/rmw.md`, read before FFI, bridge/codec or latch work.
