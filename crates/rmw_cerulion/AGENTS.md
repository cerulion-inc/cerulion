# rmw_cerulion - agent notes

ROS 2/MoveIt 2 on zero-copy SHM (cdylib+rlib); C ABI tests run in-process, only `rclpy_xproc_test` proves `.so`. CLI `ros2 run/launch` & graph `ros2:` stage `RMW_IMPLEMENTATION`.

## Invariants

- All `extern "C"` use `ffi::ffi_guard`; escaping panics abort host. `#[repr(C)]` on seam types; codecs zero padding.
- Alloc/free SAME side + SAME allocator: rcl out-params via `rcutils_allocator_t`, bridge/rosidl containers via libc `malloc`/`free`.
- No `Box<dyn>`/`Arc<dyn>` across cdylib seam - dispatch via `AnyBridge`.
- Lock entity mutexes via `runtime::lock_unpoisoned` (poison wedges; torn SHM risks UAF); `unsafe impl Send` newtypes stay under theirs.
- Positive KEEP_LAST needs safe overflow on opened service; size/report each port independently of publisher history.
- Reject hostile/over-bound codec counts BEFORE resize/alloc. NEVER write an unfillable destination: takes/`rmw_deserialize` read nested census first (`rmw_schema_mismatch_test`).
- Failure paths: unconditional counters + flood-latched logs + decade re-announcements.
- ROS names verbatim (`/chatter`=`/chatter/data`), relative refused, no alias. Eligible pubs register best-effort, never unregister. Claim excluded topic/service-family guards before ports (process lifetime). Ingress=subs, egress=pubs.
- Count/info share marker rules (count builds no records); drop quarantined-port markers; no markers in replay.
- Windowed borrows: NEVER link `cerulion_heaphook` (2nd malloc interposer); dlsym per-symbol (`src/heaphook.rs`). Thread's FIRST borrow owns window; wrong-thread finish copies + HOLDS slot till thread re-borrows (destroy/poison LEAKS slot + `PublisherData`); quarantine retires on slot REUSE. Degrade = copy, never failed publish.
- NEVER export an entry point whose types a distro lacks: cfg `extern "C"` fn out WHOLE, never stub (`rmw_absent_export_table_test`, lane `nm`).
- NEVER strip `ROS_DISTRO` around a fixture: Kilted+ `.so` refuses it (`every_ros_distro_strip_is_declared`).
- Delivery replay: structural edits in `replay/edit`, never live transport; match endpoint owners, align companions by wire stamps, request shutdown only after closing capture + releasing locks. Resume plans keep original indices, check v2 schema hashes, grade pre-roll separately, run state hooks unlocked, validate shapes pre-restore, verify timer phases, keep full-replay identity strict.

## Testing

Default `-- --test-threads=1`: SHM singleton, global registries, one `#[traced_test]` slot (1 installer/binary). Transport-free bridge/codec suites run parallel. `*_linux_test` (`LD_PRELOAD`) & `rclpy_xproc_test` (Jazzy) use `--ignored`. Put binary contracts/serial reasons/prereqs in `docs/internals/rmw.md`.

## Gotchas

- Ack OK: BEST_EFFORT
- build.rs: bindgen over ROS headers (`AMENT_PREFIX_PATH`/`CERULION_RMW_SYS_INCLUDE`), else vendored (headerless warns; SET prefix sans headers ERRORS); `RMW_RET_*` shadow bindgen's. Era gate: `wrapper.h`, `cerulion_has_*` cfgs+claim derive from SELECTED bindings; `era_check.rs` FAILS on mismatch/reserved marker; init exports refuse first.
- `install_tracing()` installs stderr subscriber (`rmw_cerulion=warn,cerulion_core=warn`), never a 2nd.
- Element-body framing has NO wire version signal: publisher + desk walker deploy TOGETHER; skew degrades nested arrays to opaque text, never misdecode.
- Forged take shadow aims container headers INTO held SHM sample - un-forge before release/`fini`. Only C++: `shim/cppstring_shim.cpp`. `rmw_deserialize`: only refusal arm pinned.
- Adopt-take requires service borrow ceiling >= 2 (1 held, 1 received): below it a reusing caller wedges, so copy instead.
- Residual: adopted take racing FINAL `rmw_shutdown` may return a sample with release callback gone (1 borrow + pool slot/take, shutdown-only, bounded; rcl stops executors first; `the_lost_registration_window_is_shutdown_only_and_bounded`).

Deep ref: `docs/internals/rmw.md` (read before FFI, bridge/codec, or latch work).
