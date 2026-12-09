# rmw_cerulion - agent notes

ROS 2/MoveIt 2 on zero-copy SHM (cdylib + rlib); C ABI tests run in-process, only `rclpy_xproc_test` proves `.so`. CLI `ros2 run/launch` and graph `ros2:` stage `RMW_IMPLEMENTATION`.

## Invariants

- Every `extern "C"` uses `ffi::ffi_guard`; an escaping panic aborts the host.
- `#[repr(C)]` on every seam type; codecs zero padding byte-ranges.
- Allocate/free on the SAME side with the SAME allocator: rcl out-params via caller `rcutils_allocator_t`, bridge/rosidl containers via libc `malloc`/`free`.
- No `Box<dyn>`/`Arc<dyn>` across cdylib seam - dispatch via `AnyBridge`.
- Lock entity mutexes with `runtime::lock_unpoisoned` (poison wedges entity; torn SHM bookkeeping risks UAF); `unsafe impl Send` newtypes hold under theirs.
- Reject hostile/over-bound counts BEFORE resize/alloc in a codec.
- NEVER write a destination the build cannot fill: takes and `rmw_deserialize` read the nested census first (`rmw_schema_mismatch_test`).
- Failure paths: unconditional counters + flood-latched logs + decade re-announcements.
- ROS names are verbatim (`/chatter` ⇔ `/chatter/data`), relative refused, no alias. Eligible publishers register best-effort, never unregister. Claim excluded topic/service-family guards before ports; retain for process lifetime. Ingress admits subscriptions only; egress admits publishers only.
- Windowed borrows: NEVER link `cerulion_heaphook` (2nd malloc interposer); dlsym per-symbol (`src/heaphook.rs`). Only a thread's FIRST borrow owns its window; a loan finished on the WRONG thread copies + HOLDS its slot till that thread borrows again (destroy/poisoned LEAKS slot + `PublisherData` - freeing wedges dead-node sweep); quarantine retires at slot REUSE, never publish. Every degrade = copy path, never failed publish.
- NEVER export an entry point whose types a distro lacks: cfg the `extern "C"` fn out WHOLE, never stub (`rmw_absent_export_table_test`, lane `nm` audit).
- NEVER strip `ROS_DISTRO` around a fixture: Kilted+ `.so` refuses it (`every_ros_distro_strip_is_declared`).
- Resume plans preserve original wait/delivery indices, check schema hashes on v2 logs, grade pre-roll separately from suffix, invoke state hooks outside recorder/registry/player locks, validate all shapes before first restore, verify timer phases before suffix, and keep full-replay identity strict.

## Testing

Default `-- --test-threads=1`: SHM singleton, global registries, one `#[traced_test]` slot (each installer needs its own binary). Transport-free bridge/codec suites are parallel. `*_linux_test` (real `LD_PRELOAD`) and `rclpy_xproc_test` (Jazzy) use `--ignored`. Add binary contracts/serial reasons/prereqs to Test map in `docs/internals/rmw.md`, not here.

## Gotchas

- build.rs: bindgen over ROS headers (`AMENT_PREFIX_PATH`/`CERULION_RMW_SYS_INCLUDE`), else vendored (headerless warns; SET prefix with no headers ERRORS); `RMW_RET_*` consts shadow bindgen's. Era gate: `wrapper.h`, `cerulion_has_*` cfgs + claim derive from SELECTED bindings; `era_check.rs` FAILS build on mismatch or reserved marker; init exports refuse first.
- `install_tracing()` installs stderr subscriber (`rmw_cerulion=warn,cerulion_core=warn`), never a 2nd.
- Element-body framing has NO wire version signal: publisher + desk walker deploy TOGETHER; skew degrades nested arrays to opaque text, never wrong decode.
- Forged take's shadow aims container headers INTO held SHM sample - un-forge before release/`fini`. Only compiled C++: `shim/cppstring_shim.cpp`.
- `rmw_deserialize`: only refusal arm pinned.
- Adopt-take is NOT armed below service borrow ceiling of 2 (one held, one received): below it a reusing caller wedges; copying take instead.
- Accepted residual: adopted take racing FINAL `rmw_shutdown` can return a sample whose release callback is gone (ONE borrow + pool slot per take, shutdown-only, bounded; rcl stops executors first; pin `the_lost_registration_window_is_shutdown_only_and_bounded`).

Deep reference: `docs/internals/rmw.md`, read before FFI, bridge/codec or latch work.
