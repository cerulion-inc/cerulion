# ROS 2 boundary invariants

- Wrap C ABI calls with `ffi::ffi_guard`; unwind cannot cross C. Match allocator and owner on alloc/free. Keep Rust trait objects out of the ABI. Recover poisoned entity locks through `runtime::lock_unpoisoned`.
- Reject codec counts before allocating or modifying an unfillable destination. Positive KEEP_LAST needs safe overflow. Size ports independently of publisher history.
- Keep ROS names verbatim, reject relative names, and claim excluded topic and service families before ports. Count/info share marker rules. Do not emit replay or quarantined-port markers.
- Never link the heap hook into the windowed borrow path; resolve symbols dynamically. The thread owns its first borrow window. Wrong-thread finish copies and holds the slot until reuse; failure degrades to a copy. Remove any adopted SHM shadow before releasing or finalizing its owner.
- Omit exports that the selected distro cannot type; do not stub them. Keep `ROS_DISTRO` for fixtures. Headerless builds cannot prove a distro library. Element framing has no wire version; deploy the two ends together.
- Keep replay structural edits outside live transport. Match endpoint owners and wire stamps. Close capture and release locks before shutdown. Validate restored shapes and phases, preserve original resume indices, and grade pre-roll separately.

Use `-- --test-threads=1` for SHM and global registry tests. Run transport-free codec tests in parallel. `rclpy_xproc_test` needs Jazzy and the built library; preload tests need Linux. Read [RMW internals](../../docs/internals/rmw.md) before touching FFI, codec, bridge, or latch paths.
