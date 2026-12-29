# `cerulion_codegen`

Schema parser, wire layout resolver, and Rust message code generator for Cerulion.

Build scripts (such as `crates/native_ros2_messages/build.rs`) depend on this crate to
parse ROS 2 `.msg` / `.srv` files and workspace `schemas/*.yaml` files, resolve
nested fixed-size wire layouts, and emit zero-copy `ShmMessage` types without
pulling `cerulion_core` or any transport runtime into `[build-dependencies]`.

All public items here are also re-exported by `cerulion_core::codegen` and
`cerulion_core::dynamic`.

## License

Licensed under `AGPL-3.0-only`. See `LICENSE` for the full text.
