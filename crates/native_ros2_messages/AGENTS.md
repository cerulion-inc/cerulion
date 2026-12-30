# Generated ROS 2 messages

- Edit generator inputs and regenerate the manifest with `tools/scripts/refresh_upstream_msg_manifest.sh`. Preserve hand-maintained source and waiver lines. `!accept` waives constants only; `!accept-fields` is a separate last resort.
- Resolve the whole corpus before codegen and keep generation sorted. An unresolved nested type can change its parent's layout without changing its hash. Use qualified nested names. Workspace mode via `CERULION_WORKSPACE_MSGS` resolves local plus built-in schemas; `BUILTIN_MSGS` stays vendored-only.
- Never re-bless the wire-capture hash pins from actual output. Deploy hash-affecting corpus changes on both sides together. Check constants in the linked crate; stale generated build directories can show another layout.
- When adding or removing a message, update the layout and round-trip oracles and the upstream manifest. Run the whole suite via `cargo test -p native_ros2_messages`; only the upstream drift test proves the vendored corpus matches its external reference.

Read [message codegen internals](../../docs/internals/native-ros2-messages.md) before modifying inputs, the manifest, or the generator.
