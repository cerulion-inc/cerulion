# DDS discovery

- Keep the engine's vocabulary-only build DDS-free. Run `cargo check -p cerulion_dds --no-default-features` and `cargo test -p cerulion_dds`.
- Reuse one discovery result for schema acquisition. Listen without publishing and decode both Humble and Iron/Jazzy GID widths. Keep endpoint USER_DATA framing at one parse seam and retain distinct skip reasons.
- Create DDS objects on the drain thread and drive the spinner and status stream on one local executor. Use sliced `poll_wait` to avoid lost service events. Preserve per-call, whole-phase, and per-node failure budgets.
- Before changing DDS forks, read [fork policy](../../docs/packaging/dds-forks.md) and [network-daemon internals](../../docs/internals/network-daemons.md). The participant lease knob is the reason for the fork. Unit oracles cannot see a silent SEDP hash regression; live acceptance requires a separate authorized DDS peer run using the recipe in `live_discovery_box_test.rs`.
