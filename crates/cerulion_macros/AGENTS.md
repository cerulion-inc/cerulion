# Macro behavior

- Resolve generated runtime paths through `crate_root::root()` or `root_at(span)`. `cargo test -p cerulion` checks the public umbrella path; macro-only tests do not.
- Change trigger policy in the parser, both emissions, `MacroPolicy`/`PolicyJson`, CLI policy parser, and user docs together. Graph YAML carries no trigger policy. A plain input cannot gate a fire. Keep the zero/single/multi-trigger Sync cases distinct.
- Preserve the frozen ABI shape and release order; writers drop before release, including copied spills. Re-emit the original struct with `compile_error!` to avoid cascaded missing-type diagnostics.
- Strip `r#` before constructing generated names. Use `LitInt::base10_parse` for integer literals. Hoist a read-back RHS before writing its port; wrapping it in a closure loses two-phase borrows.
- Read the source-order and key collision contract in `src/registry.rs` before changing the struct/impl handoff.

Run `cargo test -p cerulion_macros` and `cargo test -p node_macro_ui`. Rebuild fixtures and run affected core cdylib suites with the serial settings in the [core test map](../../docs/internals/core-testing.md). Re-bless diagnostics from CI's compiler output. See [macro internals](../../docs/internals/macros.md).
