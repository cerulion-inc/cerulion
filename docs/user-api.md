# Cerulion User API

**Ground-truth reference for the surface a Cerulion application author touches.** Anything not in this document is internal: the framework reserves the right to change it.

The user surface is intentionally narrow:

1. **The `cerulion` CLI**: workspace, node, graph, topic, schema, recording, visualization, remote access.
2. **Three macros**: `#[cerulion_node]` on the struct, `#[cerulion_node_impl]` on the impl block, and `#[derive(CerulionState)]` on a type your node holds.
3. **Field attributes**: `#[input(...)]`, `#[output(...)]`, `#[param(...)]` and `#[cerulion(...)]`.
4. **Graph YAML**: declarative wiring, plus per-node `params:` values and launch `args:` with defaults. Topology and values only; trigger policy lives on the node's macro.
5. **Schema YAML** (or ROS2 `.msg`): message type definitions.
6. **A handful of conventions inside `tick()`**: direct field access, `?` error propagation, `self.now_ns()`, `self.request_shutdown()`.
7. **Environment variables**: see [Environment variables](#environment-variables) for the complete set.

You do **not** import `cerulion_core::graph::*`, `cerulion_core::transport::*`, or instantiate `ClosureNodeEntry` / `GraphRuntime` / `TransportManager` directly. Those are framework internals; they can and do change between releases.

---

## Quick start

The [README quickstart](../README.md#quickstart) is one coding-agent prompt that runs the harness, runtime and ROS 2 trials, and each trial after it gives the same steps as commands; this section is the empty-workspace flow of the API.

```bash
# 1. Create a workspace (local commands work offline without signing in)
cerulion workspace create my_robot
cd my_robot

# 2. Create a node: produces nodes/sensor/ (Cargo.toml + src/lib.rs).
#    A source-only node (no -i / -T) MUST declare a non-data trigger policy.
#    Built-in ROS 2 types work with no setup; a workspace schema still needs
#    its Rust type wired by hand, so start with a built-in.
cerulion node create sensor --policy period_ms=100 -o geometry_msgs/Vector3 reading

# 3. Edit nodes/sensor/src/lib.rs to fill in the tick body.

# 4. Build the node
cerulion node build sensor

# 5. Create a graph and stage the node
cerulion graph create perception
cerulion node stage sensor -g perception

# 6. Run
cerulion graph run perception
```

### Automation and CI

Local and offline commands (`workspace`, `node`, `graph validate`, `graph run`,
`topic` without `--robot`, `schema`, `bag`, `trace`, `flashback`, local `viz`,
`rcp --sim`, `rcp bench`, `doctor`, `fleet check`, `fleet verify`, `fleet prepare`, `fleet seal`, `fleet receive`, `fleet diff`, `clean`, `completions`, `telemetry`) work
without an account sign-in. On a machine that has never signed in, a real-clock
`graph run` or `node run` with no explicit `network:` egress or ingress block
runs local-only with one warning and opens no network listener.

Signing in with `cerulion login` is required only for commands that call the
Cerulion account service (`account *`) or authenticate to remote robots
(`connect`, `rcp <robot>`, `viz --robot`, `graph live`, `graph fires`,
`topic echo`/`hz`/`info`/`pub`/`snapshot` with `--robot`, `service call --robot`),
for graphs declaring `network: ingress:` without saved explicit robot pairings
(or under explicit Open LAN access), and for serving topics over the network
(`network: egress:` in a graph, `ros2 attach`, or `cerulion-netd` listening). Signing in is a once-per-machine
step: it writes state under the Cerulion config directory, and later runs read
it locally, offline, and after the session has expired.

For CI jobs and non-interactive automation that call the account service without
a browser, set `CERULION_TOKEN` to a service-account token (`cer_sa_...`). When
`CERULION_TOKEN` is set, `cerulion` authenticates directly with that bearer
token without reading or writing `auth.json` or anything under `~/.cerulion`, so
runners do not need to copy `~/.cerulion` across build hosts. Use
`CERULION_HOME` when a test rig or service needs an isolated config directory
for local machine keys, device certificates, or saved pairings. Treat both
`CERULION_TOKEN` and any populated `CERULION_HOME` directory as credentials.

---

## CLI reference

`cerulion --help` prints the full tree. Every subcommand also responds to `--help`.

An argument that is not valid UTF-8, such as a file name in a non-UTF-8 locale,
is taken as given where a verb takes a path, and `ros2 run` / `ros2 launch`
forward it to `ros2` unchanged. Anywhere else, such as where a verb takes text
or in the place of a verb or flag name, `cerulion` refuses the command line with
exit 2 and one `Error: argument N is not valid UTF-8: "caf\xE9"` line per such
argument, `N` counted from 1 after `cerulion`, then a line saying what to do.
The parser does not say which argument it refused, so a path argument that is
not valid UTF-8 is named too. A usage error about another argument, such as an
unknown flag, keeps the parser's own message.

### `cerulion workspace`

| Command | Effect |
|---|---|
| `workspace create <NAME>` | New workspace under `./<NAME>/` (Cargo workspace + `graphs/`, `nodes/`, `schemas/`, `.cargo/config.toml`). Reserves the destination before scaffolding and refuses an existing path, including a racing creator or dangling symlink. |
| `workspace create <NAME> --starter obstacle_avoidance` | Complete bundled scanner/controller workspace for this CLI version, including source tests and a graph. Atomic installation on Linux and macOS refuses every existing path, including symlinks. A parent filesystem without a no-replace rename (some network, FUSE and overlay filesystems; SMB and FAT volumes) is refused with the reason; create the workspace under a local filesystem and move it. A run killed during installation can leave a hidden `.cerulion-starter-<hex>.tmp` directory beside the destination, holding only that run's half-written files; the CLI never deletes it for you, so remove it by hand. |
| `workspace init [LOCATION]` | Initialize the current (or given) directory as a workspace in place. An initially absent folder is reserved before scaffolding; a competing creator is refused. |

The starter option is absent from the public 1.0.0 binaries; inspect
`cerulion workspace create --help` before using it. Starter sources are embedded
in the CLI, so acquisition works offline without GitHub access. Dependencies
follow the same checkout-or-exact-registry selection as an empty workspace.
`starter.toml` records the selected source name, CLI version and full compiler
fingerprint. The generated README shows both the included graph and explicit
create/stage/wire commands. The name must be a single directory name.

Neither command writes a `rust-toolchain.toml`, and an existing one is left as
it is: any Rust at or above the MSRV builds loadable nodes, so Cargo and rustup
select the compiler as usual. Both then check for Rust as `node build` does
(see [Rust for building nodes](#rust-for-building-nodes)); off a terminal they
print the install command to stderr and still succeed.

Native node libraries use boundary major 1 and load when built by any supported
Rust compiler at or above the workspace MSRV. The compiler need not match the
CLI. CLI updates preserve compatibility while that boundary major remains
supported. A legacy Rust-boundary node must be rebuilt once with
`cerulion node build <TYPE>`; a different boundary major is refused with the same
rebuild instruction. Macro attributes stay unchanged. Move helper functions
that take the node context into the node's `#[cerulion_node_impl]` block; helpers
that take only data are unchanged.

Workspace scaffolding chooses dependencies based on where the `cerulion`
binary itself lives, not on the directory you run it from. A CLI installed
from a release archive, crates.io, Homebrew or apt scaffolds published crates
with exact pins matching its own version (`cerulion_core = "=X.Y.Z"` and
`native_ros2_messages = "=X.Y.Z"`). A CLI built inside a `cerulion`
checkout (`cargo install --path crates/cerulion_cli`, or run from its `target/`)
scaffolds absolute path dependencies into that checkout instead. The command
prints which one it chose on a `dependencies:` line under `Created workspace`.
The scaffolded `Cargo.toml` also pins the iceoryx2 crates to the fork revision
the CLI is built with through `[patch.crates-io]`, so the first build fetches
that git revision.

To override the default, edit the two entries in the generated root
`Cargo.toml` under `[workspace.dependencies]`; member manifests inherit them
with `{ workspace = true }`. Use another published version or a local `path`
dependency as appropriate. Recreating the workspace rewrites this file; there is
no command that rewrites an existing workspace's manifest in place.

### Rust for building nodes

`cerulion node build`, `cerulion workspace create` and `cerulion workspace init`
check for Rust 1.95 or newer, the MSRV: the `cargo` on `PATH` and the compiler it
uses (`RUSTC`, then `CARGO_BUILD_RUSTC`, else `rustc`, run in the workspace so a
toolchain file there applies; a `build.rustc` in a Cargo config file is not
read). It runs with rustup's automatic toolchain install turned off
(`RUSTUP_AUTO_INSTALL=0`), so a toolchain file naming a missing toolchain is
not fetched; a rustup too old to read that setting may still fetch it. A
pre-release or build suffix
(`1.96.0-nightly`) counts as its release, as Cargo counts it. `node build`
checks only for a node that exists.

On a terminal (stdin and stderr both TTYs), a missing or older Rust is offered
for install on stderr:

```text
Rust 1.95 or newer is needed to build nodes. Install it now? [Y/n]
```

Enter, `y` or `yes` installs; anything else, or end of input, does not. A yes
runs `cerulion-install-rust` when it is on `PATH` or beside `cerulion`; without
it, a rustup already installed adds stable
(`rustup toolchain install stable --profile minimal --no-self-update`, and
`rustup default stable` only when there is no default), and otherwise the
official rustup installer from `https://sh.rustup.rs` installs rustup alone
(`-y`, `--profile minimal`, `--default-toolchain none` and `--no-modify-path`)
and that rustup then adds stable the same way. The official installer's stdout
is shown only when it fails; its stderr and the toolchain download stay on the
terminal. The CLI then checks again and carries on with the command. When the
new Cargo is only in `${CARGO_HOME:-$HOME/.cargo}/bin`, `node build` runs it
from there and prints the PATH line to add.
When `PATH` has no `cargo` but one is installed in `$CARGO_HOME/bin`, or in `~/.cargo/bin` when `CARGO_HOME` is unset, `node build` runs that `cargo` the same way, whether or not this call installed it. A `cargo` on `PATH` still wins.

Off a terminal nothing is asked: the CLI prints `Rust 1.95 or newer is needed to
build nodes.` and the command that installs it. After a no it prints the command.
Either way nothing is installed, and `node build` then fails with the same error
and exit code as without the check. When no rustup is found on `PATH` or in Cargo's home, an older Rust is
not offered an install; the CLI says how to upgrade it. Nor is an older Rust that
a `rust-toolchain` or `rust-toolchain.toml` in the workspace or above it selects
(with rustup, and `RUSTUP_TOOLCHAIN` unset): the CLI names the file and says to
make it name `stable` or remove it. A Cargo found only in Cargo's home gets
the PATH line instead of an install. A compiler that reports no release is left
to Cargo's own error, except rustup with no default toolchain, which is offered
stable like a missing Rust. A terminal the check cannot read or write is logged
and taken as a no.

`cerulion-install-rust` ships with the Homebrew formula and the Debian package
and takes no arguments. It runs the release's `install_rust.sh`. The Rust it
checks is the one in Cargo's home when that directory holds `rustc` and `cargo`,
else the one on `PATH`; when that is 1.95 or newer it is left as it is
(`Rust/Cargo <version> is ready.`). Otherwise the helper adds current stable
through rustup, keeping an existing default, or installs rustup and then
stable through it, showing the rustup installer's stdout only when it fails. Put
`${CARGO_HOME:-$HOME/.cargo}/bin` on your `PATH` after it runs.

### `cerulion node`

| Command | Effect |
|---|---|
| `node create <TYPE> [--lang rust\|python] [-i SCHEMA NAME] [-T SCHEMA NAME] [-o SCHEMA NAME] [--policy SPEC] [--raw-ffi]` | New node crate at `nodes/<TYPE>/`, written from the `#[cerulion_node]` macro template (`node new` is an alias). `--lang python` instead creates an embedded-CPython `cdylib` whose logic lives in `node.py`; it rejects `--raw-ffi` with `--raw-ffi applies to Rust nodes only; Python nodes always use the embedded-CPython template`, needs a Cerulion checkout (or `CERULION_SOURCE_ROOT` pointing to one; otherwise: `Python nodes need a Cerulion checkout containing cerulion_pynode. Set CERULION_SOURCE_ROOT to the checkout root.`), requires `-T` or `--policy` (supporting `period_ms`, `data_trigger`, `sync_window_ms`, `unbounded_sync`, and `external`), and accepts only port names that are Python identifiers, not keywords and not runtime-reserved names. (`--raw-ffi` selects an explicit stable C-table template with local state ownership, panic containment and copied error diagnostics. Its initial tick contains no application logic; implement it before running. The macro template generates the typed port and Sync logic.) `-i` declares a regular input; `-T` declares a TRIGGER input (the new field becomes `#[input(trigger)]` and the node's policy becomes `data_trigger=<NAME>`; a Python port is declared with `trigger=True` and `@cerulion.node(trigger="<NAME>")`). At most ONE `-T` per call. A Rust node takes at most ONE `-i` and ONE `-o` per call (repeat the verb, or use `node modify`, to add more ports); a Python node accepts `-i` and `-o` repeatedly (a `sync_window_ms` or `unbounded_sync` Python node needs two or more `-i`) and also supports `node modify`; both values of each flag are REQUIRED. Bare SCHEMA names resolve against workspace schemas and built-in ROS 2 messages; see `Port SCHEMA resolution` below. See `--policy` below for the SPEC grammar and the defaulting rules. |
| `node delete <TYPE>` | Remove `nodes/<TYPE>/` and its workspace member entry. |
| `node modify <TYPE> [-i SCHEMA NAME] [-T SCHEMA NAME] [-o SCHEMA NAME] [--policy SPEC] [--no-trigger]` | Add ports to an existing node and/or change its trigger policy. For macro-form Rust nodes, splices a new `#[input]` / `#[output]` field into the struct directly; the surrounding tick body and any custom helper fields are preserved. For Python nodes, edits `nodes/<TYPE>/node.py` in place as one transaction (inserting imports and port declarations and rewriting `@cerulion.node(...)` while preserving comments, formatting, line endings, and custom code; `--no-trigger` clears input triggers and switches data/sync nodes to a 100 ms period); run `cerulion node build <TYPE>` afterwards to refresh baked metadata and stubs. For an explicit `--raw-ffi` node it regenerates the `INFO_BYTES` JSON instead. `-T SCHEMA NAME` adds a TRIGGER input (equivalent to `-i SCHEMA NAME --policy data_trigger=NAME`). Bare SCHEMA names resolve against workspace schemas and built-in ROS 2 messages; see `Port SCHEMA resolution` below. `--policy SPEC` rewrites the trigger policy atomically; see `--policy` below. |
| `node build <TYPE> [--release]` | `cargo build` the node crate as a cdylib. For a Python node it first runs the static determinism check on `node.py` and local sibling modules (refusing with `DENY` on wall-clock, unseeded RNG, and thread/process spawning unless `allow_non_deterministic=True`, and warning with `WARN` on live I/O such as sockets, subprocesses, and filesystem reads unless `uses_live_io=True` or `allow_non_deterministic=True`), then imports `node.py` with the resolved interpreter, regenerates the baked port and host metadata, and refreshes workspace message stubs. Also probes the node's **optional SYSTEM dependencies** and enables each feature whose system library is actually present; see `Optional SYSTEM dependencies` below. The probe report is printed to stderr BEFORE cargo runs (so a build that fails because of an enabled feature still says which feature that was), and a malformed declaration REFUSES the build rather than silently producing a capability-less artifact. Cargo's own output is captured and shown only when the build fails, so one progress line (`Building '<TYPE>'. …`) goes to stderr just before cargo starts; stdout carries only the result line, `Built '<TYPE>'`. The first build of a workspace also compiles the Cerulion runtime and can take a few minutes. Before any of this, a missing or older Rust is offered for install on a terminal, and named with its install command elsewhere; see [Rust for building nodes](#rust-for-building-nodes). |
| `node stage <TYPE> [-i ID] [-g GRAPH] [-I NAME SOURCE]...` | Add the node as an instance in a graph YAML. Repeated `-I name source` wires inputs (`-I image camera/image`). A staged instance carries no prefix of its own: `prefix:` is a GRAPH-level key (set by `graph create -n PREFIX`), so topic resolution for every instance in the file comes from there. |
| `node run <TYPE> [-p PREFIX] [-i ID] [--release] [--local] [--network off] [--no-cpu-dma-lock] [--no-monitor-wait]` | Run a single node on its own, which is useful for development without a full graph. Runs through `graph run` (a one-node graph, report skipped), so an output whose `schema:` the workspace defines more than once is refused the same way. `-p` sets the topic prefix (default `standalone`) and `-i` the instance id (default: the type name), so an output lands on `/standalone/<TYPE>/<port>` unless you say otherwise. `--local` and `--network off` keep the node's topics, schemas and run metadata unavailable to other machines through every Cerulion daemon. `--release`, `--local`, `--network off`, `--no-cpu-dma-lock` and `--no-monitor-wait` mean what they mean on `graph run`. |
| `node list` | List all node types in the workspace. |
| `node info <TYPE>` | Print the node's metadata (ports, schemas, trigger policy) by parsing `nodes/<TYPE>/src/lib.rs`, then a `Params:` table (name, type, default, min, max, description) read from the BUILT node library, the same document a graph's `params:` is checked against; before the first `node build` the table says so instead. |

### `cerulion graph`

| Command | Effect |
|---|---|
| `graph create <NAME> [-n PREFIX]` | New `graphs/<NAME>.yaml`. Default prefix is the hostname (with `.local` stripped). |
| `graph run <NAME> [NAME:=VALUE]... [--time-source real\|external\|virtual] [--no-validate] [--release] [--peer-loss continue\|fail] [--single-process] [--auto-partition] [--yes] [--trace-limit N] [--record[=DIR]] [--record-env allowlist\|all\|none] [--record-cpu CORE\|none] [--no-rings] [--local] [--network off] [--no-cpu-dma-lock] [--no-monitor-wait]` | Load + validate + execute the graph. `NAME:=VALUE` words after the graph name override the launch arguments the graph declares under `args:` for this run (see [Launch arguments](#launch-arguments)); a word for an argument the graph does not declare is refused before any node loads, with the nearest declared name, and a word that is not `name:=value` is a usage error. `--release` loads each node's release-profile cdylib; without it the freshest built library wins (debug or release, whichever profile you built most recently), and the other profile stays a fallback when only one is built. `--network off`, `--no-cpu-dma-lock` and `--no-monitor-wait` are documented with their environment counterparts under [Environment variables](#environment-variables); `--record-env` and `--record-cpu` are described at the end of this row. **A FAILING validation check refuses the run**; warnings stay advisory. `--no-validate` skips the pre-flight validation REPORT, not validation as such. The graph topology, the input queues, the node params, the macro trigger wiring and the node libraries are re-checked when the graph is built, so the flag cannot get a run past those refusals; it moves you from one refusal to an identical one. What it does still skip is the `schema:` family: a NON-EMPTY value naming no resolvable schema, one contradicting the producing node's own declaration, or one disagreeing with the consumer's. And any `schema:` spelling that is AMBIGUOUS in the workspace is REFUSED outright, by the workspace LOOKUP, before the graph is built and whether or not the report ran: `--no-validate` skips the report, not the resolution, and a spelling with more than one definition has no meaning for a run to proceed on, so the run (and `graph profile`, which never runs the report) refuses it with the same refusal reason the report carries, in a refusal of its own (`graph 'perception': output 'cam'.out declares schema: Foo, which this workspace refuses: 'Foo' is ambiguous …`, with every refused spelling named at once, each by the first port that declares it; a bare name the `.msg` store defines in two packages is refused the same way; a schema file the lookup cannot read or parse stops the run too, framed as `could not check` and naming that file), naming every source: an entry name declared by several `schemas/*.yaml` files, a file stem beside an entry of the same name in another file, or a YAML definition the `.msg` store also spells (a bare entry or stem beside any `schemas/<pkg>/msg/<Name>.msg`; a nested `schemas/<pkg>/<Type>.yaml` beside `schemas/<pkg>/msg/<Type>.msg`, for the qualified spelling; a bare name one nested sole-entry `schemas/<pkg>/<Name>.yaml` and any `schemas/<any>/msg/<Name>.msg` (or a second such nested file) also spell, refused before the store may answer; a nested file beside a TOP-LEVEL definition is not a twin: the bare spelling names the top-level one and the nested file is `<pkg>/<Name>`) (`'Foo' is ambiguous in this workspace`, then `defined by: schemas/a.yaml (entry Foo), schemas/b.yaml (entry Foo). …`); `cerulion schema info` refuses the same spelling the same way (a port whose Rust type a `#[cfg]` decides (a gated module beside a same-named crate, an ancestor's module reached through a gated glob (or a gated ancestor module reached through a glob), a gated `use` of the module a type's path starts with, cfg-exclusive imports of one leaf (or of that module), or a conditional import shadowing an outer scope's) has two or more valid names and accepts any of them, as a pass with a warning; a `#[cfg]`-gated glob that is the ONLY path to a port's type is not one of these: with the cfg off the type is unbound and that configuration does not build, so the port carries one name and no alternative, `graph validate` describes that configuration only, and the parser says so for the port; the node parser's own warning, said when the node is read, names the shape and, for a gated module, glob or module import, the `use ::X::T` / `use self::X::T` (or `use super::X::T`) spelling that ends it). An ABSENT or empty `schema:` is NOT in that set: it is refused by `validate_graph`, i.e. as a topology failure, which this flag cannot skip either: such a graph is REFUSED whether or not `--no-validate` is passed. A graph whose `schema:` is NON-EMPTY but wrong (the family the flag DOES skip) RUNS instead: the wire layout comes from the node's Rust type, not the label, so the consequence appears later, as a bag channel whose label resolves to nothing or to the wrong definition, a Studio decoder that renders nothing, or a replay that refuses a healthy bag. How much of the channel is wrong depends on the producing node: one built with `#[cerulion_node]` supplies both the wire hash and the fixed SIZE, so the frames are described correctly and only the NAME is wrong; a node whose port metadata carries no size (a `--raw-ffi` node whose info block omits the key, or a hand-written `NodeEntry` whose metadata omits the size) falls back to the workspace schema's size, and records `0` when neither source can size the channel, so a wrong label can be joined by a wrong or unknown size. **`--no-validate` CONFLICTS with `--record` at parse time:** a recording makes those later consequences permanent: a bag written with the schema checks off carries channel labels nothing ever checked, so it cannot be reliably replay-verified (`cerulion bag play --resim` can refuse a healthy bag, or replay one under the wrong label). Refused before the graph is read, so it costs no shared memory, no workers and no bag. Drop one: record with validation on, or run without `--record`. **Default (`--time-source real`): live event-driven loop** (RealClock on the iceoryx2 WaitSet), which wakes within microseconds of a publish. `virtual` selects the deterministic VirtualClock + 1 ms poll path (replay / benchmarking). `external` is accepted but **inert + warns**: an external time master (a sim's `/clock`) is not supported. **Multi-process:** a graph declaring `process_groups:` runs one worker PROCESS per group on Unix (Linux AND macOS), free-running by default (no shared barrier, each rank on its own wall-following clock) or in barrier lockstep under the deprecated `CERULION_EXECUTION_MODE=lockstep` opt-out (see [Environment variables](#environment-variables)); non-Unix falls back to the monolith with a loud notice (`--single-process` keeps every node in one process anywhere: one unit, or the executor units a profile or `isolate: true` forms, described below). **Multi-process by DEFAULT:** an UNPARTITIONED graph (no `process_groups:`) on Unix under the real clock DERIVES a partition (a cost-aware one, fused greedily, when `graphs/<NAME>.costs.yaml`, written by `cerulion graph profile`, exists AND is usable; without one, the process-per-node baseline; a present-but-unusable default artifact (unreadable, malformed, wrong version, failed hand-edit validation) warns loudly, names the file and falls back to that baseline, where `graph partition` and `--auto-partition` hard-error instead) and runs it multi-process. The derived groups run in memory without a prompt or partition diff, on terminals and in scripts; the graph YAML stays byte-identical. `--yes` explicitly saves the derivation with a surgical splice and `.bak` backup. The run bands over the graph's own levels and never refines them; `cerulion graph partition <NAME>` (preview and confirm a save; `--dry-run` inspects only) is the cost-refined surface, so its layout can differ from the run's when a cost snapshot moves a node to another level, and saving it makes later runs use exactly that layout. The run directory's `graph.yaml` holds the layout a run executed. Once workers are ready, the status reports the node count, multi-process mode and Ctrl-C stop instruction. `--single-process` opts out entirely (no derivation, no prompt). On the real clock a graph whose nodes split into [executor units](#executor-units) runs every unit in one worker process beside `graph run`, and a graph that is one unit runs in the `graph run` process; either way the run logs at `info` that the auto-partition default is skipped. **A `block` edge is split only when it can be credited:** a topic with an in-graph producer and a `block` consumer has its WHOLE FLOW (producers, `block` consumers, and any non-`block` siblings) placed in ONE group by the derivation (shown in `graph partition`'s consent preview; logged at `info` by `graph run`), because crossing a process boundary costs a real hop. A HAND-WRITTEN partition may still split the edge, and is accepted when the supervisor can mint each split `block` consumer a **cross-process credit word** (exactly one in-graph producer), which carries the defer through shared memory losslessly, and no split `block` input sets `block_timeout_ms`; the topic's non-`block` consumers may sit in any group. A split multi-producer `block` edge is refused before any worker spawns, naming the bar (the word counts ONE producer's outstanding frames). `--auto-partition` re-derives over an existing `process_groups:` block and runs the new groups in memory; `--yes` explicitly saves them. Conflicts with `--single-process`, and is REFUSED under `--time-source external` before any derivation (a multi-process deployment cannot follow an external clock), so the graph file stays untouched. Virtual/external time sources keep their earlier monolith routing on unpartitioned graphs. See `docs/multi_process.md` ("When does a run go multi-process?"). `--peer-loss` sets the worker-death policy. `continue` (default): the dead group is dropped from the barrier and the survivors keep running DEGRADED (loud; exit 0 unless every worker crashed); `fail`: any worker death stops the whole deployment (fail-loud, for CI/replay). `--trace-limit N` caps the in-memory fire-trace ring (default 100 000; `0` rejected, because the trace is a bounded observability window, not the replay record). Each [executor unit](#executor-units) reserves its own ring's storage when it starts, 56 bytes per entry on a 64-bit target (5.6 MB per unit at the default), so appending a fire never grows the ring; if that storage cannot be reserved, the run logs a warning and the ring grows as it fills. `--time-source external` is REJECTED for multi-process (every worker advances its OWN gating clock, its wall-faithful clock under the free-run default or the barrier-gated lockstep quantum under the opt-out, never an external time master). **Scheduler-trace rings:** every MULTI-PROCESS run provisions one shared-memory scheduler-trace ring per rank plus a supervisor departure ring, **recording or not**. That is what makes a Flashback capture of ANY serving run re-executable with `cerulion bag play --resim`, instead of only a run somebody decided in advance to record. Cost: ~40.06 MiB APPARENT per rank (`65_600 + 2^20 × 40` = 42,008,640 B) plus one 106,560 B departure ring; the segment is `ftruncate`d rather than written, so it costs a page at first and converges on the full figure only as the ring fills. `--no-rings` declines them for a memory-tight robot, and ALSO stops the Flashback window recorder being started for that run: with no trace rings nothing captured could be re-executed, so the run takes NO captures rather than frames-only ones (`CERULION_FLASHBACK=off` is the SEPARATE, orthogonal switch for the state plane + anchors). `--no-rings` CONFLICTS with `--record` at parse time (a recording without a scheduler trace is not a recording). It is an option of `graph run` ALONE: `cerulion ros2 attach` and `cerulion node run` do not define it, so passing it there is an unexpected-argument parse error, not an inert flag (those verbs reach a graph run internally and mint no ring on the monolith shapes below, but there is no flag on them to say so). On the `graph run` shapes that mint no ring anyway it is NOT a no-op: a `--single-process` run of a graph that is one executor unit, or a `--time-source external` run, still has its window recorder stopped by it, so the run takes NO captures, and each logs at `info` at launch which it was. Two shapes are true no-ops: a `--time-source virtual` MONOLITH (it starts no recorder either way, though a `virtual` run of a `process_groups:` graph still routes to the supervisor, which does start one), and any NON-UNIX build, where the recorder, the run directory and the `cerulion flashback` verb are all `#[cfg(unix)]` and there is nothing for the flag to stop. Those monolith shapes mint no ring DELIBERATELY: their gating clock is wall-driven, so a trace taken there would carry boundaries a resim cannot re-advance to (a `resimmable: true` that would not hold); routing them onto the recording clock's discipline is not implemented. Not to be confused with `--trace-limit`, which caps the IN-MEMORY fire-trace deque `cerulion graph` introspection reads. **Recording:** `--record[=DIR]` records the run to a replay-grade MCAP bag (Unix-only; requires the live clock, so `virtual`/`external` are rejected). A single-process run records wall-faithful `fire_time_ns` on the wall-following gating clock; a `process_groups:` graph records the MULTI-PROCESS run into ONE bag: the run's per-rank trace rings + the supervisor's departure ring (the ones above; `--record` drains them, it does not create them) drained by one `bagd`, each record's `reserved` stamped with its ring's rank (per-rank manifests + the `u32::MAX` departure sentinel). By default (free-run) each rank records its OWN wall-faithful timeline from a shared epoch; under the `CERULION_EXECUTION_MODE=lockstep` opt-out mp recordings are QUANTUM-timed (lockstep gating clocks), not wall-faithful (the bag's `coordination` stamp says which); `--single-process --record` on a graph that is one executor unit (or under the lockstep opt-out) forces the single-process wall-faithful path, which REFUSES a graph whose nodes read a topic no node in it publishes, before any recorder starts, naming each such topic and its readers: that recording stamps its own frames from a clock that starts at zero, while a process outside the graph stamps boot-monotonic time, so `bag play --resim` could not inject the outside frames at the steps that read them. Record such a graph without `--single-process`. A `--single-process --record` of a graph whose nodes split into several units records from its one worker process the way a multi-process run records, with one rank per unit, and does not take that refusal. See `docs/multi_process.md` ("Recording a multi-process run"). **`--record-env`** (requires `--record`) chooses how the environment is captured into the bag's `env.json`: `allowlist` (default) records every variable NAME but only records VALUES for `CERULION_*`, `RUST_LOG` and `IOX2_*`, hashing every other value so a re-execution can DETECT divergence without the bag carrying your secrets, and it hashes an allowlisted value too when the name marks a secret, which is when a part of the name (split at every character that is not an ASCII letter or digit), compared in any case and with trailing digits removed, is `TOKEN`, `KEY`, `SECRET`, `PASSWORD` or `CREDENTIAL` or one of their plurals (`CERULION_RCP_TOKEN`, `CERULION_KEY2` and `CERULION_DB-PASSWORD` are hashed; `CERULION_KEYBOARD_LAYOUT`, `CERULION_APIKEY` and a `CERT` path are not); the run directory's `env.json` follows the same rule; `all` records values verbatim (full fidelity, and the bag embeds whatever was in your environment, which is warned loudly at record time); `none` records names only. Under every mode that records values, a variable whose value is not valid UTF-8 is stored as its hash, and one whose name is not valid UTF-8 is left out, with a warning. The bag's `recorder.json` and the run directory's count the names left out as `env_names_left_out`, `0` when none was. **`--record-cpu`** (requires `--record`) says where the spawned recorder runs: a core id to pin it to, or `none` to let it float. Absent means AUTO: on Linux with at least 4 **permitted** cores the recorder is pinned to the highest-numbered permitted one, which removes the x86 recording tail. Permitted, not logical: the count comes from this process's CPU affinity mask, so a container allowed 2 cores of a 64-core host is capacity-bound and skips the pin. An explicit core must be in that permitted set, or it is a loud error naming the set. Pinning is Linux-only; elsewhere an explicit core warns loudly and the recorder floats. **Exit status**: 0 for a run that ends normally (Ctrl+C, or a node requested shutdown); **3** when one or more nodes returned `NodeError::Fatal` and were stopped during the run (the run keeps going until you stop it, then prints `Error: node '<id>' stopped on a fatal error: <message>` for each one; a `--record` run finalizes its bag first). This holds for the multi-process default too: the stopped node's worker prints that line and exits 3, and the supervisor adds one `Error:` line per such worker group and exits 3. A failure that fails the run wins over 3 and exits 1: a worker death under `--peer-loss fail`, every worker crashing, a recording failure, or a `ros2:` entry's death under `--peer-loss fail` (the stopped nodes are still logged). A degraded `--peer-loss continue` run with a stopped node still exits 3; 1 for any other failure. See [`NodeError` variants](#nodeerror-variants). |
| `graph validate <NAME> [--release]` | Parse + validate without running. One `params '<node id>'` line per node that sets `params:` or whose type declares any: a passing line lists the values in force, a failing line names the unknown param (with the nearest declared name), the wrong type or the out-of-range value, and fails the report. Once every node library reads and the `graph topology` line passes, one `input backpressure` line when an input sets `backpressure:`, `depth:` or `block_timeout_ms`, or when a queue fails: it judges every input's queue as `graph run` does, with those keys over each node's declaration, and a failing line gives the refusal `graph run` gives (see [Input-side policies](#input-side-policies)). On a topic listed in `multi_publisher_topics:`, the shared subscriber cap is judged only when the graph is built. `graph validate` checks a declared `process_groups:` block's membership on its `graph topology` line, but not whether the partition can run: a split multi-producer `block` edge and a `block_timeout_ms` on a `block` edge split across the groups are refused by `graph levels`, and by a multi-process `graph run` before any worker starts. The report names the node library it found for each node and its profile; `--release` makes it look for release-profile libraries only, matching `node build --release` and `graph run --release`. |
| `graph list` | List all graphs in the workspace. |
| `graph levels <NAME>` | Read-only view of the derived DAG levelization: one row per level (nodes + trigger policies), the triggering edges leaving each level, and, when the graph declares `process_groups:`, the group → owned-level band mapping with the spawner-consumability verdict (an invalid partition still prints in full, then exits nonzero: CI-gateable). That verdict also NAMES any split `block` edge it found CREDITABLE, so this is the verb that answers "will my hand-written split work?". It says which edges depend on a supervisor-minted credit word. Judged on SOURCE metadata; `graph run` re-checks the built cdylibs and refuses on drift. The report closes with the **chains block**: the trigger edges that could run as one FUSED chain (a linear single-consumer chain inside one process, whose members would be called in turn when the chain head's level ends instead of each waiting for its own level's pass), each with its nodes, hop topics and level band, and for every other consumer edge the reason it keeps the queued path: `latest-value-read`, `no-in-graph-producer`, `multiple-producers`, `fan-out`, `producer-branches`, `separate-processes`, `block`, `sample`, `consumer-policy`, `join`, `level-not-adjacent`, `throttle`, `block-involved`, `late-context-input`, `early-latest-value-reader`, `length-ceiling`. The two add up to every consumer edge in the graph. The chains are judged against the graph's DECLARED colocation (its `process_groups:` block, or one process), which a run may not use: every `graph run` writes its own census into its run directory. Nothing in the runtime fuses chains yet. See [Fused chains](#fused-chains). |
| `graph plan <NAME>` | Read-only view of the processes a free run of the graph starts and the executor units inside each: where the units come from (no profile, so each process is one unit apart from its `isolate: true` nodes, or the graph's profile), every unit with its nodes, the reason printed for each node that starts it (`no profile`, `no profile` on a process an isolated node cuts, `isolate: true`, past an isolated node's level, and, from a profile, `source`, not a chain link with the census reason such as `fan-out` or `join`, after an isolated node, a merge the profile does not show safe, unknown feed, `tick budget` with the profile it came from, a merge or an `isolate: false` join that would break the unit's band of levels, or on a cycle of chain links) and any `block` topic that keeps nodes together. The groups are the graph's `process_groups:`, or the partition `graph run` derives when it declares none. See [Executor units](#executor-units). |
| `graph profile <NAME> [--duration SECS] [--fires N] [-o/--out PATH]` | Profile the graph LIVE and write its cost snapshot to `graphs/<NAME>.costs.yaml` (`-o/--out` overrides). An output whose `schema:` the workspace defines more than once is refused before profiling, naming every source (the resolver's refusal, the same as `graph run`'s: a profile executes the graph and never runs the validation report). Runs on the real clock; measures per-node p50 tick durations + per-edge fire rates, and FREEZES the core-count default budget into the v2 artifact (`derived_budget_ns` = `ceil(Σ p50 / profile_cores)`, from the profiling machine's permitted cores), the input of the cost-aware auto-partitioner (see `docs/auto_partitioning.md`). The same file forms the graph's [executor units](#executor-units) in a free run on the real clock: a graph that has it runs each process in the units it forms, and that section says how to keep a process as one unit. **Default: per-node fire targets are AUTO-DERIVED**: a warm-up of `clamp(cap/10, 1s, 3s)` observes each node's rate, projects its fires over the cap, halves that (rate-droop tolerance) and clamps into [20, 1000]; the run stops when every warm-up-active node meets its OWN target, at the `--duration` cap (default 30 s), or on Ctrl+C. Harvest isolation is judged against the same observation re-projected to the ACTUAL observed window: an early Ctrl+C isolates only genuinely under-sampled nodes, never everything against a cap-length projection. `--fires N` overrides with ONE uniform target for every node (the escape hatch for nodes whose first fire lands after the warm-up, e.g. a period > 3 s). A node that falls short of its target is **ISOLATED**: no cost is recorded (never fabricated) and it stays in its own process group, warned loudly per node (a node silent through warm-up carries the "no target derived" marker, and a never-fired node whose triggering inputs saw a zero-rate topic gets the starved-trigger hint: profile under representative load, running the driver graph alongside), but exit 0 (isolation is a valid outcome; raise `--duration`, or force uniform mode with `--fires N`). The artifact is user-editable; its `hop:` block (per-platform defaults) can be overwritten with hop costs measured on your machine. See [Splitting a `block` edge across processes](#splitting-a-block-edge-across-processes-the-credit-word). |
| `graph partition <NAME> [--costs PATH] [--budget-ns N] [--dry-run] [--yes]` | Derive and WRITE the graph's `process_groups:` partition: a cost-aware greedy fusion when a cost snapshot exists (the default `graphs/<NAME>.costs.yaml`, or an explicit `--costs`, which must exist and parse; a present-but-malformed artifact is a hard error, never a silent baseline fallback), else the process-per-node baseline. With a cost snapshot the DAG levels are refined first, and a `level_assignments:` block is written beside the partition only when that refinement moves at least one node (no snapshot, or a refinement that changes nothing, writes none and removes a stale one); see [Deployment keys](#deployment-keys-process_groups-process_group_order-level_assignments). `--budget-ns` caps each group's summed p50. **Default: the artifact's FROZEN `derived_budget_ns`** (`ceil(Σ p50 / profile_cores)`, computed at profile time on the profiling machine and never re-derived by a reader; re-profile on the TARGET machine to re-derive); an explicit value always overrides, and an earlier (v1) artifact or absent frozen value falls back to unbounded fusion with a loud re-profile info. The `graph run` default resolves the budget through the SAME point (the two surfaces cannot diverge). The rewrite is SURGICAL: only the `process_groups:` and `level_assignments:` blocks change (a stale `process_group_order:` block is also removed, because the emitted listing order IS the rank order); comments and formatting are preserved byte-for-byte and the prior file is backed up to `<file>.bak`. NEVER writes without consent: a TTY run shows the proposed bands + a block-scoped diff and asks y/N; non-TTY requires `--yes` (else a loud refusal naming `--yes` and `--dry-run`); `--dry-run` previews only (wins over `--yes`). Uses replace-scoped validation (every check EXCEPT the partition blocks being replaced), so it is also the recovery tool for a stale/broken `process_groups:` block. |
| `graph pause <RUN>` / `graph resume <RUN>` | Pause a live run, or let it go on. Every process of the run holds at its next step boundary, so no node steps and no level is left half run, and the run's clock stands still: a `Period` timer neither skips ticks nor bursts on resume, and a recording of the run shows no gap across the pause. `SIGSTOP` does neither. `<RUN>` is the run id (`0x` and 32 hex digits, printed by `graph run` and recorded in the run's `run.json`) or a graph name that matches exactly one live run. `run.json` records `"paused": true` or `false`, and the viz daemon's `runs` rows carry `"paused": true` while a run is held (the key is absent otherwise). The run's own state is the truth and `run.json` its mirror: if `run.json` cannot be rewritten, the verb still succeeds, prints a warning that `run.json` and the viz row may show the old state, and running the same verb again repairs them. Pausing a paused run, or resuming a running one, succeeds and changes nothing. Exit 0 on success, 4 when no live run matches, 1 when the run cannot be paused (it was started by an older build, runs on `--time-source virtual` or `external`, or its graph has ROS 2 entries, which are separate processes a pause cannot hold), the name matches more than one run, or the registry could not settle which runs are live (name the run by its id and try again). Two commands on one run take turns. Run the verb with the same `CERULION_HOME` as the run, because it refuses a run directory outside that home's run directory root. A node that reads the hardware clock itself (`real_ns()`) still sees it advance through a pause, and a source outside the graph keeps publishing into its inputs' queues under their own backpressure policy. Unix only. |
| `graph live [--connect LOCATOR]... [--robot NAME] [--json]` | Show what a remote robot is running. Asks each robot's runs query once and prints, per run, a header (robot, run id, graph name, state, host, start time in UTC), one row per node (`<id>  <type>  <trigger>  → <output topics>`, with the inputs beside the trigger and whether the node reports its writes), one row per endpoint (the topics the code around an embedded graph publishes and subscribes), and whether the run serves fire telemetry. A run started by `graph run` reports no node list. Without `--connect` it asks through this machine's `cerulion-netd`; with it, through a session of its own that reaches only the locators given (for example `tcp/127.0.0.1:7683`), with no discovery beside them. While no robot has answered, it asks again for up to 5 s; through `cerulion-netd` it asks again only while netd has not yet reached any robot and has looked for less than 5 s. A locator that does not accept a connection within 1 s is skipped with a warning; when no locator accepts one, the command stops at once and names them. Without `--robot`, every robot that announces itself answers. A run whose node list uses a topology version this cerulion does not read gets a note that its node rows can be wrong. Control and invisible format characters in what a robot sends never reach the terminal (they print as `�`, or `?` in a reason), and a name, id or topic longer than 120 characters is cut with `…`; `--json` keeps whole values and writes those characters as `\u` escapes. `--json` prints one object per line: one per run, carrying only ids, names, topics and numbers (`run_json_readable` is `false`, with nulls, when the run's `run.json` does not read; `topology_version` is the version of its node list), and one per robot that gave no readable run (`refused`, `no_runs`, `incomplete`, `unusable`, `silent`). A robot whose answer may not name every run (another run did not answer in time, or the robot could not describe one) gets an `incomplete` object after its runs too; its `undescribable` lists the ids of the runs the robot could not describe. Under `CERULION_NETWORK` (the run and query parse) or `CERULION_NETD_NETWORK=off` it asks nothing: it refuses before it contacts `cerulion-netd` or a `--connect` locator, naming each engaged variable. Exit 1 when no robot gives a readable answer, or under a kill switch. |
| `graph fires [--connect LOCATOR]... [--robot NAME] [--run RUN] [--follow \| --for SECS] [--json]` | Show each node fire of a remote run as it happens. Reads the run's nodes from one runs answer, waiting for it as `graph live` does, then asks the run for its fires every 250 ms, passing the last sequence it holds. A row is one node tick: its age on the robot's clock (no clock sync is needed), the node, its trigger (`every 1 s`, `on /topic`, `on one of: ...` when more than one input can trigger it), how long the tick ran, the output topics it wrote (`nothing`, or `not reported` for a node that cannot report its writes) and `panicked` or `tick error`. No message content is read. The robot records fires only while a desk asks and stops when its lease (5 s) ends after the last ask. `--run` takes a run id or a graph name; without it, the one run that serves fire telemetry. Only a run id chooses while a robot asked refused, did not answer, or may have more runs than it named: the error then names the run heard and each gap. `--for SECS` reads for that long (default 5), `--follow` until Ctrl+C. The last ask of a `--for` window is made when it ends, and full pages are read on until a short page, a page that brings nothing new, or 3 s past the window, so the totals cover at least the whole window (fires the robot records while the pages are read count too, and the elapsed time can pass the window); a robot that is not answering when the window ends gets up to 3 s more to answer. The reading ends with the number of fires read and the number the robot lost before this desk read them. `--json` prints one object per fire (ids, names, topics and numbers) and a summary object. What a robot sends prints as for `graph live`. Without `--connect` it reads through this machine's `cerulion-netd`, which needs protocol 12 or newer: an older one is refused before anything is read, naming both versions. With `--connect` it reads through a session of its own, and each locator is checked as for `graph live`. A kill switch refuses it as it refuses `graph live`, so no robot starts recording fires. Exit 1 under a kill switch, when no robot gives a run to read (the error names each robot that refused, gave an incomplete answer or one this desk cannot read, or did not answer), the robot refuses the fires query, does not answer it for 3 s, or serves no fire telemetry for the run, the run's node list uses a topology version this cerulion does not read, or `cerulion-netd` is older than protocol 12 or stops answering. |

### `cerulion topic`

| Command | Effect |
|---|---|
| `topic list [--all] [-t] [--local] [--no-network] [--connect LOCATOR]... [--listen LOCATOR]... [--scan]` | List LOCAL topics FIRST/instantly, then REMOTE topics from account-owned and explicitly paired robots anywhere. Paired access skips implicit LAN discovery; explicit open access, `--connect`, `--listen` or `--scan` enable the LAN query. The framework's own channels (the recorder's `/bagd/status`, anything under `/__cerulion/`) are HIDDEN from the LOCAL section of the default listing (private observer channels under `/__cerulion/` are hidden too; `--all` shows them with the internal marker and origin robot); when any were, ONE count line says so (`1 internal topic hidden (--all shows it)`), and `--all` lists them with an `internal` marker after the path (the path stays the row's first token; `topic echo`/`info`/`hz` read an internal topic by name either way). Automagic: account discovery (and existing saved pairings) runs BY DEFAULT. The LAN ladder runs under explicit open access, locators or `--scan` (gossip scouting on, zenoh multicast scouting only under `CERULION_MULTICAST_SCOUTING=on`, a bounded sub-second query across the demand + announce key-spaces), rendered as a `REMOTE TOPICS` section, account and paired robots need no locators; when the bounded gather finds nothing the section collapses to ONE line, `remote: none discovered in 500 ms (sign in with the robot's account using cerulion login; account and paired robots are reached automatically)` (a peer that IS reachable, a given locator or a discovered robot, but advertised no topic in time gets a `retry` hint instead of the `--connect` one). `--local` (also spelled `--no-network`) or `CERULION_NETWORK=off` skips the whole remote query, including the discovery ladder and `--scan`; explicit locators are ignored in this scope. Existing shared-memory mirrors remain REMOTE rows attributed to their origin robot. `--connect tcp/192.168.123.99:7683` (repeatable; `--listen` mirrors it) ADDS locators to reach a peer the ladder can't find (7683 is the well-known permissive-gateway port; a graph with an explicit `network:` block listens wherever its `listen:` says); no gating flag required. The remote half is best-effort: a session/query failure is a LOUD note + exit 0 (the local list already printed), never a silently-empty section, never a fake-success. **Discovery ladder:** the LADDER (mDNS `_cerulion._tcp` browse, the PRIMARY rung, plus verified cached peers `~/.cerulion/peers.json` plus the `CERULION_PEERS`/config/`<name>.local` hostname convention, in parallel under a ~1.5 s ceiling) finds robot gateways with zero typed addresses, folds their locators into the query session, and renders a `ROBOTS` section (robot, gateway port, locator, rung) above `REMOTE TOPICS`; account and paired robots remain in `ROBOTS` even while offline; LAN-only discovery shows no section when empty. **`--scan` (rung 4, OPT-IN):** also unicast-sweeps the local `/24`(s) on the well-known gateway port for robots that BOTH multicast and mDNS reflection hide: verify-before-trust (only a gateway that answers a beacon probe is shown), the subnet clamped to the host's `/24`. OFF by default and STRUCTURALLY unreachable without the flag (a horizontal connect sweep reads as port-scan recon to corporate IDS; `--scan` is the sole producer, no env/config path). See `docs/networking.md` "Finding robots". |
| `topic info <TOPIC> [--local] [--robot NAME]` | Schema name and schema hash, plus the last message's sequence number and wire timestamp. |
| `topic echo <TOPIC> [--local] [--robot NAME] [--truncate-length N]` | Stream messages as YAML, one document per frame: a `# seq=.. ts=..ns schema=0x.. size=..` comment, a `# <type>` comment, the message in the [message YAML](#message-yaml) form, then `---`. Every type the workspace or a robot can name decodes (built-in, `.msg` store, `schemas/*.yaml`); a frame no schema names prints `#` comment lines that say why, with a hex preview of its first 64 payload bytes. `--truncate-length` caps how many elements of each array print (default 128, minimum 1); a cut array ends in `!truncated <n>`, the number left out. Raise it to see a whole payload, lower it to keep a fast topic readable. A frame whose YAML passes 2000 lines prints its first 2000, then a `!truncated` line and a comment; echo stops writing there, so a huge frame costs no more than its first 2000 lines. |
| `topic hz <TOPIC> [--local] [--robot NAME]` | Publish-rate measurement. |
| `topic list -t` (also `--show-types`) | The same listing with each topic's message type after its name: `/robot/camera/image  [sensor_msgs/Image]`. The topic name stays the first token of the row; `--all`'s `internal` marker and a mirror row's `● streaming` marker follow the type. A LOCAL topic is typed from one message, read in batches of 128 topics that each share one one second wait, so a listing costs about one second per 128 local topics (hidden internal topics are not read unless `--all` is given), and named from the built-in, `.msg` store and workspace types; a topic that sent nothing in its batch's second shows `[unknown]`, and a type no local schema names shows its schema hash, `[0x...]`. A REMOTE row is typed from its robot's catalog (the schema name the robot sends, else its schema hash named as above), and a mirror row from its origin robot's catalog only, never from another robot that publishes the same topic name; a row no catalog types, or every remote row under `--local`, shows `[unknown]`. Plain `topic list` output does not change. |
| `topic type <TOPIC> [--local]` | Print the topic's message type as `package/Type`, or as the bare YAML key for a workspace schema declared with no package. Opens the topic exactly as `topic info` does, so a REMOTE robot's topic works the same way, and names it with the same ladder. Exit 1 with an error naming the topic when it is not found, when it sends no message within the wait (1 s local, 3 s remote), or when no known type names its schema hash. A local topic whose hash no built-in or workspace type names is looked up once on the network, as `topic echo` does, which can add a few seconds; `--local` (or `CERULION_NETWORK=off`) skips that lookup. |
| `topic find <TYPE> [--local] [--connect LOCATOR] [--listen LOCATOR]` | Print, one per line and sorted, every topic whose type is `TYPE`: each LOCAL topic typed from one message, and each REMOTE robot's topic that `topic list` discovers, typed from its catalog. `--connect` and `--listen` (repeatable) add locators to discovery as on `topic list`, for a robot discovery cannot find. `--local` (or `CERULION_NETWORK=off`) reads local topics only. Each robot's catalog is matched on its own, so a topic two robots publish with different types is found by either type. A mirrored remote topic is searched through its origin robot's catalog only (another robot that publishes the same topic name does not count); when that catalog does not list it (under `--local`, or a failed remote query) one stderr line counts the mirrored topics not searched. A failed remote query prints the `topic list` stderr line and the local result still stands; a robot that served no catalog (it was never asked, did not answer, or refused) is named in one stderr line, since its topics were not searched. A local topic that could not be read (its open, its local lease or its receive failed) is named in one stderr line too, and a local topic that sent no message in the one-second wait (a topic slower than that) in another, since its type is not known. Takes the name `topic type` and `topic list -t` print, as printed: `package/Type`, or a bare `Type` for a workspace schema declared with no package, whose YAML key may be any text (`1scan`, `Scan-2`). The ROS 2 form `package/msg/Type` also finds `package/Type`. A type no topic carries prints nothing and exits 0; a malformed name (an empty part such as `pkg//Type`, or a control character) exits 1 naming it. |
| `topic bw <TOPIC> [--local] [--window N]` | Print once a second the bandwidth of the topic's message payloads over the newest `N` messages (default 100, from 2 to 100000): `bandwidth: 480 B/s, mean: 24 B, min: 24 B, max: 24 B, window: 100`. Units are decimal (1 KB = 1000 B) up to TB. The rate uses the messages' own wire stamps, so a played-back bag measures what the live run measured. A second with no new message prints a `no messages received` line instead and keeps the window, as `ros2 topic bw` does, so a topic slower than one message a second still measures a rate (a figure can then span a pause until the window fills with new messages). Each publisher of the topic is measured on its own stamps and the topic's rate is their sum, so two publishers whose clocks disagree (a sim clock and a wall clock on one `multi_publisher_topics` topic) still read what they send. A message stamped behind all of its publisher's messages in the window, as when `bag play --loop` starts a new pass, is a clock reset of that publisher: its earlier messages leave the window, so a figure never mixes two passes. Messages that arrive over the network carry the identity of the local publisher that re-injects them, so remote writers that share one re-injector are measured as one. Runs until Ctrl+C; a missing topic exits 1 naming it. |
| `topic pub <TOPIC> <TYPE> <MESSAGE> [--times N] [--rate HZ] [--wait-subscribers SECS] [--local \| --robot NAME]` | Publish a message given as text, the `ros2 topic pub` shape. `TYPE` is `package/Type` or `package/msg/Type`, resolved like `topic echo` resolves one (built-in, `.msg` store, `schemas/*.yaml`, then a robot on the LAN that serves it unless `--local` or `CERULION_NETWORK=off`). `MESSAGE` is a JSON or YAML mapping in the [message YAML](#message-yaml) form, except that a field it leaves out takes its `.msg` default, or zero (`0`, `false`, `""`, `[]`, a nested message of defaults): `'{"linear": {"x": 0.2}}'` is a whole `geometry_msgs/Twist`. A key that is not a field is an error naming it. Waits up to `--wait-subscribers` seconds (default 2) for a subscriber it can send to, publishes `--times` frames (default 1; `--rate` Hz between them, default 1), stays open half a second so the last frame is read, and prints one line: `published: topic=/cmd_vel type=geometry_msgs/Twist frames=1 subscribers=1`, where `subscribers` counts who received the last frame (0 when no subscriber could be reached in the wait: the frame is still published). Unless `--local` or `CERULION_NETWORK=off`, a topic whose name starts with `/` is also offered through `cerulion-netd` under paired access by default. A paired remote subscriber can demand its frames; LAN access requires an explicit open posture. Ctrl+C before the first frame exits 1. Exit 0 when published, 1 for a value that does not fit its field, 2 for a usage error, malformed text or an unknown type. |
| `topic snapshot <TOPIC> [-o PATH] [--timeout SECS] [--quality Q] [--local \| --robot NAME]` | Save the newest frame of a camera topic as a JPEG. Takes a `sensor_msgs/Image` in `yuv422_yuy2` (or `yuyv`), `rgb8`, `bgr8`, `rgba8`, `bgra8` or `mono8`, converted with the BT.601 matrix for YUYV and encoded at `--quality` (1 to 100, default 80), or a `sensor_msgs/CompressedImage` holding a JPEG, written as it came. Writes `-o PATH`, or a new `cerulion-snapshot-<topic>-<stamp>.jpg` in a new private directory (mode 0700, a random `cerulion-snapshot-` name) under the system temp directory, and prints one JSON line: `{"path":"/tmp/cerulion-snapshot-Vq3xLp/cerulion-snapshot-wrist_image_raw-1761480000000000000.jpg","width":640,"height":480,"encoding":"yuv422_yuy2","stamp_ns":1761480000000000000,"bytes":41233}` (`stamp_ns` is the frame's `header.stamp`; `encoding` is a `CompressedImage`'s `format`). Opens the topic exactly as `topic echo` does, so a REMOTE robot's camera works the same way. Exit 0 when written, 3 when the topic cannot be opened or sends no frame within `--timeout` seconds (default 5; the error names the last reason), 1 for another type or an unsupported encoding, 2 for a usage error. |

A signed-in desk lists all robots registered to its account, plus robots in its
explicit pairing directory. Each robot shows `online, direct`, `online, relayed`,
`offline (not reached: ...)`, or `unknown (...)` when its bounded check did not
complete. `--all` also shows whether its trust comes from the account or a pairing.
Each remote topic row names its robot; identical topic names remain separate rows.
The local section prints and flushes before account or robot requests. Account
directory fetches wait at most two seconds. An expired session first gets another
two-second budget to refresh; saving a successful rotation can wait one more
second. The robot metadata sweep has one
four-second budget regardless of the number of robots. A saved directory and
authenticated direct-address hints preserve paired access when the account service
is unavailable. Cache-backed reads keep service diagnostics at debug; `topic list`
reports them on one stderr line. Topic reads claim absence only on this machine and
robots whose catalogs answered successfully. Absence messages list robots with missing
or failed catalogs under `not checked`, with their offline, unknown or catalog-unavailable reason.
With `--robot`, errors refer to the selected source rather than a local search.
LAN robots are queried after pairing with them or with `CERULION_LAN_ACCESS=open`;
a skipped search does not claim absence on the LAN. A failed discovery pass reports
that it has not converged and names the robot catalogs that were not checked.

A sign-in without a device certificate cannot authenticate this machine to an
account robot. With a still-valid session, the CLI enrolls its existing device key
automatically in the background, without a browser step. It waits at most two
seconds and attempts enrollment only once per process. A successful enrollment
logs `this machine was enrolled as a device on your account` at info:
`viz --robot` and `graph run` show it, and other commands show it with `-v`. An expired
session or refused enrollment names the remedy. If access is refused because this machine's key is unpaired, run
`cerulion login` again to enroll it. An authentication refusal does not mean the
robot is offline. A producing run reports automatic robot registration failures
at warn on stderr, with the cause, while netd retries. A robot state directory
must be owner-only: use `chmod 700 <dir>` to correct its permissions.

`topic echo`, `hz`, `info`, `find`, `snapshot`, and `viz --robot` use the existing
authenticated remote plane automatically for those robots. Reads demand the topic
on arrival and release it on exit. No manual `connect` command is needed. When a
topic exists on several robots, or locally and remotely, `echo`, `hz`, and `info`
refuse with exit 2, name the candidates, and ask for `--robot NAME`. Use `--local`
to select a genuine local producer. A robot's canonical topic remains unchanged
on the wire; desk observer channels under `/__cerulion/observers/` keep its data
separate from a local topic of the same name. These channels share one mirror per
source and disappear when the last observer releases it. An explicit
`topic snapshot --robot NAME` uses the authenticated ops snapshot verb, which
the Android embedded remote host does not support. For automatic remote snapshots,
connection setup has bounded network waits and `--timeout` starts its frame wait
after setup. `--local` and the network
kill switch suppress account requests, remote catalogs and remote demands.

The discovery verbs map onto the ROS 2 ones:

| ROS 2 | Cerulion |
|---|---|
| `ros2 topic list -t` | `cerulion topic list -t` |
| `ros2 topic type /chatter` | `cerulion topic type /chatter` |
| `ros2 topic find std_msgs/msg/String` | `cerulion topic find std_msgs/msg/String` (or `std_msgs/String`) |
| `ros2 topic bw /chatter --window 100` | `cerulion topic bw /chatter --window 100` |
| `ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.2}}'` | `cerulion topic pub /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.2}}'` |
| `ros2 service call /trigger std_srvs/srv/Trigger` | `cerulion service call /trigger std_srvs/srv/Trigger` |

### `cerulion service`

| Command | Effect |
|---|---|
| `service call <SERVICE> <TYPE> [REQUEST] [--timeout SECS] [--robot NAME]` | Call a service once and print its response as one JSON document on stdout, fields in declaration order (`{"ok":true,"state":{"id":3,"label":"active"}}`; a NaN or infinite float prints as the string `"NaN"`, `"inf"` or `"-inf"`). `TYPE` is `package/srv/Type` or `package/Type`, read from the workspace's `schemas/<package>/srv/<Type>.srv` (the messages it uses come from `schemas/<pkg>/msg/` and the built-in types). `REQUEST` is a JSON or YAML mapping (default `{}`) where a field left out takes its `.msg` default or zero, as on `topic pub`. Speaks the protocol ROS 2 nodes on `rmw_cerulion` serve, so a ROS 2 service answers with no ROS tools installed: `cerulion service call /controller_manager/list_controllers controller_manager_msgs/srv/ListControllers`. The server must run on this machine, or, with `--robot NAME`, on that paired robot (see below). Waits up to `--timeout` seconds in total (default 5) for a server and its response. A server built with a different `.srv` drops the request, which then times out: copy the `.srv` and `.msg` files the server was built with. Exit 0 with the response, 3 when no server or no response arrives in time, 2 for a usage error or an unknown type, 1 for a value that does not fit its field or a response that does not decode. |

`--robot NAME` on `topic pub`, `topic snapshot` and `service call` runs the
operation on a paired robot instead of on this machine: `NAME` is a
`~/.cerulion/robots.toml` name or a 64-char-hex
endpoint id, and the call rides the robot's ops plane with this machine's
paired device key, so the topic or service needs no LAN path of its own. The
robot resolves the type from its built-in types and the `.msg`/`.srv` store
in the directory `CERULION_REMOTED_SCHEMAS_DIR` names. Publishing and calling
a service need an access row with the teleoperate capability; a snapshot
needs observe. The output and exit codes are the local ones; a snapshot's
JPEG is written on this machine. A robot that cannot be reached exits 3, and
one that refuses the call exits 1 with its reason. A remote
`topic pub --robot` request is capped at a 500 ms first-to-last
span (`(times - 1) / rate <= 0.5 s`, default 1 Hz when `--rate`
is omitted, so `--times 2` without `--rate` is refused; a single frame
with `--times 1` is always allowed). Requests over 500 ms are refused with
exit 2 before anything is published, and a running remote publish stops after
500 ms from its first send (plus a 50 ms scheduling margin) or when its
client connection closes. A disconnect before or at the send gate sends zero
frames, and a frame already in flight when the disconnect lands may complete.
Ctrl+C or a lost link does not stop frames the
robot has already accepted at once: up to 500 ms of them can still go out,
and a send already in progress cannot be interrupted. If the first frame
would go out more than 100 ms after the robot read the request (including
after a subscriber wait that matches or times out), the robot sends one 1 s
transport probe before publishing and publishes nothing if it is not
acknowledged. Worst case is about 1.5 s of publishing after the client's
last sign of life (up to 1 s for the probe acknowledgement plus up to a
500 ms first-to-last span). That probe only proves the client's network process
is reachable: `cerulion topic pub --robot` spawns `cerulion-connectd act`
as a child, so killing only the parent `cerulion` process can leave the
child alive and still acknowledging probes. Ctrl+C during that wait publishes nothing only when the signal reaches the whole process group, as a terminal Ctrl+C does. A SIGINT sent to only the parent `cerulion` process leaves `cerulion-connectd act` running, and it still publishes, the same as in 2.2.0. A request delayed in transit
that finds a subscriber immediately skips the probe; if the client never
receives the reply, whether the publish ran is unknown; and the actuator
node still needs its own command timeout. Engaging the robot's e-stop stops
an active publish. While `CERULION_NETWORK`
engages the kill-switch, `--robot` is refused with exit 2 before anything is
sent to the robot, and before the login gate, so a machine that never signed
in gets the refusal rather than a sign-in. The value is read as the run and
query entry points read it: `off` after trimming, ASCII case-insensitively,
and any other non-empty value fails closed, so `CERULION_NETWORK=typo` refuses
`--robot` too. Without `--robot` the command is not refused, and runs on this
machine.

### Message YAML

`topic echo` prints a message in one YAML form, and the same form is how
Cerulion reads a message from text (the `cerulion_core::dynamic::yaml_to_message`
API): a message printed whole (no `!truncated` element) is valid input as it
stands, with or without the `---` line echo prints after it. An unset nested field prints as its zero values, so reading it back
gives the same values in a full-size frame, not the same bytes.

```yaml
header:
  stamp:
    sec: 1
    nanosec: 2
  frame_id: "map"
name: ["shoulder", "elbow"]
position: [0.5, 1e-7]
velocity: []
effort: [1.5]
```

- **Keys.** One key per field, in the order the `.msg` or schema YAML
  declares them. Every field is required on input, and a key that is not a
  field of the type is an error. A program can ask the reader to write a
  left-out field as its zero value instead (`yaml_to_message_with` with
  `MissingFields::Zero`); the Android app's JSON publish does. A message type with no fields is `{}`
  (empty input is accepted for it).
- **Numbers.** Integers are decimal. An integer that does not fit its
  field is refused as out of range at that field; past 128 bits YAML reads
  the digits as a float, so the error is `expected uint64, got float`. Floats print in the shortest form that
  reads back to the same value (`1.0`, `0.1`, `1e-7`, `-0.0`), with `.nan`,
  `.inf` and `-.inf`; an integer is accepted for a float field. A
  `float32` reads back to the same bits. The one exception is NaN: every
  NaN prints `.nan` and reads back as the standard quiet NaN, so its sign
  and payload bits are not kept.
- **Strings.** Always double quoted, so `"true"`, `"1"` and `""` stay
  strings. Control characters and the characters YAML reads as line breaks
  print as escapes (`\n`, `\t`, `\x1B`, `\u2028`).
- **Arrays.** Arrays of numbers, booleans and strings are flow sequences
  (`[1, 2, 3]`); arrays of messages are block sequences (`- x: 1.0`).
  `uint8[]`, `int8[]` and `bytes` are sequences of integers. A fixed-size
  array (`float64[9]`) must have exactly its length. An unbounded array of
  messages with no fields (`std_msgs/Empty[]`) is always `[]`: the wire
  form holds no count for it, so a longer one is refused. Arrays of
  strings and messages nest at most 8 deep through variable-size messages
  (ones holding a string, `bytes` or an unbounded array at any depth): a
  nonempty ninth level is refused (`arrays of strings and messages nest
  more than 8 deep here`), because echo could not print it back.
- **Time and duration.** `builtin_interfaces/Time` and `Duration` are plain
  messages: `stamp: {sec: 1, nanosec: 2}` in block form.
- **Constants.** A field that takes a `.msg` constant (`uint8 WARN=1`) is
  written as the number: `level: 1`, not `level: WARN`.
- **Bounds.** A `string_fixed[n]` value is at most `n` bytes of UTF-8 and
  holds no NUL character. A ROS `string<=N` value (or each element of
  `string<=N[]`) is at most `N` bytes, and a `T[<=N]` array holds at most
  `N` elements (`dimensions: expected at most 3 elements, got 4`). A
  `wstring<=N` value (or each element of `wstring<=N[]`) is at most `N`
  UTF-16 code units, as ROS 2 counts them. Echo prints a frame past its bounds
  as it is; reading that output back is refused.
- **Refused input.** Anchors (`&a`), aliases (`*a`), tags (`!name`),
  duplicate keys and more than one document are refused. A `!truncated`
  element is refused with a message that says the array was cut for
  display.
- **Size.** A message whose YAML form is longer than 256 MiB is not
  printed: the error names the field being written when the cap was
  passed (`inner.rows[0].leaves[9].v: the YAML form passes the
  268435456-byte output cap`). An unset nested field prints its zero
  values, so a small frame can name a very large form. Message YAML
  longer than 257 MiB (the 256 MiB form plus room for echo's comment
  lines and `---`) is refused before it is read.

Every error names the full field path (`(message)` for the whole message)
and the expected type or bound:

```text
pose.position.x: expected float64, got string
header.stamp.nanosec: -1 is out of range for uint32 (0 to 4294967295)
pose.positon: unknown field; geometry_msgs/Pose has fields: position, orientation
pose.orientation.w: missing field required by geometry_msgs/Quaternion
covariance: expected exactly 36 elements, got 35
tag: string is 5 bytes, over the bound of 4 bytes
ranges[4]: this array was cut short for display (elements left out: 310); print the message again with a larger --truncate-length
```

### Local scope for runs and topic inspection

This source version accepts `--local` on `graph run`, `node run`, and `topic
list`, `echo`, `hz`, `info`, `type`, `find` and `bw`. Released CLI 1.0.0 uses `--network off` for
runs, `--no-network` for listing, and `CERULION_NETWORK=off` for observers.
Those spellings remain supported; `--local` adds a consistent spelling.

```sh
cerulion graph run obstacle_avoidance --release --local
cerulion topic list --local
cerulion topic echo /obstacle_avoidance/safety_controller/linear_velocity --local
cerulion topic hz /obstacle_avoidance/safety_controller/linear_velocity --local
```

Use `cerulion graph run <NAME> --local` for a graph, or
`cerulion node run <TYPE> --local` for an individual node.

For runs, `--local` and `--network off` suppress this run's gateway
registration/startup, network session, egress and ingress, regardless of the
graph's `network:` block. For inspection, `--local` skips remote discovery,
network-daemon demand/startup and remote schema lookup. Genuine local producers
still read from shared memory. An unknown local schema prints the existing
hash/hex fallback instead of requesting a decoder over the network.

Local scope wins over `topic list`'s `--connect`, `--listen` and `--scan`.
The environment kill-switch is also honored: unset or whitespace-only
`CERULION_NETWORK` leaves the default networking behavior; trimmed,
case-insensitive `off` suppresses networking. Any other nonempty value warns
and fails closed, preserving the existing behavior. No CLI option overrides
an engaged environment kill-switch to enable networking. `--local` and the
legacy run switch may be supplied together. The inspection verbs (`topic
list`, `echo`, `hz`, `info`, `type`, `find`, `bw`, and `schema info`) also read the network
daemon's own switch, `CERULION_NETD_NETWORK`, with the daemon's parse (only
the exact value `off` engages it): engaged, they open no discovery session,
query and start no network daemon, and look up no schema remotely, and a
refusal names the variable that engaged the scope.

Local selection applies to the command's runtime and topic plane. Local and
offline verbs run without signing in; commands that call the Cerulion account
service or target a remote robot still require `cerulion login`.

The flag does not stop another process's gateway or remove its mirrors.
Listing still shows already mirrored shared-memory topics under REMOTE,
attributed to the source robot, or `origin unavailable` when attribution failed.
Network injectors retain a required shared-memory identity marker separately
from that attribution. `echo`, `hz`, and `info` refuse such mirrors
in local scope because holding a mirror requires a network-daemon demand;
the refusal names the mirror and the option to read on its source robot.
A topic your own graph declares under `network: ingress:` is not such a mirror:
the gateway `graph run` starts for that graph re-injects it as part of the run,
so `topic list` shows it under LOCAL and `echo`, `hz`, and `info` read it from
shared memory directly, with or without `--local`.
While a local observer runs, its source lease refuses remote replacement even
if its local producer stops; exit releases the lease. Listener quota exhaustion
or simultaneous local/remote creation fails explicitly. The marker listener quota
uses the native event configuration (default 16 local observers per topic).

Upgrade and restart an older gateway before relying on this source distinction:
an already-running older injector without either a marker or attribution cannot
be distinguished from a local producer. Custom network injectors must use the
marked transport APIs; raw local DDS and bag playback remain local sources.

### `cerulion schema`

| Command | Effect |
|---|---|
| `schema create <NAME>` | New `schemas/<NAME>.yaml` (creates `schemas/` if missing). PascalCase'd from the name. |
| `schema delete <NAME>` | Remove `schemas/<NAME>.yaml`. Workspace schemas only; built-in ROS 2 messages cannot be deleted. |
| `schema info <NAME>` | Display fields (fixed vs variable), wire fixed size + schema hash, as ONE unified recursive tree: every non-primitive field's schema expands inline, indented directly beneath it (built-in nested types expand exactly like custom ones; arrays expand their element type once; a repeated type reads `(…, expanded above)`). Resolves workspace schemas (`schemas/*.yaml`, by file stem or schema name) AND built-in ROS 2 types (`pkg/Type` or `pkg::Type`, e.g. `sensor_msgs/Image`), and a robot's custom types over the network when unresolved locally. One consistent `source:` provenance line names the origin (built-in / workspace file / `.msg` store file / robot over the network). A workspace schema shadowing a built-in name wins, with a loud stderr warning. |
| `schema list` | List workspace schemas plus all built-in ROS 2 types grouped by package; shadowed built-ins are marked inline. |

**A port's `schema:` is CHECKED, and an un-checkable one is refused.**
Where a port names a workspace schema, `graph validate` (and `graph run`'s pre-flight gate, and the authoring
verbs `node create -o/-i` and `node modify`) size the definition the workspace binds
before accepting the name: a schema the wire cannot carry is refused with the
same text `cerulion schema info` gives it. Three conditions are REFUSALS rather
than warnings, because accepting them would let the name pass validation while
the recording fold warned and skipped the file, so the name would get no
hash-map entry and the downstream checks would be silently skipped:

Each row is the payload; `graph validate` wraps it as shown below the table.

| Condition | What the message says |
|---|---|
| the `schemas/*.yaml` the spelling binds cannot be re-read | `could not verify this schema's size — schemas/<file> (bound by the port spelling): the file the workspace lookup bound could not be re-read (<io error>)` |
| that file no longer parses | `… : the file no longer parses (<YAML error>)` |
| that file no longer declares the entry | `… : it no longer declares '<entry>'` |

Each names the FILE to fix, and the three are kept apart because their remedies
differ: a syntax error is not a missing declaration. Where one file declares the
same schema twice (`pkg/Type` and `pkg::Type` are one identity), the name is
refused if EITHER declaration is un-carryable, matching `cerulion schema info`,
which judges both declarations and refuses on the un-carryable one. (A duplicated
identity whose declarations are ALL carryable is accepted here and by `schema info`,
while the recording fold binds no hash for it, so a bag records that channel with no resolved schema. Give the identity one definition to have it recorded with a hash.)

These are "could not CHECK" answers, not "does not EXIST" ones, and
`graph validate` says so: it reports `could not be checked against this
workspace … what failed is the CHECK, not the lookup`, so you look at the file
named rather than hunting for a missing definition.

### `cerulion ros2`

The ROS 2 interop family. `run` and `launch` run stock ROS 2 entry points on
Cerulion transport: swap the command, not the stack. Put Cerulion delivery
flags before the ROS arguments, which pass through unchanged. Edit replay
supervises its child process group; the other modes replace the launcher with
`ros2` (`exec()`, Unix only). See `ros2 run --help` and `ros2 launch --help`
for native flags.
`attach` bridges a live ROS 2 / DDS robot onto Cerulion (there is no
`cerulion ros attach`: that spelling fails with an error naming this one). `migrate` is a normal verb with its own
surface (nothing is forwarded, nothing is exec()'d) and carries no platform
restriction of its own; it runs wherever the clang engine binary does.

With `rmw_cerulion`, publisher counts and publisher details by topic include
other processes on the same host that share publisher metadata. Subscription
queries stay local. See [ROS 2 compatibility](ros2_compatibility.md) for limits.

Use `--record-deliveries <DIR>` with `run` or `launch`. With `run`, add
`--anchor-every <SEC>` to set the capture interval for registered state hooks.
Use `run --replay-deliveries <LOG>` for a full replay. Add
`--resume-at <ROS_SEC|anchor:N>` to compare a suffix after a code edit, and
`--preroll <SEC>` to choose the warmup duration. A resumed match is marked in
the verdict. See [ROS 2 replay](ros2_replay.md#resuming-after-a-code-edit).

With `rmw_cerulion`, a reliable publisher's `wait_for_all_acked()` call in
`rclcpp` can throw. See [publisher acknowledgments](ros2_compatibility.md#publisher-acknowledgments)
before using the wait to decide when to close a publisher.

| Command | Effect |
|---|---|
| `ros2 run [ARGS...]` | `ros2 run demo_nodes_cpp talker` becomes `cerulion ros2 run demo_nodes_cpp talker`; nothing else changes. Stages the child environment: `RMW_IMPLEMENTATION=rmw_cerulion`, the Cerulion lib dir prepended to `LD_LIBRARY_PATH`, a minimal ament prefix (whose `lib/librmw_cerulion.so` links the built cdylib) prepended to `AMENT_PREFIX_PATH`, and an automatic `LD_PRELOAD` of `libcerulion_heaphook.so`, which the Linux packages install beside the binary (one `info` line names the injected path; `CERULION_ROS2_PRELOAD=off` disables). Outside edit replay it then **`exec`s** `ros2 run [ARGS...]`. The `cerulion` process BECOMES `ros2`: stdio, Ctrl+C and the exit code all flow through the kernel untouched. Nodes started this way find each other by topic name on the shared-memory plane, but the ros2 CLI graph tools (`ros2 topic list`, `ros2 topic echo`, `ros2 node list`, rqt) do not see Cerulion topics (the rmw's discovery is process-local); inspect them with `cerulion topic list` / `cerulion topic echo`. The rmw cdylib is looked for next to the `cerulion` binary (the Linux packages install it there; in a checkout `cargo build -p rmw_cerulion` puts it there); `CERULION_LIB_DIR` points elsewhere. **Exit codes** are the verb's own only when it never got to `exec`: **69** `librmw_cerulion.so` missing (on Linux the message names the install routes and the override; on macOS it says ROS 2 Jazzy has no macOS binaries and the verbs need a Linux machine), or `--adopt-take` given at all (see below), **127** `ros2` not on `PATH`, **1** any other pre-exec failure, **2** clap's own usage error (bare `cerulion ros2`) or `CERULION_RMW_ADOPT_TAKE` set in the environment WITHOUT `--adopt-take`; a successful `exec` inherits `ros2`'s exit code. A bad package name, a missing launch file or a wrong flag are `ros2`'s own errors, reported by `ros2` itself. **`--adopt-take` is REFUSED by this verb: exit 69.** It is a leading Cerulion flag and is refused even after a delivery flag. It asks for zero-copy plain takes: a take of a forgeable type serves the shared-memory bytes IN PLACE instead of copying them, and the application's own `free` of each sequence releases the sample. That needs `libcerulion_heaphook.so` loaded IN THE NODE, and the launcher hands the hook over as an inherited descriptor (`LD_PRELOAD` names `/proc/self/fd/<N>`, never the hook's path, so no name is resolved a second time between validation and `exec`), but `ros2 run`/`ros2 launch` are a Python CLI that spawns the node as a FURTHER subprocess with `close_fds=True`, so that descriptor is already closed when the node's loader reads `LD_PRELOAD`. The hook would not load and every take would be served by copy, after this verb had already reported success, so the verb refuses at launch instead, naming the cause and the alternative; no two-hop-safe binding scheme exists. **To get zero-copy plain takes, launch the node executable DIRECTLY**: one hop keeps the preload. Run this in a shell that has already sourced your ROS 2 setup; each path variable is PREPENDED to the sourced value, exactly as this verb stages it, because replacing them would drop the distro's own ament index and libraries: `LD_PRELOAD=<lib dir>/libcerulion_heaphook.so${LD_PRELOAD:+:$LD_PRELOAD} LD_LIBRARY_PATH=<lib dir>${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH} AMENT_PREFIX_PATH=<ament prefix>${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH} RMW_IMPLEMENTATION=rmw_cerulion CERULION_RMW_ADOPT_TAKE=1 <install>/lib/<pkg>/<executable>`. The refusal message prints that line with your actual paths filled in **when those paths can carry it**. When they cannot, it prints no command at all and says why instead: `LD_PRELOAD` is split by the loader on spaces AND colons (`LD_LIBRARY_PATH` and `AMENT_PREFIX_PATH` on colons), and a path whose bytes are not valid UTF-8 cannot be rendered as text without silently rewriting it, so a pasted command would start the node WITHOUT the hook, or point at a location that does not exist. Quoting does not help: the shell hands the variable through intact and the loader splits its value. Relocate the library to a path with no space, no colon and valid UTF-8 (for example beside the `cerulion` binary), then run the verb again to get the command. Adoption is **Linux/GNU only** either way: the hook interposes glibc's `malloc`/`free`. Two environment variables belong to the child, not to this verb: **`CERULION_RMW_ADOPT_TAKE`** is read by `rmw_cerulion`; this verb does not set it (the flag refuses), and setting it yourself here is refused (exit 2) rather than honoured as a request nothing validated; set it on a node you launch DIRECTLY, with the hook preloaded; and **`CERULION_RMW_ADOPT_TAKE_BUDGET`** (a positive integer) caps how many samples one subscription may hold adopted at once, defaulting to the built-in borrow budget; an unusable value warns and uses the default (once per subscription that reads it, not once per process: creates are rare and each is its own report). |
| `ros2 launch [ARGS...]` | The same staged environment and `exec()`, forwarding to `ros2 launch [ARGS...]`: `ros2 launch demo.launch.py use_rviz:=false`, the `pkg file.launch.py` package form, `--show-args`, all verbatim. Same exit contract, and the same leading-position-only `--adopt-take` (given right after `launch`), refused for the same reason. |
| `ros2 attach --iface IP [--domain N] [--timeout SECS] [--graph-name NAME] [--topic-prefix PREFIX] [--robot-name NAME] [--dry-run] [--yes]` | Discover a running ROS 2 system's DDS topics, resolve each type, and generate a bridge graph (`graphs/<NAME>.yaml` + `graphs/<NAME>.bridge.yaml`) that carries those topics onto Cerulion. `--iface` is REQUIRED and is the robot-LAN interface IP to run discovery on; it restricts discovery to that interface so a multi-homed host does not drop fragmented discovery data. `--domain` must match the robot's `ROS_DOMAIN_ID` (default 0). `--timeout` is the discovery collection window in seconds (default 5; must be finite and within `(0, 3600]`, rejected at parse time). Types that resolve neither in the workspace `.msg` store nor in the built-in corpus are acquired over the wire from the robot's own `~/get_type_description` service and materialized under `schemas/<pkg>/msg/`; see `docs/schema_resolution.md`. Nothing is written or run until you consent: `--dry-run` prints the discovery report and stops (it wins over `--yes`, and it does not require a workspace; a workspace that is present still supplies its `.msg` store), `--yes` writes and runs non-interactively, and a TTY run asks. Writing or running requires a workspace. A workspace-less dry-run still needs one writable directory outside a workspace: it creates an empty one under `TMPDIR` and removes it again at exit, and on a host where that directory cannot be created the run exits with a notice naming both remedies: Point TMPDIR at a writable location, or run the dry-run from inside a workspace. `--robot-name` sets the generated graph's `prefix:` namespace; it is NOT the announced network identity, which comes from this machine's hostname or `CERULION_ROBOT_IDENTITY`. **Every run's report ends with an automatic MIGRATION section** (no flag; `--dry-run` prints it too): the discovered processes grouped by whether they could run under `rmw_cerulion` instead of being bridged: restartable today (every message type resolves locally), restartable once this attach's acquired schemas are written on consent, or stays bridged (unresolvable types named; endpoints with no `ros_discovery_info` record are worded as absence of evidence, a vendor/raw-DDS process or a node table the window did not observe; and a robot where that is everything gets the zero-restartable line), plus the equivalent `cerulion ros2 launch` line, a paste-ready `ros2:` graph-entry block (`<package>`/`<executable>` placeholders: DDS discovery sees endpoints, not launch metadata), the bridged-vs-native cost facts (a bridged topic pays a per-message CDR decode in the bridge; a native topic has no decode hop and is zero-copy eligible), and a closing pointer at `cerulion ros2 migrate`. Pure rendering over the discovery data already in hand: it never blocks, opens no network, and changes no outcome or exit code. **No visualization node is staged on the robot**: to see the data, run `cerulion viz --robot <name>` on your own machine. |
| `ros2 migrate [--workspace DIR] [--write] [--yes]` | Migrate the colcon workspace's C++ publish call sites to the ROS 2 **loaned-message API** (`borrow_loaned_message()` → fill → `publish(std::move(loaned))`) wherever a clang AST prover shows the rewrite is behavior-preserving: an AST transform over the workspace's `compile_commands.json` (build with `colcon build --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON` first; the verb names that command when the database is absent), never a regex. The safe pattern is a locally-built message (`std::make_unique`/`std::make_shared`/a stack local) filled and published once, to a provably-fixed `rclcpp::Publisher`, with no other use of the pointer; everything unprovable lands in a **manual-candidates report** with a fixed reason (pointer escapes, built in another function, retained member, conditional publish, publisher not provable, constructor arguments, …). rclpy nodes are **report-only**: rclpy has no loaned-message API upstream, so those keep one copy per side (two copies become one under the launcher's heap hook). Migrating does not couple the workspace to Cerulion; rclcpp falls back to allocate+copy when the rmw cannot loan. **INITIALIZATION, HOWEVER, IS NOT IDENTICAL ON EVERY RMW, and this decides whether a site is safe to migrate.** `make_unique<T>()` VALUE-INITIALIZES: every field the code does not write holds its declared default (a Quaternion's `w=1`, zeros elsewhere). A LOANED message carries that guarantee only where the rmw provides it, and `rclcpp::LoanedMessage` does NOT construct on the can-loan path; it takes the pointer `rcl_borrow_loaned_message` returns and casts it (`rclcpp` jazzy, `loaned_message.hpp`), placement-new'ing `MessageT()` only in the CANNOT-loan branch. So: on `rmw_cerulion` initialization matches `make_unique` on both paths; a loanable (recursively-fixed) type's SHM slot is constructed by running the typesupport's own `init_function` with `MessageInitialization::ALL` (`rmw_borrow_loaned_message` → `init_loaned_payload`, so declared defaults hold), and a type it cannot loan returns `RMW_RET_UNSUPPORTED` so rclcpp heap-constructs it. On ANY rmw that cannot loan the type, rclcpp constructs it too, so that case matches everywhere. But on an rmw that CAN loan and does not initialize, the loaned buffer is **uninitialized, possibly recycled memory**: `rmw_fastrtps`, the ROS 2 default, calls Fast DDS `loan_sample()` with no `LoanInitializationKind` and constructs nothing afterwards, and that parameter's default is `NO_LOAN_INITIALIZATION` ("Do not perform initialization of sample … the user should take care of writing every field on the data type before calling write"). So **the rewrite value-initializes the loaned message itself**: it emits `<loaned>.get() = <MessageT>();` immediately after the borrow, restoring exactly what `make_unique<T>()` gave on every rmw, at the cost of one value-init store on a path that has just taken a loan. It is an ASSIGNMENT rather than a placement-new deliberately: on the cannot-loan path rclcpp has already constructed a real message that may own heap members, and a placement-new over it would leak them, while on the loaning path the type is `is_plain()` and the implicit copy-assignment is trivial (it writes the destination without reading it). Without that store a field the site does not write would read as whatever the loan pool last held, with no compile error and no crash. (Fast DDS loans only "plain" fixed types, so a message with a string or a vector, `std_msgs/String` among them, takes the constructing fallback; a plain one such as `geometry_msgs/Twist` does not, which is why the matrix carries a partially-written `Twist` fixture.) **Dry-run by default**: prints the full unified diff + the candidates report and refreshes the machine-readable manifest at `.cerulion/ros2-migrate-manifest.json` (its only write; atomic). `--write` applies behind consent (a TTY asks; non-TTY requires `--yes`): it REFUSES a dirty git tree, writes **one commit** plus `cerulion-ros2-migration.patch` (undo = `git revert <sha>` or `git apply -R cerulion-ros2-migration.patch`). **One case puts other paths in that commit:** a `pre-commit` hook stages INSIDE `git commit`, after this verb's own index check, so a hook that stages (`git add -A` is the common shape) adds its own paths to the migration commit. Hooks are the user's responsibility; the run does not refuse or unwind, it COMMITS AND WARNS, naming the unplanned paths, and when that warning appears the safe undo is **`git apply -R cerulion-ros2-migration.patch`**, which reverses only the migration's own edits. `git revert <sha>` is NOT an equivalent there: it would undo the hook's paths too. After the commit, `--write` runs `colcon build --packages-select <affected>`: a build failure exits 1 and names the revert path; the commit stays. A Ctrl-C during the write window does not silently strand a partial migration: the interrupt is observed at the write safepoints, the run rolls back what it wrote and refuses, and anything the rollback cannot restore (a write failure) or deliberately preserves (another actor changed the file mid-run) is REPORTED for hand repair, never dropped silently (after the commit exists, an interrupt changes nothing: the commit is the durable state; a hard kill such as SIGKILL can still leave partial state, which is what the patch file and the clean-tree gate's committed baseline are for). While `--write` is applying, it holds the workspace lock (`<workspace>/.cerulion/workspace.lock`), **on Unix** (see the platform note below), so a second Cerulion writer on the same directory (another `ros2 migrate`, or a `ros2 attach` / `node` / `graph` / `schema` command when your Cerulion workspace root IS this colcon workspace) WAITS (with one loud line naming the lock file) instead of interleaving its writes with the migration's. The lock is per-directory: if `--workspace` is not also your Cerulion workspace root, those other verbs lock a different file and do not wait. It is taken after you consent and released before the build, so reading the diff blocks nobody and the build does not hold it; Ctrl-C ends the wait (the run refuses without rewriting a source file or committing anything; the wait may have created the untracked `.cerulion/`, and the message says so) rather than leaving you with a process no ordinary signal can stop. One consequence of the commit happening under the lock: a `pre-commit` hook that itself runs a `cerulion` command which writes this workspace will deadlock; hooks are your responsibility. The dry-run takes no lock and leaves no lock file (so a dry-run run alongside someone else's `--write` can report a half-migrated tree; re-run it if the report looks inconsistent). **Platform note:** the lock is a kernel `flock(2)`, so every guarantee in this paragraph is a UNIX guarantee. On a non-Unix build the guard is a declared-weaker no-op that locks nothing and waits for nobody; two concurrent writers there can interleave. Every `cerulion` workspace writer behaves that way on a non-Unix build. The dry-run diff and the applied bytes come from the same code path (byte-identical by construction); a second run proposes nothing (idempotent). Requires the migration engine binary `cerulion-ros2-migrate-clang` (beside the `cerulion` binary, on `PATH`, or via `CERULION_ROS2_MIGRATE_TOOL`): **exit 69** with container build instructions when absent, never a silently-inert analysis. |

**Replay one ROS 2 process.** `cerulion ros2 run --replay-deliveries <LOG> --edit [--input-bag <BAG>] [--record-out <OUT.mcap>] <pkg> <exe> [args...]` accepts changed arguments and topology and writes `<LOG>.edit.json`. `--input-bag` supplies aligned frames to added subscriptions. `--record-out` saves outputs to a new MCAP file. Both require `--edit`. Replay without `--edit` verifies the original process and writes `<LOG>.verdict.json`; `--verify` selects that default explicitly. Give these options before the package. See [ROS 2 delivery replay](ros2_replay.md).

### `cerulion viz`

| Command | Effect |
|---|---|
| `viz [TOPIC...] [--robot NAME] [--connect LOCATOR]... [--listen LOCATOR]... [--detach]` | Visualize live topics in Cerulion Studio. Zero YAML, zero hand-written nodes. The verb is a thin CLIENT of the long-lived `cerulion-vizd` daemon: it starts the daemon if absent and sends one attach per topic. It starts no viewer: Studio connects to the same daemon and renders whatever is attached, so open Studio to see the topics (before or after the run). The daemon owns the taps, the schema-generic decode and the render. Each `TOPIC` is absolute (a missing leading `/` is added); pin a type with `TOPIC=SCHEMA` (`/go2/cloud=sensor_msgs/PointCloud2`) when it cannot be resolved locally; otherwise a local topic's schema back-fills from its first frame. **With NO arguments** it attaches every decodable local topic the daemon finds (silent or undecodable topics are skipped). `--robot NAME` visualizes a REMOTE robot: the daemon declares gateway ingress, re-injects the robot's frames into desk-local shared memory and taps the mirror; the robot serves raw bytes and nothing else, and each topic's type is resolved from the robot's served catalog, so no schema pin is needed. A topic the robot does not serve is a hard error, not a silent skip. `--connect`/`--listen` (repeatable, each requires `--robot`) add zenoh locators for a robot mDNS discovery cannot reach; they are threaded into the daemon's config only when THIS command starts it; a daemon already running keeps its boot-time locators. `--detach` attaches and returns immediately, leaving the daemon up. Without `--detach` the verb stays attached until Ctrl+C, then detaches only the topics it added; the shared daemon keeps running. Topics from Cerulion 2.1.0 publishers are also shown: remote custom types are verified against the robot's definitions (and refused if definitions are not served or differ), local custom types are shown with a warning and can be wrong if a nested definition differs, a robot that changed a built-in type without serving it can still show wrong values, and 2.1.0 topics stop showing until the viewer restarts if two different definitions are seen. |

### `cerulion connect` / `rcp` / `login` / `logout` / `account`

Reaching a robot that is not on your LAN. See `docs/remote_plane.md`.
Robots on your account are reached by signing in with `cerulion login`: the
robot adds this machine to its access list the first time this machine's
network daemon reads one of the robot's topics (`cerulion viz --robot` does),
and `connect`, `rcp` and `--robot` on `topic pub`, `topic snapshot` and
`service call` are admitted after that. Code pairing is not
available in this release: `cerulion pair` is not listed in
`cerulion --help` or offered by `cerulion <TAB>`, and running it with any
arguments exits 2 with an error that says so, before the login gate.

| Command | Effect |
|---|---|
| `cerulion connect [ROBOT] [--eid HEX] [--addr IP:PORT]... [--topic TOPIC]... [--all] [--key-file PATH] [--schemas-dir DIR] [--relay-url URL] [--relay-disabled] [--network off]` | Dial a paired robot's wire plane and re-inject its topics into desk-local shared memory, so `topic echo` and `viz` see them as LOCAL topics. `ROBOT` is a 64-char-hex endpoint id or a name pinned in `~/.cerulion/robots.toml` (a `[robots]` table of `name = "<64-hex-eid>"` lines); `--eid` gives the id directly. `--key-file` is the desk device key, by default this machine's key `~/.cerulion/identity/device.key` (also named `~/.cerulion/desk.key`), which `cerulion login` creates. Data flows from the robot to the desk only: the `cerulion/wire/2` connection it opens has no path for writing a topic or sending teleop commands to the robot. `--topic` (repeatable) selects what to bring across; `--all` brings everything. Runs until Ctrl+C. It spawns the `cerulion-connectd` sibling binary (a separate binary because it links iroh), which it looks for beside `cerulion`. The release archive, which the installer and the apt package unpack, puts it there; it is not published to crates.io, so a CLI installed with `cargo install` has none. In a source checkout `cargo build -p cerulion_connectd` builds it, and `CERULION_CONNECTD_BIN` points at one that lives elsewhere. |
| `cerulion rcp [ROBOT] [--eid HEX] [--addr IP:PORT]... [--key-file PATH] [--relay-url URL] [--relay-disabled] [--network off]` | Serve a robot's `cerulion-rcpd` as a local stdio MCP server: stdin and stdout carry newline-delimited JSON-RPC and nothing else, so an MCP client can run `cerulion rcp <robot>` as a stdio server. It dials the robot's `cerulion/rcp/1` plane with this machine's device key; the robot's `cerulion-remoted` forwards each message to its local `cerulion-rcpd` and receipts tool calls under this desk's identity. The robot admits only a desk on its access list and checks every message: `resources/*`, `subscriptions/listen` and `tools/list` need the observe capability, `tools/call` needs the teleop capability and the operator role, and any desk on the access list may call the `estop` tool. That `estop` also engages the robot's ops e-stop, and while the ops e-stop is engaged every other tool call is refused (see `docs/rcp.md`). While `CERULION_NETWORK` or `--network` engages the kill-switch it is refused with exit 2 before it resolves the robot or spawns the helper, so nothing reaches the robot; either value is read with the run and query parse, so `OFF` or an unrecognized value refuses too. The robot's refusal, a revoked access, a session the robot ends or a stream that breaks (a reset, a lost connection, a cut-off frame, or a robot frame over the 16 MiB cap) exits 1 with the reason on stderr; it exits 0 only after stdin reaches EOF and the robot finishes the stream. `ROBOT` and `--key-file` resolve as for `connect`. It spawns `cerulion-connectd rcp`, found as for `connect`. |
| `cerulion login` | Sign in to a Cerulion account. Runs the RFC 8628 device-code flow: prints a short code and a verification URL to open on any device, then waits for you to authorize. It is headless-friendly, so it works over SSH. Use it any time to sign in, re-authenticate or switch accounts. Only commands that call the Cerulion account service (`account *`) or authenticate to remote robots (`connect`, `rcp <robot>`, `viz --robot`, `graph live`, `graph fires`, `topic echo --robot`, `topic hz --robot`, `topic info --robot`, `topic pub --robot`, `topic snapshot --robot`, `service call --robot`) require a signed-in machine: on one that has never signed in, those commands start this flow at a terminal and refuse with exit 7 naming the Cerulion account service anywhere else. Every other verb (`workspace`, `node`, `graph validate`, `graph run`, local `topic` and `service`, `schema`, `bag`, `trace`, `flashback`, local `viz`, `rcp --sim`, `rcp bench`, `doctor`, `clean`, `completions`, `telemetry`, `ros2`, `login`, `logout`) works offline with no sign-in. On a machine that has never signed in (and is not a claimed/paired robot), a real-clock `graph run` or `node run` without an explicit `network:` egress or ingress block degrades to local-only with one warning and never opens a network listener; explicit `network: ingress:` under paired access without saved robot pairings enters the login gate (and under explicit Open LAN access requires a prior login or robot pairing before startup); explicit `network: egress:`, non-dry-run `ros2 attach`, `graph run-gateway`, and `cerulion-netd` listening still require a prior login or robot pairing. |
| `cerulion logout` | Sign this machine out. Removes the session and refresh tokens from `~/.cerulion/auth.json` (the account id and the signed-in-before marker stay, the same record Cerulion Studio's "Sign out" writes), then revokes the session at the account service (`POST /v1/auth/revoke`). Every account and remote-robot command the login gate covers is then refused (exit 7, naming the Cerulion account service and that this machine is signed out) until the next `cerulion login`; at a terminal that command starts the sign-in instead. Local and offline commands keep working. STDOUT is one line, `signed_out: account=<id>`, or `not_signed_in` when no session was stored (exit 0, nothing changed). Exit 1 when `auth.json` could not be rewritten (nothing was signed out), or when the machine was signed out but the service did not confirm the revoke (offline, service error): the session then stays valid at the service until it expires. A cached device certificate is left; revoke the device with `cerulion account devices revoke`. |
| `cerulion account devices list` / `devices revoke <DEVICE_ID>` | List and revoke the desks enrolled on your account: self-service management of your own machines. Robot access management lives in Studio and the web account page, not the CLI. |

### `cerulion rcp --sim` / `rcp bench`

The [Cerulion harness](harness.md) on a simulated robot: its MCP tools, and the benchmark it was measured on.
Experimental. Neither form requires a Cerulion account sign-in, reaches a robot or calls a Cerulion service,
and neither is refused by the network kill switch: the first run downloads the simulator from
the benchmark's and the Python packages' own hosts, and `bench` calls your own model endpoint. Supported hosts:
macOS on Apple silicon, Linux on x86-64 or arm64; Linux also needs the CPU renderer `libosmesa6`.

| Command | Effect |
|---|---|
| `cerulion rcp --sim [--http ADDR] [--task NAME]` | Serve the harness's MCP tools with a simulated robot on this machine: over stdio, where stdout carries only MCP messages, or with `--http ADDR` over streamable HTTP at `http://ADDR/mcp`. Each MCP connection gets its own episode, which ends at the model's claim, at the episode's clock, when the client goes away or when no call arrives for the idle limit. `--task NAME` is the task an episode is set up for: `bowl-on-plate` (the default), `open-drawer` or `soup-in-basket`. The first run installs the simulator, the benchmark scenes and the episode server once, into the folder the harness runs from (below), with its progress on stderr; a later run checks the install and starts in seconds, and an install that stopped resumes. Ctrl+C, or a SIGTERM or SIGHUP sent to `cerulion`, stops the install and the programs it runs, and exits 130. `--sim` takes none of the robot flags (`ROBOT`, `--eid`, `--addr`, `--key-file`, `--relay-url`, `--relay-disabled`, `--network`), and `--http` and `--task` need `--sim`. It exits with the install's code when the install fails, else with the server's: 1 when it cannot start, 2 for a usage error. |
| `cerulion rcp bench --model MODEL [--base-url URL] [--key-env NAME] [--cell ID] [--out DIR]` | Run one benchmark cell (one LIBERO-PRO task at one start state) twice against your model: once through the benchmark's published three-tool interface, once through the harness's tools, with the same budget and the benchmark's own success check, and print the verdict of each. `--base-url` is any OpenAI-compatible chat completions endpoint that takes tool calls and images (default `OPENAI_BASE_URL`); the key is read from the variable `--key-env` names (default `OPENAI_API_KEY`) and sent only to that endpoint. `--cell` names a cell as the results package's `cells.csv` does (default: the harness's development cell). `--out` is the results folder (default: a new `cerulion-bench-<UTC time>` folder in the current directory). With a Claude model the setup with the harness keeps every earlier picture in the conversation up to the context limit, so the endpoint's prompt cache is read; every other model and setup replaces each picture beyond the newest 4 with a text ([Pictures](harness.md#pictures) names both modes and how to pick one). With no endpoint or no key it exits 2 before anything is installed or started. The first run installs as `--sim` does. Exit 0 when both episodes ran and were scored, 1 when one was not scored, 2 when it refused to start. |
| `cerulion rcp bench --verify` | Check every file of the harness's measured code against the provenance ledger that ties it to the manifests of the two measured code trees, and exit 0 only when both manifests have their snapshot ids and every file matches its ledger row. It installs nothing; it needs `python3` on the PATH or a finished install, and needs no account sign-in. `--verify` takes no other flag. |

The harness folder is found in this order: `CERULION_HARNESS_DIR` when it is set and not empty (a value that
names a missing folder, or a folder without the harness's `rcp.sh` and `install.sh`, is an error and the search
stops there); `harness/` beside the canonicalized `cerulion` binary; then `harness/` at the root of the Cerulion
source checkout the binary sits in, the nearest folder above it that holds `crates/cerulion_cli/Cargo.toml`, so a
`cerulion` built in a checkout (`cargo run`, `target/debug/cerulion`) finds that checkout's harness. The current
directory is never searched. `CERULION_HARNESS_DIR` is taken as given, and the last two places are never taken
from a folder that every user can write to, such as `/tmp`: the search for a checkout stops at the first one. Every release package installs the harness
beside the `cerulion` binary (the install script's directory, `/usr/bin/harness` from the Debian package, the
Homebrew keg's `bin`), so a release's `cerulion` finds it with no setting, and `CERULION_HARNESS_DIR` runs another
harness folder in its place, such as a checkout's. A `cerulion` installed with `cargo install` has no harness beside it: clone this repository at the tag of its version (`git clone --depth 1 --branch v<version> https://github.com/cerulion-inc/cerulion`, with the version `cerulion --version` prints) and set `CERULION_HARNESS_DIR` to the clone's `harness/` folder, or, for one installed from a checkout (`cargo install --path`), to that checkout's `harness/`. With none found
it exits 1 and the error names where it looked. Both forms run the folder's `rcp.sh` under `bash` with the
terminal attached and exit with its code. The folder beside the binary is never written, however it is found:
the first run copies it once to `harness/<version>` under the Cerulion config directory and installs and runs
there, one copy per version. Any other folder runs in place, and is copied the same way only when the user cannot
write to it.
A robot pinned under the name `bench` is reached with `cerulion rcp --eid HEX`, because `cerulion rcp bench` is
this verb.

### `cerulion fleet test` (experimental)

On Unix with Python 3, run a trusted test command for each required version 2
case. Use independent, isolated CI fixtures only. Do not target hardware.
The CLI includes the collector and preserves the test's existing Python
search paths and ROS middleware. No separate helper installation is required.

```sh
cerulion fleet test --run-id "$RUN_ID" --build-id "$BUILD_ID" \
    -- python3 -m pytest -q test_cell.py
```

The command above supports coverage checks with a CI-supplied build ID.
It does **not** save the manifest needed by `fleet verify`, Studio release
checks or `fleet diff`. For a release, use `--inputs` on the CI runner.
Keep the external build SHA256 as an explicit declared file alongside
the public inputs and use a pinned runtime identity. See the
[CI handoff recipe](../tools/fleet/README.md#release-handoff-from-ci).

```sh
cerulion fleet test --inputs inputs.json --runtime-id "$RUNTIME_ID" \
    -- python3 -m pytest -q test_cell.py
```

Use a nonempty JSON array such as `["test_cell.py", "fixtures/policy.txt"]`.
Name each regular source or fixture file once, relative to the list. Do not
include secrets, hidden paths, links, directories, globs or parent traversal.
The runner neither scans the workspace nor executes entries from the list.
It hashes the inventory bytes, file names and contents, runtime ID, exact
test arguments and embedded collector with SHA256. It prints the build and
run IDs. With `--inputs`, omit `--run-id` to generate one on a fresh run
or load the saved one on `--resume`. Keep the same mode when resuming.

Run `cerulion fleet collector-id` on the **same CLI build** used for testing.
It prints a JSON object with the `collector` SHA256 from the embedded Python
source. Compare it to `command.json` for a local `--inputs` run. This is
neither the executable hash nor proof of the origin of a saved run.

To pin an approved source tree before a run, use `fleet fingerprint` with
the same public input list, inventory, runtime ID and literal test arguments:

```sh
cerulion fleet fingerprint --inputs inputs.json --runtime-id "$RUNTIME_ID" \
    -- python3 -m pytest -q test_cell.py
```

On Unix with Python 3, this prints JSON containing `build_id` and `manifest`
(the contents expected in `command.json`). It never runs the test or opens an
existing qualification. Compare both fields against the later run in CI.
Pin the result independently, using a trusted checkout and the same CLI.
The fingerprint hashes inventory bytes without checking the inventory's
meaning. It cannot establish runtime identity, test success or approval.

Keep the declared inputs immutable during testing. The runner checks them
again before publishing. It cannot attest to the runtime or detect a change
in an undeclared dependency. Derive the external CI digest from the full
tested dependency set before adding it to the local manifest.

With `--inputs`, even a change to the file status timestamp (`ctime`) during
testing blocks publication, including when the content hashes still match.
On a fresh host bind mount, metadata can change after files appear. Stage
stable copies of the inventory, input list and declared files on the CI
runner's local filesystem before qualification. Run the tests against those
copies. If the runner reports metadata drift, inspect the inputs and start
a fresh run in a new output directory.

Pass the executable and arguments after `--`. The runner never reads a
command from the workspace. Each invocation gets `FLEET_UNIT`, `FLEET_MODEL`
and `FLEET_FIRMWARE` to select its fixture. After checking delivery, record
one observation from the test itself:

```python
from cerulion_fleet import record

record(unit=device.serial, model=device.model, firmware=device.version,
       status="pass", commands=len(trace.requests))
```

Do not copy the requested identity into the observation. For a withdrawal,
verify the exact refusal and record `refuse` with zero commands. A nonzero
process exit or missing observation leaves the case unverified.

Cases run one at a time by default. For independent, isolated simulated CI
stations, pass `--jobs N` before `--` to run up to N different units at once
(1 to 32). Cases for the same unit always run in inventory order, one at a
time. The test must isolate its own ROS traffic, files and other resources.
The runner does not change ROS domains or middleware.

If `ROS_LOG_DIR` is unset or empty, the runner creates a separate `ros-logs`
directory inside each attempt and passes its absolute path to the command.
This keeps concurrent ROS launches from sharing a `latest` link. If you
set `ROS_LOG_DIR` yourself, choose a path outside `--out`. The runner rejects
paths inside the snapshot before starting a test so that operator logs cannot
be mistaken for unresolved attempts on resume. Your test must then
isolate logs for each concurrent launch.

Each case has a deadline of 300 seconds. Set `--timeout-seconds N` before `--`
to choose a whole number from 1 to 86400. Keep child processes in the test's
process group. On timeout the runner sends SIGTERM to that group, then
SIGKILL after a short grace period. It logs the timeout and records exit 124
and an unverified case even if the test wrote a passing result.

The defaults are `--inventory fleet.json` and `--out qualification`, relative
to the working directory. Fresh runs require a new directory. The runner
saves `fleet.json`, `fleet-run.json`, `fleet-results.json` and per-job logs.
Keep the entire directory. The runner saves each job's `receipt.json` before
reusing its slot. Each invocation appends new receipts in inventory order,
regardless of finish order. Pending successes in the public snapshot are
`unverified`. After checking a private copy and rechecking declared inputs,
the runner atomically replaces `fleet-results.json` with the checked results.
An abrupt stop can leave the aggregate incomplete.
The runner checks the whole inventory even if you select a subset with repeated
`--unit NAME` flags. Only complete coverage exits 0.

* If the only gaps are cases that never started, repeat the original command
  with `--resume` before `--` and without `--unit`. The inventory bytes, run ID,
  build ID and test command must match. Verified cases do not run again.
* A failed or unverified case stops further tests on that unit. Independent
  units continue. Failed, unverified and unresolved attempts block resume.
  An interruption also blocks resume, even during the final check.
  Inspect the job's `test.log`, correct the problem and start a fresh run
  with a new run ID and output directory.

### `cerulion fleet check` (experimental)

Check the qualification results for one run and build offline:

```sh
cerulion fleet check --inventory fleet.json --evidence fleet-results.json \
    --run-id "$RUN_ID" --build-id "$BUILD_ID" --json
```

Keep the reviewed inventory in version control, independent of driver profiles.
Have a trusted runner assign a fresh run ID before launch and compute the build
ID from all tested inputs. Supply those IDs independently of the receipts.
Use read-only snapshots. The runner must authenticate them and check each
job's delivered report and exact outcome before assigning a status.

The checker refuses a sibling `.in-progress` marker beside either file,
including a broken link. Check the original job logs and reconcile unfinished
attempts before acting on an unverified result or a missing receipt in a copy.

Use the same integer `version` in the inventory and evidence. The report
uses that version. The checker never upgrades a snapshot.

* **Version 1 is model-only.** Each case covers a unique combination of
  `model` and `firmware`. It cannot establish which physical units were tested.
  Do not include `unit` or `observed_unit`.
* **Version 2 checks individual units.** Each inventory entry, receipt and
  output check also requires `unit`. Each receipt must include `observed_unit`.
  The combination of `unit`, `model` and `firmware` identifies a case. One
  unit can have separate cases for different firmware versions.

For example, if `west` and `east` share a model and firmware, a passing job
for `east` still leaves `west` missing. If a job for `west` observes `east`,
check the runner's unit selection and rerun the case for `west`. Do not
relabel the receipt. Only an `unverified` job can have a null observation,
and it never establishes coverage.

Both files are JSON objects. Except for the optional decision fields below,
all fields for the selected version are required.
The checker rejects extra fields and duplicate keys. Identifiers,
including firmware, are strings of 1 to 128 ASCII letters, digits, dots,
underscores or hyphens. A build ID is a SHA256 digest in 64 lowercase hex digits.

* The inventory has a nonempty `pairs` array. Each object names a unique
  case and sets `expect` to `pass` or `refuse`.
* Evidence has a `receipts` array of qualification jobs. Each object contains
  a unique `job`, `run_id`, `build_id`, `model`, `firmware`, `observed_model`,
  `observed_firmware`, `status` and `commands`, plus the unit fields for
  version 2. Keep fault injections separate.

The `commands` key is required. Use an unsigned integer for `pass`, `refuse`
and `fail`. The collector writes JSON `null` for `unverified`: the number
of commands is unknown. Older unverified records can contain an integer,
including zero. Ignore that count. A lost response can follow an executed
command. Reconcile the endpoint trace before considering a fresh attempt,
even when a separate failure or an identity mismatch takes precedence.
Only a verified refusal establishes that the fixture reported no commands.

For a v2 `pass` case, set `expected_decisions` in the reviewed inventory to
require an ordered list of public decision labels. A passing v2 receipt
can record `decisions` even without a reference. Both lists use 1 to 64 labels
matching `[A-Za-z0-9_][A-Za-z0-9_.-]{0,63}`. A required list must match
exactly. Missing, extra or changed labels fail that job and report the
one-based positions. For example, `["ok", "review"]` does not match
`["review", "ok"]`. Neither field applies to a refusal.

Keep the approved list outside editable test expectations. Do not generate
it from the run being checked. Match the sample order and independently
verify the sample inputs. This check cannot detect substituted inputs that
produce the same decisions. Older readers reject the new fields.

Every case needs at least one receipt. All jobs must match the run, build and
observed identity. A supported pair requires `pass` with at least one command.
A withdrawn pair requires `refuse` with zero commands. A verified refusal
confirms withdrawal. It does not indicate support. A `fail` or `unverified`
job blocks coverage even when another job passes.

Omit `--json` for a human report. JSON includes `version`, `ok`, `run_id`,
`build_id`, `checks` in inventory order and global `errors` such as unknown
pairs or repeated jobs. Each check reports the case identity, expectation,
`reason` and a `state` of `verified`, `missing`, `unverified` or `failed`.
It does not repeat the decision lists.
Exit 0 means every check verified with no errors. Exit 1 means incomplete or
invalid evidence. Unreadable or malformed inputs produce a diagnostic on stderr.

The result describes the named snapshot only. It does not establish the current
workspace state or authorize motion. The checker never runs workspace commands,
contacts a robot, signs in or sends telemetry.

### `cerulion fleet prepare` (experimental)

On Linux or macOS, prepare one closed run for **project review**:

```sh
cerulion fleet prepare --plan protected/proposal --source finished/proposal --output review/proposal
```

Before launching, save the output of `fleet fingerprint` on the approved
tree as `fingerprint.json` in a new protected plan directory. Use identical
inventory, inputs, runtime, collector and test command for collection.
Choose a fresh run ID in CI and pass it to `fleet test --run-id` with
`--inputs`. In the same plan, provide `expected.json` in the CI requirements
format under `fleet verify` below, **omitting** `files`, `inventory_sha256`, `build_id` and each
case's `job`. Keep the run ID, report mappings and independently approved
cases. Never derive these from the run under review.

The trusted fixture records two JSON objects under `events/` in that plan:

- `<job>.start`: `run_id`, `job`, `unit`, `model`, `firmware`, `start`.
- `<job>.end`: `run_id`, `job`, `end`, `exit`.

Use the same increasing integer clock per job. Require a zero process exit
and exactly one pair per approved target. Protect these events against writes
from tested code. The source needs `inputs/`, `inventory.json`,
`qualification/` and `reports/`, as in `fleet verify --release`. Keep only
approved fields in vendor reports.
Freeze both trees and use a separate, private CI output parent.

On success the new output contains `release/` without logs and a separate
`ci.json` for the project gate. Exit 2 means preparation failed. Existing
outputs are never replaced. CI must authenticate the plan, check application
semantics and endpoint traces, and explicitly approve the resulting record
before sealing. Only the release directory belongs in the public export.

### `cerulion fleet seal` (experimental)

On Linux or macOS, run this **in trusted producer CI before transport**:

```sh
cerulion fleet seal --exports staged/runs --approvals protected/passed \
    --output protected/register.json
```

Use a closed public export per stage in `staged/runs/{reference,proposal,rollback,restored}`.
Each must satisfy [release verification](#cerulion-fleet-verify-experimental).
Separately, the trusted project gate writes exactly four files in
`protected/passed`: `reference.json`, `proposal.json`, `rollback.json`,
`restored.json`. Each is one independently approved record:

| Field | Required value |
| --- | --- |
| `version` | 1 |
| `stage` | Filename stem, matching the approved stage |
| `ordinal` | Unsigned integer assigned in execution order, strictly increasing |
| `project_passed` | Boolean true, only after independent application and trace checks |
| `requirements` | The complete, independent `fleet verify` CI requirements object, including job assignments |

Protect and authenticate the **whole record** for this order. Supply it from
the trusted CI job, never from delivered materials. The CLI cannot infer
application approval, detect replay of an entire old order and its approvals,
or authenticate the producer. Keep inputs immutable and the output directory
private. The command checks every release, unique runs and jobs, and matching
builds and input lists for rollback/reference and restored/proposal. It creates
one new register outside both directories without replacement. The register
includes expected public fields; keep it separate from exports. Exit 0 on
success, 2 on refusal. This neither starts tests nor authorizes deployment.
Use `fleet receive` with both active paths to check the staged application.

Tree digests use the same tagged encoding in the CLI and the Python
producer. Older experimental register digests are incompatible. Regenerate
the register in trusted producer CI from the original approved exports,
never from the delivery.

### `cerulion fleet receive` (experimental)

On Unix, check an immutable delivery of completed, passing CI releases. Each
stage is one `fleet verify --release` directory. Use a producer register
from independent trusted storage, never one generated from received files.

```sh
cerulion fleet receive --delivery delivery --register trusted/register.json --json
cerulion fleet receive --delivery delivery --register trusted/register.json --vault originals --json
```

Start without a vault. A valid release under the wrong name is held even
if its build matches. A verified `delivered_stage` identifies its source.
For mismatched public report fields, follow the report path relative to the
received stage. If both values are lists, the first eight differing positions
are numbered from 1. The report contents stay out of the handoff.
To review a recovery, point to separate original exports by stage. Only
failed stages can select originals. The command never moves files or runs
tests. Keep `delivery_ok` (original shipment) distinct from `selection_ok`
(exact set chosen). Exit 0 means the selection verified, even if the
shipment remains held. Exit 1 means hold; 2 means invalid or unreadable
evidence, including incomplete qualifications. Inspect the original CI
records before trying again. Require a fresh check at the point of use.

[Prepare the register](../tools/fleet/README.md#receiving-multiple-releases)
in trusted CI. The checker enforces the supplied order, run and job pins,
declared build relationships and file hashes. It does not authenticate
the register, infer execution order from clocks, establish application
correctness, inspect a live workspace or authorize deployment.

To check a maintenance cycle, supply **both** active paths instead of a
vault. Use a separate immutable staging directory containing only
`inputs.json` and the declared application files. Keep the staged inventory
and trusted register outside that directory and outside the delivery.

```sh
cerulion fleet receive --delivery delivery --register trusted/register.json \
  --active-inputs app --active-inventory approved.json --json
```

The register must list exactly `reference`, `proposal`, `rollback` and
`restored` in order. Require `same_build_as` on the last two stages only:
`reference` for rollback and `proposal` for restoration. Supply the original
approved reference and three new runs. Each stage must pass independently.
The checker also compares the input lists byte for byte for each build pair.
A stale or incomplete active copy exits 2. For changed file contents, the
diagnostic states whether the file matches the verified reference and
rollback at the same path. A matching previous inventory is also identified.
This identifies matching bytes only, not the cause or the state of other
files. A held delivery has no cycle summary.

On success, `cycle` compares the proposal with the rollback. It lists
changed declared inputs and added, removed and retained unit/model/firmware
profiles. A firmware change removes one profile and adds another.
For retained profiles, the comparison uses the decision labels approved for
those two runs. Matching builds can have different labels in their CI records.
`changed_decisions` lists differing positions starting at 1, including
length changes. `unscored` lists profiles without comparable decision labels.
Omit `--json` to save the successful cycle as a Markdown attachment. It
includes the stage runs and builds, the fallback profiles, and a table of
decision changes. Preserve the exit code and keep errors separate. Never
use a previous attachment to approve a new delivery.

Position comparisons require the same sample order and meaning. Verify
physical identity, measurements and application behavior in the project
gate. The record covers those staged files, not a running installation.

### `cerulion fleet verify` (experimental)

For a release handoff on Unix use a separate, trusted CI record:

```sh
cerulion fleet verify --release release --requirements trusted/ci.json --json
```

The release directory must contain exactly `inventory.json` (the order used
for this release), `qualification/` (the complete local v2 run), `inputs/`
(`inputs.json` and only its declared files, retaining relative paths) and
`reports/` (one `<job>.json` per job). Put CI metadata elsewhere. Select
requirements from outside the release. Directory separation is not proof
of authenticity. Use immutable evidence and independently trusted CI storage.

This mode always checks both inventories. Do not combine it with individual
path flags other than `--requirements`. JSON also includes `run_id` and
`build_id` of the inspected snapshot, including on a blocked report. A
different release inventory blocks before evaluating per-unit observations;
`checks` is then empty. A passing report only verifies the supplied evidence.
It does not check a live workspace or authorize deployment.

On Unix, reconcile one immutable version 2 `fleet test --inputs` directory
with its public JSON reports and a separate, trusted CI record:

```sh
cerulion fleet verify --qualification qualification --inputs inputs.json \
  --requirements ci.json --reports reports --json
```

When a release includes a second inventory outside the qualification folder,
also pass `--inventory inventory.json`. Both copies must match the independent
CI digest byte for byte. On a release digest mismatch, a readable v2 inventory
can identify up to eight missing approved unit, model and firmware targets.
Matching targets alone do not prove the inventory is intact.
Without this flag only the qualification inventory
is checked. Verification does not cover unlisted release metadata.

Use the archived input list and its declared public files. Put only the
`<job>.json` reports in `reports`. Omit `--reports` if each report is in its
own job directory. Keep logs in the collector's normal locations. Use
regular files without links. Do not resume or change the run during verification.

Keep `ci.json` outside the qualification and report directories and outside
the release. Replace the placeholders below with
the trusted runner's values. Pin the approved inventory bytes and each
declared input with lowercase SHA256. Use the run and build IDs recorded
by trusted CI at collection, including the build's command, collector and
runtime identity. Retain the collector's `FLEET_JOB` assignment for each
case independently at launch. Never infer the pins or expected observations
from the evidence under review.

```json
{
  "version": 1,
  "run_id": "<run>",
  "build_id": "<build>",
  "inventory_sha256": "<inventory digest>",
  "files": {"test_cell.py": "<file digest>"},
  "session_field": "session",
  "unit_field": "serial",
  "model_field": "family",
  "firmware_field": "revision",
  "decisions_field": "labels",
  "cases": [{
    "unit": "west", "model": "arm", "firmware": "1",
    "job": "<32 lowercase hex digits>", "commands": 2,
    "fields": {"station": "left", "samples": [-1, 1]}
  }]
}
```

* Include exactly one case per inventory triple. Pin its command count and a
  nonempty set of additional public report fields. Map distinct top-level
  keys for the job session and observed identity. All selected names match
  `[A-Za-z_][A-Za-z0-9_.-]{0,63}`. Use `decisions_field` for ordered labels
  pinned by `expected_decisions` in the inventory. For a passing case without
  an inventory reference, name the report field in `decisions_field` and
  pin its labels independently in the case's `fields`, for example
  `"labels": ["hold"]`. Both pins must agree when supplied. Omit the
  mapping when no labels are recorded.
* Use JSON strings, booleans, null, signed or unsigned 64-bit integers,
  arrays and objects. Decimal numbers, duplicate keys and extra job records
  are invalid. Array order and types matter. Unselected vendor keys are
  parsed but their values are not compared.
* Verification checks the build identity, declared bytes, inventory, each
  request, zero process exit, result, both receipts and the vendor report.
  It rejects unresolved or repeated attempts. It never executes archived
  code, reads logs, signs in or sends telemetry. CI still authenticates the
  artifacts and checks application rules and undeclared dependencies.

Omit `--json` for text. JSON version 1 returns `ok`, global `errors` and
inventory-ordered `checks` with unit, model, firmware and `mismatches` naming
files or public fields, without observation values. Exit 0 means verified.
Exit 1 means blocked with a report. Exit 2 means invalid or unreadable
inputs, with a diagnostic on stderr and no verdict. On a mismatch inspect
the named evidence and correct the source before a fresh run.

### `cerulion fleet diff` (experimental)

Compare two saved version 2 `fleet test --inputs` directories on Unix.
Choose a baseline that verified every case. The runs must have distinct run
IDs, even when their build IDs match. Copying a directory preserves its run ID.

```sh
cerulion fleet diff --baseline last-good --candidate qualification --json
```

Keep both directories immutable. The command reads only `fleet-run.json`,
`command.json`, `fleet.json` and `fleet-results.json` in each directory. It
checks the saved build digest, exact inventory bytes and receipt identities,
then applies the same rules as `fleet check`. It never opens the listed source
paths, runs tests or executes a saved command.

Omit `--json` for text. JSON version 1 includes `baseline` and `candidate`
with `run_id`, `build_id` and `ok`, plus these lists of differences:

* `files`: each declared `path` and its `change` (`added`, `removed` or
  `modified`), sorted by path.
* `changed`: names of other inputs whose digests differ: `inventory`,
  `runtime`, `command` or `collector`.
* `cases`: only changed states, keyed by `unit`, `model` and `firmware`.
  `before` and `after` distinguish `verified` (passed with commands) from
  `verified_refusal` (refused without commands). `absent` means the
  inventory omitted the case. `missing` means it required the case but had
  no receipt. A recorded failure counts even if the test process exited 0.
* Optional `decision_changes`: ordered public labels reported by cases
  verified as passing on both sides, keyed by unit, model and firmware.
  These can change even if `cases` is empty. A row has `before` and `after`
  arrays; an empty side means that side did not record labels. An empty list
  of rows means no differences among the recorded sequences. An omitted
  list means no matching passing cases recorded labels on either side.
  Unreported behavior is unknown. See the [JSON adapter](../tools/fleet/README.md#adapt-a-test-that-writes-a-json-report)
  for `run_json_test` and opt-in recording on v2 receipts.

Exit 0 means the saved candidate verified. Exit 1 includes a report for a
blocked candidate. Exit 2 gives a diagnostic without a report for an invalid
comparison, including an unresolved `.in-progress` marker, linked files,
inconsistent identities or a blocked baseline. Runs using an external
`--build-id` lack the required input manifest.

On a fresh mount, the same file names and bytes can have new timestamps,
permissions or owners. These metadata changes alone do not appear in
`files`. An absolute mount path in the test arguments can change `command`
even when the source bytes match. Rebuilt artifacts can also contain changed
paths or timestamps in their bytes and appear as modified.

Differences describe saved evidence only. They do not establish a cause,
authenticate artifacts, verify current edits or authorize deployment.

#### Hand off a recovery

After a rejected candidate, add a third saved run to check whether it
verified the exact baseline build:

```sh
cerulion fleet diff --baseline last-good --candidate rejected --recovery recovered
```

The report shows the expected unit, model and firmware for each case and
the observations and command counts reported in all three runs. A zero
count is a receipt claim, not proof that a device stayed still. Check
independent device traces for actual activity.

With `--json`, the usual comparison still describes the candidate. The
additional `recovery` object includes its run and build IDs, `ok` for its
own checks, `matches_baseline` for exact build equality, and `restored`
for both plus matching recorded decisions. A missing or changed sequence
blocks restoration even on an identical build. Its `files`, `changed` and
optional `decision_changes` compare recovery to baseline. Its
`cases` cover all three inventories. Each case has a `baseline`,
`candidate` and `recovery` entry with the expectation, state and receipt.
A null entry means absent from that inventory. A null receipt means
missing evidence. An unverified receipt has null `reported_commands`.

In this mode exit 0 requires `restored`. Exit 1 reports a different build,
decision mismatch or blocked recovery. Exit 2 produces no comparison for invalid inputs,
including a passing candidate, repeated run or job IDs, or more than one
receipt per case in a run. Distinct IDs distinguish the saved attempts;
they do not prove when tests ran or authorize a release.

### `cerulion doctor`

`cerulion doctor [--json] [--local] [--check ID]... [--udp-target HOST:PORT]... [--timeout-ms MS]` checks this host for problems that slow or stop Cerulion. Each check reads one fact about the machine and reports `pass`, `info` (a fact with no judgement), `warn` (Cerulion works, slower or less reliably in the way the line says), `fail` (a Cerulion feature does not work here as the machine is) or `skip` (the check does not apply on this platform, or was not run on request). Every `warn` and `fail` prints why it matters and the exact command or edit that fixes it. No check needs root, and none writes a file or changes a sysctl or a network setting; `limits.open-files` raises the verb's own soft open-file limit the way `graph run` does, so it reads the limit a graph gets. The verb runs on a machine that has never signed in: the login gate does not run before it. Like every command it sends one usage event when telemetry is on and the network kill switch is not engaged; no finding is in it.

| Flag | Effect |
|---|---|
| `--json` | Print the report as one JSON object on stdout instead of the table. |
| `--local` | Skip the checks that use the network, `net.mdns` and `net.udp`. `CERULION_NETWORK=off` does the same. |
| `--udp-target HOST:PORT` | A QUIC endpoint for `net.udp` to probe, beside the `quic/` and `udp/...?rel=1` connect locators of the workspace's graphs; repeatable. A value without a port from 1 to 65535, or an IPv6 address without brackets (`[ADDR]:PORT`), is a usage error. Ignored when `net.udp` does not run. |
| `--check ID` | Run only this check; repeatable. An unknown id is a usage error (exit 2). |
| `--timeout-ms MS` | How long to wait for the checks, which run at the same time. A check that has not answered by then is reported as `warn` and nothing it would have read is shown. Default 4000: twice the bounded scan the stale-node check makes. |

Exit 0 when no check failed (warnings included), 1 when any check failed, 2 for a usage error.

The JSON object carries `report_version` (1; it changes only when a field is removed or changes meaning), `cerulion_version`, `os`, `arch`, `timeout_ms`, `exit_code`, `counts` (one number per status) and `checks`, one entry per check in the order below: `id`, `status`, `summary`, `why`, `fix` (a string for every `warn` and `fail`, else `null`), `network`, `elapsed_ms` (`null` for a check that did not answer) and `readings`, the named values the check read. A check id is never reused for another meaning.

| Check | Reads | Fails or warns when |
|---|---|---|
| `limits.open-files` | The open-file limit after the raise `graph run` makes, and each workspace graph's ports | Fails when `graph run` would refuse a workspace graph at that limit; the fix is the refusal's own remedy |
| `shm.dev-shm` | Linux: `/dev/shm` size, free space and mount flags | Fails when it is missing or read-only; warns when one scheduler-trace ring no longer fits |
| `shm.stale-nodes` | The iceoryx2 node registry, every lockable resim namespace slot (dead nodes and leftover shared-memory segments, skipping slots held by a running resim), and on macOS the `/tmp/*.shm_state` files, read the way `cerulion clean --report-only` reads them | Warns when dead processes left nodes, leftover resim slot segments, or state files (the fix is `cerulion clean`), or when the registry, resim slots, or the state-file scan could not be read in full |
| `iceoryx2.cwd-config` | `config/iceoryx2.toml` in the current directory against the user and system iceoryx2 config | Warns when a process started here uses another shared-memory root or prefix than one started elsewhere |
| `disk.recordings` | The filesystem under the first of `./recordings` (where `graph run --record` writes) and `<workspace>/recordings` (where flashback captures go) that exists, else the current directory (where `bag record` writes and `graph run --record` would create `recordings/`); `CERULION_FLASHBACK_DIR` is not read | For a recordings directory, fails when it is read-only, not writable or full; for the current directory, warns instead. Warns when it is tmpfs |
| `account.login` | The local sign-in state, with no network | Reports `info` when this machine never signed in or signed out (local commands work offline); fails when the sign-in file cannot be read or parsed, or no config directory resolves |
| `cpu.governor` | Linux: each CPU cluster's frequency governor, its clock now, the limits in force (`scaling_min_freq` and `scaling_max_freq`, which a power mode or a thermal limit narrows inside the hardware range) beside the hardware range, what holds a clock floor up, and the latency cluster (the cluster whose floor holds the highest clock); on a Jetson, also the nvpmodel power mode from `/var/lib/nvpmodel/status` and the modes `/etc/nvpmodel.conf` defines | Warns when the selected power mode is one `/etc/nvpmodel.conf` does not define (an L4T upgrade rewrites that file), so the next boot does not apply it; otherwise `info`. Cerulion changes no governor and no clock |
| `clock.sync` | Linux and macOS: the kernel's clock discipline state (`ntp_adjtime`, a read that changes nothing), with its error bound and last offset | Warns when the kernel marks the clock unsynchronised |
| `net.mtu` | Linux: the MTU of each IP interface (Ethernet, PPP, raw-IP LTE and 5G modems, IP tunnels, WireGuard, TUN) that is up and not a loopback | Warns when an interface is below 1228 bytes: a QUIC datagram carries at least 1200 bytes plus the UDP and IPv4 headers |
| `gpu.cuda` | Linux: the NVIDIA driver version, `/dev/nvidia<N>` devices, Jetson release, CUDA toolkit version and whether the loader cache names `libcuda.so.1`, from files only | Warns when this host has an NVIDIA device node or is a Jetson and `/etc/ld.so.cache` does not name `libcuda.so.1`; otherwise `info` |
| `ros.distro` | `ROS_DISTRO`, `ROS_VERSION` and `AMENT_PREFIX_PATH` | Never: `info` when a ROS 2 distribution is sourced, `skip` when none is (a ROS 1 shell, `ROS_VERSION=1`, counts as none) |
| `ros.rmw` | Whether `librmw_cerulion.so` is where `cerulion ros2 run` looks (`CERULION_LIB_DIR`, else `/usr/lib/cerulion/rmw/humble` under `ROS_DISTRO=humble` unless a Humble-built library sits beside `cerulion`, else beside `cerulion`), whether its baked distro matches `ROS_DISTRO`, and `RMW_IMPLEMENTATION` | Fails when a ROS 2 environment is sourced and the library is missing, built for a different ROS 2 distro, or its directory cannot be resolved (the fix is the one `ros2 run` prints, naming `cerulion-rmw-humble` on Humble); warns or informs otherwise. Not applicable on macOS |
| `account.certificates` | `device.cert` in the Cerulion config directory: its validity window and whether it attests this machine's device key (no network, no signature or chain check) | Fails when it is expired, unusable, or issued for another device key, or when this machine's device key cannot be read or `device.key` and `desk.key` disagree; warns when it is not valid yet; `skip` when there is none |
| `daemon.netd` | The `cerulion-netd` control socket, with one `status` request that registers nothing; no daemon is started, and the connection restarts a desk daemon's idle grace | Warns when the socket cannot be reached or the daemon does not answer its status; `info` when it is not running |
| `daemon.remoted` | `cerulion-remoted` beside `cerulion`, and on Linux whether one runs | Never: `info` only |
| `net.mdns` (network) | An mDNS browse of `_cerulion._tcp` for one second, the browse `topic list` makes | Warns when the browse cannot start or its responder stops mid-window; `info` with the machines that answered otherwise. A network that drops multicast, or a host whose mDNS socket could not bind, also shows no machine. Each name a peer sent shows with its control characters replaced by U+FFFD, and two names that differ only there still count as two |
| `net.udp` (network) | One 1200-byte QUIC datagram with a reserved version to each `quic/` and `udp/...?rel=1` connect locator of the workspace's graphs and each `--udp-target`, at the same time; a QUIC endpoint answers it with Version Negotiation, with no handshake and no certificate | Warns for an endpoint whose first resolved address, the one a dial connects to, does not answer within one second, refuses (nothing listens), cannot be sent to, cannot be resolved, or is unfinished within the check's fixed three seconds; `skip` when no endpoint is named, so it never probes a host you did not name. An endpoint or an error text shows with its control characters replaced by U+FFFD |
| `net.tcp-slow-start` | Linux: `net.ipv4.tcp_slow_start_after_idle`, read the way the `graph run` warning reads it | Warns when it is nonzero (the Linux default): an idle `tcp/` link's congestion window decays toward its initial size. The fix is the one `graph run` prints |

### Other

For a single-worker Flashback capture, `bag play --resim all --verify` reports
an unverified final step when the bag carries only its boundary and no evidence
of completion. See [Flashback coverage](flashback.md#what-a-capture-says-about-itself).

| Command | Effect |
|---|---|
| `cerulion bag play <BAG> [-r\|--rate N] [--loop] [--topics TOPIC]... [-s\|--start-offset S] [-u\|--duration D]` | **Playback.** Republish a bag's recorded frames onto local shared memory, wall-paced from the bag's own log times. Every frame goes back out BYTE-VERBATIM, its wire header's `sequence` and `timestamp_ns` intact, under its recorded topic name, in the order the recorder saw them. Nothing is re-executed and no node is loaded: to anything attached to local shared memory this is indistinguishable from a robot publishing, which is what makes it the way to develop a consumer against yesterday's data. Its frames reach every consumer of those topics on this machine. While `cerulion-netd` exports one of those topics for another run, every machine netd serves receives that topic's frames too, and under `CERULION_LAN_ACCESS=open` netd also serves any live topic a peer demands by name; `cerulion-remoted` streams any topic a paired desk with observe access demands; a `cerulion graph run` with an enabled `network:` block runs its own gateway, which serves the topics its `egress:` marks `external: true`, and a `cerulion graph run`, `cerulion node run` or `cerulion ros2 attach` that cannot use `cerulion-netd` runs its own permissive gateway, which serves any live topic a peer demands by name. `--rate` scales the pacing (default 1.0), `--loop` restarts at the end, `--topics` (repeatable) plays a subset, and `--start-offset` / `--duration` bound the span: skip the first S seconds of BAG TIME, and stop after D seconds of it (fractional accepted for both). A topic whose publisher slot is already held by a live producer is refused BY NAME and skipped; the rest still play. If playback publishes 0 frames across all selected topics and rejects at least one frame (for example a topic recorded with placeholder schema hash 0), it prints the summary, prints an error naming each rejected topic and why, and exits 1; if at least one frame is published, it exits 0 and prints a warning naming any topic that played 0 frames and rejected at least one. Add `--resim` to re-execute instead of republish; see `cerulion bag play <BAG> --resim all` below. |
| `cerulion bag record [TOPIC...] [-a\|--all] [-e\|--regex PATTERN] [-x\|--exclude PATTERN]... [-o\|--out PATH] [--duration SECS] [--schema-wait-ms MS] [--run[=RUN]] [--compression none\|zstd]` | **Record.** Tap live topics into a standard MCAP bag, the `ros2 bag record` shape, driving Cerulion's production recorder. `--compression` selects `none` (default) or deterministic single-threaded `zstd` chunk compression. Name topics positionally, take everything with `--all` (topics that appear later are added while it records; `CERULION_RECORD_DISCOVERY=off` turns that off), or select with `--regex` and prune with `--exclude` (repeatable). `-o` defaults to `recording.mcap`; `--duration` stops after N seconds (omit to record until Ctrl+C). **Local payload capture:** this taps THIS machine's shared memory, recording a robot's topics means running this verb ON the robot and copying the file afterwards. Schema resolution may query network peers within its configured budget; `CERULION_RECORD_SCHEMA_DEMAND_MS=0` disables those networked schema lookups. A named topic that is not live here is refused by name. `--schema-wait-ms` (default 2000) is how long each topic's first valid frame is waited for before the bag is created, so its channel can carry the real wire schema hash; frames seen during the wait are recorded, not dropped, except that once a topic has staged 4 MiB of headerless data, further headerless frames are dropped and counted as lost. A topic without a valid wire header when the window ends has its channel registration deferred until its first valid frame arrives, and is then registered with its real wire schema hash and resolved name. If no valid wire header arrives before a normal stop, finalize registers a hash-0 placeholder channel, whereas a recording whose recorder was killed (SIGKILL) does not list topics that never received a valid frame. `--run` ATTACHES to a live `cerulion graph run`, so the bag describes a RUN, carrying its effective graph, env snapshot, host and run identity, and recording the topics the run declares rather than everything live on the machine. Pass it bare when one run is live; **`--run=<RUN>`, with the `=`, names one** by run id or graph name when several are (several live runs and no id is a refusal, never a guess). Note the `=` is required: `--run foo` attaches to the sole run and records the TOPIC `foo`. Continuous recording requests zero history on every topic, including with Flashback enabled. If a publisher sent state such as `/tf_static` only before the recorder connected, republish it after connection. Live-topic discovery is also ON for `--run`, whose topic set is INFERRED rather than named (a run's declared outputs are not everything it puts on the wire); `CERULION_RECORD_DISCOVERY=off` turns that off. Channels carry the learned wire schema hash; schema resolution adds a qualified name and embeds the required custom definitions when available. Unresolved types remain explicitly unknown. A bare topic recording carries no graph execution context. With `--run`, the recorder also copies the run's graph, environment and identity, and attaches its available scheduler-trace rings. A mid-run resim additionally needs compatible checkpoints: if the run reports a standing Flashback recorder, this recorder leaves its single-consumer state rings alone, so use that recorder's captures for anchored replay. Otherwise it can discover available state rings, without arming checkpoints itself. `bag info` reports the retained context and state coverage; `bag play --resim all --verify` checks the actual recording's prerequisites before comparing outputs. See `docs/flashback.md` for the attach and resume conditions. |
| `cerulion bag info <BAG> [--json]` | Show what a bag holds (topics, frame counts, schemas, time span) without publishing anything. The same pre-scan `bag play` prints, including separate notes for placeholder schema hash 0 channels (no type recorded: the bag was opened before the topic sent anything, or the publisher stamps hash 0; `bag play` rejects frames whose wire hash differs from 0 and plays frames that carry hash 0) and non-zero unresolvable hashes (published byte-verbatim). For a Flashback capture, show the recorded triggers and replay eligibility, with its reason, from the MCAP alone. In a sliced or migrated capture, late-tap frame observations apply to the file you opened, and copied coverage describes the source capture. Inspection does not run replay. Also the way to read a torn bag: it reports what is readable. Pass `--json` to print a versioned machine-readable JSON report (`report_version: 1`) on stdout covering `kind`, `completeness`, `summary`, `trigger` (causes and recorder-clock window timestamps when known), file-level `evidence`, `replayability` (`play_recorded_messages`, `rerun_from_start`, `resume_saved_window`), `limiting_reason`, one supported `next_step`, and `unknowns`. For unfinalized or torn bags whose frames are not scanned, `summary.total_frames`, `topic_count`, `backwards_log_times`, `headerless_frames`, and `channels` are `null`. For finalized bags, attach-mode placeholder channel schema names (`"unknown"`) are resolved to their qualified schema name from the workspace and bag schema catalog when the wire hash matches, and free-run inspection checks neutral replay's default 3,000,000-record read-log and frame-index prepare budgets in bounded memory. Mid-run inspection bounds per-topic tie-band sequences, per-topic pre-anchor sequences, open target-step checkpoint anchors, target-step checkpoint anchor records, `later_steps` entries above the resume step, and `completed` anchor entries to 65,536 items each (counted across all worker ranks together for checkpoint collections), and bounds total retained target-step checkpoint payload bytes across open buffers and completed blobs to 256 MiB; a bag exceeding any of these bounds reports `resume_saved_window` as `unknown` with limiting reason `inspection_bound_exceeded` rather than truncating, unless a later replay validation gate that does not depend on those collections refuses the bag, in which case it reports `unsupported`. Human-readable output is unchanged when `--json` is omitted. |
| `cerulion bag play <BAG> --resim all [--verify] [-u\|--duration D] [--strict-state] [--allow-param-change] [--record-out FILE] [--report FILE] [--tolerance FILE] [--feed-index-budget BYTES] [--verifier-record-budget COUNT]` | RE-EXECUTE a bag carrying supported execution context, such as a `cerulion graph run --record` recording or a replayable Flashback capture: the bag supplies the graph, the recorded external inputs and the scheduler trace, and your workspace's CURRENT node builds are re-run against them in the environment of the shell you run the resim in. **The recorded environment is compared, never applied**: when the bag carries the recording's `env.json`, the resim prints one `WARNING: environment variable NAME ...` line for each variable that can change the re-execution and differs from the recording or is set only now (a `CERULION_` or `IOX2_` setting, `CARGO_TARGET_DIR`, which Cerulion reads to choose the build directory it loads your node libraries from, an `LD_` or `DYLD_` variable the dynamic linker reads, or a `PYTHON` variable the interpreter that runs Python nodes reads; a name that marks a secret, by the `--record-env` rule, is never one of them), and one `NOTE:` line counting every other recorded variable that is missing now or whose value or hash differs, which `-v` lists (an explicit `RUST_LOG` decides what is logged instead); any other variable that is set only now is not compared. Both modes print them, on a pass and a failure alike, and neither changes the exit code. A run that ends in an error after the re-execution starts (a rank that aborts, or a `--report` that cannot be written) prints only that error, and logs each variable a `WARNING:` line would name as a `WARN` log line instead; a bag refused before the re-execution starts, or one whose node libraries fail to load, is not compared. With `--report`, every variable the terminal lines warn about or count is in the JSON's `env_divergence` array, an aborted run's partial report included, with its `kind` (`Missing`, `ValueChanged`, `HashChanged`, or `Added` for one set only at replay) and its `read_by` (`cerulion`, `dynamic_linker`, `python`, or `null` for the ones the NOTE counts). The re-execution runs on a private shared-memory namespace of its own, so nothing attached to local shared memory or the network sees its frames: a live graph on the same machine, `cerulion bag record`, `cerulion topic echo`, `cerulion-netd`'s egress and the topic streams `cerulion-remoted` serves a paired desk receive neither the frames it re-executes nor the recorded inputs it re-injects (plain `cerulion bag play <BAG>` is the way to drive consumers with a bag). To watch a resim's output with `cerulion viz` or `cerulion topic echo`, run with `--record-out FILE` and then play it back with `cerulion bag play FILE`. The private namespace covers Cerulion topic frames only: a re-executed node that drives hardware or another network directly (for example a node that opens a robot's own command channel in `init`) still does so during a resim, so run a resim of such a node only where its devices are safe to drive or disconnected. A resim holds one of 256 namespace slots while it runs, and with every slot taken or passed over it fails with exit 5. **Bare `--resim all` is NEUTRAL**, it re-executes and reports what happened, makes no claim about whether the result matches the recording, and exits 0 on any completed run; divergence is the output, which is what an edit → build → re-run loop wants. **`--verify` asks for the verdict**: every produced frame is diffed byte-for-byte against the recording, so a code change that alters a node's output is caught as a regression. The outputs of an `external` (driver) node are recorded inputs, not produced frames: the resim never calls its `external_source()`, so it compares the outputs of the nodes that read the driver's recorded frames, and not the driver's own frames, except on a `multi_publisher_topics` topic whose recorded frames the replay cannot attribute to their writers, which is compared over every recorded frame (see [External nodes](#external-nodes-ingress-and-driver-policy) and `docs/bag.md`); a node is a driver when the recording marks it one (each recording records every node's driver flag; a bag recorded before that takes the nodes the build you replay declares `external`, and a warning says so), and the verdict's `NOTE:` lines and the `--report` JSON's `driver_inputs` name the driver nodes, where they came from (`declared_by`) and every topic left out of the comparison. A byte mismatch names the topic's first differing frame, the first field that differs in it and both values, spelled as `cerulion topic echo` prints them (`frame 99 on '<topic>' differs at x: recorded 0.3, replayed 0.25 (recorded 64 B, replayed 64 B)`), or the wire-header field that differs, or the differing byte with the part of the frame it sits in or why the frame was not decoded; `docs/bag.md` describes each form and the `--report` keys. With `--verify` the exit code is 0 = pass, 1 = data violation, 2 = not replay-grade / corrupt bag, 3 = node failure (build load error, or a node PANICKED, a crash is reported as the root cause, never disguised as a data diff; a node that merely returns `Err` is normal behavior and re-runs to 0), 4 = tolerance-config error, 5 = internal, 6 = the re-executed schedule diverged. When several apply, 3 beats 6 beats 1, the report still shows everything. Neutral mode declines exactly the two COMPARISON codes (1 and 6); 2, 3 and 5 mean the re-execution could not be performed and stay loud in both modes. A node SUBSET (`--resim planner,…`) is not supported and is refused by name. `--duration D` covers only the first D SECONDS of BAG TIME; there is no `--max-ticks` step cap, because a per-rank resim has k step axes and no shared step number while every rank's boundary stream shares the GO epoch, so a bound in TIME is rank-uniform where a step count is not (`--max-ticks` is not accepted: clap's unknown-argument error, exit 2, no alias, no shim); `--strict-state` refuses the run unless every executed node's state was restored (inert on a bag that begins at step 0), and `--allow-param-change` resumes a mid-run bag on the param values in force where they differ from the recorded ones instead of refusing (see [`#[param(...)]`](#param-field-attribute)), all legal in EITHER mode, because they shape the RUN rather than the comparison; `--record-out FILE` writes the re-executed frames to a new bag (one channel per graph-produced topic, labelled with the schema the re-executed graph publishes, every frame the re-executed graph published), also legal in EITHER mode; the file must not exist (an existing one is refused with exit 2, never overwritten), a run that is refused or does not finish leaves no file, the recorded external inputs are not copied, and the bag carries no scheduler trace, so it is a recording to read or index and not one `--resim` can re-execute; with `--report` the JSON gains a `record_out` field naming the written path; `--report FILE` writes the machine-readable JSON verdict for CI and `--tolerance FILE` relaxes the diff per field, both require `--verify`, since a neutral run has no verdict to persist or relax; `--feed-index-budget BYTES` bounds the index of recorded frames a `--verify` replay builds to feed each read its recorded frames (default 1 GiB, charged 40 bytes for each frame the replayed reads consume up to `--duration`, on a 64-bit build, and 40 for each producer label of the topics they consume), and a replay that needs more is refused with exit 2 naming the bytes it needs, the budget and the flag; it requires `--verify`, since only a verifying resim feeds reads. A resim of a free-run recording also holds each process or executor unit's reads, the recorded frames it consumes and each pass's recorded schedule in memory, up to `--verifier-record-budget COUNT` records of each (default 3000000; 3000000 reads take about 1 GiB; `0` is refused with exit 2, and the flag needs `--resim` and is legal with or without `--verify`); `--duration` limits the read-log count to the steps inside its window, but the frames it consumes still cover the whole recording, and a lockstep recording is never refused or stood down by it. A unit over the budget is refused with exit 2 only where the resim feeds or gates its recorded reads, naming the count, the budget and, for the reads, the step and time at which it ran past the budget, with raising the flag, `--duration` or a shorter recording as the remedy: a `--verify` of a recording at `trace_format` 8 or later feeds every unit that consumes a topic, and any other resim gates a unit that consumes a topic it produces and no other unit writes. Any other unit over the budget runs, with a warning, and its re-derivation verdict stands down with a note, while the read-log verifier still judges its reads (see `docs/bag.md`). On a supported single-worker free-run resume, read-log-steered injection matches external inputs after the prefix skipped at the checkpoint. If a logged read disagrees with the next frame, replay reports `join_mismatch` and falls back to recorded-clock injection for that topic. The playback flags (`--rate` / `--loop` / `--topics` / `--start-offset`) are refused under `--resim`, each with its reason, `--start-offset` because a resim re-executes from the anchor the recording carries, not from an arbitrary offset into it. Re-executing a bag recorded on a different architecture or OS WARNS (float results may differ in last-bit ULPs across arches, a byte-mismatch may be arch skew, not a regression) but never refuses. If a produced topic's **output schema changed** since recording, it refuses up front with exit 2 (naming the drifted topics + both layout hashes) rather than an unexplained per-frame byte mismatch, re-record or check out the recording-era schemas. If the build declares `external` a node the recording ran as an ordinary node, or does not declare `external` a node the recording ran as a driver, it refuses up front with exit 2, naming each node and the way it changed; re-record or check out the recording-era node sources. If a free-run bag splits a `block` edge across ranks and the edge's topic has two or more in-graph producers, or has one in-graph producer, is not listed in `multi_publisher_topics:` and the edge's input sets `block_timeout_ms`, it refuses up front with exit 2, naming the edge, the ranks and where the setting comes from: for `block_timeout_ms`, or a `block` from the bag's graph, re-execute an unchanged copy of the bag; for a `block` from a node's declaration, check out the recording-era node sources; or record the run again. If the embedded graph does not build (for example, it sets `block` on a `network.ingress` input), or the edge has one in-graph producer, its input sets `block_timeout_ms` and the graph fails any topology check (a `block_timeout_ms` on a topic `multi_publisher_topics:` lists is one), the edge is not refused by name: unless the bag is refused first (by another check, or by this one for a split edge with two or more in-graph producers) or an earlier rank fails, the replay runs its ranks in order and stops with exit 5 at the first rank whose build fails, after a partial `--report` of the ranks before it. `--resim all` also replays a free-run bag that splits a `block` edge, when the edge's topic has one producer in the graph, its input sets no `block_timeout_ms`, and the graph saved in the bag builds and validates. The replay feeds that edge from the bag and stands its producer down (as `block_gated`, or `suppressible_fire` for a Sync producer), so that producer's fire schedule is not judged, even where a consumer in its own process also holds it; only its `throttle_ms`, and a Sync producer's recorded fires, still are. It checks the edge's credit conservation, or reports that it makes no claim about it and gives the cause, as `docs/replay_determinism_footguns.md` lists. With `--verify`, the split edge's verdict is exit 0 when the replay matches, 1 on a frame-content divergence, and 6 on a fire-schedule or edge-read divergence; every other hold in the bag is judged as it would be for the same graph run in one process. It delivers no block events to the edge's consumer, so a node that reads `BackpressureEvent`s on that input can differ for that reason alone. For why a re-execution diverges (wall clock, unseeded RNG, hash order, cross-host float skew, …) and the sanctioned alternatives, see `docs/replay_determinism_footguns.md`. **There is no separate replay verb**: typing `replay` after `cerulion` is an unrecognized subcommand (exit 2), with no migration message. |
| `cerulion bag migrate <BAG> [-o PATH] [--dry-run] [--yes]` | Rewrite a bag whose embedded graph carries keys the graph format does not define, into a **NEW** bag that `bag play --resim` accepts. An older bag may embed your on-disk `graphs/<name>.yaml` rather than the config the run executed, so an undefined setting (a legacy `policy:` block is the one that really happens) travels into the bag and refuses to resim (exit 2). An MCAP attachment is sealed, so there is no way to edit it in place; this writes a corrected copy instead. It lists every key it would remove, with the PATH and the LINE it sits on in the embedded document, and asks before writing: `--dry-run` shows what would go and writes nothing (it wins over `--yes`), `--yes` writes without asking (required when stdin is not a terminal). **Your original bag is never modified**: the migrated bag is a second file, `<name>.migrated.mcap` beside it unless `-o` says otherwise, and an output that already exists is refused rather than overwritten. Every recorded frame (user topics and Cerulion's internal streams alike, with its topic, sequence, timestamps and payload bytes, in the order the recorder wrote them), the scheduler trace, and every other attachment are copied through unchanged (except the header upgrade described below); what changes is `graph.yaml` plus one new `__cerulion/migration.json` attachment recording the date, the source bag's SHA-256, and exactly which keys were removed. A bag recorded by a release with the 32-byte wire header is also migrated when its graph parses, or when it has no graph at all (a `cerulion bag record` bag; then only its frames change and the record carries no graph digests): every whole user frame is written with the current 40-byte header (an untagged step tag) and the record lists those topics under `wire_header_upgraded_topics`; this is the way to play such a bag whose frames exceed the 2 GiB a frame walk will hold upgraded in memory. A bag recorded with the schema hash before hash recipe 4 (a channel whose descriptor says `hash_recipe` 3) is migrated too, whatever its graph: each such channel is written with the current hash on its frames (the first 8 bytes), its descriptor (now `hash_recipe` 4) and its binding in `__cerulion/schemas.json`, using the same mapping `bag play` uses, so a node built with this release takes the migrated bag with no rewrite on play, and the record lists those topics under `hash_recipe_upgraded_topics`. A channel whose recorded hash no single definition in the recording or on this machine reproduces, which `bag play` serves as recorded, is not rewritten here either: the migration refuses and names it, and a frame that does not carry its channel's recorded hash refuses it too. A 32-byte-header frame that cannot be upgraded (shorter than the header, or declaring a size past its end) refuses the migration, since the copy would carry it in the old layout under a descriptor stating the new one; `cerulion bag info` counts such frames. The migrated graph is re-rendered from the parsed config, so YAML comments and key order do not survive it: the same normalization `graph run --record` applies; nothing but Cerulion reads that document, and your own `graphs/<name>.yaml` is not touched by any of this. It REFUSES, rather than guessing, when: the bag's graph already parses, its frames already carry the current header and its channels the current hash recipe (nothing to migrate); the bag carries no embedded graph and its frames and channels are current; the bag already carries a `__cerulion/migration.json` and still needs migrating (the refusal names why; migrate the original recording); the bag is not finalized (a torn bag has no attachment index; `cerulion bag info` reports what is readable in it); or the graph fails to parse for a reason other than an undefined key, which is real YAML damage a rewrite cannot repair. |
| `cerulion bag slice <INPUT> -o <OUTPUT> [--t0 NS] [--t1 NS] [--topics TOPIC]... [--compression none\|zstd]` | **Slice.** Extract a time- and topic-filtered slice of a finalized `.mcap` bag into a new `.mcap` file without modifying the input. `--t0` and `--t1` set inclusive lower and upper bounds on message `log_time` in nanoseconds (both optional; `--t0 > --t1` is refused). `--topics` accepts repeatable or comma-separated user topics to keep (omit to keep all user topics; unknown or reserved topic names are refused). `--compression` selects `none` or deterministic single-threaded `zstd` chunk compression (omit to preserve the input bag's compression). Preserves schemas, filtered user channels, attachments (including `__cerulion/schemas.json` and `graph.yaml`), and metadata records. Refuses to overwrite the input path or an existing output file, writing through an exclusive sibling scratch file before atomic publication. |
| `cerulion flashback [--note TEXT] [--pin] [--no-wait]` | **Capture the moment** (Unix only): write a bag covering the last ~30 seconds plus the next ~15, from the rolling window every serving `graph run` already holds. Nothing has to be armed in advance; the window is always on. The capture lands in `recordings/flashbacks/` and the verb WAITS until the bag is written (`--no-wait` returns as soon as the capture is accepted; the accepted line already carries the path it will have). `--note` records a sentence into the capture, so a bag found three weeks later says what it was about. `--pin` exempts it from retention rotation. If live-topic discovery is interrupted, the capture reports incomplete coverage even when it cannot name a missing source. Turn the whole plane off with `CERULION_FLASHBACK=off`; every size and retention knob is under [Environment variables](#environment-variables), and `docs/flashback.md` has the full model. |
| `cerulion bagd --out PATH ...` | The recorder daemon itself (Unix only): `graph run --record` starts it as a subprocess. `cerulion bag record` runs the same recorder in process. Run it by hand only when you want to attach a recorder to something already running with settings neither of those verbs exposes; `cerulion bagd --help` lists its full argument surface. Attach-mode channels learn their schema hash from the first frame; configured schema resolution can supply names and definitions. Whole-graph resim additionally requires the graph, the scheduler trace and any needed resume checkpoints; the environment record is optional, and a resim only compares it with its own environment, never applies it. `graph run --record` supplies the run context to this same recorder; invoking `bagd` on topics alone does not create it. |
| `cerulion telemetry status` / `on` / `off` | Show or change usage telemetry for this machine. `status` prints whether it is on and which setting decided it; `on` and `off` persist the choice in `~/.cerulion/telemetry.json` (a build compiled without the `telemetry` feature reports that telemetry is not compiled and writes nothing). `DO_NOT_TRACK=1` and `CERULION_TELEMETRY=0` (or `false`, `off`, `no`) override the file. Works without signing in. Only a build carrying a telemetry key sends anything, such as one run with `POSTHOG_API_KEY` set; `status` says when the build has no key. No usage event is sent by the CLI while `CERULION_NETWORK` engages the network kill switch or a command runs with `--network off` (on `connect` and `rcp`, any `--network` value that is not blank) or with `--local` on `graph run` and `node run`. A `cerulion-vizd` started while `CERULION_NETWORK` or `CERULION_VIZD_NETWORK` is set to a value that is not blank sends nothing either. A daemon already running keeps the setting it started with; `cerulion viz` says so when it reuses one under the switch, and `cerulion telemetry off` stops its heartbeats. See `docs/telemetry.md` for exactly what is sent. |
| `cerulion completions <SHELL>` | Print the shell code that enables tab-completion (`zsh` / `bash` / `fish` / `elvish` / `powershell`). Completes subcommands, flags and enum values from the command tree, **plus live names**: topics on `topic echo/info/hz/type/bw` and `viz`, type names on `topic find`, node types on `node build/run/info/...`, graph names on `graph run/levels/partition/...`, workspace + built-in ROS 2 schemas on `schema info`, robot names on `viz --robot` / `connect`, and `.mcap` bags on `bag play` / `bag info`. Install once, per shell (see `docs/cli_completions.md` for the full table); zsh needs TWO lines because the generated script ends in `compdef`, a function `compinit` defines, and macOS's system zshrc never calls it: `echo 'autoload -Uz compinit && (( $+functions[compdef] )) || compinit' >> ~/.zshrc` then `echo 'source <(COMPLETE=zsh cerulion)' >> ~/.zshrc`. These forms regenerate the shell code on demand, so they self-correct across upgrades (redirecting this command into a file also works, but hard-codes the binary's path, so re-run it after an upgrade). **A TAB press never opens the network, never starts a process (`cerulion-netd` least of all), never prints to stderr, and is bounded at 150 ms**: every source is a local directory / `~/.cerulion` file / compile-time static read. Consequence: a REMOTE robot's topics complete only while something HOLDS a mirror of them, and demands are process-scoped; a running `cerulion viz --robot NAME` leaves one standing (vizd holds the demand), `topic echo/info/hz` holds one only for as long as that command runs, and `topic list` demands NOTHING at all (it is a service-directory scan plus a liveliness gather), so with no vizd attach remote topics do not complete. Topic candidates also carry no origin label, because distinguishing a mirror from a local producer costs 620 ms. See `docs/cli_completions.md`. |
| `cerulion tui` | Interactive ratatui dashboard (Nodes / Topics / Echo tabs). |
| `cerulion clean [--report-only]` | Sweep iceoryx2 bookkeeping for **dead nodes only**; live nodes' state is preserved. **It needs no account.** The sweep reads and clears this machine's own bookkeeping, reaches no network and touches nothing on your account, so it runs on a machine that has never signed in: a CI runner, or a fresh install a `kill -9` left wedged, which is exactly the machine that needs it. In addition to the default namespace, it sweeps every lockable resim private namespace slot (reaping dead nodes and removing leftover shared-memory segments, while skipping any slot currently locked by a running resim and refusing symlink or foreign-owned lock files). On macOS it also reports the `/tmp/*.shm_state` population (the per-segment files `iceoryx2` leaves behind when a process is killed, which every dead-node sweep must then read past) and reclaims the ones owned by the current user with a single hard link (`nlink == 1`) whose creating process is **provably gone** (`kill(pid, 0)` says no such process; anything less certain is left in place and reported) **and** whose iceoryx2 namespace has no node registered in any registry the sweep covers: a state file is the whole namespace's name mapping, not one process's, so a namespace that is still in use keeps its file however long ago its first process died. The registries it covers are the one under your configured root path, the one under the compiled-in default root, and any registry one directory below either of them (which is where an isolated test root's registry lives). A process running under a hand-written `root_path` somewhere else entirely is invisible to that search, and its mappings are not protected. The verb makes ONE dead-node sweep per namespace: iceoryx2 0.10 removes a dead port's tag with the rest of its stale resources, so the directory that used to fail `rmdir` forever no longer arises and nothing is left to heal. `--report-only` performs **no side effect at all**: it lists the dead nodes it would sweep, each by the entry name it carries under the registry directory the report names, reports any dead nodes and leftover segments in lockable resim slots, and, for the `.shm_state` half, reports the size of the job rather than a list: how many state files are there, and how many of those are provably dead. It removes none of them, and leaves the registry byte for byte as it found it. Two limits on those figures, both of which the report itself states. Each is what a SHORT scan saw, so each can be a floor. And a count of provably dead files is not a promise they come off: reclamation runs only on a run WITHOUT the flag, and only when that run's own dead-node sweeps (default and lockable resim slots) converged, because a state file is the only name mapping a still-registered dead node has left. A run that leaves one registered says so and stands the reclamation down. The node listing is what the sweep would **attempt**, not a promise each one comes off: iceoryx2 reports insufficient permissions or a version mismatch only when it tries to remove a node, and the report says so under the list. It closes by saying nothing was removed. **You should rarely need this**: `cerulion graph run` sweeps dead nodes at startup under a 2 s budget, and reclaims dead nodes, lockable resim slots, and stale state files at graceful EXIT under another 2 s, where the graph is already over, so nothing you are waiting on is delayed. A run killed with `SIGKILL` skips its own exit pass; the next run that ends gracefully picks that residue up, so a desk that runs graphs heals progressively without you doing anything. Reach for `clean` when you want dead nodes, lockable resim slots, and stale state files cleared at once, or when a run reported that its budget ran out. |
| `cerulion trace inspect <dir>` | Read legacy publish-trace files (`trace_*.jsonl`, a JSON-Lines record of which topic published which sequence number when, with no payloads) and print a human-readable timeline. `--filter TOPIC`, `--limit N`, `--reverse`. No `cerulion` verb writes these files, so this verb only matters if you already hold some; see [Publish trace (legacy)](#publish-trace-legacy). **Not the recording bag**: `graph run --record` bags are standard **MCAP** (`.mcap`) and are read by `cerulion bag play` (with or without `--resim`), not this command. |
| `cerulion --verbose <SUBCMD>` | Bump the `cerulion` process's own logging to debug. Node libraries, and the worker processes and the recorder a `graph run` starts, keep their default, and `cerulion bagd` ignores the flag. `RUST_LOG` reaches all of them. |

In `bag info` and the `bag play` banner, `[from the bag's own schema records]`
identifies the source of a definition. [Rendering also depends on the nested types](bag.md#how-a-played-bag-reaches-the-viewer).

### Port `SCHEMA` resolution (`node create` / `node modify`)

The `SCHEMA` argument of `-o` / `-i` / `-T` accepts qualified names
(`geometry_msgs/Vector3` or `geometry_msgs::Vector3`) and BARE names
(`Vector3`), resolved at the command boundary BEFORE anything is created
or edited (so a bare built-in name never scaffolds a broken
`use Vector3;` import):

- A bare name matching a **workspace schema** (`schemas/*.yaml`, by file
  stem or schema name) stays bare: workspace wins over built-ins, with a
  loud stderr `WARNING:` when it shadows a built-in name. A Python node
  imports it as `from cerulion.msgs import <Name>`, a Rust node as
  `use native_ros2_messages::<Name>;`, the type generated at the message
  crate's root (see [Workspace messages](#workspace-messages)); in a workspace
  whose `.cargo/config.toml` does not set `CERULION_WORKSPACE_MSGS` that type
  does not exist, so add the setting first.
- A name matching a **`.msg` store schema**
  (`schemas/<pkg>/msg/<Type>.msg`, e.g. one acquired by `ros2 attach`)
  resolves, bare or qualified, to its `pkg/Type`. A Python node imports it as
  `from cerulion.msgs.<pkg> import <Type>`; a Rust node as
  `use native_ros2_messages::<pkg>::<Type>;`, generated from the same file
  (see [Workspace messages](#workspace-messages)). In a workspace whose
  `.cargo/config.toml` does not set `CERULION_WORKSPACE_MSGS` (one created
  before the setting existed) a Rust port of a store type is REFUSED, naming
  the store type and the line to add, since the import could not compile
  there. The store tier sits BETWEEN workspace YAML and built-ins (a
  same-named workspace YAML schema wins; a same-named built-in is
  outranked). A bare name defined in **several store packages** is an
  ambiguity error listing every candidate. A bare name whose ONLY store
  package's qualified spelling a workspace YAML file ALSO declares
  (`pkg/Type` in both) is refused too, and so is that QUALIFIED spelling,
  which is the same collision named from the other side: no tier outranks
  another for a spelling you name. **The only remedy is to remove one
  of the two definitions** (naming one of them without removing the other is
  not supported). Until then neither spelling can type a port, be introspected,
  or be recorded under that name.
- **An ambiguous workspace spelling is REFUSED, naming every source.** The
  SPELLING surfaces (port resolution, `graph run`'s pre-build lookup and
  `schema info`) take that verdict from the one workspace lookup described
  under `graph run --no-validate` above (an entry name declared by several
  `schemas/*.yaml` files; a `<name>.yaml` beside another file's entry
  `<name>`; a YAML definition the `.msg` store also spells). Two further
  shapes bind nothing in the ADVISORY maps (serving, the recording
  wire-size map, the `graph run` hash map and the replay registry), which
  cannot error mid-run and so degrade loudly instead (`schema list` marks
  every row of such an entry name with the refusal in place of a hash): a
  `<name>.yaml` declaring several entries and none named `<name>`, and a
  `<name>.yaml` whose sole entry's own name is ambiguous. Those two still
  name exactly ONE file, so `schema info <name>` renders that file and a
  port may carry the stem; what no map can do is pick WHICH entry a channel
  labelled `<name>` carries, and each says so. No precedence picks a winner:
  declare each name once. `.msg` store types remain first-class
  everywhere a name/hash suffices: `graph validate`, recording, replay and
  `schema info`.
- A bare name matching exactly **one built-in** ROS 2 message resolves to
  its qualified form (`Vector3` → `geometry_msgs/Vector3`), printing a
  stderr note on every invocation; qualify the name to silence it.
- A bare name defined in **several built-in packages** (e.g. `Pose2D`) is
  an error listing every candidate; qualify to disambiguate.
- An **unknown** name is an error pointing at `cerulion schema list`.
- A **qualified** name (`pkg/Type` or `pkg::Type`) that names a `.msg`
  store schema is validated against the store (and refused for node ports,
  as above); any other qualified name passes through unchanged (an unknown
  one fails later, at compile time; `cerulion graph validate` is the
  existence gate).

### Workspace messages

A workspace's own messages are typed in both languages from the one file that
defines them, by the same resolution the runtime uses (a workspace definition
replaces the built-in of the same qualified name, and the built-ins that embed
it are absent, with a warning).

| Definition | Rust | Python |
|---|---|---|
| `schemas/<pkg>/msg/<Type>.msg` | `native_ros2_messages::<pkg>::<Type>` | `cerulion.msgs.<pkg>.<Type>` |
| YAML schema named `pkg/Name` | `native_ros2_messages::pkg::Name` | `cerulion.msgs.pkg.Name` |
| YAML schema named `Name` | `native_ros2_messages::Name` | `cerulion.msgs.Name` |

A package name's `-` is `_` in both module paths. Rust: the workspace's
`.cargo/config.toml` sets `CERULION_WORKSPACE_MSGS = { value = ".", relative = true }`
under `[env]` (`workspace create` and `workspace init` write it), and the
message crate's build script then generates the workspace's types beside the
built-ins, regenerating when a file under `schemas/` changes; resolver warnings
appear as cargo warnings. Without the setting the crate holds the built-ins
only. A type the crate cannot declare is left out with a cargo warning naming
why, and so is every type that embeds it: a name Rust cannot spell (a keyword,
a leading digit), a field naming a type no package declares, a field naming another package's type whose name the
type's own package also declares, a field name two imported packages both
declare, and a new variable-length type in a vendored package name (a
`geometry_msgs/Mine` with a `string` field; give it a package of its own). Python: see `docs/python.md`, "Message classes".

### `--policy SPEC` (`node create` / `node modify`)

Sets the node's trigger policy in one place. Accepted SPECs:

| SPEC | Macro shape | Meaning |
|---|---|---|
| `period_ms=N` | `#[cerulion_node(period_ms = N)]` | Fire every N ms. |
| `sync_window_ms=N` | `#[cerulion_node(sync_window_ms = N)]` | Bounded sync: fire when all of the node's `#[input(trigger)]`-marked inputs receive within an N-ms window (Sync aligns ONLY trigger-marked inputs; a plain `#[input]` is a latest-value read that never gates the fire). |
| `unbounded_sync` | `#[cerulion_node(unbounded_sync)]` | Unbounded sync: fire when all of the node's trigger-marked inputs have received at least one frame, regardless of arrival window (Python: `@cerulion.node(unbounded_sync=True)`). |
| `external` | `#[cerulion_node(external)]` | Self-triggering **ingress / driver** node: watches a non-Cerulion signal (a device fd, a blocking SDK) and fires itself. Requires an `external_source()` method; see [External nodes (ingress / drivers)](#external-nodes-ingress-and-driver-policy). |
| `data_trigger=NAME` (or `trigger=NAME`) | `#[input(trigger)] NAME: T` | Fire on each message arriving on the input named `NAME`. The matching input must be declared in the same call (via `-i` or `-T`) or already exist on the node. |

`N` must be **> 0** for the time-based forms (`period_ms`,
`sync_window_ms`). Bare forms (e.g. `--policy period_ms` with no `=N`)
are rejected.

`-T SCHEMA NAME` is shorthand for `-i SCHEMA NAME --policy
data_trigger=NAME`; supplying both is accepted only when they name the SAME input (they are rejected when they disagree, and `-T` with a non-data `--policy` is always rejected).

> **Deadline watchdog:** there is no node-level `deadline_ms`
> trigger. "Fire on data, miss if no data within N ms" is expressed as a
> data trigger carrying a per-input watchdog,
> `#[input(trigger, expect_within_ms = N)] NAME: T`, which fires the node
> on arrival and counts a miss (via `expect_within_missed_count`) when no
> fresh data lands within N ms. See **QoS deadlines and miss counters** below.

Setting `--policy` on `node modify` strips any conflicting node-level args
(`period_ms` / `sync_window_ms` / `external`) before
writing the new one; the macro rejects mutually-exclusive combos at
compile time. `data_trigger=NAME` is carried by the `#[input(trigger)]`
field-attribute on `NAME`, not by a node-level macro arg; if `NAME`
already exists on the node, the engine promotes its existing
`#[input]` to `#[input(trigger)]` and clears the conflicting macro
args.

#### Defaulting rules for `node create` (when `--policy` is absent)

There is no "workspace default" policy keyword: the rules below
*are* the default behavior. The CLI applies them based on the input
count declared in the same `node create` invocation.

| Inputs declared | Default behavior | Why |
|---|---|---|
| 0 (no `-i`, no `-T`) | **error** | A source-only node can't be data-triggered; pick `--policy period_ms=N` or `--policy external` explicitly. |
| 1+ (one or more `-i`, no `-T`) | no policy attr is written, and **the scaffold does not build as created**: the macro refuses a node with no trigger (`no trigger policy: add #[input(trigger)] to a field, or specify period_ms or external on the node`) | The CLI will not guess which trigger you meant (a data trigger on one input, a sync window, a period). Declare one before `node build`: pass `-T` instead of `-i`, pass `--policy`, or run `cerulion node modify <TYPE> --policy data_trigger=<NAME>`. `node list` shows such a node with POLICY `-`. |
| Any input count with `-T NAME` | `data_trigger=<NAME>` | `-T` is itself an explicit policy declaration. |

### Optional SYSTEM dependencies (`node build`)

Before any of this, `cerulion node build` needs **your own** Rust toolchain: it
compiles the node with `cargo`, which the CLI does not ship, so `cargo` must be
on `PATH` (Rust **1.95+**, the MSRV, via [rustup](https://rustup.rs)) alongside a
**C linker** (`build-essential` on Ubuntu/Debian, the Xcode Command Line Tools on
macOS). If `cargo` is missing the build fails with a message naming rustup and
the linker, rather than a raw "No such file or directory" that reads like a lost
build artifact. Before that, a missing or older Rust is offered for install on a
terminal; see [Rust for building nodes](#rust-for-building-nodes).

Native nodes use stable boundary major 1. Any supported Rust compiler at or
above the MSRV builds loadable nodes; the compiler need not match the CLI.
Rebuild existing libraries once with `cerulion node build <TYPE>`. A library
using an unsupported boundary major is refused with a rebuild instruction.

Some nodes need a **system** library: GStreamer, librealsense, CUDA. Making
that a hard dependency punishes everyone: `cargo build` then fails for every
contributor on every machine without it, including the ones building the other
nodes in your workspace.

Cargo cannot solve this itself. A build script **cannot enable a feature of its
own crate**: the feature graph is resolved before any `build.rs` runs, and
`cargo:rustc-cfg` sets a `cfg`, not a feature, so it cannot turn on an optional
*dependency*. There is no pure-Cargo way to say "link GStreamer if this machine
has it". So the decision lives one level up, in `cerulion node build`.

Declare it in the node crate's own `Cargo.toml`:

```toml
[features]
cdylib = []
gstreamer = ["dep:gstreamer", "dep:gstreamer-app"]
default = ["cdylib"]          # NOT gstreamer; see below

[package.metadata.cerulion.optional-system-deps.gstreamer]
pkg-config  = ["gstreamer-1.0", "gstreamer-app-1.0"]
summary     = "live camera capture (H.264 decode -> JPEG)"
without-it  = "the node has no capture source, so `cerulion graph run` refuses it at launch"
install.macos  = "brew install gstreamer"
install.debian = "sudo apt install libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev"
```

The table name is the **cargo feature** to enable, and it must be a feature the
crate actually has: an explicit `[features]` key, or an optional dependency
(cargo mints an implicit feature per optional dep). Declare as many as the node
needs.

Every value below is required and required means **non-blank**: an empty string
passes serde but renders a notice naming no capability, no consequence and no
command, which is the unactionable warning the requirement exists to prevent.

| Key | Required | Meaning |
|---|---|---|
| `pkg-config` | yes | Module names. **ALL** must resolve, or the feature stays off; linking half a library family is the breakage the probe exists to avoid. |
| `summary` | yes | What the feature provides, in user words. Appears in both the found and the missing notice. |
| `without-it` | yes | What happens at RUN time without it. Your node's own statement. |
| `install.<platform>` | yes, ≥1 | Platform key → install command. Keys are free-form; `macos`, `brew`, `debian`, `ubuntu`, `linux` are the ones the CLI prefers on the matching machine. |

`cerulion node build <TYPE>` then:

1. probes every listed module with `pkg-config`,
2. passes `--features <feature>` when **all** of them resolve,
3. otherwise builds WITHOUT it and says so LOUDLY, naming what is
   unavailable, what that costs at run time, and the install command.

The build still SUCCEEDS in case 3. A missing system library is not a build
failure; a **silent** capability loss would be.

**The feature must not be in `default`.** A gated
feature left in `default` makes the system library a hard prerequisite for the
plain `cargo build` again, and the probe buys nothing. `node build` warns
loudly when it finds one.

What the notice will and will not claim:

- A **malformed block** (a misspelled key inside it, a missing required
  field, an empty `pkg-config` list) is a hard build failure naming the
  manifest. It is never ignored: a typo that silently disabled the probe would
  ship the node without its capability while the build stayed green.
- A **blank required value** (`summary = ""`, a whitespace-only `without-it`,
  an empty `install.<key>` command, an empty module name) is a hard build
  failure naming the field. Presence is not content.
- A **table name that is not a cargo feature of the crate** is a hard build
  failure naming the manifest and listing the features the crate does have.
  Left unchecked this drift fails ONLY on a machine that HAS the library
  (there the probe resolves, `--features <name>` is passed, and cargo refuses),
  while every machine without it stays green. Green in CI, broken on the robot.
- A misspelled **table name** (`ceruleon`, `cerulion-deps`) cannot be a hard
  error (`package.metadata` is a namespace shared with every other tool), so
  it is a loud warning naming both spellings.
- A resolved module is a **build-time** fact. It proves the headers are there
  and the crate will link; it does not prove the feature's run-time components
  are installed (GStreamer's dev headers and its plugins are separate
  packages). The notice says so, and the node checks its own run-time
  requirements when it runs.
- If `pkg-config` **itself** is not installed, nothing was probed at all. The
  notice says that, and gives you pkg-config's install command; it does not
  claim your library is missing.
- On a platform whose exact key is not declared, the closest match is shown
  **labelled** (`[debian] sudo apt install …`) rather than presented bare as
  your machine's command. `target_os` cannot tell Debian from Fedora, and an
  unlabelled `apt` line on Fedora would be wrong.

---

## Workspace layout

```
my_robot/
├── Cargo.toml              # [workspace] members = ["nodes/*"]
├── .cargo/
│   └── config.toml         # IOX2_LOG_LEVEL=error, RUST_LOG defaults
├── .gitignore              # ignores .cerulion/ (the CLI's per-workspace state)
├── graphs/
│   └── perception.yaml     # one file per graph
├── nodes/
│   └── sensor/
│       ├── Cargo.toml
│       └── src/lib.rs      # #[cerulion_node] struct + #[cerulion_node_impl] impl (single source of truth for ports + trigger policy)
├── schemas/
│   └── Reading.yaml        # one file per schema
└── recordings/             # NOT scaffolded: created by the first `graph run`
    └── flashbacks/         #   (the Flashback window); `--record` bags land beside it
```

You shouldn't need to hand-edit `Cargo.toml` or `.cargo/config.toml`; the CLI keeps them in sync. Hand-edit `nodes/<type>/src/lib.rs`, `graphs/*.yaml`, and `schemas/*.yaml`. Port and trigger-policy metadata lives entirely in `src/lib.rs` (there is no `.cerulion.yaml` sidecar, and graph YAML carries no `policy:` block; the macro on the node is the single source of truth, and `cerulion node info` / `cerulion node list` parse the source directly).

### A node crate is a cdylib and an rlib

`cerulion node create` writes a node crate with two library targets and a `pub` node struct:

```toml
[lib]
crate-type = ["cdylib", "rlib"]

[features]
cdylib = []
default = ["cdylib"]
```

```rust
#[cerulion_node(period_ms = 100)]
#[derive(Default)]
pub struct TimerNode {
    // ...
}
```

The `cdylib` is what `cerulion node build` and `cerulion graph run` load. The `rlib` lets another Rust crate, such as an app's own native library, link the node as a plain dependency. That crate depends on the node with `default-features = false`, which turns off the `cdylib` feature and with it the node's C exports (`cerulion_node_info` and the rest), so two linked nodes never clash on one symbol name:

```toml
[dependencies]
timer = { path = "../nodes/timer", default-features = false }
```

Keep that crate out of the node workspace: give it its own `[workspace]` table and build it from its own directory. Cargo merges a package's features across everything one build selects, so a build that also selects the node packages (a plain `cargo build` at the node workspace root, for example) turns their default `cdylib` feature back on, compiles the C exports into the linking crate, and two linked nodes then fail to link on the shared `cerulion_node_info` name.

The items the macro generates for a node take the struct's visibility, so the struct must be `pub` for another crate to reach the node.

A node crate made before this layout needs two edits to link this way: change `crate-type = ["cdylib"]` to `crate-type = ["cdylib", "rlib"]` in its `Cargo.toml`, and change `struct <Name>` to `pub struct <Name>` on the `#[cerulion_node]` struct in `src/lib.rs`. Nothing else changes: the node still builds and runs with `cerulion node build` and `cerulion graph run` as before.

An Android app links its nodes this way into one native library, its app runtime crate, and lists them once with `cerulion_android::embed_nodes! { "timer" => timer::TimerNodeEntry }`, naming each node by the entry type the macro generates for it, `<Struct>Entry`. Each string is the graph YAML `type:` the entry answers to. The app's embedded runtime runs a graph's nodes only from that list: a type that is not listed fails the start with error code 5, and `node_lib_dir` is refused for such a graph in an app. Java must call `CerulionRuntime.loadLibrary("<runtime library name>")` before any other `CerulionRuntime` call. The Android guide (`docs/android.md`, `Graph nodes in an app`) has the full steps.

---

## Node author API (the macros)

### What a node crate depends on

A node needs the runtime and the message types, and there are two manifests
that provide them.

One dependency, which is what `cargo add cerulion` writes:

```toml
[dependencies]
cerulion = "2.2.0"
```

`cerulion` is an umbrella crate that re-exports the other three at a single
version. There is no 1.x release of it: use 2.0.0 or later. A node written
against it imports `cerulion::prelude::*` and takes its port types from
`cerulion::msgs`.

Or the crates themselves, which is what `cerulion workspace create` scaffolds
and what every example in this document uses. A released CLI pins them in the
workspace manifest to its own exact version, and each node crate takes them
with `{ workspace = true }`:

```toml
[workspace.dependencies]
cerulion_core = "=2.2.0"
native_ros2_messages = "=2.2.0"
```

Either works. The macros read the package's own `Cargo.toml` at expansion
time to decide how to spell the paths they emit, because Rust resolves the
first segment of an absolute path only against a crate the package names in
its own manifest:

| The package names | Generated paths start with |
|---|---|
| `cerulion_core` and not `cerulion` | `::cerulion_core` |
| `cerulion` and not `cerulion_core` | `::cerulion::core` |
| both, with `cerulion` a plain `[dependencies]` entry without `optional = true`, and `cerulion_core` not one | `::cerulion::core` |
| both, any other way | `::cerulion_core` |

The third row is the layout where only the umbrella is linked into every
target: `cerulion_core` sits in `[dev-dependencies]`, in a
`[target.'cfg(..)'.dependencies]` table, or behind `optional = true`. A
package whose generated paths start with `::cerulion_core` gets the same
generated code it got before the macros read the manifest, so a type error on
a node's field is still reported at that field.

A package that names neither is refused: Cargo does not hand a package its
transitive dependencies, so a re-export in some crate further down cannot
stand in. The macros report that by name, with both manifests spelled out,
rather than leaving a resolution error against a path nobody wrote.

`cerulion_macros` is never a direct dependency. The macros arrive with the
prelude.

### The shape of a node

A node lives in `nodes/<type>/src/lib.rs` and looks like this:

```rust
use cerulion_core::prelude::*;
use native_ros2_messages::geometry_msgs::Vector3;
use native_ros2_messages::sensor_msgs::LaserScan;

#[cerulion_node(period_ms = 10)]                      // node-level trigger: 100 Hz period
struct SafetyController {
    #[input(depth = 1)]                               // field-level port; `trigger` here would
    scan: LaserScan,                                  // data-trigger the node (conflicts with `period_ms`)

    #[output]                                         // Vector3 = fixed-only schema (pub x/y/z: f64)
    linear_velocity: Vector3,

    #[output]                                         // also fixed-only, used for debugging
    debug: Vector3,

    // Non-port fields are normal user state.
    last_min_range: f32,
}

#[cerulion_node_impl]
impl SafetyController {
    fn tick(&mut self) -> Result<(), NodeError> {
        // Read variable-length input fields via typed accessors (the read path):
        // `self.scan.ranges()` returns `&[f32]` over the loaned SHM payload: no copy.
        let min_range = self
            .scan
            .ranges()
            .iter()
            .copied()
            .filter(|r| r.is_finite() && *r > 0.0)
            .fold(f32::INFINITY, f32::min);
        self.last_min_range = min_range;

        // Direct field writes for fixed primitives (the write path via Deref):
        // `Vector3` is a fixed-only schema, so its Shm type Derefs to a struct with
        // `pub x/y/z: f64`. Each assignment lands directly in the loaned SHM slot.
        // A reading that is not finite or not positive is invalid and never counts;
        // with no valid reading at all the controller stops rather than cruises.
        self.linear_velocity.x = if min_range.is_finite() && min_range >= 0.5 { 0.3 } else { 0.0 };
        self.debug.x = min_range as f64;

        Ok(())
    }

    // Optional: init runs once before the first tick.
    fn init(&mut self, _ctx: &mut NodeContext) -> Result<(), NodeError> {
        Ok(())
    }

    // Optional: shutdown runs once after the last tick.
    fn shutdown(&mut self) -> Result<(), NodeError> {
        Ok(())
    }
}
```

### `#[cerulion_node(...)]`: node-level attributes

Two categories of attributes: **trigger policy** (exactly one must apply, or infer from `#[input(trigger)]`) and **QoS** (orthogonal annotations, can stack).

**Trigger policy:**

| Attribute | Meaning |
|---|---|
| `period_ms = N` | Fire every `N` milliseconds. |
| `sync_window_ms = N` | Bounded sync: fire ONCE PER COMPLETE ALIGNED SET, in set order, when all of the node's `#[input(trigger)]`-marked inputs have a message within an `N`-ms window (Sync aligns ONLY trigger-marked inputs; a plain `#[input]` is a latest-value read that never gates the fire and HOLDS its last value across steps, exactly like a data-trigger node's non-trigger inputs). **Each trigger message is consumed by at most one set** (per-message FIFO consumption. This is the semantic, not a knob: `consume = latest` on a Sync node's trigger input is a compile error), so a burst holding k complete sets yields k fires, each tick reading exactly ITS set's members. Keep `N` strictly below `input_period - skew` (a window at or above that bound can silently lock onto off-by-one pairs after a single dropped frame; graph build and `cerulion graph validate` emit an advisory warning when `N` is at or above the slowest resolved trigger-input period). A sync attribute only means something with two or more `#[input(trigger)]` fields: with none it is a compile error, and with exactly ONE it compiles but is ignored (the node fires as a plain data trigger on that input, and the graph build says so with one `warn!` naming the node). Every trigger-marked port must be wired in the graph YAML: an unwired trigger port fails the graph build loudly (it would silently shrink the alignment set), and a sync node whose trigger set resolves empty is rejected by the scheduler with the cause + fix named. |
| `unbounded_sync` | Unbounded sync (loose AND): fire ONCE PER COMPLETE ALIGNED SET the moment every `#[input(trigger)]`-marked input has an unconsumed message, with no timing bound (plain `#[input]`s are latest-value reads that never gate the fire). **Each trigger message is consumed by at most one set**, and the set is the closest-in-time combination among the frames that have ARRIVED: it fires IMMEDIATELY rather than waiting for a possibly-nearer frame (the chosen trade: latency over retrospective optimality). Mutually exclusive with `sync_window_ms`. Needs two or more `#[input(trigger)]` fields, under the same rule as `sync_window_ms` (none is a compile error; exactly one compiles, is ignored, and warns at graph build). Every trigger-marked port must be wired in the graph YAML: an unwired trigger port fails the graph build loudly (same guard as `sync_window_ms`), and an empty trigger set is rejected by the scheduler with the cause + fix named. **Not recommended for control loops**: worst-case fire latency is the slowest publisher's inter-arrival interval, unbounded if it stops, and a single dropped frame on an earlier-arriving periodic stream can silently lock every later pair onto the previous period (graph build and `cerulion graph validate` emit an advisory warning when `unbounded_sync` aligns resolved periodic inputs). |
| `external` | Self-triggering **ingress / driver** node: watches a non-Cerulion signal and fires itself on the live path. Requires an `external_source()` method returning an `ExternalSource` (`Fd` / `Blocking` / `HostDriven`); see [External nodes (ingress / drivers)](#external-nodes-ingress-and-driver-policy). |

(If none of these are set, you must mark exactly one input as `#[input(trigger)]`. With 2+ trigger inputs, you must pick `sync_window_ms` or `unbounded_sync` explicitly; the validator rejects the ambiguous combination.)

#### Per-set Sync delivery

A Sync node fires **once per complete aligned set, in set order**, and each
trigger message is consumed by **at most one set**, the same contract ROS 2's
`message_filters` gives you, and the same `fifo` semantic a data trigger already
has, applied to aligned sets. A burst that arrives between two fires does not
collapse: k complete sets yield k fires, and the k-th tick reads the k-th set's
members, not the freshest frame on each topic.

**Which frames make a set.** Sets are formed in arrival order per input (no
message is ever consumed out of order), and among the orderings that preserve
that, the members chosen are the ones with the smallest **spread**, the
`max − min` of the tuple's timestamps, which is the same quantity
`sync_window_ms` bounds. Two consequences worth knowing before you tune
anything:

* **Closest among ARRIVED, fired immediately.** A set is served as soon as one
  can be formed from frames that are already here. A frame that would have made
  a tighter set but has not arrived yet does not delay the fire. The trade is
  decided: latency over retrospective optimality.
* **Serving a whole backlog beats tightening one set.** While every trigger
  input still holds a second arrived frame, a complete LATER set exists too, so
  the alignment never spends a frame to tighten the current one. Tightening
  happens only where a partner has genuinely run out.

**Per-input counters. The two mean opposite things**, so read them together (how
any counter reaches you is under
[Reading the runtime's counters](#reading-the-runtimes-counters)):

| Counter | Meaning | Healthy value |
|---|---|---|
| `sync_closer_skip_count` | A nearer arrived member of the same stream was chosen. **The feature working.** Counted, and logged at `debug!` only. | Large and growing on any mismatched-rate node (~180/s on a 200/20 Hz pair) |
| `sync_unmatched_discard_count` | The frame was provably in NO set: a partner ran more than `sync_window_ms` past it. **Something is wrong.** Logged loudly: a flood-latched `warn!` (`sync discarded an UNMATCHABLE frame`) naming the node, the topic, the stamps and the window, then `sync is still discarding UNMATCHABLE frames` with the running `total_failures`. | 0 |

How a set's member is held: on a per-set node a head is a **member of the set being
formed**. It is written once, and it is released when the alignment pass FIRES that
set or, under `sync_window_ms` only, when that pass rejects it as unmatchable.
(`unbounded_sync` declares no window, so it has no unmatchable path at all; there,
only a fire releases a head.) Window tuning belongs to the UNMATCHABLE counter above,
which is the one the window governs. (The runtime keeps a third counter,
`sync_head_refusals`, for framework-internal callers that signal a per-set node
directly; a graph run by `cerulion graph run` never moves it, so it is not a
diagnostic for your node.)

A climbing UNMATCHABLE count has three fixes, in the order worth trying: fix a
stalled or skewed producer; **raise the fast input's `depth`**; or raise
`sync_window_ms` while keeping it **strictly below `input_period - skew`**. The
`depth` fix is not obvious and applies to graphs that look perfectly healthy: a
trigger input's queue is bounded by its declared `depth` (default 10) with
`drop_oldest` reclaim UPSTREAM of the alignment, so once the fast:slow rate
ratio exceeds that depth the intervening frames are evicted before the matcher
ever sees them, the fast head lands NEWER than the slow head, and the slow
frame is never matched. At the headline 200/20 Hz that ratio is exactly 10, the
default, with zero jitter margin, so declare `#[input(depth = 16)]` on the fast
port.

Under `#[input(backpressure = block)]` that eviction failure mode does not
exist, because there is no queue eviction to cause it; the fast **producer** is
deferred instead. An under-provisioned depth then costs the producer's rate
(loud, counted, lossless) rather than an unmatched slow frame, so the remedy
inverts: raise `depth` to restore the producer's rate, not to stop the
evictions. (`block` prevents queue eviction only; it does not prevent the
wrong-period pairing described below if a producer drops or omits a frame while
`sync_window_ms >= input_period - skew` or `unbounded_sync` is used.)

**Window ceiling (`sync_window_ms < input_period - skew`).** Do not widen
`sync_window_ms` to or above the slowest trigger input's period minus the
inter-input arrival skew (or switch periodic streams to `unbounded_sync`).
Because the matcher fires immediately once a complete in-window pair has
arrived, a single dropped frame on the earlier-arriving stream leaves its
previous partner queued; when the next frame arrives within `period - skew`,
a window at or above that bound pairs `(A_{k+1}, B_k)` and silently phase-locks
every subsequent pair off by one full period while both
`sync_unmatched_discard_count` and `sync_closer_skip_count` stay at zero. When
every trigger input of a Sync node resolves statically to a declared period
(through single-producer `period_ms` or transitive `DataTrigger` chains, taking
`throttle_ms` into account), both graph build (`tracing::warn!`) and `cerulion
graph validate` (non-fatal warning check) warn when `sync_window_ms` is at or
above the slowest resolved trigger-input period, or when `unbounded_sync` aligns
resolved periodic inputs. Graphs with an `external`, multi-publisher, or
external-topic trigger input are skipped to avoid false positives.

A `sample(N)` gate on a trigger input does not raise this ceiling, and the
warning compares against the producer's period, not the gate's spacing. Each
input's gate admits a frame when its stamp is at least `N` ms after the last
frame that gate admitted, so the gate's phase comes from its own first admitted
frame and moves after a dropped frame. Two 30 ms producers with `sample(31)` on
both inputs admit every second frame in step; when one frame is lost, that gate
moves to the other producer ticks, no same-tick pair is admitted again, and a
32 ms window pairs frames 30 ms minus skew apart with both counters at zero.
With `sample(N)` on one input only, the plain input still delivers every frame,
so the same pairing needs no drop. To align at a lower rate, sample the Sync
node's output, or lower the producers' rate with `period_ms`.

A complete set that sits unfired (a burst that stopped at its per-step cap, or a
set held at a pre-fire defer) is a carried backlog: the live loop sizes its next
wake on it, so the set is served at the next boundary rather than waiting for a
new arrival.

**Not every Sync node gets this.** Per-set delivery needs the node's trigger
reads to go through the frozen-slot path. Stable node libraries use the host
head operations. A hand-written entry that cannot provide them keeps
the **legacy latest-per-set** semantic (it still fires once per
complete alignment, but its tick reads the FRESHEST frame on each trigger
rather than the members the alignment chose, and both skip counters stay 0
forever, so the depth-tuning advice above does not apply to it). Two ways in:
a hand-written `NodeEntry` without host head operations, or running with
`CERULION_DRAIN_DISCIPLINE=separate`. It is never silent: the graph build
emits one `warn!` naming the node, the reason and the fix.

**`expect_within_ms` on a Sync trigger reports the STARVED input, not the
flowing one.** A per-set trigger's arrival deadline is reset by every frame that
arrives on it, `sample(N)`-decimated frames included; the watchdog is a
PRODUCER-liveness surface and `sample(N)` is a consumer read policy, so a
healthy producer feeding a decimating input never trips it. And once an input's
frame has been chosen as a set's member it sits there until the set fires, so a
window that lapses while that member is HELD (because a partner starved, or
because the node's own `throttle_ms` / `block` gate is deferring a complete set)
is reported through `expect_within_backlogged_count()` (a `debug!` per window,
one `info!` per regime) and NOT counted as a miss. The starved partner has no
held member, so it is not suppressed and still trips: on a stalled pair, the
input that is late is the one the log names.

**Backpressure on a trigger input works, and the two policies do different
things to a set.** `#[input(backpressure = ...)]` is per-input and is honoured on
a Sync trigger exactly as it is on a data trigger; there is no degrade rung for
it, and declaring one on one trigger input says nothing about the others.

* **`sample(N)` decimates BEFORE matching.** The gate and the alignment window
  compose as a *pipeline*, never as a joint condition: the gate admits a
  subsequence of that input's arrivals spaced at least `N` ms apart by wire
  stamp, and only admitted frames are ever eligible to join a set. So a frame the
  alignment would have preferred can be gone before the alignment sees it:
  that is the policy working, not loss. Two consequences worth knowing. A gate
  drop counts in `backpressure_sampled_count(input)` and never in
  `sync_closer_skip_count(topic)`; the two accountings are disjoint. And a
  decimated read caps the per-step burst at one set: the backlog is still served
  in full and in order, one set per level boundary, rather than k-in-one-step.
  A RESUMED run re-opens the gate on whatever frame it sees first, so the
  admitted subsequence can shift for the rest of the run: on a dense stream it
  may share no frame with the recorded one, and a resumed `--verify` resim then
  reports a byte mismatch on every fire with nothing naming the cause. Whole-run replay is unaffected:
  the gate re-executes identically from the recorded frames. The gate's state
  is not part of the resume anchor, so a resumed resim cannot restore it.
  If `N` exceeds `sync_window_ms` the graph build emits one `warn!` naming both
  windows; it is not refused (two gated partners whose admitted frames land in
  phase align perfectly well at any `N`), but a stable offset between the
  admitted streams larger than the window will report every frame UNMATCHABLE on
  a graph whose producers are healthy.
* **`block` stays lossless end to end, and a HELD member counts as occupancy.**
  A frame the alignment has chosen sits in the input until its set fires, so it
  is unserved and it counts against the declared `depth`: the producer runs
  exactly `depth` frames ahead of the consumer, held members included, not
  `depth` plus whatever the matcher happens to be holding. The cost is
  the *starved-partner hold*: a `block` trigger input whose partner stops
  arriving holds its producer at `depth` unserved frames indefinitely, and the
  producer is a whole node, so its other outputs stall too. That IS the lossless
  contract: `block` promises the producer never outruns the consumer, and a Sync
  node that cannot complete a set is not consuming. The surfaces are
  `backpressure_block_fires_deferred_count` on the producer side and
  `expect_within_ms` on the starved partner. (While a member is held the input is
  re-offered rather than re-drained, so the CONSUMER-side `BackpressureEvent`
  goes quiet in that regime; the producer's counter is the live one.) On a
  mixed topic the `block` input keeps its own slot exactly as a data trigger
  does (see
  [Mixed topics](#mixed-topics-each-block-consumer-holds-its-own-slot)).

**A publisher clock RESTART re-bases the node.** Within one run a single
writer's wire stamps only move forward, so a stamp that jumps BACKWARD by more
than `sync_window_ms` in an input's own stream is evidence its publisher
restarted (a rebooted robot behind a mirror, a restarted worker, a re-attached
bridge). On that evidence the node discards the other inputs' held frames
(counted per input as `sync_epoch_reset_discards`, announced once) and re-bases
onto the new clock. Without it the node would never fire again: a held frame from
the epoch that ended is the tuple's MAXIMUM, and alignment can only ever evict
from the bottom. Nothing is wrong with your producers when you see this line and
there is nothing to fix. A `multi_publisher_topics` trigger input mixes clocks
and can trigger it spuriously; the cost is bounded at counted discards.

**Validation limits of per-set backpressure.** It is
validated in-process, not across the cdylib FFI: `sample(N)` and `block` on a Sync
trigger input of a DYLIB-loaded node ride the same `sync_head_op` seam the
in-process path drives and the declaration is carried across the FFI (ABI v8), but
that combination is not validated end to end. And a `block`+per-set run is validated
byte-identical across two live runs, not across a RECORD→REPLAY cycle: the
producer's defer decisions re-derive from occupancy, which re-derives from the
recorded frames, so replay should reproduce them, but that is not
validated.

**Non-trigger inputs are unaffected.** Non-trigger `#[input]`s are
latest-value, held across steps, and frozen once per step, so
every fire of one step's burst reads the same frozen context bytes while each
fire reads its own set's trigger members.

#### External nodes: ingress and driver policy

`#[cerulion_node(external)]` is for a **driver**: a node with no upstream Cerulion topic that watches a **non-Cerulion signal** (a device fd, a blocking SDK) and **self-triggers** the graph. It MUST define one method (a compile error otherwise):

```rust
fn external_source(&mut self) -> ExternalSource { ... }
```

`external_source()` is queried **once** at live-loop startup (after `init()`), on the **LIVE path only**, never during a replay (`cerulion bag play --resim`). The wake is record-only: it changes *when* a step runs, never *what* fires, so replay stays byte-identical to live. A replay of a free-run recording (the multi-process default) fires the driver as recorded but gives it no device, so the driver's recorded output frames are recorded inputs. A `--verify` resim of a recording at `trace_format` 8 or later feeds them to every node that reads them; a resim without `--verify`, or of an older recording, feeds only the nodes in another process or executor unit than the driver, and warns that it does not feed the rest. `--verify` compares the outputs of the nodes that read them, and not the driver's own frames, except on a `multi_publisher_topics` topic whose recorded frames the replay cannot attribute to their writers, which is compared over every recorded frame (see `docs/bag.md`). A lockstep recording of a graph with a driver is not supported by a resim, which warns and names the remedy (see `docs/bag.md`). `ExternalSource` (re-exported in the prelude) has three variants:

| Variant | Meaning |
|---|---|
| `Fd(RawFd)` | A pollable device fd (v4l2, socket, evdev, serial). Attached **non-owning** to the live WaitSet: the runtime never reads or closes it; the node owns the device and drains it in `tick()`. **Level-triggered:** an fd left readable re-fires the node every step, so drain to `EAGAIN` (open `O_NONBLOCK`; a blocking read in `tick()` stalls the whole graph). Close it only in teardown; do **not** close a handed-over fd out of band (`EBADF` hazard). |
| `Blocking(Box<dyn FnMut() -> bool + Send>)` | For fd-less SDKs whose only wait is a blocking call. Driven on a helper thread + a doorbell; each `true` return rings the node (N rings before a step coalesce to one fire). Use a **bounded** internal timeout so the thread can observe shutdown between calls; a closure panic is caught → the source is poisoned **loudly** and stops waking the node. |
| `HostDriven` | "No self-source." A placeholder: nothing in a `cerulion graph run` can fire such a node, so the run refuses it (below). It is what the `--policy external` scaffold returns so the crate compiles before you write the real source. |

**`cerulion graph run` REFUSES any external node that is provably inert at launch** with a sticky, aggregated error naming every offender **with its reason** and the fixes. The reasons: `host-driven` / `no source` (the node declares no source of its own, so nothing in the run can fire it), `invalid fd` / `duplicate fd` (the declared `Fd` cannot be watched by the live loop), `poisoned node`, `doorbell failed` (the `Blocking` doorbell could not be established), and `fd above select limit` (a live `Fd` `>= FD_SETSIZE` with the monitor-wait park OFF on macOS and the other non-Linux targets, where the select-backed WaitSet cannot watch it; on Linux the WaitSet waits with epoll and takes any live `Fd`; fix: enable the monitor-wait park, which polls via `poll(2)` with no fd-number ceiling, OR shrink the graph so the fd is minted below `FD_SETSIZE`). All are discovered at collect time, before the loop. Fix each named node: give it a working `Fd` / `Blocking` source and resolve any listed fd/doorbell problem. Under `--time-source virtual` (the deterministic poll loop) **every** external node is inert, because nothing watches their fd/doorbell, so the run is **refused at startup** with reason `virtual time` (fix: re-run with `--time-source real`), not merely warned. The refusal text also mentions driving the graph from an embedding host; that is a framework-internal seam (see the top of this document), not a user path.

```rust
#[cerulion_node(external)]
struct Camera {
    #[output] image: Image,
    // ... device state ...
}

#[cerulion_node_impl]
impl Camera {
    fn external_source(&mut self) -> ExternalSource {
        let fd = open_device();          // v4l2 / socket / evdev / serial
        ExternalSource::Fd(fd)           // runtime watches it, non-owning
    }
    fn tick(&mut self) -> Result<(), NodeError> {
        // drain the device to EAGAIN, fill `self.image`; returning Ok publishes it
        Ok(())
    }
}
```

Two runnable driver workspaces show the two real sources: `examples/v4l2_camera` is a complete V4L2 camera driver (hand-rolled MMAP-streaming FFI, `ExternalSource::Fd`, drain-and-publish in `tick()`), and `examples/realsense` drives an Intel RealSense through librealsense2, which has no fd to watch, so it hands the runtime an `ExternalSource::Blocking` wait on a helper thread and copies each frameset into the loaned slots in `tick()`.

`cerulion node create <type> --policy external` scaffolds an external node **with a `HostDriven` `external_source()` stub** so it compiles as scaffolded; replace the body with a real `Fd` / `Blocking` source. Toggling `external` ON via `node modify` deliberately does **not** inject the method: the macro's compile error tells you exactly what to add.

**Non-trigger (latest-value context) inputs.** A plain `#[input]` that is *not* the node's trigger (every input on a `period_ms` / `external` node, a non-trigger input alongside a `data_trigger`, or a plain `#[input]` on a `sync_window_ms` / `unbounded_sync` node (sync aligns only `#[input(trigger)]`-marked ports)) is a **latest-value context** read: in the tick body it yields the most recent message delivered on that topic, **held across steps**. Until that input has delivered at least once, the tick is a **no-op**: it produces no output (Cerulion never fabricates a default on genuinely-absent data). After the first delivery, the held value is replayed on every later step until a newer message arrives, so a slow / latched context source (e.g. a 1 Hz map) does **not** starve a faster consumer. The held value is a pure function of past deliveries, so replay is bit-identical to live. *Staleness:* the hold serves the last value indefinitely, so a producer that **stalls without disconnecting** gives no signal on its own; add `#[input(expect_within_ms = N)]` to count/warn on a missed inter-arrival (the watchdog is NOT reset by a held replay, so it still trips while the stale value is being served). *Limitations:* in-process macro nodes and every stable node library hold non-trigger inputs through the host-owned snapshot path (pinned for Period nodes by `cdylib_non_trigger_hold_test` and for Sync nodes by `cdylib_sync_nontrigger_test`); a `block`-backpressure non-trigger input reads live (it is producer-paced and excluded from the step-boundary snapshot). *External sources:* a macro node holding an **external / absolute-source** input as latest-value context provisions that topic's service with `subscriber_max_borrowed_samples = 3`; if a foreign publisher already created the service at the iceoryx2 default (2), the graph build fails loudly (start the holding graph first, or have the foreign side provision 3). The Android embedded runtime creates every app `publish` topic with `subscriber_max_borrowed_samples` of at least 3 (more on a recorded topic), so a linked node can hold an app topic as latest-value context.

**QoS (orthogonal to trigger policy):**

| Attribute | Meaning |
|---|---|
| `tick_within_ms = N` | Per-node tick-execution deadline. The scheduler wraps `tick()` with `Instant::now()` timing; if the callback's wall-clock duration exceeds `N` ms, the node's `tick_within_missed_count` increments and a `tracing::warn!` fires with structured `node_id`, `tick_within_ms`, `elapsed_ms` fields. Stacks with any trigger policy. |
| `throttle_ms = N` | **Producer rate cap**. The scheduler defers the node's tick while `now - last_fire < N` ms, capping how often the node fires regardless of its trigger. Stacks with every trigger **except** `period_ms` (period already pins the rate; combining the two is rejected at compile time). Composes with input-side `block` backpressure: the tick is deferred if **either** gate fires. Distinct from `#[input(backpressure = sample(N))]`, which decimates *reads* on the subscriber side. `N` must be > 0. **The live loop waits TO the throttle deadline**: a throttled node with data waiting is due-NOW by every other signal, so a loop that did not know the window would wake at its 1 ms floor for the whole window and decide to defer again each time: on a 100 ms cap, ~100 wakeups per window. The scheduler is told the window and reports the remaining time instead. This affects only WHEN the loop wakes, never what fires. |

**Determinism opt-outs (bare flags):**

| Attribute | Meaning |
|---|---|
| `allow_non_deterministic` | Suppress the determinism lint below **entirely** for this node. Declares that this node is allowed to be non-deterministic, so a recording of it cannot be re-executed byte-for-byte. |
| `uses_live_io` | Suppress only the lint's **IO-class** rows. The narrower opt-out: a node that genuinely reads the filesystem still gets the clock and thread rows enforced. |

That is the COMPLETE `#[cerulion_node(...)]` surface: `period_ms`,
`sync_window_ms`, `unbounded_sync`, `external`, `tick_within_ms`,
`throttle_ms`, `allow_non_deterministic`, `uses_live_io`. Anything else is a
compile error listing these.

#### The determinism lint

A replay is byte-identical to the live run, and the commonest
way to break it is one line in a tick body. So `#[cerulion_node_impl]` walks
your impl block for calls that cannot replay and **refuses to compile** three
of them:

| Call | Write instead |
|---|---|
| `Instant::now()` | `self.now_ns()`, the clock the scheduler is running on, so it replays identically. (`tokio::time::Instant::now()` is caught by the same rule.) |
| `SystemTime::now()` | `self.now_ns()`, or `self.real_ns()` for a duration measured against this machine's hardware clock. Note neither is a CALENDAR clock; both count from an arbitrary origin, so neither converts to a date. If you genuinely need wall-clock date-and-time there is no replay-safe way to read it: keep the call and declare `allow_non_deterministic`. |
| `thread::spawn(...)` | Split the work across nodes; the runtime already runs them in parallel where the graph allows it. An unmanaged thread's interleaving is not reproducible. |

A further set is declared warn-class in the same table: `std::fs::read_dir`
(IO-class), `std::env::var`, `rand::thread_rng`, `rand::random`,
`std::thread::sleep`, `std::process::id` and `std::thread::current().id`.
**Nothing diagnoses these**: stable Rust gives a proc macro no way to
warn, and no CLI-side check reports them either, so
writing one of them compiles silently. Each costs replay determinism just
as surely as the three above, so treat the list as a rule to follow rather than
one the compiler enforces. `std::env::var` has a direct replacement:
`ctx.env` / `ctx.env_str` read a snapshot taken when the graph is built instead
of live `std::env`, so every read in a run returns the same value; a resim builds
that snapshot from the shell it runs in and reports the variables that differ
from the recording. See
[reading configuration off the `NodeContext`](#inside-init-reading-configuration-off-the-nodecontext).

The match is on the **last two path segments** of a called path, so both
`std::time::Instant::now()` and a bare `Instant::now()` under a `use` are
caught. It deliberately accepts one false positive: your own type named
`Instant` with a `now()` method matches too; the opt-outs above are the escape
hatch. Method calls on a value (`self.timer.now()`) are never matched.

### `#[input(...)]` field attribute

Declares an input port. Field type is the schema marker (e.g. `LaserScan`).

| Inner attribute | Meaning |
|---|---|
| `trigger` | This input is the trigger source for Data-trigger nodes. |
| `depth = N` | Queue depth in messages. Default: 10 (`DEFAULT_CONSUMER_DEPTH`). **Maximum: 64** (`MAX_CONSUMER_DEPTH`): every unit of depth commits a full `max_slice_len`-sized SHM slot, so deeper queues reserve pathological amounts of shared memory (64 × 128 MiB = 8 GiB apparent for an `Image`-class topic; apparent, not resident: the pool is lazy/demand-paged, but the reservation still counts against `/dev/shm` `size=` and address space). Rejected at compile time (macro) and at graph-load (topology validation). Applies identically to dylib-loaded nodes; the declaration crosses the cdylib FFI (ABI v8). 64 in-flight messages is the cap; a consumer that needs more, whether from a burst, a transient stall or a sustained rate it cannot keep up with, wants a backpressure policy rather than a deeper queue. |
| `backpressure = drop_oldest \| sample(N) \| block` | What to do when the subscriber's queue would overflow (or, for `sample(N)`, when reads arrive faster than one per `N` ms). Default: `drop_oldest`. Zero-copy: no Cerulion-side buffer, no copy. Applies identically to dylib-loaded nodes, because the declaration crosses the cdylib FFI (ABI v8). See **Backpressure policies** section below for runtime semantics + counter surface + `#[on_event]` callbacks. On a **per-set-capable** Sync node's `#[input(trigger)]` port both `sample(N)` and `block` are honoured with no degrade; see [Per-set Sync delivery](#per-set-sync-delivery) for what each does to a SET. A Sync node that is NOT per-set-capable (a hand-written `NodeEntry` without host head operations, or any node under `CERULION_DRAIN_DISCIPLINE=separate`) keeps the legacy latest-per-set path, and there these policies have a different shape: the gate sees only the survivor of a drain-to-latest rather than every frame, and the block mirror decrements at tick-body-read time rather than at slot exit. The build says which path a node is on, loudly, once. |
| `expect_within_ms = N` | **QoS subscriber-side deadline.** Expected inter-arrival interval on this input. If `N` ms elapse without new data, the node's `expect_within_missed_count` increments and a `tracing::warn!` fires with structured `node_id`, `input`, `expect_within_ms`, `elapsed_ms` fields. Independent of `trigger`: input deadlines are orthogonal to firing policy. `N` must be > 0. **A window that elapses while the input's data is sitting unserved is BACKLOG, not silence**: on a Data node's `trigger` input with signalled arrivals unserved, and on a per-set Sync node's trigger input whose frame is already the aligned set's member, the node is behind (its own `throttle_ms` cap or a `block` gate deferred the fire), so the window is reported (`expect_within_backlogged_count`, plus a `debug!` per window and one `info!` per regime) and *not* counted as a miss; the cost is that a producer which dies mid-backlog is detected only once the backlog drains, plus at most one more window. **That bound assumes the held head is eventually consumed, and the exception below is specific to the Unified drain discipline** (the default for macro data-trigger nodes; forced-Separate, `block`/`sample` and drain-ineligible cdylib paths use independent trigger/body subscribers, never re-offer a held body head, and so keep the one-window bound): under Unified, a COLLAPSED READ CHAIN, a latest-value context input declared before this trigger whose first message never arrives (the pre-first-delivery wait), re-offers the held head at every level boundary, so the backlog never drains and the watchdog stays in BACKLOG indefinitely, never reporting the dead producer; the diagnostic for that state is the held-head `warn!` (fired after a bounded streak of consecutive re-offers naming both causes and how to tell them apart), plus a climbing `expect_within_backlogged_count`. |
| `accumulate` | **Keep every message.** On each fire the node receives every frame that arrived on this input since its last fire, not only the newest. See [Accumulate inputs](#accumulate-inputs-keep-every-message) below. |
| `cap = N` | With `accumulate` only: the most frames one fire can hold. Default: 10. Range: 1 to 64. The cap is also the input's queue depth, so `depth` is not accepted with `accumulate`. On a topic listed in `multi_publisher_topics:` the queue depth ceiling is 16, so a larger cap there is refused when the graph is built. |
| `consume = fifo \| latest` | With `trigger` only: how the trigger input's queued frames become fires. `fifo` (the default) fires once per queued frame, in arrival order, each tick reading exactly that frame. `latest` fires at most once per scheduler step: the read drains the queue and serves the newest frame, and the older frames that read drained are not served and not counted. Use `latest` when a newer frame fully replaces an older one and the consumer can be slower than the producer (a policy or a controller reading a camera); see [A trigger input slower than its producer](#a-trigger-input-slower-than-its-producer). A frame no fire has read yet (the fire was deferred by `throttle_ms` or a `block` gate) is kept until a newer one arrives, so the deferred fire still reads it. A receive that fails at that drain drops the frame, and a fire on that step reads the error. The input's source topic is created with `subscriber_max_borrowed_samples = 3`, because the held frame stays borrowed through the next drain; on an external source a foreign publisher already created at the iceoryx2 default (2) fails the graph build loudly (start this graph first, or have the foreign side provision 3). An input on `block` or `sample(N)`, or on a hand-written `NodeEntry` without unified drain capability, is read through a second subscriber that counts arrivals: there the step fires the node only while the input's own subscriber still holds a frame, so a frame that lands after one step's arrival count and before that step's read is served by that read and fires nothing more. The host probes every stable node library, including macro nodes, Python nodes and the `--raw-ffi` template, through host-owned head operations. There is no export to add. Only a hand-written `NodeEntry` can lack the probe; it answers by implementing `probe_trigger_input` and returning `true` from `probes_trigger_input`. An entry without that capability fires on every counted arrival, and the graph build names its input once. `consume` on a non-trigger input is a compile error naming the distinction: a non-trigger input never fires the node and already reads the newest frame. On a trigger input of a `sync_window_ms` or `unbounded_sync` node `consume = latest` is a compile error: a Sync node fires once per aligned set. Applies identically to dylib-loaded nodes; the declaration crosses the cdylib FFI as an additive info-JSON key (`"consume":"latest"`, absent means `fifo`). A library built before the stable boundary is refused at load; rebuild it with `cerulion node build`. |

That is the COMPLETE `#[input(...)]` surface: `trigger`, `depth`, `backpressure`, `expect_within_ms`, `accumulate`, `cap`, `consume`.

> **Not accepted:** bare `fifo` / `lifo`, `max_age_ms = N`, and `filter = "fn_name"` are not input attributes. Writing one is a compile error: the generic unknown-attribute message, which names the SUPPORTED set (`trigger`, `depth`, `backpressure`, `expect_within_ms`, `accumulate`, `cap`, `consume`). Consumption order is `consume = fifo | latest` on a trigger input; there is no LIFO mode (serving a backlog newest first), and `consume = lifo` is refused naming the two accepted values.

#### Accumulate inputs: keep every message

A plain non-trigger `#[input]` is a latest-value read: when several frames arrive between two fires, the node reads only the newest. That loses data on a topic with many writers, such as `/tf`, where each writer publishes different transforms. In ROS 2 terms, a latest-value read is a depth-1 subscription, and a `/tf` listener needs every message, as a per-message callback gets. Mark such an input `accumulate`:

```rust
#[cerulion_node(period_ms = 10)]
#[derive(Default)]
pub struct TfBuffer {
    #[input(accumulate, cap = 16)]
    tf: TFMessage,
}

#[cerulion_node_impl]
impl TfBuffer {
    fn tick(&mut self) -> Result<(), NodeError> {
        for frame in self.tf.iter() {
            let transforms = frame.transforms(); // read each frame like a plain input
            // ...
        }
        Ok(())
    }

    #[on_event(input = "tf")]
    fn on_tf_overflow(&mut self, event: BackpressureEvent) {
        tracing::warn!(dropped = event.dropped, "tf frames dropped");
    }
}
```

- **What a fire receives.** `self.tf.iter()` yields every frame received since the last fire, each read the same way a plain input is read. `self.tf.len()` and `self.tf.is_empty()` count them. An empty accumulate input never skips the tick: a fire with no new frame runs and sees zero frames. If the node fires more than once in one step, the first fire receives the frames and later fires in that step receive none, so no frame is served twice. If the tick does not run (for example, another latest-value input has not delivered yet), the frames are kept for the next fire that runs.
- **Order.** Frames come oldest first by the wire publish timestamp, then by the wire sequence, then by the frame bytes. The order depends only on the frames, never on arrival order or on which writer the transport reads first, so two runs that receive the same frames serve them in the same order.
- **Cap and overflow.** At most `cap` frames are held. When more arrive before the next fire, the oldest frames by the order above are dropped. Each writer also has its own transport queue of `cap` frames, so a writer that publishes more than `cap` frames between two fires loses its oldest frames in that queue. Both kinds of drop are one count: `self.tf.dropped()` is the number dropped before this fire, `self.tf.dropped_total()` is the lifetime count, with no rate limit, and both also go into the input's `backpressure_drop_oldest_count`. The first fire that drops frames raises one `BackpressureEvent` with `policy = DropOldest`, `dropped` (frames dropped before that fire), `count_total` (the lifetime count) and `buffer_capacity` (the cap); a fire whose collect drops nothing re-arms it. The input holds one event for the handler at a time: while an earlier event is not yet handled, a new regime's event waits, keeps the counts and timestamp of the fire that opened it, and reaches the handler at a later fire after the earlier one is handled, even if that regime has closed by then. A newer regime that opens while an event still waits replaces it; `count_total` still counts every drop. One loss is not countable: queue drops from a writer before this input received any frame from that writer, because there is no earlier sequence number to measure the gap from.
- **Firing.** An accumulate input never fires the node. The node needs `period_ms`, `external` or a separate `#[input(trigger)]`, and its accumulate inputs are collected each time it fires; a node whose only inputs are accumulate inputs and that declares none of these is a compile error that says so.
- **State capture.** A node's captured state carries its accumulate inputs: the frames no fire has received yet and both drop counts, after the node's own fields. A node resumed from that state serves the same frames and reports the same counts as the run that was captured. As for every input policy, a backpressure event not yet handled and the open overflow regime are not part of the captured state: a resumed node starts with no pending event and an armed regime, so its first overflowing fire raises a new event. Whole-run replay is unaffected, because it re-executes the collects from the recorded frames. Restoring state captured from a node with different accumulate inputs (added, removed or renamed) is refused, naming the input. The captured state does not record the cap, so a changed cap is refused only when an input holds more unreceived frames than its new cap. A refused restore is the error `StateError::AccumulateRestore`; `StateError` is `#[non_exhaustive]`, so a `match` on it outside `cerulion_core` needs a `_` arm.
- **Step boundary.** The frames are collected at the step boundary, at the same point a latest-value input takes its snapshot, so a producer firing in the same level never changes what this fire receives.
- **Node kinds.** The read works the same in an in-process node and in a node built as a cdylib and run by `cerulion graph run`, because the buffer lives inside the node itself.
- **Refused combinations** (compile errors that list the accepted keys `cap = N`, `backpressure = drop_oldest` and `expect_within_ms = N`): `accumulate` with `trigger` (a trigger input already serves every frame, one fire per frame), with `backpressure = block` (block paces the producer instead of dropping at the cap), with `backpressure = sample(N)` (decimation drops the frames accumulate keeps), and with `depth` (use `cap`). A `cap` outside 1 to 64 and a `cap` without `accumulate` are refused too. The `cerulion` commands that read a node's source (`cerulion node info`, `cerulion graph run` and the others) refuse the same forms.
- **Cost.** Each frame is copied once, into a slot the node reuses on every fire; once each slot has held a frame of the largest size the topic carries, the read allocates nothing.

### `#[output(...)]` field attribute

Declares an output port. Field type is the schema marker.

Give every output a node declares an entry with its `schema:` under that
node's `outputs:` in the graph YAML: the graph creates a publisher only for a
listed output, and a `#[cerulion_node]` node fails every tick for an output
with no publisher. `cerulion graph run` refuses a graph in which a
`#[cerulion_node]` node declares an output that its entry does not list. The
error names the node and the output, and the graph does not start.

| Form | Meaning |
|---|---|
| `#[output]` | The canonical form, for EVERY schema, fixed-only or variable. Nothing to declare per field: assignment resolves fixed vs variable at compile time (see below). |
| `#[output(promise_within_ms = N)]` | **QoS publisher-side commitment.** Promise to publish on this output every `N` ms. If `N` ms elapse without a publish, the node's `promise_within_missed_count` increments and a `tracing::warn!` fires. `N` must be > 0. |

That is the COMPLETE `#[output(...)]` surface: bare, or `promise_within_ms = N`.

> **Not accepted:** the `#[output(data, encoding)]` variable-field lists and `#[output(complex(header))]` are not output attributes. Variable-field assignment needs NO declaration. Every `self.<port>.<field> = expr` is rewritten to a uniform fallible write (under the hood: a codegen-emitted `__cer_assign_<field>(…)?` shim on the generated schema type resolves fixed-vs-variable at compile time). Writing one of the removed forms is a compile error that says `#[output]` takes no field list and tells you to assign the field in the node body instead.
>
> **Reserved prefix:** schema field names beginning with `__cer` are reserved for this generated plumbing and rejected at codegen time.

### `#[param(...)]` field attribute

Declares a typed setting on a PLAIN field, not a port. The field type is the param
type, the node reads it as `self.<field>`, and a graph file sets it per node under
`params:` (see [Graph YAML reference](#graph-yaml-reference)). A value is fixed at graph
load for the whole run: the precedence is the `default` on the attribute, then the graph
file. A param supplies a VALUE for a knob the node declares; it never changes any other
node fact (trigger policy, period, depth, schema).

```rust
#[cerulion_node(period_ms = 10)]
struct Controller {
    #[output]
    cmd: Twist,
    #[param(default = 2.0, min = 0.0, max = 5.0, description = "proportional gain")]
    gain: f64,
    #[param(default = "base_link")]
    frame_id: String,
    #[param(default = true)]
    enabled: bool,
}
```

| Key | Meaning |
|---|---|
| `default = <literal>` | Required. The value the node holds when the graph sets none. It must have the field's type exactly: a float field takes `2.0`, never `2`; an integer must fit the field's width. |
| `min = <literal>`, `max = <literal>` | Inclusive bounds, on integer and float fields only. A graph value outside them is refused at load. |
| `description = "..."` | Shown by `cerulion node info`. |

Field types: `bool`, `i8` to `i64`, `u8` to `u64`, `f32`, `f64`, `String`, written bare or
by their standard path (`std::string::String`); another type of the same name
(`my::String`) is refused. Names are flat:
a param is a struct field, so `gain`, never `motor.gain`; a dotted key in `params:` is an
unknown name. A raw-identifier field keeps its name without the prefix: `r#type` is the
param `type`.

That is the COMPLETE `#[param(...)]` surface. Rejected at compile time, each with a message
that names the field and the fix: any other key (the error lists the four above), a missing
`default`, a `default`, `min` or `max` of the wrong type or outside the field's width,
`min` above `max`, a `default` outside the bounds, bounds on a `bool` or `String` field, a
field that is also an `#[input]` or `#[output]`, a second `#[param]` on the same field, a
field under `#[cfg]` or `#[cfg_attr]` (every param exists in every build), a
`#[cerulion(reconstruct)]` field (a param is never node state, so the key adds nothing),
and `live`, which is reserved and not supported (a param
cannot be changed while the graph runs).

The resolved values are written into the fields before the node's own `init` runs, so
`init` and the first tick both read them, and they are plain field reads on the tick path:
no lookup, no allocation. A recording carries the values in force in its effective graph,
every declared param with the graph's value or the default, and `bag play --resim` applies
the recorded values, not the current graph file and not a default that changed since.

A param is not node state. A node's captured state leaves every `#[param]` field out: it
is not captured, a restore leaves it alone, and it is not part of the state shape, so
changing a param's type or name never invalidates a recorded anchor. A resume from a
mid-run anchor (`bag play --resim` on a bag that begins mid-run) keeps the values in force
for the resumed graph and first compares them with the values the recording names for each
restored node. A recording names every declared param and a value is fixed for the run, so
those are the values at every anchor it took. Any difference, including a param the
recording names no value for, refuses the resume with exit 2 and one line per param:
`node '<id>' param '<name>': recorded <value>, current <value>`. Pass
`--allow-param-change` to resume on the current values instead; each difference is then
logged as a warning, and a recorded param the node no longer declares is left out of the
resumed graph rather than refused as an unknown name. A float is compared bit for bit, so
a recorded `-0.0` against a current `0.0` is a difference.

Because a value is fixed for the run, a node must not write a `#[param]` field, in `init`
or in `tick`. An anchor does not carry the field, so a resume would run on the graph's
value instead of the one the node held live. A state capture checks each param against
the value it held when `init` began and refuses once one differs, naming the param. Keep a
value the node changes in a plain field: it is state, captured and restored like any other.

**For ROS 2 users.** The same concepts, in Cerulion's form:

| ROS 2 | Cerulion |
|---|---|
| `declare_parameter("gain", 2.0)` in the constructor | `#[param(default = 2.0)] gain: f64` on the struct |
| `ParameterDescriptor` with `floating_point_range` / `description` | `min`, `max`, `description` on the same attribute |
| `get_parameter("gain").as_double()` | `self.gain` |
| `--ros-args -p gain:=2.5` / a params file keyed by node name | `params:` on the node's entry in the graph file |
| A type mismatch is refused when the parameter is set | A type mismatch, an unknown name or an out-of-range value is refused when the graph loads, before any node runs |

Deliberate differences: no wildcards (`/**:`) and no node-name keyed params file, because
values live on the node entry in the one graph file; no type tags (`!!str`), because the
field type decides and nothing is coerced, so a `String` param given `off` keeps the string
`off`; no runtime set or parameter events, because a value is fixed for the run.

### Inside `tick()`

| Pattern | Effect |
|---|---|
| `self.<port>.<fixed_field>` (read) | Reads directly from shared memory via Deref. Zero copy. |
| `self.<port>.<var_field>()` (read) | Variable-field reads are ACCESSOR METHODS: `self.scan.ranges()` returns `&[f32]` borrowed from SHM; string fields return `Result<&str, WireError>`. The un-parenthesized `self.<port>.<var_field>` is a write-only marker: reading it compiles but yields nothing useful and fires a deprecation warning pointing at the accessor. |
| `self.<port>.<field> = expr` (output) | ONE rule for fixed AND variable fields: macro-rewritten to the fallible `__cer_assign_<field>(&expr)?` shim, which writes directly into shared memory (zero copy; variable fields do one boundary memcpy from `expr`). The `?` propagates `TransportError` as `NodeError::Transport`. |
| `self.<port>.<var_field>.fill_from(producer)?` (output) | **Zero-copy producer-callback write.** Macro-rewritten to `__cer_fill_from_<var_field>(producer)?` on the SHM type. Producer (closure, `SliceSource`, or `impl FillFrom`) receives `&mut [T]` directly into the iceoryx2-loaned region; no intermediate `Vec`. See [`FillFrom`](#fill_from-zero-copy-producer-writes). |
| `self.<non_port_field>` | Plain Rust state. |
| `self.now_ns()` | Active-source time in ns; **determinism-safe** (reads the graph's active clock: Real live / Virtual replay / External). The read node logic should use. |
| `self.real_ns()` | Raw hardware monotonic ns; always-on, **NON-deterministic** (benchmarks / explicit real-time only; not replay-safe). |
| `self.virt_ns()` | `Some(ns)` only under `VirtualClock` (replay/test); `None` otherwise. |
| `self.ext_ns()` | `Some(ns)` only under `ExternalClock` (external time master); `None` otherwise. |
| `self.request_shutdown()` | Signal the runtime to drain & exit gracefully. |
| `?` | Standard `Result<>` propagation. `TransportError` and `std::io::Error` convert to `NodeError` automatically. |

Misuse shapes are diagnosed at compile time:

| Shape | Diagnostic |
|---|---|
| `self.<port>.<var>[i] = x;` / `self.<port>.<var> += expr;` | Targeted error: "…unsupported on variable-length fields. Replace the whole value with `self.<port>.<var> = expr`, or write incrementally with `self.<port>.<var>.fill_from(\|buf\| …)`." |
| `let x = self.<port>.<var>;` / `&self.<port>.<var>` | Compiles, but the value is a useless write-only marker; a deprecation warning points at the `<var>()` reader accessor. |
| `self.<port>.<var>.push(x);` and other non-`fill_from` methods | Rustc "no method" error naming the generated marker type; use `=` or `fill_from`. |
| `self.<port>.<field>` inside a macro argument (`tracing::debug!`, `format!`, …) | Targeted error: the rewriter does not descend into macro token streams; hoist it: `let v = …; tracing::debug!(…, v);`. |

**Helper methods that write port fields must return `Result`.** Every rewritten assignment carries `?`, and a `()` method can never use `?`; the macro rejects it with a targeted error instead of rustc's generic E0277. Before/after:

```rust
// REJECTED: `()` helper writing a port field
fn set_speed(&mut self) { self.cmd_vel.x = 0.3; }

// OK: return Result and propagate at the call site (tick unchanged otherwise)
fn set_speed(&mut self) -> Result<(), NodeError> { self.cmd_vel.x = 0.3; Ok(()) }
// in tick(): self.set_speed()?;
```

**The same rule applies inside closures.** A port write inside a closure
that cannot use `?` (e.g. `for_each`, `map`) fails with rustc's E0277:
the injected `?` needs a `Result`-returning context. Two remedies:

```rust
// REJECTED: `()`-returning closure writing a port field
detections.iter().for_each(|d| { self.out.count = d.id; });   // E0277

// Remedy 1 (hoist): compute in the closure, write outside it.
let last = detections.iter().map(|d| d.id).last().unwrap_or(0);
self.out.count = last;

// Remedy 2: use a fallible combinator; the closure returns Result.
detections.iter().try_for_each(|d| -> Result<(), NodeError> {
    self.out.count = d.id;
    Ok(())
})?;
```

### Inside `init()`: reading configuration off the `NodeContext`

`init(&mut self, ctx: &mut NodeContext)` hands you the node's context. The part
of it you reach for routinely is configuration:

| Pattern | Effect |
|---|---|
| `ctx.env_str("KEY", "fallback")` | Read a string setting, returning the fallback when the key is absent. |
| `ctx.env("KEY", default)` | Read and parse a setting as any `FromStr` type. Returns `default` when the key is absent **or** the value doesn't parse, and an unparseable value fires a `tracing::warn!` carrying the key, the raw text and the target type, so a typo'd number shows up in the log instead of silently becoming the default. |

**Both read a snapshot of the environment taken when the graph was built, never
live `std::env`**, so every read in a run returns one fixed value. Three consequences,
each a contract the runtime holds you to:

- The value a node reads on its first tick is the value it reads on every later
  tick. Nothing done to the process environment after the graph was built
  reaches it; setting the variable and removing it both leave the node reading
  what was there at build time.
- A key unset at BUILD time returns the default forever; exporting it afterwards
  does not reach the node.
- There is no live fallback anywhere. A context built outside a graph runtime
  carries an empty snapshot, so every key returns its default rather than
  quietly reading the real environment.

Nodes therefore read the configuration their own run started with. A
variable whose name or value is not valid UTF-8 is not in the snapshot, so
`ctx.env` and `ctx.env_str` return the default for it. A resim
does not restore the recording's environment: its nodes read the environment of
the shell the resim runs in. The resim compares that environment with the record
the bag carries, warns by name about each differing variable that can change the
re-execution, and counts the other differing variables in one NOTE line (see
`cerulion bag play --resim`). A variable only your node code reads is in that
count when the recording had it set and it is missing now or its value (or, for a
hashed entry, its hash) differs. One set only in the resim's shell is not
reported anywhere, and a bag recorded with `--record-env none` compares names
only, so set such a variable as it was at record time before you trust a resim
that depends on it. Calling `std::env::var` in node code bypasses all of it; see
[the determinism lint](#the-determinism-lint).

### Only outputs you write are published (lazy-loan)

**An `#[output]` port your tick never writes is never loaned, never
published, and never discarded: it's a zero-traffic non-event.** The macro
loans an output's shared-memory slot ON THE FIRST WRITE to it (via any
write form: `self.out.f = …`, `self.out.set_…(…)`, `self.out.…fill_from(…)`,
a nested-field write, or a helper that writes it), not at tick start. So a
SPARSE writer, a node that leaves some outputs untouched on a given tick
(a bridge whose empty-queue tick writes nothing; a multi-output node writing
a different subset each tick), pays nothing for the outputs it skips:

- A skipped FIXED-schema output ships no frame at all (a zero-default frame every
  tick would be fabricated data).
- A skipped VARIABLE-schema output raises no loud "dropped without
  writing all declared variable fields" discard error on an empty tick
  (without lazy loan a sparse writer would log one such error per empty tick).

A per-skipped-port `tracing::trace!` (off by default) surfaces which outputs
a tick skipped for on-demand debugging; there is no counter (a healthy sparse
writer would grow it unboundedly).

> **A bare READ of an output field also counts as a touch**: `let cur =
> self.cmd.x;` on an `#[output]` port routes through the same get-or-loan
> receiver, so it LOANS the slot, just as a write would. This is intentional
> (a rare bare use loans on demand). What
> happens next depends on the schema:
>
> - **Fixed-only output** (the `cmd.x` example): on an `Ok` tick the loaned
>   slot PUBLISHES: a zero-default frame you did not mean to send.
> - **Variable-schema output**: the loan wrote no variable fields, so it hits
>   the all-variables gate and is DISCARDED with the loud once-per-regime
>   "dropped without writing all declared variable fields" error: no frame at
>   all, and an error every regime.
>
> Either way it is a bug. Keep per-tick state in your struct fields and read
> your INPUTS; do not read your OUTPUT fields for state.

**A tick that returns `Err` publishes NOTHING.** Every output the
tick DID loan (i.e. wrote to) before the error is released back to shared
memory without sending, whether it wrote some fields or every field (staged
nested writes included; staging is dropped without flushing). This covers
"complete-write-then-Err" for variable schemas. Framework-side failures inside
the tick get the same treatment: an input frame that fails schema validation
(or any other transport error surfaced through the tick) discards the loaned
outputs identically. Under the hood a loaned output is publish-DEFERRED from
the moment the write loans it, and only a fully successful tick arms it, so
ANY early exit (including a panic) publishes nothing, by construction.
**"Fully successful" means the tick BODY genuinely ran and returned
`Ok(())`**, not merely that the node's `tick()` entry point returned without
error. A no-op tick (the "Non-trigger (latest-value context) inputs" case
above: an undelivered non-trigger input collapses the WHOLE tick before the
body ever runs) never writes anything either, so, like a skipped output,
nothing loans and nothing publishes.

- A LOANED-but-INCOMPLETE output (you wrote SOME, not all, of a variable
  schema's fields, then the tick succeeded) still discards LOUDLY: the
  "dropped without writing all declared variable fields" `error!` fires
  (flood-latched once per regime). Lazy-loan changes when the loan
  happens, not this partial-write safety net.
- The tick error itself is the loud signal: it is returned to the runtime,
  logged, and the fire is still recorded (`fire_count` counts failed ticks).
  Each discarded loaned output additionally emits a `tracing::debug!`
  breadcrumb naming the topic.
- No discard-noise on the error path: a failed tick does not ALSO fire the
  unwritten-variable-field error or a staged-flush error; the discard
  preempts both.
- Publishing happens when the tick's loaned output proxies finalize at tick
  end; if a frame was already sent before the error, it stays sent; errors
  never un-send.
- The wire `timestamp_ns` is stamped at loan time, which under lazy-loan is
  the port's first-write time (not tick-start). This is replay-safe: the
  gating clock does not advance mid-step in deterministic runs, so every write
  in a tick reads the same time.

#### Fieldless outputs (heartbeats/pulses): `emit()`

A **zero-field** output schema (`std_msgs/Empty` and any other message with
no fields) has no field to write, so lazy-loan gives it nothing to trigger
the loan. Publish one with the explicit `emit()` gesture:

```rust
use native_ros2_messages::std_msgs::Empty;

#[cerulion_node(period_ms = 100)]
#[derive(Default)]
struct Heartbeat {
    #[output]
    pulse: Empty,
}

#[cerulion_node_impl]
impl Heartbeat {
    fn tick(&mut self) -> Result<(), NodeError> {
        self.pulse.emit()?;   // publish one Empty frame this tick
        Ok(())
    }
}
```

`emit()` follows the exact same rules as any other write: calling it loans the
port (the publish intent), and the frame ships when the tick returns `Ok(())`.
A fieldless output you DON'T `emit()` on a tick is a zero-traffic non-event,
exactly like an unwritten fielded output, so a conditional `if beat {
self.pulse.emit()?; }` publishes only on the ticks you choose.

`emit()` exists ONLY on zero-field schemas. Calling it on an output that has
fields is a compile error (no such method); those ports publish by writing a
field.

### `fill_from`: zero-copy producer writes

For sources that produce bytes (or typed elements) into a destination buffer (cameras, codecs, file ingest, network reads), `fill_from` hands the producer the SHM-loaned `&mut [T]` directly. The framework handles loan + commit; the producer just writes.

```rust
use cerulion_core::prelude::*;          // FillFrom + SliceSource
use native_ros2_messages::sensor_msgs::Image;

#[cerulion_node(period_ms = 33)]
#[derive(Default)]
struct CameraNode {
    #[output]
    image: Image,
    // Your device handle (any type with a `Default`). A handle is rebuilt, not
    // captured, so say so: without this attribute the state derive refuses the
    // field at compile time. See `#[derive(CerulionState)]` below.
    #[cerulion(reconstruct)]
    driver: MyCameraDriver,
}

#[cerulion_node_impl]
impl CameraNode {
    fn tick(&mut self) -> Result<(), NodeError> {
        const WIDTH: u32 = 1920;
        const HEIGHT: u32 = 1080;
        const BYTES_PER_PIXEL: u32 = 3;              // rgb8

        self.image.width = WIDTH;
        self.image.height = HEIGHT;
        self.image.encoding = "rgb8";
        self.image.step = WIDTH * BYTES_PER_PIXEL;   // bytes per row
        self.image.header.frame_id = "cam0";         // nested write, see below
        self.image.header.stamp.sec = 0;

        // Closure form: producer writes directly into SHM. A packed frame is
        // `height * step` bytes; a shorter fill describes fewer rows than
        // `height` claims.
        self.image.data.fill_from(|buf: &mut [u8]| {
            let n = self.driver.read_frame_into(buf)
                .map_err(|e| TransportError::NodeError {
                    node_id: "camera".into(),
                    reason: e.to_string(),
                })?;
            Ok(n)  // bytes written; framework truncates the loan to N
        })?;
        Ok(())
    }
}
```

Three ways to satisfy `fill_from`:

| Producer form | Use when |
|---|---|
| Closure `FnMut(&mut [T]) -> Result<usize, TransportError>` | Inline write logic, ad-hoc adapters |
| `SliceSource::new(slice)` | You already have a `&[T]` (drains progressively on repeated calls) |
| Custom `impl FillFrom<T> for MyStruct` | Reusable driver shims (`V4l2Camera`, `MyRealsenseDriver`, …) |

Key semantics:

- **Reserves remaining capacity**, calls producer, then truncates the cursor + offset-table entry to the actual elements written. The producer can write fewer elements than the loaned region; the framework finalizes the size.
- **Producer errors propagate** via `?` as `TransportError`. The cursor is rewound and the field is NOT marked written, so `OutputProxy::Drop` refuses to publish a partial frame.
- **Producer panics** propagate via Rust unwind; the publish gate stays closed (same end state as `Err`).
- **Defensive clamp**: if a buggy producer returns `written > dst.len()`, the framework clamps to `dst.len()` before committing.
- **`T` defaults to `u8`**. For typed-array fields (`DynamicArray<f32>` etc.), the producer closure takes `&mut [f32]` directly: `self.imu.samples.fill_from(|buf: &mut [f32]| { ... Ok(n) })?`.
- **String fields**: producer hands raw `&mut [u8]` and is responsible for valid UTF-8. The reader emits `WireError::InvalidUtf8` on misuse.

### Nested field writes (leaf-assignment sugar)

Write into a nested sub-message by leaf assignment, at any depth, the same `self.<port>.<field> = expr` sugar, extended through the dots:

```rust
// std_msgs/Header is Image's `header` field; Header has `stamp` (a
// builtin_interfaces/Time) and `frame_id` (a string).
self.image.header.frame_id = "cam0";   // variable leaf, 1 level of nesting
self.image.header.stamp.sec = 5;       // fixed leaf, 2 levels of nesting
self.imu.orientation.x = 1.0;          // fixed nested (Quaternion), 1 level
```

Any nested write is macro-rewritten to a fallible closure chain
(`__cer_<port>.__cer_with_nested_<f1>(|v| … v.__cer_assign_<leaf>(…))?`), so
the **same fallibility rule applies**: each nested write carries `?`, and a
helper that writes nested port fields must return `Result` (a `()` helper is
rejected with the same targeted error as flat writes). `fill_from` composes
through the nesting too: `self.image.header.frame_id.fill_from(producer)?`.

**`with_<field>`: the closure alternative.** For several writes into one
nested field, or to keep a nested writer in scope, use the generated
`with_<field>` closure API:

```rust
self.image.with_header(|h| {
    // Inside the closure `h` is the nested writer directly (NOT `self.<port>`),
    // so use its setter methods for variable leaves and direct assignment for
    // fixed leaves (the `self.<port>.<f>.<leaf> = …` sugar is only rewritten
    // outside the closure).
    h.set_frame_id("cam0")?;
    h.stamp.sec = 5;
    Ok(())
})?;
```

Repeated `with_<field>` / sugar calls on the SAME field **accumulate** (they
resume the staged state: the second call sees the first's writes). This
holds at every depth: a nested field's own staged sub-fields (e.g. the
`header` inside a nested `joint_trajectory`) persist across separate chains
within one tick and flush together, bottom-up, at publish.

**Reads are NOT sugared.** `let s = self.image.header.stamp.sec;` reads
through Deref like any fixed read; a bare variable-field READ
(`self.image.header.frame_id` without `()`) stays the write-only marker with
the deprecation-warning-points-at-the-accessor behavior. Only `=` and
`.fill_from(...)` on a nested path are rewritten.

**Schema-blind cost (E0599).** The rewriter cannot know a segment's field
kind, so a nested path routed through a *non-nested* field
(`self.image.data.len = 3`, where `data` is a plain `uint8[]`) compiles to a
call to a `__cer_with_nested_data` method that does not exist: a rustc E0599
naming a `__cer_*` method. That is the accepted cost of the declaration-free
design; the diagnostic points at generated plumbing, never silently compiles.

**One write mechanism per nested field per message.** Mixing the staged leaf
sugar (`self.image.header.<leaf> = …` / `with_header(…)`) with a whole-field
write (`self.image.header = bytes` / `set_header_bytes` / `loan_header_bytes`
/ `fill_from_header_bytes`) on the SAME field within one tick is a loud
`TransportError::NestedWriteConflict` (rejected in BOTH orders: the staged
flush runs at publish time, so either order would silently clobber). Write
each nested field by exactly ONE mechanism. This guard is for **complex
(variable) nested fields only** (e.g. `Image.header`): a **fixed** nested path
(`self.imu.orientation.x`) lands immediately in disjoint shared memory and is
plain last-write-wins, no guard.

**The every-variable-field rule extends to nested schemas.** Just as an output
schema discards its frame if any of ITS variable-length fields is unwritten, a
staged nested field must write EVERY variable-length field of its OWN schema
each tick, or the frame is discarded with a `NestedWriteConflict`-sibling
`TransportError::NestedChildIncomplete` naming the dotted `<parent>.<child>`
location, at ANY depth: a depth-2 miss names the full user-writable path
(e.g. `joint_trajectory.header.frame_id`), so the message's suggested
assignment always compiles from the port.
Example: writing only `self.image.header.stamp.sec` (a fixed leaf)
but never `self.image.header.frame_id` (Header's lone variable field) discards
the frame; write `frame_id` too, or write the whole `header` as bytes. Fixed
child leaves stay ungated (they default to zero), the same fixed/variable
asymmetry the top-level schema has.

### `#[derive(CerulionState)]`: state a capture can restore

A Flashback capture and a `bag play --resim` restart both need to put a node
back the way it was, which means capturing the node's own fields. **Your node
struct does not need this derive**: `#[cerulion_node]` emits the same
machinery itself, so an ordinary node costs zero extra lines. You reach for it
on the types your node HOLDS: the `Pose`, the `PadState`, the `SampleQueue`.
It is also the fix the compiler already names when a field cannot be captured.

```rust
use cerulion_core::state::CerulionState;

#[derive(CerulionState)]
struct Pose { x: f64, y: f64 }
```

Most fields need nothing. The per-field escapes, for the exceptional field:

| Attribute | Meaning |
|---|---|
| `#[cerulion(reconstruct)]` | A HANDLE: not captured, and left untouched on restore. Use it for something that must be rebuilt rather than restored (a connection, a device). |
| `#[cerulion(serde)]` | Capture through the field's own `Serialize` / `Deserialize` instead of Cerulion's walk. |
| `#[cerulion(unordered)]` | A hash-like container whose key has no total order; captured in iteration order. |

A resource type the framework already recognises (`File`, `TcpStream`,
`JoinHandle`, a `Box<dyn Trait>`, `Arc<TransportManager>`) is treated as
`reconstruct` **without** the attribute, so you only write one where the
framework cannot tell. An unknown key inside `#[cerulion(...)]` is a compile
error, never a silently ignored one.

### `NodeError` variants

You return `Result<(), NodeError>` from `tick`/`init`/`shutdown`. The variants you'll typically construct:

| Variant | When |
|---|---|
| `NodeError::Logic(String)` | Recoverable logic error. |
| `NodeError::InvalidInput { input, reason }` | An input message failed validation. |
| `NodeError::Fatal(String)` | Unrecoverable. Returned from `tick`, it STOPS the node (see below). |
| `NodeError::Custom(Box<dyn Error + Send + Sync>)` | Wrap any other error type. The `Send + Sync` bound is real: an error type that is not both cannot be boxed into it. |
| `NodeError::Transport(TransportError)` | Auto-converted from `?` on transport calls. |
| `NodeError::Io(std::io::Error)` | Auto-converted from `?` on `std::fs` / `std::io`. |

You typically do **not** match on `TransportError` variants; they're framework-level. Just `?` them.

#### What each error kind does

Every variant except `Fatal` is logged (`node tick failed`, flood-suppressed per reason) and counted, and the node keeps firing on its trigger as before. An erroring tick publishes nothing.

`NodeError::Fatal` from `tick` stops the node for the rest of the run:

- The scheduler does not fire it again, so it publishes nothing after the tick that returned the error. The rest of the graph keeps running.
- The log carries ONE error line naming the node, the kind and the message: `node returned a fatal error and is stopped; it will not fire again in this run node_id=<id> kind=fatal error=<message>`.
- Downstream nodes see the silence through their usual QoS: an input with `expect_within_ms` counts missed windows (`expect_within_missed_count`) and raises its `ExpectWithinEvent` as for any silent upstream. The `#[on_event]` handler runs on the consumer's own tick, so a consumer triggered only by the stopped node's data never runs it (it is never fired again); its missed-window counter is the signal, or give it a `period_ms` trigger. The stopped node's publishers stay open, so a fatal stop raises no `LivelinessEvent`.
- `cerulion graph run` exits with status **3** when you stop it, after one `Error: node '<id>' stopped on a fatal error: <message>` line per stopped node. In a multi-process run (the default for an unpartitioned graph on Unix, or a `process_groups:` graph) that line comes from the node's worker, which exits 3; the supervisor then names each such worker group on its own `Error:` line and also exits 3. `<message>` is the node's own error text (`Fatal error: lidar lost` for `NodeError::Fatal("lidar lost")`), the same for an in-process node and a built cdylib. A worker that exits 3 is not a crashed worker, so the run is not reported as degraded.
- An `external` node's wake source stops waking the live loop when the node is stopped, so a device fd that stays ready (a camera whose peer hung up) costs no CPU after the stop. Nothing reads that source again.
- The stop counts as a node death for Flashback: a live run's window recorder takes ONE capture for the node, with detail `returned_fatal_error`, as it does for a node that panicked. A replay takes none.
- The stop is part of the recorded run. `bag play --resim all --verify` on a `graph run --record` bag re-executes the node, which returns `Fatal` at the same step, and passes (exit 0). This holds for a multi-process recording too: the schedule check expects no fire of the node after the step that stopped it, and a recorded fire after that step is still a schedule divergence (exit 6). The node must read the same configuration at resim as it did live. From trace format 12 the recording also holds the stop itself, at the fire that made it, and the resim holds the re-executed stop to it: a node that stops at another fire, for another cause or not at all is a schedule divergence (exit 6), even when no fire after it differs. Two stops are not held to the recording: an `external` (driver) node's, since a resim never gives a driver its device, and a stop in a short rank's tolerated ragged tail, which is tolerated with the re-fire that made it.
- A bag that begins after the stop, such as a Flashback capture taken later in the run, states it in its checkpoint from trace format 10. `bag play --resim all` then keeps the node stopped, with each `block` slot it held as a consumer released, expects no fire of it, and lists it under `resume.stopped_at_anchor` in the `--report` JSON. A bag that fires such a node in a step the resim executes is refused before the first replayed step (exit 2). A bag recorded below format 10, a node that saves no state (it writes no checkpoint part), and a checkpoint whose part for the node was skipped or torn cannot state the stop, so the resumed replay cannot tell the stopped node from a running one that never fired; [replay footguns](replay_determinism_footguns.md) says what it reports then.

`Fatal` from `init` fails the graph build, like any `init` error (the run exits 1 before it starts). `Fatal` from `shutdown` is logged like any `shutdown` error: the node is not reported as stopped and the exit status does not change.

```rust
#[cerulion_node_impl]
impl Lidar {
    fn tick(&mut self) -> Result<(), NodeError> {
        if self.frames_lost > 10 {
            // The sensor is gone: stop this node, keep the rest of the robot running.
            return Err(NodeError::Fatal("lidar stopped sending frames".to_string()));
        }
        Ok(())
    }
}
```

The stable boundary carries the node error kind with its diagnostic. Rust macro
nodes, the `--raw-ffi` template, and Python nodes preserve every kind across the
boundary, including `Fatal` (`cerulion.FatalNodeError`). Existing libraries from
the earlier Rust boundary are refused at load and must be rebuilt with
`cerulion node build <TYPE>`.

---

## Graph YAML reference

Graph YAML carries **topology and values**: `id`, `type`, `inputs`,
`outputs` and the node's `params:` (or, for a stock ROS 2 process launched beside the
native nodes, `id` plus a `ros2:` block; see
[`ros2:` entries](#ros2-entries-stock-ros-2-nodes-in-the-same-graph)).
Trigger policy lives on the node's macro
(`#[cerulion_node(period_ms = N)]`, `#[input(trigger)]`, etc.) and
is the single source of truth. Graph YAML once accepted a
parallel `policy:` block that overrode the macro; that path is
gone; a node that needs different policies in different graphs
should be different node types.

Rust callers that build or parse a `GraphConfig` can pass it to
`cerulion_core::graph::validate_graph_config` to obtain a read-only
`ValidatedGraphConfig`. This applies the default configuration checks;
checks that need loaded node metadata still run when building the graph.

A graph is named by its FILE: `graphs/perception.yaml` is the graph
`perception`, and that stem is what every surface uses: the run directory,
the bag filename stem, the trace/state ring tags, Flashback capture names and
the `graph=` field on every log line. There is no `name:` key to keep in sync
with it.

**Every key is checked, with exactly one exception.** A key the format does
not define (a misspelling like `dpeth: 32`, or a leftover legacy
`policy:` block) is a loud parse error naming the offending key and listing
the accepted ones, not a setting silently dropped on the floor.

The exception is `name:`. It is read and ignored by design: the
file stem is the graph name, so a legacy `name:` still parses, and one that
DISAGREES with the stem gets a single deprecation `warn!` at load naming both
values. Delete the line to silence it. Nothing else is grandfathered: "an old
graph file still loads" is true of `name:` and of nothing else.

The identity itself has a representability bound: it names an iceoryx2 node,
which admits only ASCII below U+0080 and at most 128 bytes, and the cap
applies to the COMPLETE node name, prefix included, so the identity's own
budget is 119 bytes on a `graph run` (`cerulion_{identity}`) and 112 on a
resim (`cerulion_replay_{identity}`). An identity that breaks either rule
(an accented or emoji name is refused even though it is valid UTF-8) gets a
typed refusal naming the identity, the constraint it broke (both numbers on
the length arm), and the remedy: rename the graph, or the bag, and re-run.
Never a panic. The refusal fires on the paths that mint the identity
verbatim: a single-process `graph run`, `graph profile`, and a resim (the
exit-2 not-replay-grade arm). A MULTI-PROCESS run's worker and supervisor
node names sanitize the graph's bytes (non-ASCII becomes `_`) and so proceed
without it; the sanitized name is a process-naming convenience there, not
the recording identity.

That boundary reaches your BAGS. An older bag may embed the on-disk `graphs/<name>.yaml` rather than the effective config the
run executed, so if that file carried a `policy:` block the key travels into
the bag and `bag play --resim` refuses it (exit 2) naming the key and the
attachment. The recording itself is fine; its embedded graph is stale.

**To fix it: `cerulion bag migrate <bag>`** (see the CLI reference above). It
writes a NEW bag (the same recording, with the undefined keys taken out of its
embedded graph), lists every key it removes before writing anything, and never
touches the original.

If the graph has simply moved on since, re-recording from the current graph is
the better answer; migration is for a recording of something you cannot do
again.

```yaml
args:                           # optional; launch arguments with defaults, referenced as ${name} in
  use_sim: false                #   `prefix`, an output's `topic`, an input's `source` and `params:`
  robot_name: go2               #   values, and overridden at launch: `graph run <NAME> use_sim:=true`
                                #   (see Launch arguments)
prefix: my_robot                # optional; defaults to hostname (.local stripped). Topic resolution is "/<prefix>/<node_id>/<port>".
nodes:
  - id: camera                  # required; unique within the graph
    type: camera                # required; must match a nodes/<type>/ folder
                                # (policy comes from the macro: `#[cerulion_node(period_ms = 33)]`)
    outputs:
      - name: image             # required; matches an #[output] field name
                                # optional `topic: /abs/name` publishes to that ABSOLUTE topic instead (see Topic naming)
        schema: sensor_msgs/Image # required (`validate_graph` REFUSES an absent or
                                #   malformed one, so `cerulion graph run` and `graph validate`
                                #   both fail rather than defaulting it silently); matches the
                                #   field's Rust type. `pkg/Type`, `pkg::Type`, or a bare name
                                #   for a schema in this workspace's `schemas/`
        max_slice_len: 134217728 # optional; falls back to <T>::MAX_SLICE_LEN, then 128 MiB + warn
        history_size: 8         # optional; iceoryx2-native per-publisher history for late joiners (default 0; max 64 = MAX_CONSUMER_DEPTH: replays through consumer queues capped at that depth, so a larger history can't be delivered in full). Late joiners receive history even from a QUIESCENT producer that has stopped publishing (the runtime services them each live-loop iteration).

  - id: detector
    type: detector
                                # `#[input(trigger)] image: Image` on the macro side
                                # synthesizes the data trigger
    inputs:
      - name: image
        source: camera/image    # <node_id>/<port> reference
    params:                     # optional; one value per `#[param]` field the node declares.
      threshold: 0.75           #   Absent names keep the macro default. The value must have
      frame_id: camera_optical  #   the field's type (a float field takes 0.75, never 1) and lie
                                #   within the declared min/max. An unknown name, a wrong type
                                #   or an out-of-range value fails `graph run` and `graph validate`
                                #   naming the node, the param and the fix. Flat names only.
                                #   Not accepted on a `ros2:` entry: use `ros2.params` there
                                #   (a `launch:` entry takes values through `ros2.args`).

  - id: sync_consumer
    type: sync_consumer
                                # `#[cerulion_node(sync_window_ms = 15)]` on the macro
                                # fuses the `#[input(trigger)]`-marked ports within the
                                # window (keep it strictly below input_period - skew;
                                # a plain `#[input]` rides along as latest-value
                                # context and never gates the fire)
    inputs:
      - name: image
        source: camera/image
      - name: scan
        source: lidar/scan

  - id: camera_driver
    type: camera
                                # `#[cerulion_node(external)]` ingress/driver on the macro side:
                                # self-triggers off a device fd/SDK via its external_source() method
    outputs:
      - name: image
        schema: sensor_msgs/Image
```

### Trigger policy variants

Set on the macro (in `nodes/<type>/src/lib.rs`), not in graph YAML:

| Macro form | Effect |
|---|---|
| `#[cerulion_node(period_ms = N)]` | Fire every N ms. |
| `#[input(trigger)] field: T` | Fire on each message arriving on `field`, with **per-message FIFO delivery**: every message gets its own fire, in arrival order, and the tick reads exactly that message. A burst of N messages between fires yields N fires (one per scheduler step; the backlog carries across steps until drained), so no message is silently skipped; messages are lost only to the input's declared backpressure policy (eviction/decimation, both counted). (Uses field-level attribute; no node-level macro arg needed.) |
| `#[input(trigger, consume = latest)] field: T` | Fire at most once per scheduler step when messages arrive on `field`, reading the NEWEST one; the older messages that read drained are not served. For a consumer slower than its producer that only wants the freshest frame. |
| `#[input(trigger, expect_within_ms = N)] field: T` | Fire on each message arriving on `field` (per-message FIFO, as above), AND count a miss if no fresh data lands within `N` ms (the deadline-watchdog decomposition, in place of a `deadline_ms` trigger, which does not exist; the timeout records a miss, it does **not** fire the node). |
| `#[cerulion_node(sync_window_ms = N)]` + `#[input(trigger)]` on each port | Bounded sync: fire when all `#[input(trigger)]` ports receive a message within an N-ms window. Needs two or more trigger inputs to align anything (none is a compile error; exactly one compiles, is ignored, and warns at graph build). A plain `#[input]` alongside them is a latest-value context read (held across steps; see the non-trigger inputs section) that never gates the fire. |
| `#[cerulion_node(unbounded_sync)]` + `#[input(trigger)]` on each port | Unbounded sync (loose AND): fire when every trigger port has ≥1 unconsumed message; no timing bound. Needs two or more trigger inputs, under the same rule as `sync_window_ms`. Mutually exclusive with `sync_window_ms`. Plain `#[input]`s never gate the fire. |
| `#[cerulion_node(external)]` | Self-triggering **ingress / driver**: watches a non-Cerulion signal (device fd / blocking SDK) and fires itself; requires an `external_source()` method. See [External nodes (ingress / drivers)](#external-nodes-ingress-and-driver-policy). |

A **macro** node with ports, no node-level policy attribute and no `#[input(trigger)]` field is a **compile error**: the macro tells you to add `#[input(trigger)]` to a field or declare `period_ms` / `external` on the node. The fire-on-any-input default, with a `tracing::warn!` at graph-build time so the surprise is visible, applies only to a legacy `--raw-ffi` node whose `INFO` block declares no policy. The macro also rejects illegal combos (e.g. `period_ms = 100, external`) at compile time.

### Reading the runtime's counters

Every counter this document names lives on the runtime's per-node handle, a framework
object: node code is never handed one, and no `cerulion` verb prints one. What reaches
you is what the runtime says about them:

- **Log lines.** Each miss, eviction, decimation, defer or discard logs with the node
  and the port as structured fields; the flood-latched ones log the first event of a
  regime loudly (`warn!`) and the repeats at `debug!`, each carrying the running
  `total`. The sections below quote the lines.
- **`#[on_event]` handlers** in your node (see **Backpressure**), for the events that
  have one.
- **Shutdown telemetry.** A run prints `live loop delivery telemetry` lines as it stops (`graph run` only with `RUST_LOG=info`):
  `fires` per node, plus `drop_oldest` for every data-trigger input.

Counter names are given so a log line can be matched to the counter it reports.

### QoS deadlines and miss counters

Three independent observability layers, each with its own miss counter. Counters increment atomically + `tracing::warn!` fires on each miss with structured fields.

| Attribute | Owner | Counter | What it observes |
|---|---|---|---|
| `#[input(expect_within_ms = N)]` | subscriber | `expect_within_missed_count` | This subscriber didn't see data on this input within N ms. |
| `#[input(expect_within_ms = N)]` | subscriber | `expect_within_backlogged_count` | The same window elapsed while this input's data was sitting unserved: the node was BEHIND, not starved. Two shapes: a Data node's *trigger* input with signalled arrivals unserved, and a per-set Sync node's trigger input whose frame is already the aligned set's member while the set waits on a sibling or on the node's own rate cap. (Signalled ARRIVALS, not queue depth: on the unified drain discipline the boundary signals one arrival per frame it serves, so this says the node owes a fire, never how many frames are waiting.) Disjoint from the miss counter (a lapsed window lands in exactly one), reported at `debug!` per window plus one `info!` when the regime opens and closes, and it emits no `ExpectWithinEvent`. |
| `#[output(promise_within_ms = N)]` | publisher | `promise_within_missed_count` | This publisher didn't publish on this output within N ms (commitment to downstream subscribers). |
| `#[cerulion_node(tick_within_ms = N)]` | node | `tick_within_missed_count` | `tick()` callback's wall-clock duration exceeded N ms. |

Mirrors ROS2's QoS-event design: `promise_within` and `expect_within` are **independent observations on opposite endpoints**, not propagation from publisher to subscriber. A subscriber with no `#[input(expect_within_ms = N)]` is unaware of its publisher's promise misses; read the publisher's warn line, or declare your own input deadline.

Each miss path emits `tracing::warn!` with structured fields you can filter via `RUST_LOG`:

```
WARN cerulion_core::scheduler: input `expect_within_ms` exceeded (no fresh data within the expected window) — `expect_within_missed` counter incremented node_id=consumer input=image expect_within_ms=100 elapsed_ms=140
```

`N` must be > 0 for all three deadlines; the macro validator rejects zero values at compile time.

### Other runtime counters

Beyond the QoS deadline counters above and the backpressure counters in the **Backpressure** section, the runtime keeps two more per-node diagnostics (see [Reading the runtime's counters](#reading-the-runtimes-counters) for how any of them reach you):

| Counter | What it observes |
|---|---|
| `signal_failed_count` | Number of trigger signals the scheduler **rejected** for this node because they did not match its trigger policy (a wiring-desync diagnostic). RAW per-signal count: a persistent desync climbs it at the input data rate (it is not latched). `0` means no desync was ever observed. |
| `publisher_disconnects_observed_count` | Number of publisher-loss (`Lost`) transitions the runtime liveliness sweep observed on this node's inputs (a disconnect and a crash are indistinguishable via the live publisher count). The `Alive` edge does not bump it. **Live-only**: the drop is not bit-reproducible from a free re-run (replay reproduces it via the recorded trace). The always-on counterpart to the `LivelinessEvent` `#[on_event]` handler (see **Backpressure**, `#[on_event]` callbacks). |

### Publish trace (legacy)

The publish trace is an older, metadata-only observability record: one entry per
publish (`topic`, `sequence`, `publish_time_ns`, `schema_hash`), no payloads, spilled
to disk as JSON-Lines files named `trace_*.jsonl`. It is a framework-internal
facility. No `cerulion` verb attaches one to a run, and nothing in a node or a graph
file turns it on, so a `graph run` writes no such files.

The one user-facing piece is the reader, for a directory of those files you
already hold:

```bash
cerulion trace inspect ./trace-dir
cerulion trace inspect ./trace-dir --filter perception/image --limit 100 --reverse
```

To record a run, use one of `cerulion graph run <NAME> --record`,
`cerulion bag record`, or `cerulion flashback`. Those write standard MCAP bags with
full payloads (see `docs/bag.md`), which `cerulion bag play` reads.

### `max_slice_len` resolution

Three tiers, top-down:

1. Explicit YAML `max_slice_len: N` wins.
2. Else `<T as ShmMessage>::MAX_SLICE_LEN` (codegen-emitted per-schema budget) is used silently.
3. Else `DEFAULT_MAX_SLICE_LEN = 128 MiB` with a `tracing::warn!` per topic.

Stock ROS2 schemas all have explicit budgets (16 KiB to 128 MiB depending on shape); a user-defined variable schema gets the codegen catch-all budget (128 MiB) **silently**; it does not hit the warn path. The tier-3 `DEFAULT_MAX_SLICE_LEN` warn fires only when no codegen-emitted budget exists at all (raw-FFI shapes). These per-tier defaults are generous: iceoryx2 `Static` pools are demand-paged, so resident memory tracks the working set rather than the reservation, while the reservation still consumes virtual address space and shared-memory capacity.

---


### Topic naming

Canonical topic names carry a **leading slash** (ROS2 convention): an output `image` on node `camera` in a graph with `prefix: my_robot` publishes `/my_robot/camera/image`. The slash is part of the iceoryx2 service name and of what `cerulion topic list`/`echo`/`hz` show.

Two absolute (leading-`/`) escapes:

| Surface | Meaning |
|---|---|
| `source: /some/topic` on an input | ABSOLUTE reference: bypasses the prefix. If an in-graph output publishes that exact topic (derived or via `topic:`), it wires normally. If nothing in-graph produces it, it is an **external topic**: the graph attaches with its buffer requirement only (no port provisioning; out-of-graph publishers attach freely), and `block` backpressure is rejected on it at build (the scheduler cannot defer an external publisher). An external reference that falls INSIDE the graph's own prefix namespace additionally gets a loud build warn (with a did-you-mean when an overridden output's derived spelling matches); it's usually a typo'd in-graph reference, but two same-host graphs legitimately share the hostname-default prefix, so it validates rather than rejects. (A multi-process worker validates only its own process group's slice of the graph, where an input fed by another group appears as exactly such a reference; the supervisor tells each worker which topics its sibling groups produce, so a correct cross-group edge does not draw this warn. `bag play --resim` re-executes a multi-process recording one rank at a time against that rank's slice and hands each the same set, so a replay does not draw it either. Any other in-prefix miss still does.) At run time, any external topic with NO publisher attached after a 5s grace (graph clock) warns once: the silent-forever typo backstop. |
| `topic: /some/topic` on an output | ABSOLUTE override: the output publishes to that name verbatim instead of the derived one (for externally-fixed global names like `/tf`). The value must be absolute (`topic: tf` is rejected with a did-you-mean). The topic stays graph-OWNED: single-writer provisioning holds, and two nodes (or graphs) publishing the same override collide at build / publisher creation, UNLESS the topic is listed in `multi_publisher_topics:`. Relative references to an overridden output are rejected with the actionable fix (`reference it as `source: /tf``). |
| `multi_publisher_topics: [/tf,...]` (top-level) | Opt a topic into MULTIPLE publishers. Entries must be absolute, well-formed, and unique (derived names embed the node id and can't be shared by construction). A listed topic with in-graph producer(s) relaxes the double-producer rule and provisions the three iceoryx2 service knobs as **shared graph-independent loose constants** (publishers 16, subscribers 16, buffer ceiling 16). There is deliberately NO per-topic count knob: you can't always know how many publishers a `/tf`-class topic will carry, and graph-dependent values would lock a second graph out of the creator's service (iceoryx2 open requirements are at-least; equal constants pass everywhere). `block` consumers defer EVERY in-graph producer, and the gate is a single conservative total across all of the topic's publishers, so one producer's burst alone can defer a sibling producer that published nothing (lossless by design; per-connection queues never overflow). `block` is still rejected when the topic has no in-graph producer (deferring out-of-graph publishers needs a host-level scheduler, which does not exist). A graph that ALONE exceeds a shared cap (consumers or depth) is rejected at build with the arithmetic named. A listed topic nothing references warns; listed + consumed-only warns (External topics already admit multiple publishers). **Scheduling:** among a DAG level's in-graph producers of a listed topic that SHARE A PROCESS and reach the within-level parallel REST, publishes happen in graph (declaration) order: that level's REST walks serially instead of under the rayon pool, so the shared FIFO's interleave is the same on every run and in replay. A serial-gated producer on that level (a node library with non-trigger inputs and a no-op snapshot, or any `block`-involved node) publishes FIRST, in the serial pass ahead of the REST, so the level's order is fixed but is not declaration order across that boundary. Producers SPLIT across processes (the default multi-process partition puts them in different workers) have NO cross-process order, and this rule creates none: which worker's connection is drained first is an attach-order race nothing here pins. What IS guaranteed is that a consumer never sees one writer's frames interleaved with another's (the drain is per publisher CONNECTION), and that the recorder labels every frame of such a topic with its writer, so replay is per-writer. This changes WHEN those nodes fire, never WHAT: the fire set, trace and data are unchanged; the level forgoes within-level parallelism. **Under multi-process, a listed topic with exactly ONE in-graph producer is still CREDITABLE**, so a hand-written `process_groups:` may split its `block` edge and the supervisor mints it a cross-process credit word: the listing is a permission, not a producer count, and the word describes the in-graph producer it can actually defer. The residual is the same one the paragraph above states for the co-located case, and the split does not change it: an OUT-OF-GRAPH writer on a listed topic fills the consumer's queue without raising `outstanding`, so the defer arrives late and the queue can evict. That is a property of `block` on a listed topic, co-located or split. The consumer reports it when a drain removes more frames than its credit word has queued, which means the drain removed frames the word never counted. A slot released because its consumer stopped for good or its process died counts nothing, and a drain of it never counts as one. Four lines report a run of such drains. The first drain of a run warns `block credit drain removed frames its word never counted`, with `topic` and `total_failures`. The drain that takes `total_failures` to a power of ten (10, 100, ...) while the run lasts warns a different line, `block credit drains still remove frames their word never counted`, with `topic`, `total_failures` and `suppressed_count`. Every other drain of the run logs `block credit drain clipped at zero again` at `debug`, and a run that had such drains ends with one `info` line, `block credit drains match the word's count again`, with `topic`, `suppressed_count` and `total_failures`. The in-graph producer's frames drain clean between the outside writer's, so a run ends only after a stretch of consecutive clean drains: 1 for an input's first run, doubling each time a run ends, up to 65536. An outside writer interleaved with the producer therefore opens at most 17 runs (at most two when its frames alternate with the producer's) and then stays in one instead of warning once per frame; a writer whose frames are 65536 or more clean drains apart warns at every frame, and after 65536 clean drains in a row the next such drain warns again. An outside frame drained while the word still has in-graph frames queued is reported at the later drain that removes more than the word has queued, and a counted frame the queue evicts keeps its count on the word, which hides one outside frame from the report. |

```yaml
nodes:
  - id: tf_broadcaster
    type: tf_broadcaster
    outputs:
      - name: tf
        schema: tf2_msgs/TFMessage
        topic: /tf            # absolute override; single-writer enforced
  - id: localizer
    type: localizer
    inputs:
      - name: tf
        source: /tf           # absolute: matches the in-graph producer above
      - name: scan
        source: lidar/scan    # relative: → /{prefix}/lidar/scan
      - name: ext
        source: /vendor/cam   # absolute, no in-graph producer: external (block forbidden)
```

Malformed shapes are rejected at graph load: bare `/`, trailing `/`, empty `//` segments, and prefixes that start/end with `/`.

### Launch arguments

One graph file serves many setups. A graph declares launch arguments under a
top-level `args:` map, each with a default, and an operator picks a setup at
launch with `name:=value` overrides on `graph run`. Precedence is the declared
default, then the override.

```yaml
args:
  robot_name: go2                 # short form: the name and its default
  side: left
  gain: 2.5
  use_sim:                        # long form: a default plus a description
    default: false
    description: drive the simulator instead of the robot
prefix: ${robot_name}
nodes:
  - id: cam
    type: camera
    params:
      gain: ${gain}               # exactly one reference: the param takes the argument's typed value
      frame_id: ${side}_cam       # text around a reference makes text ("left_cam")
      simulated: ${use_sim}
    outputs:
      - name: image
        schema: sensor_msgs/Image
        topic: /${robot_name}/${side}/image
  - id: detector
    type: detector
    inputs:
      - name: image
        source: /${robot_name}/${side}/image
```

```bash
cerulion graph run robot                            # the defaults: /go2/left/image, gain 2.5
cerulion graph run robot side:=right gain:=0.5      # one setup change, same file
cerulion graph run robot use_sim:=true --record     # the recording carries simulated: true
```

In a graph that declares `args:`, a reference is `${name}` and `$$` is a
literal `$`. References are accepted in exactly four places: the graph
`prefix`, an output's `topic`, an input's `source` and a node's `params:`
values, and the `$$` escape collapses in those four places only. A `${`
anywhere else, in a key or in a value (a node `id`, a `schema`,
`multi_publisher_topics`, a `params:` key), is a load error naming the key.
Inside a flow mapping or list quote the reference (`params: {gain: "${gain}"}`):
a bare `{` there opens a nested mapping. A graph that declares no `args:` is
read as written, every `$` included: nothing is substituted and no escape
collapses, so a graph written before launch arguments existed loads exactly
as it always did, and an override passed to such a graph is refused.

Values are typed. A default takes the type it is written with (`false` is a
bool, `2.5` a float, `go2` text, `"123"` text); an override's value is read
as a YAML scalar the same way (`use_sim:=true`, `rate:=50`, `name:=go2`;
quote digits to keep them text: `id:="'123'"`). A `params:` value that is
exactly one reference takes the argument's typed value, so the param type
check applies to the resolved value as it would to a literal: `gain:=fast`
on an `f64` param is refused as a wrong type naming the node, the param, the
argument that fed the value and the override that set it (or that the
declared default did). Text around a reference makes text, each value
written as it reads (`2.0` keeps its decimal point, a bool is `true` or
`false`).

Resolution happens once, when the graph is read, before any node library
loads, and it is the same pure function on every path: `graph validate`,
`graph levels`, `graph profile` and `graph partition` see the declared
defaults; `graph run` sees the defaults with its overrides applied. What a
run validates, executes and records is the resolved graph: the `graph.yaml`
in a recording and in the run directory carries the substituted prefix,
topics, sources and param values and no `args:` section, so `bag play
--resim` re-executes exactly the setup that ran and resolves nothing again
(a recorded graph declares no `args:`, so it is read as written). The graph
file itself is never rewritten; `node stage` and `graph partition` splice
into the author's document, `args:` and references included, and an edit
that wires an input to an output copies the output's `topic` as written,
reference included, so the wire follows the argument on every run. `graph
run --yes` saves a derived partition for the graph as declared only: when a
run's overrides change the prefix, a topic or a source and its derived
partition differs from the one the file carries, the `--yes` run is refused
before anything is written, naming `graph partition` as the way to save one
(without `--yes` the same run uses its derived groups in memory).

Every mistake exits non-zero before any node loads. An override that is
not `name:=value` is a CLI usage error, refused before the graph file is
read. The rest are refused when the graph is read: a mistake in the file
names the argument and its YAML location (a misspelled key elsewhere in a
graph that declares `args:` keeps its line and column); an override the
graph does not declare has no place in the file, so it names the declared
arguments instead; a `--yes` save under overrides that move the wiring
names `graph partition`:

| Mistake | What you see |
|---|---|
| `graph run robot sdie:=right` | `launch argument 'sdie' is not declared by this graph (did you mean 'side'?); declared args: robot_name, side, gain, use_sim` |
| `graph run robot side=right` | a usage error: ``launch argument override 'side=right' is malformed: expected `name:=value`, found no `:=` `` |
| `topic: /${robot}/image` with no `robot` argument | ``node 'cam' output 'image' `topic` references launch argument 'robot', which this graph does not declare (did you mean 'robot_name'?)`` |
| `prefix: ${robot_name` | `` `prefix` has an unterminated substitution in "${robot_name": '${' needs a closing '}' `` |
| `gain:=fast` on an `f64` param | ``node 'cam': param 'gain' expects f64, got string "fast" (from launch argument 'gain', set by override `gain:=fast`)`` |
| a default or override whose text contains `${` | `launch argument 'robot_name' default contains '${', but argument values are literal and are not substituted into each other` |
| `graph run robot side:=right --yes` (the override moves a topic) | `graph 'robot': this run's launch-argument overrides change its wiring (the prefix, an output's topic or an input's source), so the partition derived for this run is not saved into the graph file with --yes; drop --yes to run the derived groups in memory, or save a partition for the declared defaults with `cerulion graph partition robot`` |

**For ROS 2 users.** The same concepts, in Cerulion's form:

| ROS 2 launch | Cerulion |
|---|---|
| `DeclareLaunchArgument('use_sim', default_value='false', description='...')` | `use_sim: {default: false, description: ...}` under `args:` in the graph file |
| `LaunchConfiguration('use_sim')` in a node's parameters, namespace or remapping | `${use_sim}` in `params:`, `prefix`, `topic` or `source` |
| `ros2 launch pkg robot.launch.py use_sim:=true` | `cerulion graph run robot use_sim:=true` |
| `--ros-args -p gain:=2.5` on one node | `params: {gain: "${gain}"}` with a `gain` argument (quote a reference inside `{...}`), or the literal value |

Deliberate differences: there is no launch language. A graph file is data, so
there are no Python launch files, no `PythonExpression`, no `OpaqueFunction`
and no substitution inside a substitution: an argument's value is literal,
and `${a}` inside another argument's value is refused rather than resolved.
Conditions (`IfCondition`), `IncludeLaunchDescription`, `PushRosNamespace`
and remappings are not supported; a graph that needs two shapes is two graph
files, or one file whose differences are argument values.

### `ros2:` entries: stock ROS 2 nodes in the same graph

One graph file can describe the WHOLE robot: native Cerulion nodes (`type:`)
and stock ROS 2 nodes (`ros2:`), brought up together by `cerulion graph run` on
one transport. A `ros2:` entry names a ROS 2 process to launch; the run spawns
it as a supervised child on the same staged environment `cerulion ros2 run`
uses (`RMW_IMPLEMENTATION=rmw_cerulion`), so its topics land on the shared
transport beside the native nodes'.

With `rmw_cerulion`, each subscription has its own live queue. A positive
`KEEP_LAST` depth keeps that many pending messages per publisher, up to the
transport limit of 16. For example, if two messages arrive while a depth-one
reader is busy, its next take returns the newer message. A deeper reader on
the same topic can still take both in order.

Positive `KEEP_LAST` depths require safe overflow on the topic. Without it,
a full queue can block the publisher or discard the newest message. If the
topic has safe overflow disabled, subscription creation fails. To use
`KEEP_LAST`, set `defaults.publish-subscribe.enable-safe-overflow = true`
in the topic creator's `iceoryx2.toml` and recreate the topic. Changing only
the reader's settings cannot change an existing topic.

On ROS 2 Jazzy, a refused Python subscription can report
`Failed to create subscription: invalid allocator, at ./src/rcl/subscription.c:261`
instead of the refusal reason. This was reproduced with `rcl` 9.2.11 and
`rclpy` 7.1.13, and the Jazzy `rcl` source at 9.2.12 still runs the same
cleanup. When a subscription fails with that message, check stderr for the
`rmw_cerulion` error line `subscription creation failed`, which names the
topic and the reason. The default log level already prints it. If you have
lowered the log level below error, set `RUST_LOG=rmw_cerulion=error`. Only if
that line says safe overflow is disabled, set
`defaults.publish-subscribe.enable-safe-overflow = true` in the topic
creator's `iceoryx2.toml` and recreate the topic.
Other subscription failures, such as a bad topic name, invalid arguments, or a
refused scope, can show the same Jazzy message. A refused scope logs
`subscription scope admission failed` instead, and some of these failures log
no `rmw_cerulion` line at all, so search stderr for `rmw_cerulion` rather than
one exact message.

A depth of zero and history policies other than `KEEP_LAST` use the transport
default of 16. This also bounds `KEEP_ALL`. If the queue depth differs from
the request, creation warns with both values. Subscription endpoint info and
`rmw_subscription_get_actual_qos` report the live queue depth. Durability and
publisher history separately limit what a late subscriber receives.

```yaml
nodes:
  - id: detector              # native, unchanged
    type: yolo_node
    outputs:
      - name: boxes
        schema: vision_msgs/Detection2DArray

  - id: move_group            # a ROS 2 node: `ros2 run <package> <executable>`
    ros2:
      package: moveit_ros_move_group
      executable: move_group
      args: ["--log-level", "warn"]      # optional; the executable's own args
      params_file: config/move_group.yaml # optional; --ros-args --params-file
      params:                             # optional; --ros-args -p key:=value
        planning_time: 5.0
        use_sim_time: false

  - id: bringup               # OR a launch file: `ros2 launch <file> [args]`
    ros2:
      launch: launch/robot.launch.py
      args: ["use_rviz:=false"]           # launch arguments
```

| Key | Meaning |
|---|---|
| `package:` + `executable:` | The `ros2 run` form: `ros2 run <package> <executable> [args...]`, plus `--ros-args --params-file <params_file> -p <k>:=<v>...` when either params key is present. Both keys are required together. |
| `launch:` | The `ros2 launch` form: `ros2 launch <file> [args...]`. The ALTERNATIVE to `package`/`executable`: an entry declares one shape or the other, never both. Relative paths resolve against the workspace root and must exist (a missing file is refused by name before anything spawns, because `ros2 launch` would otherwise reinterpret the name as a package). |
| `args:` | Forwarded verbatim: the executable's arguments in the `run` form, launch arguments (`name:=value`) in the `launch` form. |
| `params_file:` / `params:` | ROS parameters for the `run` form only (a launch file carries its own; pass launch arguments through `args:`). `params:` values must be scalars: a string, number or bool, one `-p key:=value` each, in declaration order; put nested parameter trees in a `params_file:`. |

**What a `ros2:` entry is NOT.** It is an opaque process the run spawns and
supervises; spawning and supervising is ALL it does:

- **Not scheduled.** No trigger policy, no DAG level, no barrier seat, no
  determinism claim. `graph levels` lists these entries apart from the DAG as
  "spawned, not scheduled"; `level_assignments:` and `process_groups:` may not
  name them (each is refused with the remedy named).
- **No ports.** `inputs:` / `outputs:` are refused on a `ros2:` entry. Its topics
  meet native nodes on the shared transport BY NAME (a native `#[input]` whose
  `source:` is the absolute `/tf` reads a ROS 2 `/tf` publisher directly), so
  the wiring is simply not modelled in the graph (remaps are not rewritten).
- **Recorded, never re-executed.** `--record` records its frames like any
  other live topic (live-topic discovery covers them; the entry declares no
  outputs to name), and the bag's embedded `graph.yaml` carries the `ros2:`
  entries VERBATIM, in authored node order, interleaving included (so does the
  run directory's; both embed the effective config cloned BEFORE the split). `bag play --resim`
  re-executes the NATIVE nodes against the recorded frames and
  classifies-and-skips the entries: one warn names them, the `--report`
  JSON carries them under `ros2_entries_skipped`, and ROS 2 is never
  respawned; `bag info` renders them as their own section. On a free-run
  bag `--resim all --verify` feeds the native nodes' reads, those of topics a
  `ros2:` entry publishes included, by recorded identity; what the ROS 2
  process itself took is not replayed (`cerulion ros2 run
  --replay-deliveries` replays one ROS 2 process from its own delivery log).
- **Not the whole graph.** A graph of only `ros2:` entries is refused: the
  runtime has nothing to schedule; `cerulion ros2 launch <launch-file>` is the
  tool for a bare launch file.

**Lifecycle.** Every `ros2:` entry spawns before the graph starts, on every run
shape (`--single-process`, the multi-process default, `--record`, a virtual
clock), in its own process group; the graph process drives its teardown. On
shutdown each child is frozen and PEEKED first (an exit already in flight is
judged as the child's own death by the run's `--peer-loss` policy, never as
the run's stop), then gets a graceful SIGINT, a 10 s grace (long enough for `ros2
launch` to wind its own nodes down), then a SIGKILL backstop to the entry's
WHOLE process group (each entry runs as a group leader on Unix, so a hung `ros2
launch` takes the nodes it started with it); a leader that dies on its own is
given the same group kill before it is reaped, so a crashed `ros2 launch` cannot
strand the nodes it started. Every exit path takes the entry's group with it,
with two exceptions: a group kill the kernel refuses is logged loudly and the leader
alone is reaped, and a leader whose exit the kernel will not let the run look at
(a refused `waitid` peek, said once, then at debug) is judged from the plain
wait alone with its group untouched. An error path that skips the graceful
teardown (a graph build or run that fails) still takes every entry's group with
it: at once, with no SIGINT and no grace. A child that **exits 0** mid-run is a warning and
the graph keeps running (a sidecar finishing must not stop the robot); a child
that **dies** (non-zero, or lost) follows `--peer-loss`: the default `continue`
warns and keeps the graph running degraded (it is not restarted), `fail` stops
the run and exits non-zero naming the entry. A death is judged when it happens
by the death-watch AND at teardown: before the run signals a child it FREEZES it
and looks (a frozen child cannot exit, so there is no instant between the look
and the signal for a death to slip through), and a child found already dead is
judged by the policy, while a child the run itself stops is never counted as
one. The look itself happens on every platform; the freeze and the graceful
signal are the Unix half. Should the kernel refuse the freeze (no live child of
the run produces this), the run looks without freezing, judges what the look can
see and signals; only a death landing in that one instant is then taken for a
response to the signal. On a platform without job control there is no graceful
signal at all: the look still judges a child already dead, and a running child
is stopped by the backstop at the grace deadline (said loudly). If the
death-watch thread cannot start at all, a `fail` run is REFUSED before the graph
starts (the promise would be carried by nothing); a `continue` run warns and
judges deaths at teardown only. `librmw_cerulion.so` is a deployment
precondition checked before anything spawns (the same 69-class message as
`cerulion ros2 run`, with its remediation), and so is `ros2` on `PATH`.

### Deployment keys: `process_groups`, `process_group_order`, `level_assignments`

Three optional top-level keys shape how the graph is DEPLOYED across processes
and levels. All three are written for you by `cerulion graph partition` and are
hand-editable; all three are validated loudly at load, because a hand-edited
file is untrusted input.

```yaml
process_groups:                 # optional; group name → the node ids in it
  perception: [camera, detector]
  control:    [planner, actuator]

process_group_order:            # optional; explicit rank order (first = rank 0)
  - control
  - perception

level_assignments:              # optional; node id → DAG level index
  camera: 0
  detector: 1
  planner: 1
  actuator: 2
```

| Key | Meaning |
|---|---|
| `process_groups:` | One worker PROCESS per group (Unix), free-running by default or in barrier lockstep under the deprecated `CERULION_EXECUTION_MODE=lockstep` opt-out. Declaring it pins the partition; omitting it lets `graph run` derive one (see the `graph run` row for the full default). Every node must appear in exactly one group. A topic with an in-graph producer and a `block` consumer may be SPLIT across groups only when the edge is **creditable** (exactly one in-graph producer) and its split `block` input sets no `block_timeout_ms`, in which case the supervisor mints each split `block` consumer its own cross-process credit word and the defer crosses the boundary losslessly. Splitting a multi-producer `block` edge, or a `block` edge whose split input sets `block_timeout_ms`, is refused before any worker spawns, naming the bar and the fix; the topic's non-`block` consumers may sit in any group. The DERIVED partition co-locates every `block` topic's whole flow regardless: crossing a boundary costs a real hop whether or not the edge is correct. |
| `process_group_order:` | Explicit cross-process rank order: the group names from `process_groups:` in the order you want them ranked, first = rank 0. When present it must be a PERMUTATION of the group names: every group exactly once, no unknowns, no duplicates. When absent, rank follows the `process_groups:` listing order, which is the normal case; `graph partition` emits listing order and REMOVES a stale block of this key rather than maintaining two answers. |
| `level_assignments:` | Per-node DAG level index, used INSTEAD of the derived levelization. This is the baked output of the cost-aware refinement `graph partition` emits, and it is what lets you hand-tune the schedule. Hard contract, all checked at build: every key names a real node; EVERY node is covered (a partial map is ambiguous about intent and is rejected; delete the whole block to fall back to the derived levels); every triggering edge is strictly level-increasing; and the levels form a contiguous `0..K` with no gaps (the level index is how the executor and the merged multi-process fire trace name a DAG stage, in every execution mode; under the `CERULION_EXECUTION_MODE=lockstep` opt-out the cross-process barrier is a further consumer of that index, advancing one generation per level). Within-level fire order is NOT taken from this map; it is always `nodes:` declaration order, exactly as on the derived path. |

### Cross-machine networking: paired by default + the `network:` block

A real-clock live run uses **paired access by default on every platform**.
`graph run` (monolith or multiprocess), `node run` and `ros2 attach` register
allowed exports with the shared daemon. The first live export starts authenticated
serving automatically. A saved login (including an expired one) or valid durable
claimed robot pairing permits serving. The command-wide identity gate accepts
that same validated robot state without creating a login record or enrolling
again; incomplete or corrupt state does not bypass it. A query-only desk and a local-only run
start no server. Last-export release reaps the server after active shell/exec
work, owed e-stop delivery and its latch clear, using bounded graceful shutdown.
Signed-in desks
discover same-account robots, and saved explicit pairings join the same path.
iroh uses a direct connection when possible, including on one LAN, and a relay
otherwise. No listen setting, IP address or `--connect` flag is required for that
path. See [authenticated discovery](networking.md#making-a-robot-discoverable).

If a held remote mirror cannot be restored within a transition's five-second
budget, netd names its robot and topic. CLI observers re-demand their pinned
source and schema, or exit with a named error if recovery fails. Graph imports revalidate their pinned producer before
reconnecting; visualization re-demands its pinned source and schema. Status checks use separate connections, so a busy daemon does not release healthy readers. Visualization retries each lost source with backoff independently.
Initial reads and re-demands automatically retry transient controller or login-store
contention on the same connection with a short bounded backoff. If contention
persists, the command reports the daemon's refusal.

Remote schema reads use current producer registrations, including a registration
that arrives after the reader connects. A schema lookup without topic data
opens no data reader and does not prevent a local producer from starting.
Authorization and producer privacy are checked again before returning metadata.

An enabled `network:` block restricts exported topics and declares imported
topics. Under paired access each import selects a unique authenticated producer;
schema, QoS, single-writer and recording-plus-ingress checks remain enforced.
A declared import requires its producer's native service to permit only one
publisher, even if a multi-publisher service currently has one live writer.
A machine that serves and imports shares its existing remote endpoint. The graph
process itself stays network-free and reads or publishes local shared memory.
Imported topics retain the source robot's access policy and are read remotely
on that source robot, including when the consuming machine also serves graphs.
Account ownership proofs remain valid when serving begins; a bounded restoration
reports any unresolved ingress so it can reconnect.
Account imports can use a saved authenticated directory when the account service
is unreachable or the saved session has expired. A failed revocation refresh
warns with the robot and cause; the import still checks the saved identity,
source key and producer policy before requesting frames. Repeated refresh
failures are counted and suppressed until recovery or a periodic reminder.
Only graph runs that export producers require local serving authority, supplied
by a prior login or an established local pairing. The serving gate starts no
login transaction for producer-free runs.

The zenoh LAN plane refuses topic reads, catalog/schema requests and inbound
frames while paired. `CERULION_LAN_ACCESS=open` explicitly enables unauthenticated
LAN compatibility and prints an open-access warning for strict and permissive
export plans. The optional zenoh locators below apply to that compatibility path;
they do not override paired access. Opening access after startup does not replay
withheld topic announcements.

`--local`, `--network off` and `CERULION_NETWORK=off` keep a run's topics local
through every serving plane, including another already-running daemon. See
[networking](networking.md) for the routing model and two-machine graph example.

```yaml
network:
  mode: peer                     # peer | client | disabled (omitted means disabled; see `mode` below)
  connect:                       # zenoh locators to dial (remote peers/routers)
    - tcp/192.168.123.99:7447
  listen:                        # zenoh locators to bind locally
    - tcp/0.0.0.0:7447
  egress:                        # canonical absolute topics this graph EXPORTS
    - /go2/utlidar/cloud
  ingress:                       # canonical absolute topics this graph IMPORTS
    - /go2/cmd_vel/keyboard
```

- `mode`: the graph's zenoh role. `peer` joins the mesh; `client` connects
  to a router without routing traffic. `disabled` (also what an omitted `mode:`
  means) makes the BLOCK inert, which is NOT the same as turning the network
  off: a run treats a disabled block exactly like no block at all, so under the
  real clock every produced topic is eligible for paired export through the
  shared daemon. Explicit open LAN access retains mDNS and announcement
  compatibility. The local-only switch is
  `--network off` / `CERULION_NETWORK=off`, nothing in this block. `router` is
  deliberately NOT exposed. An unknown mode string is rejected at parse
  listing the valid values.
- `connect` / `listen`: each entry maps 1:1 onto a zenoh locator string,
  used verbatim on the explicit open-LAN compatibility path (a Strict block
  adds no scouting and no bind ladder). That path needs one side to `listen`
  and the other to `connect`; paired imports use authenticated identities instead. (Gossip, opt-in multicast scouting and the 7683 bind
  ladder are permissive-default behavior, not block knobs.)
- `egress`: topics this graph exports to the network, enforced as a TRUE
  **allow-list**: only declared egress topics ever leave the machine (a
  remote machine's request for any other produced topic is refused at the
  bridge gate: its bridge flag structurally never flips on; an
  ingress-only graph installs a deny-all gate). Each entry must be
  **produced by an in-graph node** (derived names and `topic:` overrides
  both count), unless it is marked `external: true`: a topic a process
  outside the graph publishes on this machine (a ROS 2 program on
  `rmw_cerulion`, for example) is listed as `{topic: /chatter, external:
  true}`, and must have no in-graph producer.
  An entry is a topic name or a map with `topic` and optional
  `reliability`, `external`, `send_queue` (see the send queue below) and
  `backpressure`, for example `{topic: /r/scan, reliability:
  best_effort}`; `reliability` is `reliable` or `best_effort`, which puts
  the topic on QUIC datagrams over a `mixed_rel=1` QUIC locator. An entry
  with no `reliability` (a bare name included) is put at
  `default_reliability`. An entry may also set `backpressure: drop_oldest`,
  which is what network egress always does, so the entry is put the same
  with or without it. `backpressure: block` is refused at parse, naming the
  topic: the gateway's zenoh put never blocks, so no credit can reach the
  producer from another host.
- `default_reliability`: `reliable` (the default) or `best_effort`, for
  every `egress` entry that sets no `reliability`. An entry's own
  `reliability` wins in both directions: `{topic: /r/cmd, reliability:
  reliable}` stays reliable under a `best_effort` default.
- Egress send queue: the gateway hands each egress topic's frames to that
  topic's own send queue and sender thread, so a congested link holds up the
  topics it carries and not the gateway's other links (closing LAN access
  while a put waits on a congested link waits for that put). Topics sent to
  the same peer share that peer's link. A publishing node writes to shared
  memory and does not wait on the network. A `reliable` frame waits for
  zenoh's transmit queue instead of being dropped at the sender, for up to
  zenoh's `wait_before_close` (5 s by default), after which zenoh drops it and
  closes its link to that peer. When the topic's send queue is itself full, a
  `reliable` topic refuses the new frame, counts it, and a warning names the
  topic; a `best_effort` topic drops its oldest queued frame instead (newest
  wins), counted too. An entry's `send_queue: N` (a whole number of frames,
  1 or more) sets the queue's bound, for example `{topic: /r/camera,
  send_queue: 32}`; without it the bound is the depth of the gateway's tap on
  the topic. Each queued frame is a heap copy, so a topic's queue can hold
  up to `send_queue` times its frame size. Every gateway logs, every 10 s, a
  warning for a topic that refused or failed frames since the last report
  (an info line for best-effort drops alone), and each topic's totals when it
  stops. The gateway `cerulion-netd` hosts (a run with no
  `network:` block) also reports each topic's `forwarded`, `dropped`,
  `refused`, `failed`, `discarded`, `queued`, `in_flight` and `send_queue` in
  its `status` reply; a run with a `network:` block uses its own gateway
  process, which reports through its log. `forwarded` counts puts zenoh
  accepted; a best-effort frame zenoh discards inside its own transmit queue
  afterwards, and a reliable frame dropped at `wait_before_close`, are not
  reported to the gateway.
- `tls`: absolute PEM paths for `quic/` and `tls/` locators: `certificate` +
  `private_key` for a listener, `root_ca` for a connect (the
  connect also checks the certificate names the host or IP dialled, and zenoh
  trusts the public Web PKI roots beside `root_ca`). The carrier is the
  locator's first segment:
  `tcp/` (default), `quic/<host>:<port>?mixed_rel=1`, `tls/<host>:<port>`
  (TLS 1.3 over TCP, reading the same `tls` files as `quic/`), or
  `udp/<host>:<port>?rel=1;mixed_rel=1` (QUIC without encryption or peer
  authentication, for a WireGuard overlay only). See `docs/networking.md`
  "Carriers and per-topic reliability".
- `ingress`: topics this graph imports from the network. Each must **NOT**
  have an in-graph producer: they are external sources, the same class as
  a producer-less absolute `source:`. Each must be CONSUMED by an in-graph
  node (an ingress nobody reads fails the build), and received frames are
  validated against the consuming input's schema hash before re-injection.

Validation (at graph load, so `graph validate` and `graph run` both apply it). Every
rejection names the offending topic or setting and the fix:

| Rule | Rejected shape |
|---|---|
| Loop safety | The same topic in BOTH `egress` and `ingress` (it would loop back to itself); remove it from one list. |
| Egress ownership | An `egress` topic no in-graph node produces (list a topic published outside the graph with `external: true`), or an `external: true` topic an in-graph node produces. |
| Ingress externality | An `ingress` topic an in-graph node produces; remove the entry or the producing node. |
| Canonical names | A bare (non-`/`) topic in either list: rejected with the expected `/`-prefixed form, never silently canonicalized. Malformed absolute shapes (trailing `/`, `//`, zenoh-reserved chars) are rejected like every other topic name. |
| Disabled-with-lists | `mode: disabled` (or omitted) with a non-empty `egress`/`ingress`; enable the network (`mode: peer\|client`) or remove the lists. |
| Duplicates | The same topic twice in one list. |
| Carrier | A `listen`/`connect` locator whose carrier this build does not compile (`ws/`, no `<carrier>/`), a `rel`/`mixed_rel` value zenoh refuses, or a datagram-only locator (plain `udp/<host>:<port>`, `udp/...?rel=0`, `quic/...?rel=0`), which sends each message once with no retransmission. |
| Certificate files | A `quic/` or `tls/` listener without `tls.certificate` + `tls.private_key`, a `quic/` or `tls/` connect without `tls.root_ca`, a relative `tls` path, `root_ca` with no `quic/` or `tls/` connect, `certificate`/`private_key` with no `quic/` or `tls/` listen, or a `tls:` block that sets no file. |
| Best effort | A `reliability: best_effort` topic, or `default_reliability: best_effort`, with no `mixed_rel=1` QUIC locator in `listen` or `connect` (`mixed_rel=auto` does not count). |

Empty `egress`/`ingress` under `peer`/`client` is valid (an
export-restricted robot). Inspect what remote machines are advertising with
`cerulion topic list`: same-account robots (and existing saved pairings) are discovered
without locators. The legacy zenoh discovery and `--connect` options apply to
explicit open LAN deployments.

Runtime controls (`cerulion graph run`, `node run`):

- `--local` (also `--network off`; also `CERULION_NETWORK=off`, honored by the
  run and query entry points that read the variable: `graph run`, `node run`,
  `ros2 attach`, `topic list`, `topic echo`, `topic hz`, `topic info`, and
  `schema info`) is the kill-switch: run LOCAL-ONLY (no gateway, no zenoh
  session; a loud notice). Its topics, schemas and run metadata are unavailable
  to other machines through every Cerulion daemon, including one already serving
  another run with open LAN access. Local observers and recording still work. Opaque `ros2:` graph children inherit the run scope, including topics and service replies created dynamically.
  A remote demand retained from an earlier producer must close before this run
  can claim the same topic as local-only; otherwise startup refuses it.
  The YAML stays untouched. `off` is the only accepted
  `--network` value. (`cerulion connect` and the `cerulion-remoted` daemon honor
  the switch too, exiting before they start their network transport, but parse
  it less strictly: `cerulion connect` engages it only on the exact value `off`,
  and `cerulion-remoted` on `off` in any case with surrounding whitespace
  ignored; for any other non-empty value both warn and leave the network on.)
  `cerulion topic list --local` (also spelled `--no-network`) selects the same
  scope by flag: it skips the whole remote-discovery query.
- Networked MULTI-PROCESS is FIRST-CLASS:
  the supervisor spawns ONE gateway beside the workers; each worker stays
  network-free. See `docs/multi_process.md`.
- `--record` KEEPS the network (the robot stays visible while recording).
  The ONE exception: `--record` + an explicit block declaring `ingress:` is
  refused (naming both workarounds: recorded ingress re-injection
  is not replay-faithful). Re-execution (`cerulion bag play --resim all`)
  and ROS 2 delivery replay (`cerulion ros2 run --replay-deliveries`) are
  structurally network-inert (the recording is the input, and a replay must
  match the live run): each runs on a private shared-memory namespace of its
  own (`cer_resim_<slot>_`, from the same 256-slot pool) and Cerulion opens
  no network session for it, so neither live subscribers nor `cerulion-netd`
  or `cerulion-remoted` on this machine see its frames. A replayed node's
  own device or network I/O outside Cerulion still runs (see the
  `bag play --resim` row under [Other](#other) and `docs/ros2_replay.md`
  ("Replaying")). Plain playback (`cerulion bag play` without `--resim`) is
  not isolated: it publishes on this machine's shared-memory namespace,
  where every live subscriber here receives it and a Cerulion process that
  serves topics to the network can carry it to other machines (see the
  `bag play` row under [Other](#other)).
- `--time-source virtual`/`external` keep the network INERT (replay-class);
  `graph profile` is local-only by design.

See `docs/networking.md` for the full model + a two-machine quickstart.

## Node metadata: source code is truth

Per-node metadata (port names, schemas, trigger policy) lives in
`nodes/<type>/src/lib.rs`; there is no sidecar file. The CLI
derives metadata directly from the source: for macro-form nodes
by walking the `#[cerulion_node]` struct's `#[input]` / `#[output]`
field attrs and the node-level macro attribute, and for legacy `--raw-ffi`
nodes by reading the `// CERULION:INFO_START` JSON marker block
(its optional `policy:` field carries the same five-variant shape
the macro emits). The CLI and the cdylib loader reject JSON metadata that
populates multiple trigger policy variants, naming the conflicting fields.
They also reject zero `period_ms` or `sync_window_ms` and an empty or
whitespace-only `data_trigger.input_name`.
`cerulion node info` and `cerulion node list`
print this derived metadata with a `POLICY` column showing the
trigger; `cerulion node modify` mutates the source in place
(splicing new fields into the macro struct, or regenerating the
raw-FFI INFO block).

`schema:` references in graph YAML accept either `pkg/Name` or
`pkg::Name`; the CLI canonicalizes to `/`.

---

## Schema YAML

Generated by `cerulion schema create <NAME>`:

`fields:` is a **mapping**, not a list. Each KEY is the string
`"<type> <name>"`; the value is unused (leave it empty). One parser applies
the rules below to every workspace schema file, so a malformed file never
loads as a silent zero-field schema. What you see depends on the verb:
`schema info <Name>` on that file exits with the error named; the verbs that
load the whole `schemas/` directory (`graph run`, `schema list`,
`schema serve`, `topic`, `node create`) log the error as a warning naming
the file, skip that file, and load the rest, so a schema from the skipped
file is then unknown to them:

| Rule | Error text |
|---|---|
| each entry under `schemas:` is a mapping (`description:`, `fields:`) | ``schema '<Name>': definition must be a mapping (`description:` / `fields:`), got a non-mapping YAML value`` |
| `fields:` is a mapping; absent or empty (`fields:` with nothing under it) means no fields; a list (`fields: []`) is refused | ``schema '<Name>': `fields:` must be a mapping of '<type> <name>' keys`` |
| each field key is exactly `<type> <name>` | `schema '<Name>': invalid field key "<key>": expected exactly '<type> <name>' (e.g. 'uint32 height'), got N token(s)` |
| field names are unique within a schema | `schema '<Name>': invalid field key "<key>": duplicate field name '<name>'` |

A workspace that still loads with one of these shapes after an upgrade
(for example `fields: []`) needs the one-line fix the error names.

```yaml
schemas:
  Reading:
    description: "An example reading"
    fields:
      # Add fields: "type name" (the value is unused)
      "u32 sequence":
      "f64 value":
      "string source":            # variable
      "u8[] payload":             # variable (dynamic array)
      "f64[3] position":          # fixed array
      "Quaternion orientation":   # nested: fixed here, because Quaternion is
                                  # recursively fixed (see Field types below)
```

A worked in-repo example is `examples/perception/schemas/detections.yaml`.

### Field types

| Type form | Notes |
|---|---|
| `bool`, `i8`, `u8`, `i16`, `u16`, `i32`, `u32`, `i64`, `u64`, `f32`, `f64` | Primitives. Fixed. |
| `string` | UTF-8 string. Variable. |
| `<T>[N]` | Fixed-size array (where `N` is a literal `usize`). Fixed if `T` is fixed. |
| `<T>[]` | Dynamic array. Variable. |
| `string_fixed[N]` | Fixed-capacity string. Fixed. |
| `<SchemaName>` | Nested schema reference. Resolved BOTTOM-UP: if the target is recursively fixed, the reference is **fixed** and its layout is inlined into the parent's fixed section. Only a reference whose target is variable (or which cannot be resolved) classifies variable. Every resolved reference, fixed or variable and at any array depth, folds its target's schema hash into the parent's, so a layout change inside a nested type changes the hash of every type that holds it. |

A schema is "fixed" iff every field is fixed: a primitive, a `string_fixed[N]`, a `FixedArray` of fixed elements, or a nested reference that resolved fixed. Otherwise it's "variable" and the runtime allocates per-publisher iceoryx2 SHM sized by the 3-tier `max_slice_len` ladder above.

---

## ROS2 `.msg` re-use

Standard ROS2 message types live in the `native_ros2_messages` crate (22 packages, 254 schemas; `cerulion schema list` prints the current set). Reference them by qualified name in graph YAML and node Rust code:

```yaml
schema: sensor_msgs/Image
```

```rust
use native_ros2_messages::sensor_msgs::Image;

#[output]
image: Image,
```

### Constants and defaults

A `.msg` constant line (`int8 STATUS_FIX=0`, `string MODE="AUTO"`) becomes an
associated constant on the generated type, so node code reads it as
`NavSatStatus::STATUS_FIX`. Constants never reach the wire and do not change the
schema hash. A constant takes a primitive type or `string`, its name is upper case
(`A_B2`, not `type` or `Mixed`) as in ROS 2, and its value must fit the type:
`uint8 X=256` is a parse error that names the line. A `float32` value is refused only
when it rounds to infinity, the same rule the Rust compiler applies.

A field default (`float64 w 1`, `string frame "map"`, `int32[] ids [1, 2]`,
`bool[2] mask [true, false]`) is kept and applied by the generated `Default`, so
`QuaternionSnapshot::default().w` is `1.0`. Defaults work on primitives, strings and
arrays of primitives or strings, with `[a, b]` list syntax; a fixed-size array default
must have exactly that many elements, and a `<=N` bound is checked (a `string<=N`
counts UTF-8 bytes, a `wstring<=N` counts UTF-16 units). A `wstring` is written
as UTF-8, not the UTF-16 a ROS 2 peer reads, so a non-empty `wstring` default is a
parse error; an empty one (`""`, `[]`) and a `wstring` constant are accepted. A message-type
field takes no default, and a fixed-size `string[N]` field does not generate yet,
with or without a default. A default never changes the wire layout or the schema hash,
and a loaned output slot still starts zeroed: the default applies when you build a
value with `Default`.

As in ROS 2, the first `#` on a line starts a comment, inside quotes too, so a
constant or default cannot hold a `#`: `string s a#b` has the default `a`.

### Service files

A `.srv` file is a request body and a response body split by one `---` line. Each
part parses as its own message in the package of the service, named as ROS 2 names
it: `std_srvs/SetBool` gives `std_srvs/SetBool_Request` and
`std_srvs/SetBool_Response`. The schema hash covers that name, so a native peer and
a ROS 2 peer on `rmw_cerulion` agree on the hash of each part. A message type a part
names without its package is that package's type, as in ROS 2 (`Item[] items` in a
`demo_msgs` file is `demo_msgs/Item`), and a bare `Header` the package does not
define is `std_msgs/Header`; the hash covers the qualified name. The generated Rust
types keep that name too (`SetBool_Request`, `SetBool_RequestShm`,
`SetBool_RequestSnapshot`), and each carries `#[allow(non_camel_case_types)]`, so
code generated from a `.srv` passes `clippy -D warnings`.

A message type your own robot needs goes in your workspace's `schemas/` directory
(see [Schema YAML](#schema-yaml)), not in this crate. Adding a type to the BUILT-IN
corpus is a change to the Cerulion repository itself, made in a source checkout, and
it takes three steps, not one:

1. Drop the `.msg` file under `crates/native_ros2_messages/msg/<package>/<Name>.msg`.
2. If the schema is **variable**, add a tier arm to
   `crates/cerulion_codegen/src/generator/wire_impl.rs::variable_schema_max_slice_len`.
   This is mandatory, not conditional: the silent 128 MiB catch-all is reserved
   for user-defined schemas, and codegen **panics** on a variable schema from an
   in-repo package that has no arm. A brand-new package also needs an
   `IN_REPO_PACKAGES` entry, or that guard cannot see it.
3. Run `tools/scripts/refresh_upstream_msg_manifest.sh`. The upstream-drift gate fails
   closed on a vendored message with no manifest entry, so CI rejects the
   addition until the manifest is refreshed.

---

## Fused chains

A **fused chain** is a linear single-consumer trigger chain inside one process, executed as one
synchronous call sequence. The producer's publish is unchanged: it still loans a shared-memory
slot, writes into it and commits, so `topic echo`, `topic hz`, a recorder tap and any external
attach see the same frames, in the same bytes, with gap-free sequences. The consumer would still
take each frame off its own queue, so its read log would be the one a queued run records. What a
fused chain removes is the wait for the level loop: when the chain head's level ends, the executor
would call every member of the chain in turn, on the same thread, each draining its own input,
deciding, freezing its latest-value inputs and ticking, instead of each one waiting for its own
level's pass. A called member's trace entries would be held until the level loop reaches the
member's level and written at its place there, so the fire trace, read log and frames stay those
of a queued run.

**Nothing in the runtime fuses chains yet.** The chains block that closes
[`cerulion graph levels`](#cerulion-graph) reports which edges of your graph would qualify, and
for every other consumer edge the reason it keeps the queued path. The two add up to every
consumer edge in the graph. It sits in the levels report because a fused hop is a level boundary
the executor would not have to cross, so the chains read directly off the levels above them:

```console
$ cd examples/perception && cerulion graph levels perception
graph: perception  prefix: percep
levels source: derived (trigger-aware Kahn levelization)
nodes: 4  levels: 3
level 0: camera [period(33ms)], imu [period(10ms)]
  -> /percep/camera/image_raw  camera -> detector (level 1)
level 1: detector [data(image_raw)]
  -> /percep/detector/detections  detector -> tracker (level 2)
level 2: tracker [data(detections)]
chains: 1 fusable, 2 hop(s), 0 of 2 consumer edge(s) queued
  colocation: one process (this graph declares no process_groups:; `cerulion graph run` may derive a partition, and each run writes its own census into its run directory)
  chain 0  levels 0-2  3 nodes, 2 hop(s)
    camera -> detector  on /percep/camera/image_raw
    detector -> tracker  on /percep/detector/detections
```

An edge that keeps the queued path says why, edge by edge:

```console
$ cd examples/go2 && cerulion graph levels teleop
graph: teleop  prefix: go2
levels source: derived (trigger-aware Kahn levelization)
nodes: 4  levels: 2
level 0: joystick_teleop [external], keyboard_teleop [external], teleop_mux [period(20ms)]
  -> /go2/cmd_vel  teleop_mux -> sport_driver (level 1)
level 1: sport_driver [data(cmd)]
chains: 1 fusable, 1 hop(s), 2 of 3 consumer edge(s) queued
  colocation: one process (this graph declares no process_groups:; `cerulion graph run` may derive a partition, and each run writes its own census into its run directory)
  chain 0  levels 0-1  2 nodes, 1 hop(s)
    teleop_mux -> sport_driver  on /go2/cmd_vel
  queued by reason: latest-value-read 2
  queued  /go2/cmd_vel/joystick  joystick_teleop -> teleop_mux.joy_cmd
    latest-value-read: the consumer reads this topic as a latest value and is not woken by it
  queued  /go2/cmd_vel/keyboard  keyboard_teleop -> teleop_mux.key_cmd
    latest-value-read: the consumer reads this topic as a latest value and is not woken by it
```

An edge qualifies when all of these hold. Each is decided from your declarations, once, at graph
build: the set never varies with load, because a fusion set that did would make a replay a
different program.

| Rule | Reason printed when it fails |
|---|---|
| The consumer is WOKEN by the edge (`#[input(trigger)]`, or the one input of a data-triggered node). | `latest-value-read` |
| Exactly one node in the graph publishes the topic. | `no-in-graph-producer`, `multiple-producers` |
| The topic has exactly one consumer edge, and the producer feeds exactly one qualifying edge. A chain ends at a fan-out: the second consumer would otherwise wait for the first consumer's whole chain. | `fan-out`, `producer-branches` |
| Producer and consumer run in the same process. A node in another process is not in the runtime that runs the chain head, so the end of the head's level cannot call it. | `separate-processes` |
| The input declares neither `block` nor `sample(N)`. An input on `block` or `sample(N)` is read through a second subscriber that counts arrivals, and a chain member's trigger input is drained through the node's own subscriber. | `block`, `sample` |
| The consumer fires on THIS frame: a data trigger, not `period_ms`, `sync_window_ms`, `unbounded_sync` or `external`, and this edge is its only trigger. | `consumer-policy`, `join` |
| The consumer sits on the level RIGHT AFTER the producer's. A derived levelization already guarantees that for a single-trigger consumer, but a `level_assignments:` block may place one further down while the executor still opens the levels in between, so calling it when the producer's level ends would fire it before those levels, which a queued run fires first. | `level-not-adjacent` |
| The consumer declares no `throttle_ms`. A rate cap can defer a fire past the step its frame arrives in, and a chain member is called to fire on that step. | `throttle` |
| Neither end is on a `block` topic; those nodes are already fired serially against a shared outstanding count. | `block-involved` |
| The consumer reads no latest-value input written by a node at or after the CHAIN HEAD's level. Everything below the head's level has ticked before the head fires, so its values are final. The chain is called when the head's level ends: a writer above that level may not have ticked by then, so the member could freeze a different value from a queued run's. A writer on the head's own level has ticked by then, and is refused as well. | `late-context-input` |
| No node reads one of the consumer's outputs as a latest value at a level after the chain head's level and at or before the consumer's own. A fused consumer would be called when the head's level ends, so such a reader would freeze the consumer's new frame one level early. | `early-latest-value-reader` |
| The chain holds at most 32 nodes, which bounds how many members are called back to back when one chain head's level ends. | `length-ceiling` |

A refused edge CUTS its chain rather than killing it: the refused consumer heads a new chain,
judged against its own level.

**Which colocation the census is judged against.** The chains block uses the graph's DECLARED
shape: its `process_groups:` block, or one process when it declares none. A run may place the nodes
differently, because an unpartitioned graph derives a partition by default on Unix (see
[`graph run`](#cerulion-graph)), and a process-per-node partition fuses nothing. So every
`cerulion graph run` also writes its own census, under the colocation it actually executes, into
the run directory's `run.json`:

```json
{
  "chains": {
    "fusable_chains": 1,
    "fusable_hops": 2,
    "consumer_edges": 4,
    "longest_chain_nodes": 3,
    "queued_by_reason": [{ "reason": "fan-out", "edges": 2 }],
    "chains": [{ "nodes": ["cam", "rect", "det"],
                 "topics": ["/percep/cam/out", "/percep/rect/out"],
                 "head_level": 0 }]
  }
}
```

`"chains": null` means the census could not be computed for that run (node source that does not
parse), never that the graph has no chains.

**Ending a chain at a node: `isolate: true`.** A fused chain never leaves an executor unit, so a node
declared `isolate: true` (see [Executor units](#executor-units)) ends any chain at itself and its ticks
never hold the nodes that feed it. The `fuse:` key that used to say this is retired: a graph that
still declares `fuse:` on a node is refused at load, naming the node and pointing to `isolate:`.

## Executor units

Nodes that share a process can run in **executor units**, and units are **opt in**. Without a
profile a process runs its nodes as ONE unit, one level loop, as it did before units existed, and a
node that declares `isolate: true` runs in a unit of its own (see the overrides below). With the
graph's profile (`graphs/<NAME>.costs.yaml`, written by `cerulion graph profile`), units form from the
profile by the rules below. A graph that already has that file for the cost-fused partitioner
therefore runs in units in a free run on the real clock, and such a run, when it derives its process
groups from it (a graph without `process_groups:`, or `--auto-partition`), can derive other groups
than before, since the partitioner keeps each linear chain within the per-group budget in one group
(below). Without the file each process runs as one unit again unless a node of it declares `isolate: true`
(`graph partition --costs <path>` reads a profile moved elsewhere), but the default run of a graph
without `process_groups:` then derives one process per node, so declare the groups to keep them
(`cerulion graph partition <NAME> --yes` writes the groups the cost rules derive). With the file
kept, `isolate: false` changes no process group; declared on every node that another node of its
process triggers, it keeps that process in one unit when no node of it declares `isolate: true` and
its trigger and `block` edges connect all of its nodes, and it never joins nodes that no such edge
connects. A unit runs the level loop over its nodes on one thread, so a frame
passes from one node to the next at the next level of the same step, on the same thread, with no
wake. Each unit runs on its own executor, with its own step counter, gating clock and trace ring, and
waits only on its own inputs, timer, watchdog deadlines, external sources and credit words. Units are
joined by the same bounded drop-oldest queues that join processes, so a slow unit delays the units
that read its output, when that output arrives, and never holds another unit's fire.

**How a hop between units wakes.** A unit waits for a frame from another unit the way a process waits
for one from another process: its live loop parks, and the producer's publish rings the topic's
doorbell. The park is woken by the kernel on ONE input, the first declared trigger or sync input that
another unit or process writes, and sees a frame on any other input when its current wait ends: within
20 µs where the CPU has a monitor-wait instruction such as WAITPKG or MWAITX, within one event-stream period on
an Arm host whose park is WFE (around 130 µs on an Orin-class board), and within one 100 µs recheck
elsewhere, plus the kernel timer's overshoot. A linear chain has one such input per unit. A join (a
node with several trigger edges, or a sync node) with two or more such inputs is therefore woken at
once only by the first of them, and a frame that completes its set on another can wait up to that
bound ([#755](https://github.com/cerulion-inc/cerulion/issues/755)). Inside one process a join has two
or more when, for example, its unit holds none of its producers: it declares `isolate: true`; with a
profile, no `isolate: false` or `block` edge keeps it with its producers; without one, it runs past
an isolated node's level in a later unit that holds none of them, as the overrides below describe,
or its producers all declare `isolate: true`. With a profile, `isolate: false` on the join
keeps it in the unit of the nodes of its process that trigger it, with no hop from them, where the
joined unit keeps its band of levels (see the overrides below; a producer that declares
`isolate: true` keeps its own unit); without one, `isolate: false` changes nothing,
and a join runs in its process's unit unless it declares `isolate: true` or the overrides below
place it in a later unit past an isolated node's level. On an oversubscribed host
(more runnable threads than cores), each hop between units can also wait one scheduler quantum, a few
milliseconds, for the reading unit's thread to be run, which a process that runs as one unit does not
pay; that wait is the p99 of a run in units on a loaded host. On a host with neither a monitor-wait
instruction nor a doorbell wake word (macOS before 14.4, or `CERULION_DOORBELL_OS_SYNC=0`), every hop
between units waits for the park's recheck, up to 100 µs plus the kernel timer's overshoot. See
`CERULION_DOORBELL` and `CERULION_DOORBELL_OS_SYNC` under [Environment variables](#environment-variables).

With a profile every node starts a unit, and a node may join its producer's unit only across a **chain link**: the producer's frame is a trigger
edge, the topic has one in-graph producer and one consumer, the producer feeds no other link, and the
consumer fires on that frame alone (a data trigger with one trigger edge). The fused-chain census and
the partitioner start from these same link rules; the census then adds its own fusion rules. A link joins the two units only when the graph's profile
(`graphs/<NAME>.costs.yaml`, written by `cerulion graph profile`) shows it is safe: the unit's summed
p50 tick, the new node included, stays under a quarter of the shortest period the merged unit is fed at,
and under a quarter of the tightest `tick_within_ms` of its members. A unit is fed at each member's own
period, at the profiled rate of each trigger edge into a member, and at the profiled fire rate (the
fastest profiled trigger edge out) of each member that no graph node triggers or that fires on a topic no
graph node publishes; a member whose fire rate the profile does not hold makes the feed unknown. A trigger
edge the profile does not rate feeds the unit at an unknown rate from another process, and from a node of
the process as often as that node's unit is fed before any chain link joins it: the node and every node
`isolate: false` or a `block` edge keeps with it. A link whose nodes the profile holds no tick for
does not merge. A link also merges only where the merged unit keeps the band of levels the partition
validator asks of every unit: a contiguous band of the graph's levels, and, when the levels are
derived from the trigger edges rather than given by `level_assignments:`, each node above the band's
first level fed from inside the unit at the level below. A link that would break it, as one whose
consumer sits two levels past its producer around an isolated node, stays split, and an
`isolate: false` join is held to the same band (see the overrides below). A process whose split the
partition validator still refuses, as when a `block` edge keeps nodes on both sides of a level in
one unit, runs as one unit; `graph plan` prints the refusal, and a run logs it at warn, naming the
process and each node of it that declares `isolate: true`.

`cerulion graph plan <NAME>` says where the units come from and prints why each node that starts a
unit starts it. Without a profile only the first four reasons occur; the others come from a profile:

| Reason | The node |
|---|---|
| no profile | is the first node of the process's one unit: the graph has no profile, so every node of the process that does not declare `isolate: true` runs in it |
| no profile, apart from units past an isolated level | is the first node of the process's first unit when an isolated node cuts the process: the nodes that do not declare `isolate: true` run in it, apart from those in a unit that starts past an isolated node's level |
| `isolate: true` | declares it |
| past an isolated level | is the first node, without a profile, of a unit past the level of a node that declares `isolate: true`: no node of an earlier unit that does not declare `isolate: true` feeds it at the level below, and a unit runs a contiguous band of the graph's levels, each node above the band's first level fed from inside the unit at the level below |
| source | has no trigger input fed by a node of the same process (a period or external node, or a consumer of another process's topic) |
| not a chain link | its trigger edge is no link: the census reason is printed (`fan-out`, `producer-branches`, `join`, `consumer-policy`, ...) |
| after an isolated node | is fed by a node that declares `isolate: true` |
| the profile does not show it safe | the profile does not show that joining its producer's unit is safe, as when it holds no tick for a node the merge involves |
| unknown feed | the profile holds no rate for how often a node is fed (the reason names it), so the merged unit's period is unknown; the node is a member of the merged unit, or of a unit that feeds it through trigger edges the profile does not rate (the unit as `isolate: false` and `block` edges make it, before any chain link joins it) |
| tick budget | the profile shows the merged unit would tick for a quarter or more of the shortest period it is fed at, or of the tightest `tick_within_ms` of its members |
| band of levels | joining its producer's unit, across a chain link or as `isolate: false` asks, would leave a level out of the joined unit while it runs levels below and above it, or leave a node of it with no node of the unit feeding it at the level below; a node that declares `isolate: false` prints it when it joins none of its producers, naming the first it could not join |
| on a cycle of chain links | sits on a cycle made only of chain links, which no chain head reaches |

Latest-value inputs never join units. Every producer and consumer of a topic with a `block` consumer
stay in one unit, a node declaring `isolate: true` included, and a link into that unit is judged with all of them: the tick budget
sums their ticks and reads their feeds and `tick_within_ms`. A node in one unit with a node that triggers it starts no
unit and prints no reason. Units are decided when the graph loads and never move during a run. When
`graph run` derives process groups from the graph's profile for a free run on the real clock, the
cost-aware partitioner keeps every linear chain within the per-group compute budget in one process
group, so a chain's units share one process; a chain over the budget is cut where the cost model
cuts it, and a chain is cut at a node the profile isolated. That node keeps a process group of its
own unless a `block` edge puts it in one group with that edge's producers and consumers; a chain is
then cut at every node of that group, and only the cost rules can add another node to it.
`graph partition` and the lockstep execution mode partition by the cost rules alone.

**Overrides: `isolate:`.** `isolate: true` gives a node a unit of its own, with or without a profile.
A unit runs a contiguous band of the graph's levels, and each of its nodes above the band's first
level is fed from inside the unit at the level below, so without a profile a node past the isolated
node's level stays in the process's unit when a node of that unit feeds it at the level below or
that unit starts at its level, and otherwise runs in a later unit: the earliest that starts at its
level or feeds it at the level below, or else one it starts (`graph plan` prints
`past level N of <node>` for the node that starts it). Isolating the last node
of a chain takes only that node out; isolating one in the middle of a chain also gives the nodes past
it a unit of their own, while a node on another branch that the process's unit feeds level by level
stays in that unit. With a profile, `isolate: false` keeps it in the unit of every node of its process that triggers it,
whatever the rules above say: a fan-in node merges its producers' units, a fan-out consumer shares its
producer's unit, and the tick budget is not applied to it. The joined unit still keeps its band of
levels. The joins are made before any chain link merges, and when a unit still breaks its band once
the link merges are held to it (above), the joins are made again before the link merges, the nodes
taken lowest level first and each node's producers nearest level first, each only where the joined
unit keeps the band. A node then joins only the producers whose units keep it, and one that joins
none of them runs in a unit of its own, for which `graph plan` prints the band of levels reason. In
a process of three nodes where `a` feeds `c`, which declares `isolate: true`, and both
feed a join that declares `isolate: false`, the join joins neither: joined to `a` alone, its unit
would leave out `c`'s level. Without a profile `isolate: false` changes nothing: a node that does
not declare `isolate: true` runs where the rule above places it. A producer's `isolate: true` wins
over its consumer's `isolate: false`.

```yaml
nodes:
  - id: planner
    type: slow_planner
    isolate: true        # its long ticks never hold the control loop
```

Units form, from a profile or `isolate: true`, in a `process_groups:` group with more than one node, a
cost-fused group, and under `--single-process` on the real clock. A graph run one process per node, the lockstep execution mode
and the virtual and external time sources run as before. Under `--single-process` a graph whose nodes
split into several units runs them all in one worker process beside `graph run`, and its recording
embeds one process group holding every node; a graph that is one unit runs in the `graph run` process
as one level loop, as before. A recording of a process with several units
is a bag with one rank per unit, the same shape as a process-per-node recording. Flashback takes no
checkpoints in a run where one process hosts several units: a checkpoint forks its process, and a fork
copies only one thread.

## Backpressure

Backpressure is handled as a **scheduling** problem, not a buffering one. Cerulion never copies your data into a side buffer and never holds an iceoryx2 `Sample` handle to apply policy; every variant works either with iceoryx2's native subscriber queue or with the scheduler's pre-fire defer. The whole hot path stays zero-copy.

There are **three input-side policies** (`#[input(backpressure = ...)]`) plus **one node-level producer rate cap** (`#[cerulion_node(throttle_ms = N)]`).

### Input-side policies

| Declaration | Behavior |
|---|---|
| `#[input(backpressure = drop_oldest)] image: Image` (default) | iceoryx2-native eviction. When the subscriber's queue is full and a new sample arrives, the oldest unconsumed sample is reclaimed for the new one. This bounds the queue; it does not make the read skip ahead: a `fifo` trigger input still serves every surviving sample one fire each, oldest first, so a consumer slower than its producer reads samples up to `depth` frames old. For a consumer that wants only the newest sample, declare `consume = latest` (see [A trigger input slower than its producer](#a-trigger-input-slower-than-its-producer)). The data path stays fully iceoryx2-native (no Cerulion buffer/copy), and the subscriber **counts** evictions at drain time via **per-publisher-stream wire-sequence gaps**, keyed by iceoryx2's `sample.origin()` id (on a read a fed `--verify` replay serves, by the writer the recording names for the frame), so `backpressure_drop_oldest_count` and the `#[on_event(input = "...")]` handler surface the loss **exactly per publisher stream**, with no cap: a consumer lagging by many buffers' worth reports the true loss, multi-publisher topics attribute evictions to the right stream, and a publisher restart simply starts a new stream (its first observation baseline-establishes, uncounted; prior history is unknowable). History replay to late joiners (*backward* sequences within a stream) is recognized as duplicate re-delivery and never counted (re-warned periodically if it persists). Corrupt (undersized) frames and errored drains reset the detector's baselines, and a stream displaced by baseline-capacity eviction under publisher churn re-establishes uncounted for one window; every edge errs toward under-reporting (the conservative direction; never fabricated). This is the default for any input that declares no policy. |
| `#[input(backpressure = sample(N))] lidar: PointCloud` | Subscriber-side **read-gate** (decimation). On each read (a `fifo` trigger input pops its next queued sample in FIFO order; a `consume = latest` trigger input and a latest-value context input drain to the newest, and the gate sees that newest frame), the sample is accepted only if its **wire `timestamp_ns`** (publish clock, replay-deterministic) is ≥ `N` ms after the last accepted read; otherwise it is **decimated** (dropped and counted, returning no data this tick). Caps the *read* rate without copying or buffering. On a per-set **Sync** trigger input the gate runs BEFORE matching, so only admitted frames are eligible to join a set, and a decimated read caps that step's burst at one set (the backlog is still served in full, one set per boundary). A decimated frame still resets that input's `expect_within_ms` watchdog: the arrival is evidence the producer is alive, and decimation is this consumer's own policy. A gate wider than the node's `sync_window_ms` builds with one `warn!` naming both windows; see [Per-set Sync delivery](#per-set-sync-delivery). |
| `#[input(backpressure = block)] image: Image` | Scheduler **pre-fire defer**: no data loss. A real-time `outstanding` counter mirrors the consumer's queue depth (incremented at publish, decremented at drain). The moment `outstanding == depth` (the declared `#[input(depth = N)]`, which IS the input's real iceoryx2 queue: the topic's service is provisioned at `max(transport default, largest consumer depth)`, so the declaration is always honored, never silently capped), the producer's tick is **deferred**, *before* the queue overflows, so no sample is ever dropped. A producer may commit at most one frame per output per fire on a `block` topic (`#[cerulion_node]` and Python nodes already do so); a `--raw-ffi` node that attempts a second commit on the same `block` output in one fire gets an error naming the node, the output, the topic and the `block` consumer without sending the frame (outputs with no `block` consumer are unaffected). Commits outside a fire, such as in the node's init or shutdown call, are not limited. On a `fifo` data-trigger consumer this is lossless **end to end**: per-message FIFO consumption serves every queued sample to its own fire, so the tick observes the complete, contiguous stream (not just the newest at fire time). A `consume = latest` consumer is not lossless: each fire's read drains the queue and serves only the newest frame. On a per-set **Sync** trigger input it is lossless end to end too, and the mirror counts a frame the alignment is HOLDING as unserved, so `depth` stays exact rather than becoming `depth` plus the matcher's slots. The cost is that a starved partner holds the producer at `depth` indefinitely; see [Per-set Sync delivery](#per-set-sync-delivery). Each `block` consumer has its **own** counter (its credit slot), so the topic's other consumers may declare any policy (see [Mixed topics](#mixed-topics-each-block-consumer-holds-its-own-slot)). The deferral is of the producer's whole **node**: a deferred node does not tick, so none of its outputs publish that step, including outputs nobody consumes with `block`. A `drop_oldest` or `sample(N)` consumer of the topic therefore receives frames at the pace its `block` consumers allow, not at the producer's own rate, and graph load warns once per such topic (see [Mixed topics](#mixed-topics-each-block-consumer-holds-its-own-slot)). The topic **must have an in-graph producer** (build-time validated; an external publisher can't be deferred, and a `network.ingress` topic is refused by name). Under multi-process, the producer and every consumer of the topic are put in ONE process group automatically. A hand-written `process_groups:` may SPLIT them, and is accepted when the edge can carry a **cross-process credit word**, a shared-memory cell both workers operate on, minted per `block` consumer by the supervisor for a topic with exactly one in-graph producer, and the split input sets no `block_timeout_ms`. Splitting a multi-producer `block` edge is refused at plan time, before any worker starts. |

**Setting it from the graph.** An input entry takes the same settings as keys, beside `name` and `source`; a key present wins over the node's attribute:

```yaml
inputs:
  - name: cmd
    source: /planner/cmd
    backpressure: block       # or drop_oldest
    depth: 4                  # 1 to 64
    block_timeout_ms: 250     # block only; one producer, in the consumer's process group
```

**Releases.** A `block` consumer's slot is released, and its producer stops waiting on it, in two cases. Each release logs a `warn!` naming the producer, the consumer input, the topic and the reason, and bumps `NodeHandle::backpressure_block_slot_releases_count` on the consumer input:

- *The consumer stops for good*: its node returned `NodeError::Fatal` (the node's own process releases the slot, across processes too), or its worker process died (the supervisor releases it). The release lasts for the rest of the run. The topic's other `block` consumers keep their slots. A tick panic in a node library is not a stop: the library catches the panic and the node keeps running and draining, so its slot stays armed.
- *`block_timeout_ms` passes*: the slot stayed full and the consumer freed nothing for that long. The slot's count is forgiven and the producer resumes; the slot stays armed and can hold the producer again. Frames the consumer had not drained may be evicted from its queue by the next `depth` publishes; a frame published after the release is not: the consumer's later reads pay off the forgiven frames before any newer one, and a forgiven frame a per-set **Sync** trigger input's alignment holds stays forgiven, so the slot holds the producer again once `depth` frames published after the release are queued or held unserved. The key is refused at load on a topic with more than one in-graph producer or listed in `multi_publisher_topics:`: each producer's connection is its own queue, so a release there could leave the slot's count high and release a consumer that keeps up again. It is also refused on an edge whose producer runs in another process group or executor unit: the two fire on different threads, so after a release a read and a publish can interleave and the slot can count a frame that is gone, or miss one and let a frame published after the release be evicted. Put both nodes in one process group, or run `--single-process`, to keep the key. On such a topic or edge the slot is released only when its consumer stops for good. A consumer that drains at any rate restarts the clock, so a slow consumer never times out. The release happens at the producer's first pre-fire evaluation at or after the deadline; a producer that is due by then wakes its executor at the deadline for it. A `period_ms` producer that was held for many periods fires the periods it missed in the step it is released, as after any long stall.

**Refused at load:** a ring of `block` edges (each node of the ring would hold the one before it, and none could tick again; one non-`block` edge breaks the ring), `block` on a `network.ingress` topic, `backpressure: block` on a `network.egress` entry (network transport never blocks), `backpressure: block` or `depth:` on an `#[input(accumulate)]` input (the same refusals the macro makes on the attribute), and `block_timeout_ms` on a non-`block` input, set to 0, on a topic with more than one in-graph producer or listed in `multi_publisher_topics:` (the refusal names the edge and the topic's producers), or on an edge whose producer runs in another process group or executor unit (refused before any worker starts, naming the edge and both sides). `graph validate` refuses the egress entry when it reads the graph, and reports every other refusal here on its `input backpressure` line except the split-edge one: it does not judge whether a partition can run, and `graph levels` refuses that edge over the `process_groups:` the graph declares. **Replay:** a whole-run replay of a lockstep recording evaluates `block` again, `block_timeout_ms` included, so a deferral and a release fall at the same steps as live, and a replay of a lockstep recording resumed from a mid-run anchor evaluates it from empty slots, except that a slot whose consumer the checkpoint states as stopped starts released; a replay of a free-run recording, whole or resumed, takes its fires from the recording, so a deferral shows up as a fire that did not happen. [Determinism: replay matches live](#determinism-replay-matches-live) says which recordings are lockstep.

**Default is `drop_oldest`.** Inputs that declare no policy get it.

### A trigger input slower than its producer

When a node's tick takes longer than its trigger input's publish interval (a policy forward at a few Hz reading a 30 Hz camera), the frames queue faster than the node consumes them. Under the `fifo` default every queued frame gets its own fire, so the node works through a backlog of up to `depth` frames and each tick reads a frame that waited behind the earlier ones. For a sensor-rate input where a newer frame fully replaces an older one, declare `consume = latest`:

```rust
#[input(trigger, consume = latest)]
image: Image,
```

Each step then fires the node once and its read serves the newest queued frame, so the observation age at the tick is about one tick, not `depth` ticks. The older frames that read drained are not served and not counted; queue evictions under `drop_oldest` are still counted. `consume = latest` composes with every policy: with `sample(N)` the gate sees the drain's newest frame, and with `block` each fire's read empties the queue, so the producer is paced only when `depth` frames queue between two of the node's reads, as while a deferred fire (`throttle_ms`, or a `block` gate on the node's own output) spans `depth` publishes. Keep the `fifo` default for inputs where every message matters (commands, events, deltas). `depth = 1` also bounds the age, but every frame it evicts is counted as a `drop_oldest` loss and logged as an overflow regime.

There is **no `drop_newest`**: it has no real local use case (`block` already covers "ordered, don't skip").

### Node-level producer rate cap: `throttle_ms`

`#[cerulion_node(throttle_ms = N)]` caps how often the **producer node** fires: the scheduler defers the node's tick while `now - last_fire < N` ms. It is a node attribute, **not** a per-input policy and **not** subscriber-side; contrast `sample(N)`, which decimates reads at one specific subscriber. `throttle_ms` stacks with every trigger except `period_ms` (mutually exclusive: period already pins the rate; rejected at compile time) and composes with `block` (the tick defers if **either** gate fires; they share the scheduler's single pre-fire slot). See the node-attribute QoS table above.

### Counter surface: per-input observation

For each `(node, input)` pair the runtime keeps lock-free atomic counters:

| Counter | Counts |
|---|---|
| `backpressure_drop_oldest_count` | `drop_oldest` evictions (EXACT per publisher stream, multi-publisher and restarts included; replays and corrupt drains never fabricate one) |
| `backpressure_sampled_count` | `sample(N)` decimations |
| `backpressure_block_fires_deferred_count` | `block` pre-fire defers (NO data loss) |
| `backpressure_block_defer_regimes_count` | `block` defer REGIMES the producer-side edge opened (each owes one loud regime-opening warn) |

See [Reading the runtime's counters](#reading-the-runtimes-counters) for how they reach you: the log lines below, the `BackpressureEvent` handler, and (for `drop_oldest` on a data-trigger input) the shutdown telemetry (`graph run` prints it only with `RUST_LOG=info`).

There is **no `drop_newest` counter** (there is no such policy). Counters are **per-input**, indexed by input field name. The three policy counters are independent: bumping one does NOT bump the others. `backpressure_block_fires_deferred_count` is **not** a data-loss event: it counts how many producer ticks the scheduler deferred so the consumer would never lose a sample. `backpressure_block_defer_regimes_count` counts regime OPENINGS, never steps: it is bumped at the defer edge's re-armed→firing transition (before, and independent of, the warn it then emits), so at quiescence it is `<=` `backpressure_block_fires_deferred_count`; it is what a test compares the loud regime-opening warns against where the sustained `debug!` repeats are compiled out.

The first event of a regime emits a structured `tracing::warn!` carrying `node_id`, `input`, `policy` and the running `total`; sustained repeats carry the same fields at `debug!`, so a steady overflow does not flood the log while the total stays readable.

### `#[on_event]` callbacks

`#[on_event]` is the unified event handler for all reactive node events. Annotate a method in a `#[cerulion_node_impl]` block; the macro reads the **event parameter type** to determine which event to bind and validates the filter at compile time. Handlers dispatch at the **tick tail** (after `tick()` returns `Ok`) in **declaration order**, deterministically. They do NOT fire if `tick()` returns `Err`.

#### Filter and scope rules

The `#[on_event]` attribute **requires** a filter that matches the event type's scope:

| Filter form | Required for event types |
|---|---|
| `#[on_event(input = "<port>")]` | `BackpressureEvent`, `ExpectWithinEvent`, `LivelinessEvent` (input-scoped) |
| `#[on_event(output = "<port>")]` | `PromiseWithinEvent` (output-scoped) |

Mismatched scope (e.g. `BackpressureEvent` with `output =`) is a **compile error**. The filter must name a declared `#[input]` or `#[output]` port (string literal; unknown name = compile error).

Two handlers on the **same port with different event kinds** are allowed: for example a `BackpressureEvent` handler and an `ExpectWithinEvent` handler both on input `"imu"`. Two handlers with the **same (port, event kind)** pair are a **compile error**.

There is **no node-wide (filterless) handler** and **no `TickWithin` event** (`tick_within_ms` is a counter-only knob).

#### Event type 1: `BackpressureEvent` (input-scoped)

Fires when the input's backpressure policy triggers, for **all** policies. Edge-triggered: the first trigger in a regime queues one event; subsequent triggers in the same regime are silent until the policy clears and rearms.

```rust
use cerulion_core::prelude::*;   // BackpressureEvent

#[cerulion_node_impl]
impl TrackerNode {
    fn tick(&mut self) -> Result<(), NodeError> {
        // ... read self.lidar, etc.
        Ok(())
    }

    // Fires (once per regime) after a successful tick when a backpressure
    // event is pending on the "lidar" input, for ANY policy on that input.
    #[on_event(input = "lidar")]
    fn on_lidar_pressure(&mut self, event: BackpressureEvent) {
        // event.policy: BackpressurePolicy   (Sample(N) | DropOldest | Block)
        // event.dropped: u64                 (messages LOST this regime; 0 for Block)
        // event.input_name: Arc<str>
        // event.count_total: u64             (matches handle.backpressure_<variant>_count at event time)
        // event.count_in_regime: u64
        // event.regime_started_at_ns: u64
        // event.buffer_capacity: usize
        tracing::warn!(policy = ?event.policy, dropped = event.dropped, "lidar backpressure");
    }
}
```

> **Fires for ALL backpressure policies**; branch on `event.policy`:
>
> | Input policy | Fires when | `event.dropped` |
> |---|---|---|
> | `sample(N)` | a read arrives within the N-ms window and is decimated | messages decimated |
> | `drop_oldest` | iceoryx2 evicts the oldest sample(s) on overflow (detected by the subscriber via a wire-sequence gap) | messages evicted |
> | `block` | the consumer's queue reaches the defer threshold (producer deferred on its behalf) | `0` (lossless flow-control signal) |
> 
> The `block` row has one exception, on a **per-set Sync trigger input**: the event fires from inside a DRAIN, and while the matcher is HOLDING that input's frame as an aligned set's member the head is re-offered rather than re-drained. So a node whose partner has gone quiet stops emitting this event even though its queue is full and its producer is deferred. The live surface in that regime is the PRODUCER's `backpressure_block_fires_deferred_count`, not the consumer's event.

Manual escape hatch inside `tick`: `ctx.take_backpressure_event("lidar")` returns `Option<BackpressureEvent>` (draining the single pending event). The macro calls this same method in generated code.

#### Event type 2: `ExpectWithinEvent` (input-scoped)

Fires when the `#[input(expect_within_ms = N)]` watchdog window elapses without fresh data on that input; **edge-triggered**, once per silence regime (not once per missed interval).

Deliberately does **not** fire while that input's data sits unserved (a Data node's trigger input with signalled arrivals under a `throttle_ms` cap or a `block` gate, or a per-set Sync node's trigger input whose frame is already the aligned set's member): a handler that fails over to a backup source on staleness must not fire while the source it would abandon is still delivering. Such a window is reported through `expect_within_backlogged_count` instead, and the first genuinely silent window after the backlog drains still fires exactly one event.

```rust
use cerulion_core::prelude::*;   // ExpectWithinEvent

#[cerulion_node_impl]
impl FusionNode {
    fn tick(&mut self) -> Result<(), NodeError> { Ok(()) }

    // Fires after a successful tick when the "imu" input has not received
    // fresh data within its expect_within_ms window.
    #[on_event(input = "imu")]
    fn on_imu_deadline_miss(&mut self, event: ExpectWithinEvent) {
        // event.input_name: Arc<str>
        // event.expect_within_ms: u64
        // event.elapsed_ms: u64          (how long since the last data)
        // event.count_total: u64         (total misses on this input)
        // event.missed_at_ns: u64        (scheduler-clock ts of this miss)
        tracing::warn!(input = %event.input_name, elapsed_ms = event.elapsed_ms, "IMU data overdue");
    }
}
```

Manual escape hatch: `ctx.take_expect_within_event("imu")` returns `Option<ExpectWithinEvent>`.

#### Event type 3: `PromiseWithinEvent` (output-scoped)

Fires when the `#[output(promise_within_ms = N)]` commitment window elapses without a publish on that output; **edge-triggered**, once per silence regime.

```rust
use cerulion_core::prelude::*;   // PromiseWithinEvent

#[cerulion_node_impl]
impl ControlNode {
    fn tick(&mut self) -> Result<(), NodeError> { Ok(()) }

    // Fires after a successful tick when the "cmd_vel" output has not been
    // published within its promise_within_ms window.
    #[on_event(output = "cmd_vel")]
    fn on_cmd_vel_overdue(&mut self, event: PromiseWithinEvent) {
        // event.output_name: Arc<str>
        // event.promise_within_ms: u64
        // event.elapsed_ms: u64
        // event.count_total: u64         (total misses on this output)
        // event.missed_at_ns: u64        (scheduler-clock ts of this miss)
        tracing::warn!(output = %event.output_name, elapsed_ms = event.elapsed_ms, "cmd_vel publish overdue");
    }
}
```

Manual escape hatch: `ctx.take_promise_within_event("cmd_vel")` returns `Option<PromiseWithinEvent>`.

#### Event type 4: `LivelinessEvent` (input-scoped)

Fires when the **publisher set** on an input's topic changes: a publisher (re)connected, or the last one disconnected. **Edge-triggered**: it fires on the transition, not on every step.

```rust
use cerulion_core::prelude::*;   // LivelinessEvent, LivelinessState, LivelinessCause

#[cerulion_node_impl]
impl LocalizerNode {
    fn tick(&mut self) -> Result<(), NodeError> { Ok(()) }

    // Fires after a successful tick when the "scan" input's publisher set
    // transitioned (a publisher connected, or the last one disconnected).
    #[on_event(input = "scan")]
    fn on_scan_liveliness(&mut self, event: LivelinessEvent) {
        // event.input_name: Arc<str>
        // event.state: LivelinessState        (Alive | Lost: the state AFTER the transition)
        // event.cause: LivelinessCause        (PublisherConnected | PublisherDisconnected)
        // event.count_total: u64              (total transitions on this input)
        // event.changed_at_ns: u64            (scheduler-clock ts of detection)
        // event.publisher_count: usize        (live publishers at detection; Lost fires only when this hits 0)
        match event.state {
            LivelinessState::Lost => tracing::warn!(input = %event.input_name, "scan publisher lost"),
            LivelinessState::Alive => tracing::info!(input = %event.input_name, "scan publisher connected"),
            // `LivelinessState` is `#[non_exhaustive]`: the wildcard arm is required.
            _ => {}
        }
    }
}
```

> **Dispatch limitation: read this before relying on a `Lost` handler.** Every `#[on_event]` handler dispatches on the **consuming node's tick Ok-path**. A *purely data-triggered* node stops ticking the moment its input goes silent, so it will **not** fire its `Lost` handler until it next ticks (which may be never). If you need the handler itself to fire on a disconnect, give the node a `period` / `external` trigger (or another live input). The **always-on** record of a disconnect is the runtime's `publisher_disconnects_observed_count` counter (see [Other runtime counters](#other-runtime-counters)), which the liveliness sweep bumps regardless of whether the node ticks. The signal you can SEE without a tick is `#[input(expect_within_ms = N)]` on that input: its watchdog warns while the node is starved.

> **Determinism.** A `LivelinessEvent`'s fields are scheduler-clock / wire data (no `Instant`/wall read), so a *replayed* event is bit-identical. But the live disconnect **observation** itself is **not** bit-reproducible from a free re-run (when a publisher's teardown is observed depends on the OS), so unlike the four backpressure/QoS surfaces, liveliness is replay-deterministic only via the recorded trace, not by free re-execution.

Manual escape hatch: `ctx.take_liveliness_event("scan")` returns `Option<LivelinessEvent>` (`#[must_use]`; discarding it silently loses observability).

#### Combining handlers on one port

Two handlers with **different** event kinds may target the same port; they dispatch in declaration order:

```rust
#[on_event(input = "imu")]
fn on_imu_pressure(&mut self, event: BackpressureEvent) { /* ... */ }

#[on_event(input = "imu")]
fn on_imu_deadline(&mut self, event: ExpectWithinEvent) { /* ... */ }
```

Two handlers with the **same (port, event kind)**, e.g. two `BackpressureEvent` handlers both on `"imu"`, are a compile error.

### Mixed topics: each `block` consumer holds its own slot

| Topology | Behavior |
|---|---|
| Every consumer of the topic declares `block` | The producer is deferred while any consumer's slot is full (`backpressure_block_fires_deferred_count` bumps on that consumer). No data lost. |
| **Mixed**: some `block`, some non-`block` consumers | The same: the producer is deferred while any `block` consumer's slot is full. The non-`block` consumers hold no slot, never defer anyone, and receive every frame the producer does publish, under their own policy. A `block` consumer defers the producer's whole node, which publishes nothing while deferred, so a `drop_oldest` or `sample(N)` consumer receives frames at the pace the `block` consumers allow, not at the producer's own rate. |

**The load-time warning.** Graph load logs one `warn!` for each topic with at least one `block` consumer and at least one `drop_oldest` or `sample(N)` consumer, at build and never per frame or per step. It names the topic, its producer node or nodes, its `block` consumers with their depth and any `block_timeout_ms`, slowest declared first (the smallest depth, then no timeout, then the longest timeout), and the `drop_oldest` and `sample(N)` consumers they pace:

```text
WARN mixed `block` topic: its `drop_oldest` and `sample(N)` consumers receive frames at the pace its `block` consumers allow, because the producer node defers while any `block` consumer's queue is full and a deferred node publishes on none of its outputs. `block_consumers` lists the slowest declared first graph=demo topic=/demo/cam/out producer_nodes=cam block_consumers=recorder.frames (depth 2), planner.frames (depth 4, block_timeout_ms 250) paced_consumers=viz.frames (drop_oldest), logger.frames (sample(100))
```

A multi-process run logs it in the worker that runs the producer, with the consumers of every process group: the supervisor derives it from the whole graph and hands it to that worker in its plan. A replay logs none.

### Topic provisioning

Graph topics are provisioned from the topology (no knobs to tune):

| Service setting | Value | What it means for you |
|---|---|---|
| Subscriber buffer | your declared `#[input(depth = N)]` (≤ 64) | the depth IS the real queue, honored even above the transport default |
| `subscriber_max_buffer_size` (ceiling) | `max(transport default, largest consumer depth)` | `cerulion topic echo`/`hz` always attach |
| `max_subscribers` | in-graph subscribers (bodies + trigger drains) + **5 extra slots**: four spare for tools, one budgeted for the gateway's standing topic-liveness observer | up to 4 simultaneous introspection tools per topic (`--record`, `topic echo` / `hz` / `info`, a viz attach) beside the observer; the next one fails loudly with the count + remedy |
| `max_publishers` | **1** (single-writer) | a rogue second publisher (another graph, a raw transport user) is rejected by iceoryx2 itself at port creation; multi-publisher topics need the explicit `multi_publisher_topics:` opt-in. On a service some default opener created FIRST (where the port cap can't enforce: pre-existing services keep their slots), the graph itself refuses to attach its publisher when one is already connected; two graphs publishing the same topic error either way, naming the cross-graph collision |
| `multi_publisher_topics:`-listed topics | publishers **16**, subscribers **16**, buffer ceiling **16** (shared loose constants) | cross-graph topics need graph-INDEPENDENT provisioning on all three knobs (per-graph values would lock the second graph out at open); slots are shared across every graph + tooling on the topic, exhaustion fails loudly at port creation, and a single graph exceeding a cap on its own is rejected at build |
| external topics (absolute `source:`, no in-graph producer) | iceoryx2 defaults (**buffer ceiling only**) | the graph doesn't own the topic: no port requirements imposed (a foreign creator's provisioning can't fail the graph at open), out-of-graph publishers attach freely; the buffer-ceiling requirement stays real (a too-shallow foreign service rejects the graph loudly) |

Event-service listener/notifier caps are provisioned as subscribers + publishers (each attacher of either kind uses one listener + one notifier), so the spare slots hold for the whole attach (data + events). Declaring `history_size` larger than a consumer's `depth` warns at build: that consumer's queue can only retain the newest `depth` replayed frames.

### Determinism: replay matches live

All policies, and their `BackpressureEvent`s, are deterministic under `VirtualClock`:
- `drop_oldest`: iceoryx2 queue-driven, not clock-driven; deterministic by construction. The eviction *event* is keyed off the **wire `sequence`** gap (publish-side, monotonic per producer), not wall-clock; replay-identical.
- `sample(N)`: read-gate keys off the **wire `timestamp_ns`** (publish clock), not `Instant::now()`; replay-identical to live.
- `block`: pre-fire defer AND the consumer event are driven by the `outstanding` counter vs the threshold (queue depth), not wall-clock; deterministic. `block_timeout_ms` reads the scheduler's clock. A replay whose verdict reads `coordination: lockstep` evaluates `block` again on its virtual clock. A recording is lockstep when its run executed no process groups (under the live clock `--record` requires, a `--single-process` run of a graph that is one executor unit, or any `--single-process` run under `CERULION_EXECUTION_MODE=lockstep`) or ran multi-process under that opt-out; a bag with no coordination stamp replays as lockstep too. A whole-run replay of a lockstep recording holds the producer, and releases each `block_timeout_ms` slot, at the same step as live. A replay of a lockstep recording resumed from a mid-run anchor (`bag play --resim` on a lockstep bag that begins mid-run) starts every `block` slot empty, its `block_timeout_ms` clock not started, because the anchor carries neither: a producer the live run held at the anchor is not held until its slot fills again, so its fires and later releases can fall at other steps than live. A replay whose verdict reads `coordination: free_run`, whole or resumed, does not evaluate `block`: each rank's fires come from the recording.
- `throttle_ms`: reads the scheduler's canonical clock (`now_ns`), not `Instant::now()`; replay-identical.

Two runs of the same graph with the same input sequence and `VirtualClock` advance pattern produce bit-identical accept/drop/evict/defer sequences, counter values, and `BackpressureEvent` queues across all four policies.

### Not supported

- **Adaptive backpressure** (policy switch under load, queue-depth auto-grow) is not supported.

---

## Splitting a `block` edge across processes: the credit word

`block` is lossless by declaration (no data loss): the producer defers its own fire while the
consumer is at depth, so nothing is evicted. Inside one process the producer reads the
consumer's `outstanding` counter directly. Across a process boundary it cannot, so
a `block` edge whose producer and consumer land in different `process_groups:` cannot
use it.

Such a split is accepted **when the edge is CREDITABLE** and its `block` input sets no
`block_timeout_ms`, and the supervisor mints it a **cross-process credit word**: a shared-memory page both ranks map, carrying the same
`outstanding` mirror the co-located case reads from the heap.

A `--record` of such a deployment replays: `cerulion bag play --resim` feeds the split edge from
the bag, with the rules `docs/replay_determinism_footguns.md` lists.

### What "creditable" means, and the two refusals you can actually hit

An edge is creditable with **exactly one in-graph producer**; each of the topic's `block` consumers in another process gets its own word.
A credited edge cannot carry `block_timeout_ms`: the supervisor refuses the key on it before any worker spawns, naming the edge and both process groups or executor units, because a timeout release keeps its count exact only on a process-local word.
Every other shape is refused **before any worker spawns**, naming which bar it hit
(`CreditBar` in `crates/cerulion_core/src/graph/topology.rs`).

One of `CreditBar`'s three variants is reachable as a refusal here. A colocation seed
requires both an in-graph producer and a `block` consumer, so `NoInGraphProducer` and
`NoBlockConsumer` cannot arise on this path; the renderer still renders them rather than
failing, and both are listed below, marked as unreachable:

| bar | what it means | the fix |
|---|---|---|
| `NoInGraphProducer` (**not reachable here**) | nothing in this graph publishes the topic, so there is no fire for the scheduler to defer | not a partition problem: `GraphTopology::validate` already refuses `block` on a producer-less topic with its own message, which is why a seed never carries this bar |
| `MultipleProducers(n)` (always `n >= 2`) | the topic is `multi_publisher_topics`-listed with two or more in-graph writers. The word counts ONE producer's outstanding frames, so two writers would each spend the other's credit | co-locate the flow, or reduce the topic to a single in-graph producer |
| `NoBlockConsumer` (**not reachable here**) | one producer and no `block` consumer at all (no consumers, or only non-`block` ones) | nothing to credit, and nothing to refuse: a seed requires a `block` consumer, so this edge never reaches the bar |

The DERIVED partition never produces any of these: it co-locates a `block` topic's whole flow
regardless, because crossing a boundary costs a real hop whether or not the edge is creditable.
The bars exist for a HAND-WRITTEN `process_groups:` block.

**`cerulion graph levels` tells you before you run.** Its partition verdict NAMES the creditable
split edges rather than just saying the partition is spawner-consumable, so a credited split
and an ordinary co-located flow never render the same line: the answer to "will my hand-written
split work?" depends on N supervisor-minted credit words, and the verdict says so
(`render_levels_report` in `crates/cerulion_cli_engine/src/graph_cmd.rs`):

```
  partition: spawner-consumable (1 split `block` edge(s) creditable: /p/n1/out -> n2.inp (front -> back); judged on source metadata — `graph run` re-checks the built cdylibs and refuses on drift)
```

(one line as emitted by `render_levels_report`, two-space indented; wrapped here only by your pager.)

Note the caveat the line carries itself: `graph levels` judges on SOURCE metadata, while
`graph run` re-checks the built cdylibs and refuses on drift, so a stale `.so` can still turn
a green `levels` into a refused run.

A split edge whose `block` input sets `block_timeout_ms` reads `partition: INVALID` instead,
with the refusal `graph run` gives that edge before any worker spawns, and the verb exits
nonzero. Such an edge is not a credited split, so re-deriving over it warns of nothing replaced.

And if you hand-write a creditable split and then re-derive, you are told that it was REPLACED,
past tense, deliberately: the warn fires strictly AFTER `write_yaml_atomically` has committed the
new block (`warn_creditable_split_overwritten` in
`crates/cerulion_cli_engine/src/partition_emit.rs`, called from
`graph_partition` and from `run_auto_partition_preflight`, so
`graph run --auto-partition` reaches it too, not just the `graph partition` verb). It is a
notification that the file has already changed, not a prompt you can answer; the `.bak` the
write leaves behind is what you recover from.

### When the consumer dies: `--peer-loss continue`

Under `--peer-loss continue` a worker death leaves the survivors running degraded. On a
credited edge that is a specific hazard (the dead rank was the consumer whose `outstanding`
the producer is gating on), so the supervisor RELEASES that consumer's slot (its word only;
every other consumer of the topic keeps its own) and the producer resumes. The head is a `warn!`
(`CreditDeathWatch::report_deaths` in `crates/cerulion_cli_engine/src/graph_cmd.rs`) carrying, as structured fields:

```
group  node_id  topic  consumer_input  producer  reason  slot_released  dead_rank
deferred_producer_ranks  deferred_producer_groups  total_failures
```

with the message *"a cross-process `block` edge lost its CONSUMER: its credit slot is RELEASED …"*
and `reason="consumer_died"`.
`deferred_producer_groups` names the GROUPS, not the batch: it renders a real group name per
producer rank rather than a constant. A rank whose group cannot be resolved renders
`<rank N>` rather than being filtered away: an unknown rank is
reported loudly, because dropping it would under-report who is stuck.

Three further behaviours, all on the shared `FailureRegimeLatch`:

- **The report is flood-latched.** One loud head per regime; repeats are `debug!`
  (`RegimeDecision::Suppressed`); an open regime re-announces at each decade of the
  running total as a `warn!`, *"a cross-process `block` edge is STILL without its consumer"*,
  and `total_failures` is unconditional, never reset by recovery.
- **A producer named alive and then killed is RETRACTED.** If an earlier line reported a
  producer as deferred-but-not-known-dead and that producer later dies, a `warn!` says so
  (field `dead_producer_group`): *"RETRACTION: a producer this edge previously
  reported as deferred (not known dead) has now died"*. The earlier line stays in the log as
  written, and the retraction is the update to read alongside it.
- **Under free-run, the departure line names its dead groups** (`groups=`,
  `warn_free_run_departure`).

### Scope: what is armed and what is not

**The producer park is armed.** A producer deferred at a
cross-process `block` gate whose edge is backed by a MAPPED credit word parks on that word:
the live loop claims its bit via `ParkedEdgeGuard` and blocks on the word's `wake_seq`
(`crates/cerulion_core/src/graph/runtime.rs`, the credit arm of `monitor_wait_block`), and the
consumer's drain rings it. The block is BOUNDED by the park deadline, so a consumer that stops
draining costs latency, never a wedge. Two switches control it, independently of each other and
of the barrier's: `CERULION_CREDIT_WAKE=0` turns the plane off entirely (the watch list stays
empty, so predicate, routing and kernel block are all skipped), and on macOS
`CERULION_CREDIT_OS_SYNC=0` drops just the kernel-wake tier to the sleep-recheck fallback. Both
are documented under [Environment variables](#environment-variables).

So the supervisor's sweep clears a bit production really does set.
Note the qualifier that applies here: `BarrierShared::park_enter`
is a DIFFERENT function on the barrier's own word (`crates/cerulion_core/src/barrier.rs`), and the two
planes keep separate switches on purpose.

One limit on scope: a producer whose edge-local slot is at or beyond
`PARKED_MASK_BITS` (32) claims no bit and degrades to the slice cadence rather than parking on
the word: correct and bounded, simply without the wake-syscall win. Pinned by
`credit_test::a_slot_beyond_the_mask_claims_no_parked_bit` (the bit claim, read while parked),
`credit_block_iox2_test::prc_a_slot_beyond_the_parked_mask_degrades_to_the_slice_cadence`
(the degradation, against an in-mask control) and
`credit_block_iox2_test::prc_a_lockstep_barrier_rank_credit_blocked_at_depth_does_not_wedge`
(a lockstep rank holding a barrier participant AND blocked at depth still returns from the
park).

### Pinned by

| contract | test |
|---|---|
| the credit word's own semantics | `crates/cerulion_core/tests/credit_test.rs` |
| `block` over a real credited edge | `crates/cerulion_core/tests/credit_block_iox2_test.rs` |
| free-run construction | `crates/cerulion_core/tests/free_run_ctor_iox2_test.rs` |
| the death report over REAL processes: the loud head and its field set, the ABSENCE of a repeat, the retraction, the free-run `groups=` | `crates/cerulion_cli/tests/credit_death_e2e_test.rs` |
| the latch's DECADE re-announcement (`"STILL without its consumer"`) | `crates/cerulion_cli_engine/src/graph_cmd.rs` (in-crate tests) |

---

## Environment variables

### accountd Supabase Auth

When `cerulion-accountd` is configured with Supabase Auth, clients exchange a
verified Supabase access token at `POST /v1/auth/supabase/exchange`:

```json
{ "access_token": "<supabase-jwt>", "user_code": "<optional-device-user-code>" }
```

Without `user_code`, the response contains `session_token`, `refresh_token`,
`token_type: "Bearer"`, and `expires_in`. With `user_code`, a valid token
authorizes the pending device login and returns `{ "status": "authorized",
"user_id": "..." }`. Invalid or expired tokens return
`401 Unauthorized` without exposing claims.

Set these variables in the accountd process to enable the provider:

| Variable | Meaning |
|---|---|
| `CERULION_ACCOUNTD_SUPABASE_ISSUER` | Required issuer, typically `https://<ref>.supabase.co/auth/v1`; presence enables Supabase Auth. Surrounding whitespace is trimmed; an empty value is treated as unset. A derived JWKS URL inherits the issuer's scheme. |
| `CERULION_ACCOUNTD_SUPABASE_AUDIENCE` | Accepted JWT audience; defaults to `authenticated`. Surrounding whitespace is trimmed; an empty value is treated as unset. |
| `CERULION_ACCOUNTD_SUPABASE_JWKS_URL` | JWKS endpoint; defaults to `<issuer>/.well-known/jwks.json`. The URL must use `https://`; `http://` is allowed only for `localhost`, `127.0.0.0/8`, or `[::1]`. Surrounding whitespace is trimmed; an empty value is treated as unset. |
| `CERULION_ACCOUNTD_SUPABASE_JWT_SECRET` | Optional legacy HS256 secret. HS256 is unavailable when unset; surrounding whitespace is trimmed; an empty value is treated as unset; fetched JWKS keys never authorize HS256. |

Cached Supabase signing keys are re-validated against the JWKS endpoint at least
hourly of process uptime, so removed keys stop verifying after the cache maximum
age. Wall-clock steps do not affect key caching; they only affect token expiry.

Anonymous Supabase sign-ins (`is_anonymous: true`) are refused; only real
accounts can mint accountd sessions.

An unset issuer leaves Supabase unconfigured and the exchange endpoint refuses
loudly with the same provider-not-configured response as other optional
identity providers.

### Logging

| Variable | Meaning |
|---|---|
| `RUST_LOG` | Standard `tracing` filter, e.g. `RUST_LOG=cerulion=info,iceoryx2=warn`. The workspace's `.cargo/config.toml` sets a sane default. |
| `IOX2_LOG_LEVEL` | iceoryx2's own log filter. The workspace defaults this to `error` so the framework's chatter doesn't drown out user logs. |

With `RUST_LOG` unset the filter depends on the verb. Verbs that run and exit, and the two runtime verbs whose output is their result, `graph run` (with its worker processes and its recorder) and `bag play`, default to `warn`: a run prints one line saying it is running and how to stop it, any warning, and `recording written to <path>`; a verification prints its verdict. The other runtime verbs (`graph profile`, `node run`, `bag record`, `ros2 attach`, `viz`, `connect`, `login`, `flashback`) and the daemons default to `info` and print their lifecycle lines, such as worker spawn, trace ring and ready-file names, topic provisioning and daemon boot. The recorder daemon is the exception: `cerulion bagd` defaults to `warn` also when you run it by hand, while `bag record`, which records in its own process, keeps `info`. `RUST_LOG=info` prints those lines for `graph run`, `bag play` and `cerulion bagd` too. Lifecycle bookkeeping (startup sweeps, worker drains, exit hygiene and the recorder's clean-finalize accounting) is logged at `debug` under every verb. A release build of `cerulion` (which hosts the recorder, `cerulion bagd`) and of `cerulion-netd` compiles `debug` and `trace` out entirely (`tracing`'s `release_max_level_info`), so the demoted lines do not appear there at any `RUST_LOG`. Binaries built without cargo's `--release` keep them, and `RUST_LOG=debug` shows them there. That is cargo's flag for building `cerulion` itself; the `--release` flag of `cerulion graph run` and `cerulion node build` selects the node crate's profile instead.

### Node (cdylib) logs

A node compiled as a cdylib (the default for `cerulion graph run` / `cerulion node run`) statically links its own `tracing` dispatcher, separate from the host's. Macro-generated nodes and the `--raw-ffi` template install a cdylib-local `stderr` subscriber before constructing the node for the author's `tracing` events. Its filter comes from `RUST_LOG` **as captured in the graph's environment snapshot at build time**. Absent or empty `RUST_LOG` defaults to `info` for your node's own code and `warn` for the framework inside the cdylib (`info,cerulion_core=warn`). A filter that fails to parse is reported on stderr and falls back to `info`; only that fallback prints a line naming the filter (`node-side logs -> stderr (filter: info (fallback: RUST_LOG spec unparseable))`). A filter that parses, including `off`, and the default print no breadcrumb.

The host emits output discard and recovery diagnostics through its own subscriber. Host logs and node-side logs go to `stderr`; node-side events use their own filtering and formatting. Setting `RUST_LOG=off` in the graph environment silences node-side events. It does not silence host diagnostics if the host's filter admits them. Release builds compile out `debug` and `trace` node-side through `release_max_level_info`; build the node without `--release` to see those levels. The `debug-logging` feature does not lift that ceiling (see [Cargo features](#cargo-features)).

The framework's subscriber is installed **first**, at node init, before any of your node code runs, so it wins. Do **not** install your own global `tracing` default inside node code (e.g. `tracing_subscriber::fmt::init()` in `init()` panics on "global default already set", which fails the node load); use `RUST_LOG` to control output instead. A global default that genuinely pre-exists node init (e.g. installed by a link-time constructor) is respected; the framework's install is then a no-op.

### Live-loop tuning

Live-run tuning knobs read by `cerulion graph run` (and its multi-process
workers). All are optional; the defaults are the recommended production
shape. Values are matched exactly where noted; a malformed value never
silently changes behavior (it warns and falls back to the documented
default: loud over silent).

**When the live loop wakes.** Between data events the loop waits for the
soonest pending fire. A `period_ms` deadline still ahead is waited for
exactly, so a node whose park wakes on time fires on its own grid even after a
step or a wake ran late; a deadline less than 10 µs away waits 10 µs, which
costs at most one extra wake per fire. How promptly the park wakes is the
host's: on macOS the degraded park nap can wake later than the slack a busy
tick leaves in its period, and such a node can still fall behind its grid and
catch up with a double fire. A node that is due but cannot fire yet (a Data or Sync backlog, a
`period_ms` node past its deadline, a `throttle_ms` window, a `block` slot
waiting for its drain or its `block_timeout_ms` release) is read again at no
less than a 1 ms poll, so no node is polled faster than once a millisecond,
and with nothing pending the loop wakes every 250 ms for its liveliness sweep.
A data wake returns at once, whatever the wait.

| Variable | Meaning |
|---|---|
| `CERULION_MONITOR_WAIT` | Live-loop monitor-wait **park** override. `1` forces the park on, `0` disables it (exact match; any other non-empty value warns and uses the auto default). `0` is a real off on every host: an unset `CERULION_DOORBELL` follows the park, so the doorbell is off too. `CERULION_DOORBELL=1` turns the park back on only where a monitor-wait primitive exists, and then warns once at startup, naming both variables; on a host without one, `0` stands even then, and a warning says the doorbell was forced off because the park is off. With the park off, `graph run` and `node run` on Linux apply the automatic C-state cap (`CERULION_CPU_DMA_LOCK` below) to a latency-sensitive graph; add `--no-cpu-dma-lock` or `CERULION_CPU_DMA_LOCK=0` to let the CPU idle deep as well. **Auto default: ON for live runs** (`--time-source real`/`external`) and in every worker of a multi-process run, off for a single-process `--time-source virtual` run. On Linux x86_64 with WAITPKG, on Linux x86_64 with AMD MWAITX (an AMD CPU that reports `mwaitx` in `/proc/cpuinfo`; WAITPKG wins on a CPU with both) and on Linux aarch64 the park is a real shallow CPU monitor-wait (`UMWAIT`/`MWAITX`/`WFE`) that slices at 20 µs and **yields the core after every slice** (a monitor-wait-parked thread is RUNNING to the OS scheduler, so without the yield a co-located runnable process waited a scheduler tick, ~7 ms, whenever graph processes outnumber cores). On aarch64 the effective slice is the generic-timer event-stream period (base `WFE` has no timeout operand), so a same-core peer wakes within ~one period there (machine-specific, and on an Orin-class board it is around 130 µs; x86 `UMWAIT` and `MWAITX` honor the 20 µs slice); cross-core wake latency is unaffected. On targets **without** a CPU monitor-wait primitive (macOS, x86 with neither WAITPKG nor MWAITX, including a KVM guest on an AMD host, since KVM does not pass MWAITX through to its guests) the park runs in the **degraded sleep-recheck tier**; see below. The `--no-monitor-wait` flag beats this variable and `CERULION_DOORBELL` in both directions: it turns the park off on every host, the degraded tier included, and no environment value turns it back on. **Also read by `rmw_cerulion`'s event-driven `rmw_wait`** through the same classification; there unset means the measured platform default (a one-rung park on aarch64, off on x86), `1` forces the rmw park on, `0` off; see "ROS 2 rmw wait tuning" below. |
| `CERULION_DOORBELL` | Data-**doorbell** arm of the park: `1` forces it on (a producer's publish rings a shared-memory line that wakes the parked consumer instantly), `0` disables it (timer-only park). Exact match; near-misses warn and use the auto default, which **follows the park**: on for live runs while the park is on and the host can arm a doorbell, off whenever the park is off, so `CERULION_MONITOR_WAIT=0` turns it off as well. `CERULION_DOORBELL=1` turns the park back on only where a monitor-wait primitive exists: there an explicit `1` beside `CERULION_MONITOR_WAIT=0` turns the park on with the doorbell armed and warns once at startup, naming both variables. On Linux a parked consumer hears the ring through the CPU monitor-wait primitive where the CPU carries one, and otherwise kernel-blocks on the ring's wake word, a shared futex in the doorbell page; on macOS 14.4 and later it kernel-blocks on the ring's wake word (see `CERULION_DOORBELL_OS_SYNC` below). Where no wake word exists (macOS before 14.4, other targets) a ring is still made, but it is observed no sooner than the park's recheck poll already observes the listener, so the doorbell is **forced off** with a warning if you request it. It never implies the park on a target without a CPU monitor-wait primitive. **Native live loop only:** `rmw_cerulion` does NOT read this flag; its publishers always arm the topic doorbell (per publish, one atomic increment and one load in one cache line on Linux and two increments on macOS 14.4 and later; on both, a kernel wake syscall only while a consumer holds the page's parked claim, which on Linux also adds the second increment, and a claim a killed consumer leaves set means a later publish can pay a syscall with nobody there) and its `rmw_wait` park tier is governed by `CERULION_MONITOR_WAIT` alone. |
| `CERULION_CPU_DMA_LOCK` | CPU C-state cap override (Linux; needs root / `CAP_SYS_NICE` for `/dev/cpu_dma_latency`: a failed acquire warns and the run continues). `1` forces a hard C0 pin, `0` disables the cap (exact match; near-misses warn and use the auto decision). **Auto default:** a graph-derived exit-latency cap computed from the graph's tightest timing, and **skipped entirely while the monitor-wait park is active** (they are alternative shallow-idle mitigations). The `--no-cpu-dma-lock` flag disables the auto cap. No-op off Linux. |
| `CERULION_CPU_DMA_LOCK_US` | Explicit C-state exit-latency cap in µs (e.g. `=10`), used under the auto mode. A valid non-negative integer wins over the graph-derived cap (but **not** over `CERULION_CPU_DMA_LOCK=1`/`=0`); malformed/negative values warn and fall through to the graph-derived cap. |
| `CERULION_BARRIER_SPIN_US` | **Deprecated** with the `lockstep` opt-out it tunes (see [`CERULION_EXECUTION_MODE`](#multi-process-execution)); it is outside Semantic Versioning and may change or be removed in a 2.x minor release. Multi-process under the `CERULION_EXECUTION_MODE=lockstep` opt-out only (Unix); inert on a free-run run, which creates no barrier to wait on: the barrier-boundary **spin-then-block** budget in µs at each cross-process DAG-level boundary: the bounded spin runs before the blocking tier (the futex sleep on Linux; on macOS ≥ 14.4 the `os_sync_wait_on_address` kernel wake, with the chunked ~100 µs sleep-recheck as the fallback on older hosts / under `CERULION_BARRIER_OS_SYNC=0`; one knob, every tier). Default **20** on Linux and on macOS with the os_sync tier active (the kernel-wake knee); **150** on the macOS sleep-recheck fallback (covers its ~100 µs arrival skew). `0` is the kill switch; the bounded spin is skipped entirely: on Linux the hard-bounded 50-iteration read loop + futex block; on macOS straight to the blocking tier (no pre-block iteration loop exists on the macOS paths). Values above **100000** (100 ms) are clamped with a warning so a typo can never turn the bounded spin into a busy-spin; garbage warns and uses the default. |
| `CERULION_BARRIER_OS_SYNC` | **Deprecated** with the `lockstep` opt-out it tunes, as `CERULION_BARRIER_SPIN_US` is; it is outside Semantic Versioning and may change or be removed in a 2.x minor release. macOS only (no-op elsewhere), and, like the budget above, only under the `CERULION_EXECUTION_MODE=lockstep` opt-out: the barrier's kernel-wake tier (Apple `os_sync_wait_on_address` / `os_sync_wake_by_address_all`, macOS ≥ 14.4, resolved at runtime via `dlsym` so older hosts degrade cleanly instead of failing at launch). `0` disables it: barrier waits take the chunked ~100 µs sleep-recheck fallback (and the spin default above resolves to 150 µs), and the step-start park's barrier-arrival kernel wake (the wake word a parked context blocks on so a peer's arrival wakes it in µs) is disabled with it, restoring the polled ~100 µs cadence. `1`/unset = enabled (the default); anything else warns and stays enabled (exact match; loud over silent). |
| `CERULION_PARK_OS_SYNC` | macOS only (no-op elsewhere): the live-loop **park nap**'s kernel-wait tier. On a host with no CPU monitor-wait primitive the park is a bounded recheck nap, and on macOS ≥ 14.4 each nap is an `os_sync_wait_on_address` timed wait (roughly half `nanosleep`'s timer-coalescing overshoot). `0` disables that tier and restores the plain sleep-recheck nap; `1`/unset = enabled; any other value warns, naming this variable, and keeps it enabled. See `docs/deployment_tuning.md`. |
| `CERULION_DOORBELL_OS_SYNC` | macOS only (no-op elsewhere): the **data doorbell**'s kernel-wake tier, the data-plane sibling of the barrier, park-nap and credit os_sync switches in this table. On macOS 14.4 and later a producer's publish bumps a wake word in the topic's shared-memory doorbell page and wakes a consumer that is kernel-blocked on it, so a hop between processes, or between executor units of one process, wakes on the data instead of on the park's recheck timer. `0` turns the data-wake doorbell off on macOS: with no kernel block the ring buys nothing the recheck timer does not already give, so the doorbell does not arm at all and the park stays on its bounded sleep-recheck pacing. It differs from `CERULION_DOORBELL=0` only in reach, which is macOS alone. `1`/unset = enabled; anything else warns, naming this variable, and keeps it enabled. It speaks only for the doorbell: every os_sync switch in this table rides one backend and one unrecoverable-errno latch, and disabling one says nothing about the others. The wake word arms only where the doorbell itself is on, so `CERULION_DOORBELL=0` and `CERULION_MONITOR_WAIT=0` each turn it off as well. The block is carried by the first declared data-trigger or sync-input topic of a consumer that a publisher outside its executor unit can write (another process, or another unit of its process), the same line the Linux CPU monitor-wait primitive arms; a ring on any other topic is still observed at the next recheck, so a join that runs as a unit of its own is woken at once only by its first such input (see [Executor units](#executor-units)). **Who the doorbell serves:** any blocked consumer, including one in a graph nobody planned alongside the publisher. A graph publishes on a doorbell for EVERY topic it produces while the doorbell is on, because the readers a ring can reach are not knowable from the publishing graph; a graph opens a doorbell PAGE only when one of its own trigger topics admits a writer outside the executor unit that reads it. What a ring costs on a topic nobody blocks on is one atomic and one cached backend read per publish, with the kernel wake itself held behind the page's parked claim. An `rmw_cerulion` consumer that opened no page still blocks on its own listener descriptor and falls back to that wait, and a tool that reads a topic opens no doorbell and so has nothing to be woken on. An `rmw_cerulion` publisher arms its own bell whatever this decides, so an rmw to rmw hop on Linux still wakes on the ring. A consumer arms no block at all when every one of its trigger topics is written only by nodes of its own executor unit (a graph that runs as one unit, or a unit whose trigger topics are all produced inside it): every publish by such a node happens inside a step the waiting thread itself drives, so no ring can arrive while that thread is blocked. A topic another unit of the same process writes is armed like one another process writes, because each unit steps on its own thread. A topic listed in `multi_publisher_topics:` is armable even where the consumer's own unit publishes it, since the opt-in admits writers the graph does not own. See `docs/deployment_tuning.md`. |
| `CERULION_CREDIT_WAKE` | Multi-process only (Unix): the **producer-side credit park**. A producer deferred at a cross-process `block` gate blocks on that edge's shared credit word, and the consumer's drain wakes it; `0` turns that off, so the producer keeps the park's recheck cadence instead. Correct and bounded either way (the pre-fire gate is unchanged and re-derives on every pass), so the only thing `0` costs is wake latency. `1`/unset = enabled (the default); anything else warns and stays enabled (exact match; a typo must not silently disable a latency plane, because the result is correct output at collapsed latency, which nothing downstream can notice). Inert on any run that splits no `block` edge: the watch list is empty, so the whole plane costs one cached read. |
| `CERULION_CREDIT_OS_SYNC` | macOS only (no-op elsewhere): the **credit** word's kernel-wake tier, the credit-plane sibling of `CERULION_BARRIER_OS_SYNC` above. `0` disables it: a credit-blocked producer takes the chunked sleep-recheck fallback instead of the `os_sync` kernel block. `1`/unset = enabled; anything else warns and stays enabled. It controls credit waiting independently of `CERULION_BARRIER_OS_SYNC`: both words ride one backend and one unrecoverable-errno latch, but each switch speaks for its own plane, so disabling the barrier's macOS wake tier says nothing about the credit plane. `credit_os_sync_independence_test` drives both switches in both directions in subprocesses (the switches are process-cached, so one process can observe only one combination) and fails if the credit tier consults the barrier's switch. |
| `CERULION_FIRE_THREADS` | Within-level parallel-fire pool size. Read **once at graph build**. Default: `min(available_parallelism, widest DAG level width)`, at least 1. A positive integer is honored; `0` or garbage warns and auto-sizes. Thread count never changes **what** fires or its recorded order (the level structure fixes that), only how a wide level's independent fires are spread across cores. |
| `CERULION_PERIOD_PARK` | Live-loop **period-park**, opt-in. **Default (unset): off**; `1` turns it on; `0` or empty is off; any other value warns once and leaves it off. The monitor-wait park holds its core between steps (a `UMWAIT`/`WFE` parked thread is running to the OS). With the period-park on, a park that expects something (the next `period_ms` deadline, or a data arrival it predicts from the input's earlier arrivals) sleeps in the kernel in 100 µs naps until a measured lead before it, then parks for the window that remains, so a periodic graph gives its cores back between ticks. A ring on the first input topic written from outside the process ends a nap at once; a frame on any other input, and the wake of an `external` node's `Blocking` source, is read at the end of the nap it lands in, so up to about one nap later than with the park alone. It applies only where every wake the park waits for can end a nap: not to a multi-process lockstep rank (barrier), a process that produces on a cross-process `block` edge, or a graph with an external fd source, which keep the park as it is, and not on a host without a CPU monitor-wait primitive (macOS, x86 without WAITPKG), whose park already sleeps. It engages on Linux x86_64 with WAITPKG (`UMWAIT`) and on Linux aarch64 (`WFE`). On aarch64 its arrival prediction does not engage yet (on a Jetson Orin NX no data arrival was ever predicted), so there it waits for data in kernel naps alone: it gives cores back, and a fast round trip takes longer than with the park alone. Wherever `1` does not engage, the graph logs one warning, `period park requested but not engaged`, with `target_arch` and a `reason` field naming the first term that refuses it, in this order: no CPU monitor-wait primitive (`no_monitor_wait_primitive`), the park off (`park_off`), a lockstep rank (`barrier`), a producer on a cross-process `block` edge (`credit_edge`), an external fd source (`fd_source`), or an input written from outside with no doorbell wake word (`no_data_wake`); the park then runs as it does with the switch off. What fires and in what order is unchanged; only when the loop re-polls moves, and a step that follows a kernel wake can land later than one that follows a park. An engaged worker logs `live loop period park on` at start and `live loop period park telemetry` at exit. |
| `CERULION_LIVE_SPIN_US` | Live-loop **spin-then-block** budget in µs before the loop parks. **Default (unset): derived**. The loop spins only while a wake is imminent per the graph (a `period_ms` node due within one hop, or the last step just fired), and blocks immediately during predicted idle, so a quiescent graph still gives its core back. `0` disables the spin outright (always block immediately). A positive `N` is a fixed manual ceiling, **clamped to 100 000 (100 ms)** with a one-time warn: the spin is a pre-block latency optimization for an imminent wake, never a polling loop. Garbage warns and falls back to derived. Reach for it when you are measuring the last microseconds of wake latency on a pinned core; leave it alone otherwise. **Also read by `rmw_cerulion`'s event-driven `rmw_wait`** through the same parse and the same 100 ms ceiling, with ONE asymmetry: `unset` there means NO spin (the rmw wait has no graph to derive an imminent wake from, so its default is park-first), not a derived spin; see "ROS 2 rmw wait tuning" below. |
| `CERULION_OPEN_FILE_CHECK` | The open-file check of `graph run` and `graph profile`. Unset or `1` refuses a graph estimated to need more open files than the process may hold (40, plus 14 per output port and 22 per input port, against the soft limit after the raise and, on macOS and other non-Linux targets, against 1024), naming both limits and the fix; `0` logs the same text as a warning and starts the graph anyway. Exact match; any other non-empty value warns and keeps the refusal. See the open-file row of `docs/deployment_tuning.md`. |

### Sign-in environment variables

| Variable | Meaning |
|---|---|
| `CERULION_ACCOUNT_SERVICE` | Base URL of the account service `cerulion login` (and Cerulion Studio, which shares `~/.cerulion/auth.json`) signs in to. Default `https://app.cerulion.com`, the hosted issuer, so a CLI sign-in and a web sign-in are ONE identity and `account_id` is the web account's own id. Set it to run against another service, e.g. `http://127.0.0.1:8787` for a local `cerulion-accountd`. A trailing slash is trimmed; an empty/whitespace value falls back to the default. (Cerulion Studio applies one extra rule to the same variable: it refuses cleartext `http://` off the loopback literals, because its Team panel posts the session to that origin.) |

A service is only required to serve the sign-in surface (`POST /v1/auth/device/start`,
`/v1/auth/device/poll`, `/v1/auth/refresh`, `/v1/auth/revoke`, `GET /v1/me`). Device
**certificates** (`/v1/devices*`) are `cerulion-accountd`'s surface and the hosted default
does not issue them. Against such a service:

- `cerulion login` takes the account id from `/v1/me` and caches no
  `~/.cerulion/device.cert`. Only a **404** on the device surface reads as "certifies
  nothing": a registration that fails at the transport or with a status of its own (401,
  5xx) leaves the outcome unknown and **refuses the login**, rather than deleting a cert
  the service does issue and committing the switch with no certified key. A cert an
  earlier login cached is **cleared** (a rename to a hidden sibling, described
  below, not a delete), because it
  attests this machine's key under the account that issued it and device-binding
  resolution treats it as authoritative; keeping it would leave the desk bound to the
  previous account while `auth.json` names the new one. The clear happens only **after**
  `/v1/me` names the new account: a login that fails leaves the working cert alone. It
  covers every path a consumer reads: `~/.cerulion/device.cert` plus, when set,
  `CERULION_NETD_DEVICE_CERT` (or the `device.cert` sibling of `CERULION_NETD_DESK_KEY`),
  since `cerulion-netd` resolves the cert from its own environment. Both variables must be
  **absolute**: `cerulion-netd` resolves a relative path against ITS working directory, not
  the one `cerulion login` ran in, so the same value would name two different files and
  neither the clear nor the caching could know which one netd reads. A relative value is
  refused by name rather than resolved against the CLI's own directory.
  Both variables are checked on **every** login, including the ones that clear nothing (a
  re-login to the same account, an issuer that certifies nothing on a machine with no cert
  cached): a relative override is a property of the configuration, not of the branch a
  particular login takes.
  Every path is attempted
  even if one refuses, so no switch leaves some consumers cleared and others not; a cert
  that cannot be cleared fails the login, naming the paths that are still there, and the
  ones already cleared are PUT BACK: the clear is all-or-nothing, since a desk holding
  the netd copy but not its own reads two different answers about which account it is.
  "Cleared" is a **rename** to a hidden sibling of the same name
  (`.device.cert.superseded.<account>`), not a delete, and three properties follow
  from that. A cert this machine cannot READ (a mode, an ACL,
  a type that refuses `read`) is cleared like any other, because a rename never opens it.
  A symlink stays a SYMLINK, at the same target, when the clear is undone, never a
  regular file holding the bytes it resolved to, which would freeze one account's cert at
  the path and take it out of whatever rotates the target. And an interrupted login is
  recoverable: see below. A symlink pointing at nothing is an entry, not an absence, and
  is cleared too; otherwise its target reappearing would make the previous account's cert
  authoritative again. Cert writes take the same store lock, so a certifying login on
  another process cannot land inside the window between a clear and its rollback.
  The clear and the `auth.json` write are ONE commit, taken under the store lock, and
  the clear goes **first**: the two files are separately durable, so one interruption
  window has to exist, and a kill after publishing `auth.json` would leave the new
  account's tokens beside the OLD account's cert, which device-binding resolution reads
  as truth. A kill in that window is then **repaired by the next login**, which is what
  the account tag in the aside's name is for: the next `cerulion login` puts the aside
  back when the store still names the account it certifies (the interrupted login
  published nothing, so that sign-in is still the live one and it keeps its device
  binding), and drops it when the store names anyone else (the cert would bind this desk
  to an account it is not signed in to). A write that then fails puts the certs back, and
  if one cannot be put back the failure says so rather than claiming the previous sign-in
  survived intact.
  The put-back does not wait for a login: any command that RESOLVES the device binding
  runs it when the cert it needs is absent, so a login killed in that window is finished
  by the next command that needs the binding. The certs are also published one path at a
  time, so an interruption there leaves some consumers holding the cert and the rest
  holding nothing; a consumer holding NOTHING is cached to by the next certifying login
  (whether or not that login cleared anything there), and by any command that resolves
  the binding, which caches the cert it has just **verified** (it decoded, it attests
  this machine's device key, and `auth.json` names the account it binds it to) at every
  consumer with none. A cert that fails any of those checks is copied nowhere: spreading
  one on the strength of its bytes is how a previous account's cert would come back after
  a switch. The same holds in the other direction: when the CLI's own path is the one the
  killed login never reached, a binding only a `CERULION_NETD_*`-relocated cache holds is
  **adopted** from there, after the same two checks, rather than reported absent, and
  the propagation then fills the CLI's own path from it. A relocated cache naming another
  account is left where it is and the binding reads as absent, which is what
  `cerulion login` fixes; one that is present but not a regular file (including a
  symlink whose target no longer exists) is named, not reported as an absence
  somewhere else. The account is re-checked against the store
  under the store lock at the moment of the copy, so a `cerulion login` that switches
  accounts while another command is resolving wins: the copy is skipped rather than
  refilling the paths that login just cleared. A consumer holding something (of any kind, including a symlink something
  else rotates) is never rewritten. A cert path that is not a regular file (a named
  pipe, a socket, a device node) is refused by kind, naming what is there, rather than
  opened: reading one can block forever, and a command that hangs silently is worse than
  one that says what is wrong.
- `cerulion account devices list` / `revoke` use the hosted device routes through
  the shared client's pairing-protocol header. A custom issuer without device
  registration fails with a message naming this variable instead of a bare 404.
  `revoke` distinguishes the two 404 readings by asking
  `GET /v1/devices` whether the service registers devices at all; only a 404 (no surface)
  and a success (a surface this id is not on) are answers; a probe that fails, at the
  transport or with a status of its own (401, 5xx), makes the error say the outcome is
  **unknown** rather than reporting a missing device.

Against a service that **does** issue certificates, the same commit rule holds with the
new cert added to the end of it: the previous account's cert is cleared, `auth.json` is
published, and only then is the freshly issued cert cached, all inside ONE hold of the
store lock, so no window, and no interruption inside one, leaves a cert and an `auth.json`
naming different accounts. A store write that fails puts the previous cert back and caches
nothing, so the machine keeps exactly the sign-in it already had. Every path the new cert
is destined for is prepared BEFORE `auth.json` is published, and one that cannot take it
(an unwritable directory, a path that is not a file) **refuses the whole login** with
nothing published: a session published against a cert only SOME consumers hold would leave
`cerulion-netd` reading no binding at all under an account it is signed in to. The prepared
writes are then published one per consumer, and a failure part-way through leaves some
consumers on the new cert and the rest on nothing: the command **reports that as a failure**
naming the path, rather than printing `Signed in as …` for a desk whose consumers are not
all bound. The ones that succeeded **keep** the cert: every one of them names the account
just signed in, so nothing is misbound, and emptying them again would turn a partly bound
desk into an unbound one, including a path that held a perfectly good cert for this same
account before the login touched it. The message names which paths hold it; what is left
empty is filled by the next command that resolves the binding, or by the next
`cerulion login`. The session itself is published and stays (nothing on disk names another
account). `~/.cerulion/device.cert` is the CLI's OWN file: a
symlink there is REPLACED by the cert rather than written through, because following it
would write a secret wherever the link points. The one link left alone is one that already
resolves to **exactly this cert**, a same-account re-login, where the write would change
nothing but the entry's kind and would take the path out of whatever rotates the link's
target. The clear runs only when the account
actually **changes**: re-signing in to the same account rewrites `~/.cerulion/device.cert`
in place and leaves a `CERULION_NETD_*`-relocated copy of that same account's cert alone.
When it does run, the new cert is cached at every path it emptied as well as at
`~/.cerulion/device.cert`, so a `CERULION_NETD_*`-relocated cache holds the new account's
cert rather than nothing: `cerulion-netd` resolves that path itself, and an emptied one
would leave the desk with no device binding after a login that succeeded.

A local `cerulion-accountd` serves the sign-in API only: it advertises `{origin}/v1/auth/device`
as the RFC 8628 verification URI, but **no browser page is served there**: authorizing a
local device code means driving the daemon's own API (`POST /v1/auth/magic-link/start` with
the `user_code`, then the emailed `GET /v1/auth/magic-link/complete` link, or the
`/v1/auth/oauth/{provider}/start` flow). Front it with your own approval page, or sign in
against the hosted default, if you want a URL a user can open. It reads
`CERULION_ACCOUNTD_BIND` (default `127.0.0.1:8787`) and forms that URI under whichever
origin it is **listening** on: move it to another port and the verification URI moves with
it, and an ephemeral bind (`127.0.0.1:0`, where the
kernel picks the port) prints the port it actually got rather than `0`. A wildcard bind
(`0.0.0.0:PORT`, `[::]:PORT`) resolves
to the loopback of that family, since a wildcard is not an address a browser can open. Set
`CERULION_ACCOUNTD_VERIFICATION_BASE_URI` when it is reachable under some other origin (a
tunnel, a LAN address); reachability from elsewhere is the one thing the daemon cannot
infer from its own socket.

### macOS / no-primitive park behavior

On targets without a CPU monitor-wait primitive (macOS, x86 with neither WAITPKG
nor MWAITX),
the live-loop park is **on by default** and degrades to a **chunked ~100 µs
bounded sleep-recheck loop**: it can never busy-spin, and the condition is
rechecked roughly every 100 µs, so an event arriving mid-park waits for the next
recheck plus whatever the OS scheduler adds. It is on by default there
because, measured against the plain blocking wait, whose median wake latency
is unstable from run to run, the degraded
park holds a stable and lower one.

The tier is logged once at the first park (`DEGRADED sleep-recheck tier …`).
Opt out with `CERULION_MONITOR_WAIT=0` or `--no-monitor-wait`; both restore
the plain blocking wait.

**Graphs with `external`-policy ingress nodes** (fd / Blocking sources) park
like every other graph, on every tier: the park's recheck loop **polls each
external fd directly**
(level-triggered, non-blocking) alongside its listener and data-doorbell
checks, so fd readiness wakes a parked loop within one recheck slice. The
slice, and so the fd wake bound, is per tier: **20 µs** on the x86
WAITPKG and MWAITX tiers (`UMWAIT` and `MWAITX` honor the requested deadline); **one generic-timer
event-stream period** on the aarch64 `WFE` tier (base `WFE` has no timeout
operand, so the requested 20 µs is quantized up to the period, which is
machine-specific); **~100 µs** on the degraded
sleep-recheck tier.
Without that poll a park would never watch external fds at all and an
ingress node would wake only at the ≤250 ms park timeout, throttling a lidar
to a few Hz. Wake attribution is observable via the `wakes_external_fd` field in
the live-loop exit telemetry. Note the C-state cap table entry
above: the cap is skipped while the park is active, which includes
external-fd graphs on all tiers.

### ROS 2 rmw wait tuning

Read by `rmw_cerulion` (`RMW_IMPLEMENTATION=rmw_cerulion`) inside the ROS 2
process, per `rmw_wait` call. `rmw_wait` blocks on the attached
entities' existing iceoryx2 event listeners (plus one fd doorbell per wait
set, which the wait registers on its guard conditions) rather than sleep-polling, and on Linux it goes one
tier shallower: every rmw publisher arms its topic's shared-memory doorbell
at create, and a wait whose subscription topics have mapped doorbell pages
PARKS on them with the same CPU monitor-wait the native live loop uses
(`UMWAIT`/`MWAITX`/`WFE`; a bounded sleep-recheck where the CPU has no primitive), so
a publish wakes the waiter hardware-instantly. Whether that tier is ON is a
platform default set by measurement (see the `CERULION_MONITOR_WAIT` row
below): aarch64 parks the first rung of each call by default, x86 does
not: its `ppoll` kernel wait
measured faster at both 2 ms and 10 ms. Where it runs the park is bounded
and yields the core every recheck slice: 20 µs where `UMWAIT` or `MWAITX` honors the
deadline; on the aarch64 `WFE` tier (the park's platform-default home) one
generic-timer event-stream period per slice, which is machine-specific.
A wake then drains and probes only
the entities that fired (plus the rung topic), not the whole set.

On Linux aarch64 the wait also learns each subscribed topic's arrival
period: the period-learned park, built into every Linux aarch64 build of
`rmw_cerulion` and on by default there. Once a topic is regular (eight gaps
in a row between 200 µs and 100 ms, with a smoothed deviation of at most an
eighth of the smoothed period and at most 25 µs), a wait sleeps in the
kernel `ppoll` block until shortly before the next expected message, then
parks on that topic's doorbell through a window of at most 200 µs, so the
publish wakes the subscriber from the park rather than from the kernel. A
`WFE` slice can end up to one event-stream period after the window closes.
A message the wait finds already there when it starts counts as an
arrival too. Topics that are not regular and wait sets of more than 16
subscription topics keep the stock wait above, which on Linux aarch64 is
the one-rung park. `CERULION_MONITOR_WAIT=0` turns the period-learned park
off with the rest of the park tier, and a CPU without a monitor-wait
primitive never takes it. `CERULION_RMW_PERIOD_PARK=0` turns it off alone,
leaving the stock wait above as it is without the period-learned park. Other Linux targets carry it only in a build with the
`period-park` Cargo feature (see [Cargo features](#cargo-features)); on
x86_64 it parks in `UMWAIT` where the CPU has WAITPKG and in `MWAITX` where it
has MWAITX and no WAITPKG. On macOS and Android
the wait never takes it, with or without the feature.

There are two rmw-only knobs, the kill-switch and the period-learned park's
switch. Otherwise the wait reads the SAME `CERULION_LIVE_SPIN_US` and
`CERULION_MONITOR_WAIT` the native live loop reads (same parse, same ceiling,
the rows in "Live-loop tuning" above; their rmw-side meanings are restated
below). The block-timeout ladder (first
rung 200 µs, doubling after 50 consecutive empty timeouts up to the 20 ms
pump cap; any wake resets it) is internal constants, not knobs. On Linux the
first `rmw_wait` on a thread also sets that thread's kernel timer slack to
1 ns (`prctl(PR_SET_TIMERSLACK, 1)`), deliberately thread-wide (no narrower
scope exists), so the
ladder's 200 µs `ppoll` rung does not pay the default 50 µs slack on every
empty wake.

| Variable | Meaning |
|---|---|
| `CERULION_LIVE_SPIN_US` | The SAME knob as in "Live-loop tuning" above, read by `rmw_wait` through the same parse and the same 100 000 µs (100 ms) ceiling. The ONE asymmetry: **unset means the consumer's own default, and the rmw wait's default is PARK-FIRST, no spin** (it has no graph to derive wake-imminence from; the native loop's derived default spins only while a wake is provably imminent). A positive `N` arms the µs busy-probe in front of the FIRST kernel block of each `rmw_wait` call, at most twice per call: once on entry, and at most one recovery spin after a wake whose probe found nothing (consumed on first use, never re-armed); never after an empty timeout. The entry spin is also bounded ACROSS calls: it is armed only by a previous call that RETURNED READY, and a call that delivered nothing disarms it (however its blocks woke), so neither an idle executor nor a notification-without-readiness storm spins more than once per idle period, even at the 100 ms cap (the value that is safe on the native loop's imminence-gated spin). It yields between probes. `0` disables (what unset already means here); malformed warns once and stays park-first. The measured basis for the park-first default: spin off is best-or-equal in every posture (stock 30 µs, C1 cap 19, C0 pin 17; 64 B ping-pong p50), while spin on put roughly half the processes into a per-lifetime ~123 µs same-core scheduling mode in the stock and C0 postures (never under a C1 cap). Ignored entirely under `CERULION_RMW_EVENT_WAIT=off`. |
| `CERULION_MONITOR_WAIT` | The SAME flag as in "Live-loop tuning" above, resolved by `rmw_wait` through the same classification, applied to a PLATFORM default that is measured, not chosen: **unset ⇒ the platform default: park ON for the first rung of each call on aarch64 (`WFE`), OFF on x86**; `1` ⇒ force the park on (on x86 the bounded one-rung shape, the experiment hatch); `0` ⇒ off (the wait blocks in `ppoll` on the entities' fds; still event-driven, µs wakes), and the period-learned park is off with it; any other non-empty value warns once and keeps the default. The basis (64 B rmw ping-pong p50): x86-64 2 ms park-on 30.1 vs **off 27.7**, 10 ms park-on 58.8 vs **off 19.8**; aarch64 (Jetson), park held through every block, 2 ms park-on **74.8** vs off 127.1, 10 ms park-on **84.3** vs off 135.7; that shape held one core per idle subscriber, so the aarch64 default parks only the first rung of each call. The park, where it runs, is bounded and yields the core every recheck slice: 20 µs where `UMWAIT` or `MWAITX` honors the deadline, one generic-timer event-stream period (machine-specific, around 130 µs on an Orin-class board) on the aarch64 `WFE` tier that is the park's default home (a parked thread looks busy to the scheduler, so an unbounded park can starve a thread sharing its core). Elsewhere no ring wakes this wait's park, so the flag changes nothing there. rmw publishers open the topic bell unowned and never unlink it (a ROS topic may carry two publishers, so a dying one must not pull the page from under the survivor; a re-created publisher joins the same page), and a page replaced by an owned creator is re-mapped automatically on the first frame that arrives without a ring. Residual: one 64-byte page per topic can outlive every publisher on the machine until the next creator. Ignored under `CERULION_RMW_EVENT_WAIT=off`. |
| `CERULION_RMW_EVENT_WAIT` | The rmw-only kill-switch. `off` restores the polling wait loop **verbatim**: probe, `sleep(100 µs)`, probe: **no fd block, no park, AND no spin** (`CERULION_LIVE_SPIN_US` is ignored, and the once-only `info!` says so). Everything else (the ready probe, the zero-timeout arm, the 20 ms publisher-event pump cadence) is identical. `on`/unset/empty = event-driven (the default); any other value warns once and stays ON (exact match, no case forgiveness). Independently of this switch, a wait set whose listener drain FAILS mid-call degrades itself to the same sleep pacing for the rest of that call (loud once, counted in `degraded_waits`) and retries the event path on the next call. |
| `CERULION_RMW_PERIOD_PARK` | The period-learned park's switch (the paragraph above), read through the same exact-match parse as `CERULION_MONITOR_WAIT`. **Unset: on in every build that carries it** (every Linux aarch64 build, and a build with the `period-park` Cargo feature elsewhere). `0`: off; the stock wait above stays as it is without the period-learned park (on Linux aarch64, the one-rung park, unless `CERULION_MONITOR_WAIT` says otherwise). `1`: on, the same as unset; where the park cannot run (a build that does not carry it, macOS or Android, or a CPU without a monitor-wait primitive) it warns once and the wait keeps its stock wait. Any other non-empty value warns once and keeps the default. Unlike the other variables of this section, it is read once per wait set, when the wait set is created, not per `rmw_wait` call: set it before the ROS 2 process starts, and a change made later applies only to wait sets created after it. `CERULION_MONITOR_WAIT=0` and `CERULION_RMW_EVENT_WAIT=off` turn it off whatever this says. |

### ROS 2 rmw slice ceilings

How big an SHM slot a bridged VARIABLE-layout topic reserves under
`rmw_cerulion` (`RMW_IMPLEMENTATION=rmw_cerulion`). Fixed-layout types are not
in play; the rmw sizes those exactly (wire header + fixed section). For
variable types the ceiling comes from the same five-tier per-type table
(16 KiB / 256 KiB / 4 MiB / 16 MiB / 128 MiB) that sizes graph-declared
outputs of the same schemas (one judgement, applied to both planes), with the
128 MiB catch-all for types the table does not list. A bridged topic has no
graph YAML to write `max_slice_len:` in, so the per-topic escape hatch is an
environment variable:

| Variable | Meaning |
|---|---|
| `CERULION_RMW_SLICE_CEILING` | Comma-separated `<pkg/Type>:<bytes>` list overriding the per-type slice ceiling for bridged variable topics, e.g. `sensor_msgs/Image:33554432,my_pkg/Big:268435456`. An override wins OUTRIGHT over the table (it can widen or narrow; the operator's explicit word is adopted verbatim). Type names must be EXACTLY `pkg/Type`, two non-empty components: never `pkg::Type` (`:` is the name/bytes separator) and never the rosidl `pkg/msg/Type` (the `msg` segment is not part of the wire name; that entry is skipped with a did-you-mean hint). Any other name shape is skipped loudly rather than stored: a stored name that can never match a bridge topic would be a silently-inert override. Each entry is trimmed of surrounding whitespace (a space after the list comma is fine); a name still carrying whitespace after that trim is skipped loudly. Bytes must be an unsigned integer in `[40, 4294967295]`: the 40-byte wire-header floor below, `WireHeader::total_size`'s `u32` above. A malformed entry is SKIPPED with a loud warn naming it (never a silent zero, never a crash), and the well-formed entries around it still apply; duplicate entries for one type warn and the LAST wins. **The rmw path honors this variable**: `rmw_cerulion` reads it ONCE per process, at the first publisher creation (so a malformed entry warns once per process, never once per publisher, and a value changed after that first creation is not re-read), and resolves every bridged VARIABLE topic's ceiling override-first, then the per-type table, then the 128 MiB catch-all; the resolved value really is the created iceoryx2 slot bound, so an over-ceiling publish fails its SHM loan loudly (`RMW_RET_ERROR`) instead of reserving a blanket slot. An entry naming a FIXED-layout bridged type is IGNORED with a warn at publisher creation: fixed types are always sized exactly at wire header + fixed section, and a narrower slot would refuse every publish. |

### Networking and identity

Read by `graph run`, `node run`, `ros2 attach` and the topic verbs. See
`docs/networking.md` for the model these knobs sit in.

| Variable | Meaning |
|---|---|
| `CERULION_NETWORK` | The network kill-switch. It covers Cerulion service traffic: robots, relays, hosted Cerulion services and usage telemetry (the CLI's, and that of a `cerulion-vizd` started under it). It does not cover signing in to your account, which you ask for yourself: on a machine that never signed in, an account verb at a terminal starts the login gate's sign-in, and `cerulion login`, `logout` and `account` reach the account service under it, as they do without it. `off` runs LOCAL-ONLY: no gateway process or zenoh session, and no other Cerulion daemon can expose that run's topics, schemas or run metadata to another machine. Local observers and recording still work. A loud notice says what the switch covers. The run and query entry points match `off` after trimming, ASCII case-insensitively; an empty or whitespace-only value is treated as unset, and any other non-empty value fails CLOSED: a loud notice names it and the run or query goes LOCAL-ONLY too. Read by `graph run`, `node run`, `ros2 attach`, `topic list`, `topic echo`, `topic hz`, `topic info`, `topic pub`, `topic snapshot`, and `schema info`; on `topic list` it skips the whole remote query, the same scope `--local` selects, and on `topic pub` it skips the remote type lookup and the LAN offer through `cerulion-netd`. `--local` and the legacy `--network off` run flags enforce the same producer policy through every daemon and are the same switch (`--network` accepts only `off`), and `--local` on `topic list` (also spelled `--no-network`), `topic echo`, `topic hz` and `topic info` selects the same scope by flag; no flag enables networking over an engaged kill-switch. `cerulion connect` and the `cerulion-remoted` daemon honor the switch too: when it is engaged, each warns and exits before starting its network transport. They differ from the run and query entry points only in how they parse the value. `cerulion connect` engages the switch on the exact value `off`; any other non-empty value warns and it still connects. `cerulion-remoted` trims and lowercases the value, so `off` with surrounding whitespace or capitals engages the switch and `on` is accepted explicitly; any other non-empty value warns and its network stays on. `cerulion viz --robot` refuses under the switch, with the run and query parse, before it spawns or contacts `cerulion-vizd`. `--robot` on `topic pub`, `topic snapshot` and `service call` is refused under the switch (exit 2) before it spawns `cerulion-connectd`, and `cerulion-connectd act`, the helper it runs, refuses too (also under its own `--network off`) before it binds an endpoint, so nothing reaches the robot. The CLI reads the value with the run and query parse, as `cerulion viz --robot` does, so `OFF` or an unrecognized value refuses `--robot` too; `cerulion-connectd act` reads it as `cerulion connect` does: the exact value `off` engages the switch, and any other non-empty value warns and the call goes ahead. `cerulion rcp` is refused the same way (exit 2, also under its own `--network`), and `cerulion-connectd rcp` refuses before it binds an endpoint, with the `cerulion connect` parse. `graph live` and `graph fires` ask robots in every form, so they are refused under the switch with the run and query parse, and under `CERULION_NETD_NETWORK=off`, with or without `--robot` or `--connect` (exit 1), before they open `cerulion-netd` or a zenoh session of their own. Every one of these refusals comes BEFORE the login gate, so on a machine that never signed in a refused verb neither asks for a sign-in nor contacts the account service, and it comes before the verb's other argument checks: `rcp` and `--robot` on `topic pub`, `topic snapshot` and `service call` (exit 2), and `viz --robot`, `graph live` and `graph fires` (exit 1), print the refusal a signed-in machine prints, and `connect`, under `--network off` or `CERULION_NETWORK=off`, prints its own warning and exits 0 without resolving the robot or starting its helper. `viz --robot` with no TOPIC is answered with its usage error first. No other verb is refused under the switch: account verbs still meet the login gate as without it, and local verbs run without signing in. The switch does not keep every other verb off the network: a local `cerulion viz` starts `cerulion-vizd` and `cerulion-netd`, whose network planes read only `CERULION_VIZD_NETWORK` and `CERULION_NETD_NETWORK`; `ros2 attach` still runs its DDS discovery on `--iface`; a recording asks a running `cerulion-netd` for schemas; and `node build` runs cargo, which can fetch crates. While the switch is engaged, or the verb runs with `--network off` (or `--local` on `graph run` and `node run`), the CLI sends no usage event and shows no telemetry notice. |
| `CERULION_GATEWAY_PORT` | The port the network gateway listens on, instead of the well-known **7683** (which bind-probes upward on conflict). Set it when 7683 is taken by something else on the robot, or to run two gateways on one box. |
| `CERULION_ROBOT_IDENTITY` | The robot's announced network identity: the name that shows up in `cerulion topic list`'s `ROBOTS` section, in the mDNS `_cerulion._tcp` record, and as the first chunk of every announce key. Default: this machine's hostname (`.local` stripped). Set it on a stock-image fleet where every machine boots with the same hostname, or when the hostname is not the name your operators use. Resolved identically by the gateway and the remote-plane daemon, so the LAN and WAN planes can never advertise two different names. |
| `CERULION_LAN_ACCESS` | Who may demand this machine's topics over the LAN, read by `cerulion-netd` and the `graph run` gateway. `open` removes the paired-only posture gate, leaving each demand to the configured inner authorizer (which can still deny it); `paired` refuses every LAN topic demand, catalog and schema query with a reason naming the posture, and re-injects no frame a LAN peer publishes into an ingress topic. A paired desk with observe access (`CAP_OBSERVE`) can still read this machine's topics through the paired remote plane (`cerulion-remoted` beside `cerulion-netd`), whose `cerulion/wire/2` protocol carries data from the robot to the desk only: it has no path for a desk to write a topic or send teleop commands. A paired desk with the teleoperate capability (`CAP_TELEOP`) and at least the operator role can publish a message on a topic of this machine or call one of its services through that plane's ops protocol instead (the `topic-publish` and `service-call` verbs, `cerulion topic pub --robot`, `cerulion service call --robot`); that path does not consult this posture and is refused while this machine's e-stop is engaged. Under `paired`, unauthenticated LAN frames cannot enter this machine's ingress topics. A graph with declared `ingress:` may instead pull the allowed stream of an authenticated same-account or explicitly paired producer. That pull does not authorize arbitrary `topic-publish` or `service-call` requests. (A machine that subscribes to topics from a robot still receives that robot's frames; `paired` governs who may read or write this machine's topics over the LAN.) Under `paired` an Android embedded app's topics are not reachable over the LAN at all, and a paired desk reads them only through the remote plane the app hosts with its `remote` runtime key, which refuses `topic-publish` and `service-call`. Unset, empty or whitespace-only selects `paired` on every platform. Open LAN access requires an explicit `open` selection. Values match after trimming, ASCII case-insensitively; any other value warns and fails CLOSED to `paired`. A non-Unicode value also warns and fails closed to `paired`. Choose the posture at startup with this variable; an Android app sets its posture with the `lan_access` runtime key. Opening access after a paired start does not replay topic announcements withheld while paired; an Android app started with open access announces its registered topics when its start completes. |
| `CERULION_MULTICAST_SCOUTING` | `on` (trimmed, ASCII case-insensitive) turns zenoh multicast scouting back on: periodic scout packets to UDP `224.0.0.224:7446`. Default off. The explicit open LAN compatibility path finds peers through the `_cerulion._tcp` mDNS browse, peer cache and hostname rung. Paired robots use authenticated account or saved pairing discovery instead. Set it on a network where mDNS does not cross but multicast does, on every machine that should find or be found that way: a session with it off neither sends nor answers scouts. `off` or empty keeps the default; any other value keeps it off and logs a warning. Read by `cerulion-netd` and `cerulion-vizd` at daemon start, by `graph run` for a permissive gateway process it spawns itself, and by the `topic list` discovery session. A running daemon picks a change up only when it restarts, and a permissive `graph run` whose egress rides a running `cerulion-netd` gets that daemon's value. |
| `CERULION_PEERS` | Comma-separated `host[:port]` list feeding the discovery ladder's hostname rung, the scripted / CI escape hatch for a robot mDNS and multicast cannot reach. The same list can live in `~/.cerulion/config.toml` under `peers`. Prefer `--connect tcp/<host>:7683` for a one-off. |
| `CERULION_TOKEN` | Non-interactive bearer token (such as a service-account token `cer_sa_...`) for CI and automation. Trimmed of surrounding whitespace; empty or whitespace-only counts as unset. When set, the CLI passes the login gate and authenticates account-service requests directly using this token over HTTPS (or loopback HTTP for local testing), skips session refresh, device-certificate renewal, and usage telemetry writes, and writes nothing to `auth.json` or `~/.cerulion`. Treat it as a secret. |
| `CERULION_HOME` | The Cerulion config directory, used verbatim instead of `~/.cerulion` (`auth.json`, the machine key `identity/device.key` and its legacy name `desk.key`, `device.cert`, `robots.toml`, `peers.json`, `config.toml`, `epochs/`, `runs/`, `ros2/`). Empty counts as unset. The isolation knob for a test rig, local machine keys, or a second identity on one machine. |
| `CERULION_DEVICE_CERT_RENEW_WINDOW_S` | How long before the cached device certificate expires it is renewed, in whole seconds (60 to 2592000). Unset: half the certificate's lifetime, 3.5 days for the hosted issuer's 7-day certificate. The same device key is registered again (`POST /v1/devices/challenge` + `POST /v1/devices`) and the cached copies are replaced when the certificate is that close to expiry: by a command that uses the account session with a session that is valid or refreshable, by the automatic account step of remote robot discovery (`topic list`, for example), which waits at most 2 s for it once per process, and by the robot's revocation sync. Local commands never renew it. A machine on which such a command succeeds in renewing at least once in any 3.5 days keeps a valid certificate. It never creates a key. A failure is one warning while the cached certificate stays in use, and the next attempt waits an hour. A value out of range is named in a warning and the default applies. |
| `DDS_BRIDGE_CONFIG` | Path to the bridge mapping file a `cerulion ros2 attach` graph's `dds_bridge` node loads. `ros2 attach` sets it absolute when it runs the graph for you; a hand-written `graph run` of an attach graph inherits whatever your shell exported, so export it there. |

### ROS 2 on Cerulion transport

Read by `cerulion ros2 run` / `ros2 launch` and by `graph run` for a graph's
`ros2:` entries; every path stages the identical child environment.

| Variable | Meaning |
|---|---|
| `CERULION_LIB_DIR` | The directory holding `librmw_cerulion.so` and `libcerulion_heaphook.so`, overriding the default distro-aware lookup (under `ROS_DISTRO=humble`, `/usr/lib/cerulion/rmw/humble/` from the `cerulion-rmw-humble` package unless a Humble-built library sits beside `cerulion`, with `libcerulion_heaphook.so` still beside `cerulion`; on Jazzy and other distros, both beside `cerulion`). It is prepended to the child's `LD_LIBRARY_PATH`; a minimal ament prefix linking it is staged under `~/.cerulion/ros2/` (or used as-is when the directory is already an install's `lib/`) and prepended to `AMENT_PREFIX_PATH`. A missing library is exit 69 with the remediation (naming `cerulion-rmw-humble` on Humble), never a silent fall-through to the Jazzy library or stock rmw. Set but empty is a loud error. |
| `CERULION_ROS2_PRELOAD` | Preload control for the ROS 2 child. **Unset (the default): auto-inject**. When `libcerulion_heaphook.so` exists in `CERULION_LIB_DIR` (when set) or beside the `cerulion` binary (where the main Linux package installs it) it is prepended to the child's `LD_PRELOAD`, with one `info` line naming the injected path. The hook (Linux + glibc + libstdc++ only) interposes the `malloc` family and exports a versioned handshake the rmw uses to fill an unbounded message field directly into a loan slot; while no borrow window is armed it forwards to the real allocator. With the hook active, the rmw offers `borrow_loaned_message` for types carrying at least one FORGEABLE sequence, an unbounded, non-`bool`, default-less primitive sequence (`Image.data`, `PointCloud2.data`, `LaserScan.ranges`; bounded, `bool[]`, and default-valued sequences are excluded and such members always copy), and arms a window over each borrow's slot tail: an adopted fill publishes zero-copy, every escape is copied loudly, and without the hook (or on any handshake skew) the copy path is exactly what runs. **`off` / `none`**: no preload injection at all, the kill switch. **Any other value**: that `.so` is an ADDITION that STACKS `.bashrc`-style, so the child's `LD_PRELOAD` becomes `<your .so>:<hook, when present>:<ambient LD_PRELOAD>` (yours first, so first-wins is yours; the hook kept; the ambient kept); the auto-inject `info` line reports the FULL composed list. A missing path is exit 69, an empty value a loud error. It never silently drops. |
| `CERULION_RMW_DELIVERY_LOG` | Directory for this process's delivery log. Excludes `CERULION_RMW_REPLAY`. |
| `CERULION_RMW_REPLAY` | Delivery log file to replay in a private shared-memory namespace. |
| `CERULION_RMW_ANCHOR_EVERY` | Positive capture interval in seconds. Defaults to 10 when a state hook is registered; capture waits for a quiescent executor boundary. |
| `CERULION_RMW_RESUME_AT` | ROS seconds or `anchor:N` (zero-based) in the selected replay log. Unset for full replay. |
| `CERULION_RMW_RESUME_PREROLL` | Pre-roll in seconds for a ROS time target without a usable anchor. Defaults to 15. |
| `CERULION_RMW_ADOPT_TAKE` | Read by `rmw_cerulion` in the ROS 2 CHILD: `1` arms adopt-take for every subscription whose type is forgeable: a plain take serves the shared-memory bytes IN PLACE and the application's own `free()` of each sequence releases the sample. `0`/unset disarms; any other value warns once and disarms. A `cerulion`-staged ROS 2 child never has it set: `cerulion ros2 run|launch --adopt-take` REFUSES (exit 69, because the `ros2` CLI closes the inherited descriptor the hook rides), and setting this variable yourself on those verbs is refused too (exit 2) rather than honoured as a request nothing validated. Set it on a node you launch DIRECTLY, with the hook preloaded. Armed but with the hook inactive in the process, adopt-take stays OFF with one warn, never a silent copy behind a flag that promised adoption. |
| `CERULION_RMW_ADOPT_TAKE_BUDGET` | Read by `rmw_cerulion` in the ROS 2 CHILD: a positive integer capping how many samples ONE subscription may hold adopted at once (each adopted take holds its sample until the application frees the forged pointers). Unset uses the built-in borrow budget; a value that is not a positive integer (or not valid UTF-8) warns and uses the default (once per subscription that reads it, not once per process: creates are rare and each is its own report). Raising it past the topic's provisioned borrow capacity does not raise that capacity, and a take beyond it is a REFUSAL, not a copy: `rmw_take` returns success with `taken = false`, the frame stays queued (nothing is consumed and nothing is delivered), and the refusal is counted and reported. It self-heals (freeing any one adopted message lets the next take succeed), so a caller that holds messages faster than it frees them sees empty takes rather than degraded ones. |
| `CERULION_HEAPHOOK_DEBUG` | When truthy (set, non-empty, not `0`), `libcerulion_heaphook.so` writes a one-line load breadcrumb to stderr naming its ABI version and whether it won `malloc` resolution (**cerulion heap hook loaded: abi vN won_malloc=1**). Diagnostic only: a stock ROS 2 process installs no `tracing` subscriber, so this raw line is how you confirm the preloaded hook actually loaded. The load breadcrumb is off by default; a real allocator loss always warns, including with debug disabled. |

The winner check follows the loaded `malloc` definition. A non-PIE Python
interpreter, including Python 3.8 on Ubuntu 20.04 and Python 3.12 in ROS 2 Jazzy,
can expose an executable import stub. That stub does not disable the hook when
its calls reach the hook's allocator.
The handshake stays active, so eligible fields can still fill a borrow slot.
If an earlier preloaded or linked allocator supplies `malloc`, the hook reports
the loss and unbounded borrowing falls back to copying. Put the hook first if
you want it to own those allocations.

### Recording

Read by the recorder (`cerulion bagd`), including the one `graph run --record`
spawns for you. `graph run --record` builds the recorder's command line
itself, so on that path these variables are the only way to reach the settings
below; that is why they exist.

| Variable | Meaning |
|---|---|
| `CERULION_RECORD_DISCOVERY` | `off` disables live-topic discovery for any recorder in that environment. The rule is whether the topic set is **open or chosen**: discovery is ON for `graph run --record` and `cerulion bag record --run`, whose topics are inferred from a run, and for `cerulion bag record --all`, which asks for everything. It is OFF whenever you chose the topics yourself (`bag record` with positional topics or `--regex`). It is on for `--run` because a run's DECLARED outputs need not be what it actually puts on the wire: a bridge graph can declare a handful of topics while many more bridge routes stream, and a bag claiming to describe a run while omitting most of it is the defect discovery exists to close. Reach for `off` when you want a strictly declaration-shaped bag, or when discovery's extra taps are competing for subscriber slots on a busy machine. |
| `CERULION_RECORD_DISCOVERY_SETTLE_MS` | How long the recorder holds bag creation open for late-appearing topics, in ms. This is a CAP: the hold is released as soon as 500 ms have passed with nothing new discovered and the recorder's first look at the live topics is in, so a graph whose topic set is already complete pays about that 500 ms and not the cap. Default **2000**. `0` disables the hold. Discovery continues after the file opens. A new topic records only from attachment. The equivalent flag is `cerulion bagd --discovery-settle-ms`. |
| `CERULION_RECORD_SCHEMA_DEMAND_MS` | The budget, in ms, for resolving a recorded channel's schema over the network when the local corpus does not name it (default **4000**). Each topic gets its own budget, so one that appears late in a recording is still looked up; its frames wait in memory until the answer arrives or the budget ends. `0` disables the networked rungs. It matters most on a `ros2 attach` robot, where the bridged routes are exactly the channels a local schema store may not know. Flag equivalent: `cerulion bagd --schema-demand-timeout-ms`. |

Live discovery, `--all` and `--regex` never record a network mirror. The recorder
decides once where each of those topics comes from:

- **A local publisher:** a network mirror cannot take over the topic while the
  recording runs, even if the publisher stops. Another local publisher can.
- **The run's own network input:** it is recorded, also after it restarts. If
  another publisher joins it or takes its place, the recording of that topic ends and
  `cerulion bag info` reports it as a gap.
- **A network mirror:** the topic is excluded for the rest of the recording, even
  if a local publisher takes the name later. A warning names it. To record it,
  start a new recording.

Frames that arrive but cannot be proven to be local or the run's own are not
recorded. They count as `frames_lost`.

If a new channel needs a different definition of a type already in the file,
the recorder keeps the earlier definition. It records the new channel's name,
wire hash and frames without linking the hash to an incompatible definition.
The bag keeps matching workspace definitions verbatim, including their
comments. It keeps a workspace override when a recorded type needs it. The
viewer refuses overrides of built-in names, so a message that depends on
one can have a valid bag definition and still fail the replay check. A
matching name alone cannot link a new wire hash to a workspace YAML definition.

One more recording switch is read by the RUN (each process that writes scheduler
trace records), not by the recorder: `CERULION_READ_LOG_FOLD=off` stops runs of
identical read-log records being folded into one counted record, so the bag stamps
trace format 5 instead of 6 and stays readable by an older binary. It changes the
bag's shape only; a `bag play --resim --verify` verdict is the same either way.
Unset, or any other value, leaves folding on. See `docs/read_log_forensics.md`.

### Flashback (the always-on capture window)

Every serving `graph run` holds a rolling window so `cerulion flashback` can
capture the recent past. These size that window and its retention. All are
read ONCE at graph start; turning one up mid-run does nothing, restart the
graph. See `docs/flashback.md`.

For a saved Flashback, `cerulion bag info` reports
[channel coverage](flashback.md#what-a-capture-covers) separately from the
first observable frames on late taps.

For free-run captures with several workers that need a mid-run start,
`anchor.resimmable_reason` reports each worker's first step and checkpoint
coverage. Missing state is `PARTIAL RECONSTRUCTED` only when the capture
proves all affected inputs and outputs, otherwise `PARTIAL UNVERIFIED`.
The checkpoint reader refuses conflicting worker assignments. It checks
local indices against the trace when the bag maps state rings to workers.
Even complete checkpoints do not enable multi-worker resume.

Even without `--record`, the capture's `__cerulion/capture_recorder_health.json`
reports per-topic wire sequence gaps observed since the recorder attached.
Window retention cuts do not count as gaps.

| Variable | Meaning |
|---|---|
| `CERULION_FLASHBACK` | The kill switch: `off` disables the whole capture plane for the run, with a loud line saying so. Read once; nothing re-reads it. (`graph run --no-rings` is the separate, orthogonal switch for the scheduler-trace rings.) |
| `CERULION_FLASHBACK_ON_<TRIGGER>` | Per-trigger arming, `on` / `off`. The triggers are `WORKER_DEATH`, `PANIC_DISABLE`, `RUN_VANISHED`, `ESTOP`, `DECLARED`, `STALL`, `RATE` (all default **on**) and `SILENT` (default **off**). An unrecognized value keeps the row's default and prints what you typed; it never guesses a direction. |
| `CERULION_FLASHBACK_STALL_EXCLUDE_TOPICS` | Comma-separated exact topic names that cannot start an automatic `STALL` capture. Use for topics that publish only on request. Default: empty. Wildcards are ignored with a warning. The listed topics remain eligible for other triggers and can still be recorded in captures. |
| `CERULION_FLASHBACK_DIR` | Where captures land. Default `recordings/flashbacks/`, resolved relative to the directory the graph was run from: a workspace-relative path, like `graphs/` and `nodes/`. |
| `CERULION_FLASHBACK_WINDOW_MS` | How far BACK the window reaches, in ms. Default **30 000**. Not an arbitrary round number: it is the 15 s forward window plus the 15 s anchor cadence, because a capture covering `[T−15s, T+15s]` needs a checkpoint at or before its own start to be re-runnable. Shortening it below that produces captures anchored *after* the thing that went wrong. |
| `CERULION_FLASHBACK_WINDOW_MAX_MB` | The hard BYTE ceiling on the rolling frame window, in MiB: the backstop the time span cannot provide (30 s of a small robot and 30 s of four 4K cameras are not the same number of bytes). **Default: derived from the memory this process may actually use**, that figure divided by 16, floored at 320 MiB and ceilinged at 8 GiB. "May actually use" is the tighter of the machine's own total and the cgroup ceiling binding the process (every cgroup from the process's own up to the mount point, and `memory.high` as well as `memory.max` on cgroup v2), so a container sizes its window from its own share rather than from the host it happens to run on; a machine whose memory cannot be read lands on the 320 MiB floor. An explicit value WINS over the derivation (you know something the machine's RAM does not) and it drags the anchor ceiling with it. Set it when the derived window is bigger than you want to stand, or when you want more window than a share of this machine would buy. Past the ceiling it is the only way up. |
| `CERULION_FLASHBACK_ANCHOR_MAX_MB` | The byte ceiling on retained state ANCHORS, in MiB. Default: the RESOLVED window above, so raising the window raises this with it and the plane stays one priced cost rather than two that drift apart. |
| `CERULION_FLASHBACK_CADENCE_MS` | The anchor cadence, in ms of logical time. Default **15 000**. The one real lever on the plane's standing CPU cost (the duty is roughly `smear / cadence`), which is why it is reachable at all. |
| `CERULION_FLASHBACK_MAX_STATE_MB` | The arm-time ceiling on a node's captured state, in MiB. The default is DERIVED (the largest footprint whose projected first-tick smear still fits the stall budget, ≈ 673 MiB at the default values), so it moves if that budget or the measured rate does. Raise it for a big-state robot whose duty cycle genuinely has room for the longer smear; you will almost always have to raise `CERULION_FLASHBACK_STATE_RING_MB` with it. It does not apply to an executor unit that shares its process with other units: such a unit captures on its own thread and makes no copy of its process. |
| `CERULION_FLASHBACK_STATE_RING_MB` | Per-rank state-ring size, in MiB (default **64**). Every executor unit is its own rank, so a process split into N units reserves N rings. The ring must hold the anchors a capture's pre-window needs (`window / cadence + 1` of them), so a big-state robot legitimately needs more and a tiny one is paying for space it can never fill. In a unit that shares its process with other units, the free part of the ring also bounds the state one anchor writes from the unit's own thread. On Linux a run checks that its state rings fit in the free space of `/dev/shm`, beside its scheduler-trace rings when it provisions them, before it creates them: a multi-process run checks every rank's ring together, and a run whose rings do not fit takes no checkpoints and logs a warning naming this knob. The check reads the free space at launch and reserves nothing, so another process that fills `/dev/shm` later can still exhaust it. |
| `CERULION_FLASHBACK_TRACE_MAX_MB` | Byte ceiling on retained scheduler TRACE, in MiB (default **64**). Past it the oldest records go, and a capture that loses its own resume boundary reports itself NOT resimmable rather than shipping a trace that begins mid-step. A capture whose `handoff.trace` names this ceiling is telling you to raise it. |
| `CERULION_FLASHBACK_TAP_BUDGET_MB` | Per-topic budget for the standing window tap, in MiB (default **64**). On window-only Flashback runs (without `--record` or `--no-rings`), also sets the create-only iceoryx2 service buffer ceiling for graph-owned single-writer topics (budget divided by slot size, bounded to 16..=1024 slots; external topics use a create-only floor of 64 slots, while non-Flashback runs stay at 16). Neither floor raises the open requirement against pre-existing services. A property of the machine, not of Cerulion: a desk with 128 GB can afford a deeper standing tap than a Jetson. |
| `CERULION_FLASHBACK_EXCLUDE_TOPICS` | Comma-separated canonical topic names the window does NOT hold, each either exact or a trailing-`*` prefix (`/cam/*`). The lever for buying window SECONDS back on a robot whose state is big: trimming camera topics buys them directly, and it is the axis that still works once the duration knobs are spent. **It governs the WINDOW, never a recording**: `cerulion bag record` and `graph run --record` still record every topic they were asked to. |
| `CERULION_FLASHBACK_MAX_MB` | Total disk retention across all captures, in MiB. Default **2048**. Oldest captures rotate away when the cap is reached; `cerulion flashback --pin` exempts one. |
| `CERULION_FLASHBACK_MAX_CAPTURES` | How many captures are kept (default **20**): the second cap, because a byte budget cannot bound inode churn or keep a listing readable. |
| `CERULION_FLASHBACK_MAX_PER_HOUR` | Rolling-hour cap on captures taken (default **20**). The number every rate-cap refusal quotes; two of the budget are reserved for manual captures. |

Automatic captures have a fixed [60-second cooldown per cause](flashback.md#captures-the-runtime-takes-on-its-own).
If the cooldown prevents a new stall from starting a capture, the recorder
retries once at expiry unless the monitor has cleared that stall. A stall
that joins an open capture gets no separate retry. A continuous stall does
not repeat.

### Desk daemons

`cerulion-netd` (the shared network/mirror daemon) and `cerulion-vizd` (the
visualization daemon) are spawned for you on first use and configured entirely
from the environment; the only flags are `--help` (both) and `--version`/`-V`
(`cerulion-netd` only; prints `cerulion-netd <version>` and exits). Set these
before the first command that spawns one; a daemon already running keeps its
boot-time configuration.

`cerulion-vizd` answers one more request on its control socket, `sample`, for
a controller that wants to see what an attached topic is saying without a second
subscription. The socket speaks one JSON request line and one JSON reply line:
`{"id":1,"method":"sample","topic":"/imu","n":5}` returns
`{"id":1,"ok":true,"topic":"/imu","rows":[{"seq":7,"ts_ns":1700000000000000000,"size":56,"fields":{"x":1.5},"summary":"geometry_msgs/Vector3: x=1.5"}]}`:
the newest `n` messages of the topic, oldest first. `n` is 1 to 20 (default 5;
a larger number is clamped to 20 and `0` is refused). `fields` is the decoded
message as `{field: value}`, or `null` when the daemon holds no schema for the
frame, the frame is larger than 16 KiB (an image or a point cloud keeps `seq`,
`ts_ns` and `size` only), or it did not decode; `summary` is a one line label, or
the reason `fields` is `null`. An array of more than 16 elements, or one cut
short by the 512 value limit, is
`{"len":N,"head":[the values kept]}`, and NaN and the infinities are the strings `"NaN"`,
`"inf"` and `"-inf"`. One decoded frame emits at most 512 values; past that the
remaining fields are replaced by one `"..."` entry. A byte array (`uint8[]` and
`int8[]`) is shown as unsigned values from 0 to 255. The `summary` shows a number
to three significant figures, in scientific notation outside 1e-4 up to 1e3. The
daemon keeps frames for a topic only while it is being
sampled: the first `sample` of a topic starts a ring and returns the frames that
arrive after it (so it is usually empty), and the ring is dropped five seconds
after the last `sample` that named the topic, so poll a few times a second. At most
eight topics are sampled at once. `sample` reads frames the daemon already drains
and opens no subscription of its own, so a topic that is not attached is refused
with an error; `cerulion viz TOPIC` attaches it. The protocol version in the
connect banner is unchanged, and a daemon without the verb answers it with the
structured unknown-method error.

`cerulion-vizd` also answers `activity`, which shows how the nodes of a run
hosted on a robot are firing (a run whose `run.json` carries
`telemetry.fires`, such as an Android app's embedded graph). No message content
is read. `{"id":1,"method":"activity","robot":"temi","run_id":"0x5d1c00000000000000000000000f9e02","after":5119}`
returns `{"id":1,"ok":true,"activity":{...}}`. `robot` is one robot name as the
run's `runs` row gives it (no `/`, `*`, `$`, `?` or `#`, and not an `account:`
route) and `run_id` is the run id as that row gives it (`0x` and 32 lowercase
hex digits); anything else is refused with an error. A LOCAL-ONLY daemon
(`CERULION_VIZD_NETWORK=off`) refuses every `activity` with an error and asks
no robot, even when `cerulion-netd` has its network on. The first `activity` for a
run starts a follower that asks the robot for the run's fires four times a
second, through `cerulion-netd` (protocol 12 or newer) on a connection of its
own, and answers `starting`, so ask a few times a second. Each `activity` keeps
the follower until three seconds after it; the robot records fires only while it
is asked, and stops five seconds after the follower's last poll. At most four
runs are followed at once: a fifth is answered `degraded` until one of the four
goes three seconds without an `activity`.

The answer carries `state`: `starting`, `live` (with `armed_since_ms_ago`, how
long ago the robot began recording), `silent` (the robot did not answer),
`unknown_run` (ask `runs` again), `not_served` (the run records no fires),
`refused` (the robot refused this desk), `unusable` (the robot's answer cannot be
read) and `degraded` (netd could not ask, or four runs are already followed);
the last three carry a `reason`. Pass the answer's `next` as the next `after`: `next` is the
last fire sequence the answer accounts for, and `fires` (newest first, at most
256), `lost` and `skipped` together account for every sequence after `after` up
to `next` (from the start of the follow when `after` is older or left out).
`lost` counts fires the robot dropped before the follower read them; `skipped`
counts fires the follower read that this answer leaves out, past the newest 256
or older than the 2048 it keeps per run (a robot loss that old is counted there
too). A fire is `{"seq","node","cause","flags","ms_ago","dur_ns","wrote"}`:
`node` is an index into the run's `topology.nodes`, `cause` is `1` period, `3`
data, `4` sync, `5` external or `0` unknown, `flags` has bit `1` panicked, `2`
tick error, `4` writes not observed, `8` more than 64 outputs, `16` a duration
past 4.29 s (`dur_ns` is capped) and `32` more than one input could have
triggered the tick, and bit `k` of `wrote` means the node's output `k`
wrote a frame in that tick. `nodes` has one row per node with a fire or inside a
tick: `fires`, `panics`, `errors`, `dur_p50_ns` and `dur_max_ns` over the last
`window_ms` (5000, or less once the run fired more in that span than the 2048
fires kept; a follow younger than that holds fires only since its first poll),
and `last_ms_ago`, `last_cause`, `last_wrote` and `last_flags` of its newest fire.
`in_tick` lists `{"node","ms"}` for each node inside a tick and for how long.
Every age is on this machine's clock, so the robot's clock needs no sync. The
connect banner's protocol version is unchanged, and a daemon without the verb
answers it with the structured unknown-method error.

### Model control protocol

The visualization daemon accepts `load_model` with `id`, an absolute local
`urdf_path`, an already-attached `topic`, a single-segment `model_id`, and ordered
`motor_joints`. This queues preparation without filesystem work on the control
thread. `model_status` takes only `id` and returns the latest operation or null. A
failed preflight releases route alias ownership; failure after SDK installation
starts retains it until a fresh worker and recording store are created.
Both return `{id, ok: true, model: ...}` on successful request handling; inspect
`model.phase` separately to distinguish admission from installed statics. Errors
retain the existing `{id, ok: false, error: ...}` envelope.

Models occupy `models/<model_id>` and bind only to the chosen LowState route.
No root pose or sensor transform is inferred. Auto layout adds a separate model
pane; existing explicit layouts remain unchanged. A `set_blueprint` view whose
origin is the installed model root counts as grounded, so neither the automatic
pane nor an explicit layout naming it draws an ungrounded origin warning. A
custom model-only explicit layout is not yet supported by topic-based grounding.

Detaching the model input before installation cancels the operation. Unrelated
topics and their network demands remain removable if the render worker fails.
Once installation starts, the model route cannot be detached or replaced in that worker. Recovery after
partial installation requires restarting `cerulion-vizd` and discarding the partial
recording in Studio and any external recording endpoint. Viewer reconnect alone
does not reset the worker; daemon restart alone cannot erase retained viewer data.
Status exposes errors and joint/static submission counters; none is proof of GPU rendering or live
spatial alignment. The first binding supports 1..12 measured movable joints,
with every movable joint named exactly once in motor-array order.

`cerulion-wsd` is the standing local workspace-engine daemon for proprietary
Studio clients. It serves workspace, graph and node inspection (workspace schema
NAMES only; there is no schema inspection verb) plus surgical node/graph edits,
the three create verbs and a streaming node build over
versioned NDJSON on a private Unix socket. Run, profile and schema
inspection are not part of protocol 1. Every connection is
greeted with `{"hello":"cerulion-wsd","protocol":1}`; a client that reads a
`protocol` it does not know must disconnect. Requests with a field this version
does not know are refused (`bad_request`), never silently ignored. Error codes:
`bad_request`, `unknown_verb`, `workspace_not_found`, `not_found` (graph/node
type/schema), `invalid_request` (the engine refused; the CLI's own message),
`version_conflict`, `engine_error`; the graph edit verbs below add
`schema_mismatch` and `would_break`. `cerulion-wsd --help` documents the flags
and environment; the daemon logs to stderr under `RUST_LOG` (default `info`).

The create and build verbs of protocol 1, besides the ones above. Adding them
did not change the protocol version: a daemon that lacks one answers
`unknown_verb`, and every older request and response is unchanged.

| Request | Result |
|---|---|
| `{"id":1,"verb":"graph.create","root":R,"name":"main","prefix":"bot"}` | `{"version":"<sha256>"}` of the new `graphs/main.yaml`. `prefix` is optional, as `graph create -n`. |
| `{"id":1,"verb":"node.create","root":R,"spec":{"node_type":"camera","outputs":[{"schema":"sensor_msgs::Image","name":"image"}],"policy":{"kind":"period","period_ms":50}}}` | `{"version":"<sha256>"}` of the new `nodes/camera/src/lib.rs`. `spec` takes the flags of `node create` as data: `inputs` (`-i`), `trigger_input` (`-T`), `outputs` (`-o`), `policy` (`--policy`, the `kind` vocabulary of `node.info`) and `raw_ffi`; every field but `node_type` is optional. The CLI's own defaulting and refusals apply, so a node with no input and no `policy` is `invalid_request`. |
| `{"id":1,"verb":"schema.create","root":R,"spec":{"name":"lidar_scan"}}` | `{"version":"<sha256>"}` of the new `schemas/lidar_scan.yaml`. The name takes ASCII letters, digits, `_` and `-`, and must not read as a number or a boolean once PascalCased (`123`, `true`); any other is `bad_request`. |
| `{"id":1,"verb":"node.build","root":R,"node_type":"camera","release":false}` | A stream, below. `release` is optional. |

Every request carries a numeric `id`, which the reply echoes. A successful
reply is `{"id":1,"ok":true,"result":{...}}` and the Result column above is that
`result` object, so a create answers `{"id":1,"ok":true,"result":{"version":"<sha256>"}}`;
a refusal is `{"id":1,"ok":false,"error":{"code":...,"message":...}}`. Creating a graph,
node type or schema that already exists is `invalid_request`. The create verbs
take the same exclusive workspace lock as every other mutation. The `version`
of a created graph can be sent as `expect_version` to `graph.stage_node`,
`graph.wire`, `graph.unwire` or `graph.unstage`, and that of a created node
type to `node.modify`; protocol 1 has no verb that edits a
schema, so a schema's `version` is a fingerprint of the file only.

`node.build` answers with one line per event, each carrying the request `id`:
zero or more `{"id":1,"event":"diagnostic","file":"nodes/camera/src/lib.rs","line":9,"col":18,"end_line":9,"end_col":24,"level":"error","message":"mismatched types","code":"E0308","rendered":"..."}`
lines while cargo compiles, then one `{"id":1,"event":"done","ok":false}`. `ok`
is whether cargo succeeded. A diagnostic is one compiler message (`level` is
rustc's: `error`, `warning`, `note`); `line` and `col` are 1-based, `file` is
relative to the workspace root for the workspace's own crates, and `file`,
`line`, `col`, `end_line`, `end_col` and `code` are `null` when the message has
no location (a linker failure) or no code. `rendered` is rustc's own text for
the message. The "aborting due to" and "N warnings emitted" summaries are not
sent. Cargo output that is not a compiler message (a resolver error, a missing
toolchain) arrives as one `error` diagnostic with `null` positions, and a
node's optional-system-dependency notice as a `note`, both before `done`.
A compiler message over 1 MiB is not sent; one `warning` diagnostic with `null`
positions says it was left out, and `cerulion node build` shows the full text.
A `node.build` refused before cargo starts (`bad_request`, `workspace_not_found`,
`not_found` for an unknown node type) is the ordinary one-line error response
with no `done`, so a client reads lines for its `id` until one has `error` or
`"event":"done"`. The build runs the engine function behind `cerulion node build <type>` and
holds the workspace lock only to open the workspace, not while cargo runs. A client that closes its end of the connection cancels the build in
progress (cargo and every compiler it started are killed), so keep the
connection open until `done`; no other verb treats a closed write side that way.
Requests sent behind a running `node.build` on the same connection are held and
answered once the build is done; each is held to the usual line limit, and
queueing more than 8 MiB in all cancels the build.

| Variable | Meaning |
|---|---|
| `CERULION_NETD_SOCK` / `CERULION_VIZD_SOCK` | Absolute control-socket path, instead of the default `$XDG_RUNTIME_DIR/cerulion/<netd\|vizd>.sock`, then `~/.cerulion/…`, then `/tmp/cerulion-<euid>/…` (per user; two users on one machine never share a socket directory). For running a second, non-default instance. All three daemons apply the same directory rule. A sticky, world-writable directory (mode `1777`) owned by root or by you is accepted as is (`/tmp` itself, or a `1777` directory of your own): the sticky bit stops every *other* user unlinking your socket, and the one user it does not stop, the directory's own owner, is then root or you (a daemon running as root must also not re-mode the machine's `/tmp` from `1777` to `1755`). A directory of yours that no other user can write into is used as is: nothing is changed and nothing is logged: the `0700` directories the ladder creates, or a `~/.cerulion` another Cerulion command created under a `umask 0022`; one created under Ubuntu's default `umask 0002` is `0775` and is tightened once, with the warn, the first time a daemon uses it. The directory must be readable by you as well as searchable: it is judged and, if need be, tightened through one open descriptor (so a symlink swapped in between the check and the change cannot redirect it), and that open needs the read bit; a search-only `0300` directory of yours is refused with "could not be inspected: Permission denied" (no ladder rung has that shape; only an explicitly configured path can). Otherwise a directory of yours that other users could write into (group or world write bit) is tightened automatically: the write bits are stripped, sticky and setgid bits kept, and one `warn!` line says so; a directory of yours whose bits could **not** be stripped (a filesystem with a fixed mode, such as a CIFS home mounted `dir_mode=0777`) is refused with the reason, as is one that is neither yours nor a root-owned `1777` share. Another user's `1777` share is refused too, not accepted the way `/tmp` is: the sticky bit does not bind that directory's own owner, so its owner can unlink your socket and bind an impostor at the same path. A missing directory is created `0700`. |
| `CERULION_WSD_SOCKET` | Absolute control-socket path for `cerulion-wsd`; defaults to `$XDG_RUNTIME_DIR/cerulion/wsd.sock`, then `~/.cerulion/wsd.sock`, then `/tmp/cerulion-<euid>/wsd.sock`; the same ladder and directory rule as the row above. |
| `CERULION_WSD_HARD_EXIT_MS` | Deadline for `cerulion-wsd`'s graceful shutdown before in-flight requests are aborted, in ms (default **5000**): a request blocked on a workspace lock must never turn SIGTERM into a zombie holding the socket. |
| `CERULION_NETD_NETWORK` / `CERULION_VIZD_NETWORK` | `off` forces a strictly LOCAL-ONLY daemon: no zenoh session ever, and a remote demand surfaces a plain "not network-configured" answer instead of hanging. Only the exact value `off` engages it; any other non-empty value warns and the network stays on. Any `CERULION_VIZD_NETWORK` value that is not blank also stops the telemetry of the `cerulion-vizd` it starts with. Mirrors `CERULION_NETWORK=off` but scoped to the daemon, so it never surprises a `graph run` sharing the machine. The commands that reach the network through the daemon honor it too: with `CERULION_NETD_NETWORK=off`, `topic list`, `topic echo`, `topic hz`, `topic info` and `schema info` stay LOCAL-ONLY, opening no discovery session of their own; with either variable at `off`, `cerulion viz --robot` refuses before contacting the daemon; with `CERULION_NETD_NETWORK=off`, `graph live` and `graph fires` refuse (exit 1) before the login gate, with or without `--connect`. |
| `CERULION_NETD_CONNECT` / `CERULION_VIZD_CONNECT` | Optional zenoh LAN settings; account and paired access discovers its authenticated route without them. Comma/whitespace-separated zenoh locators to dial (`tcp/192.168.123.99:7683`). Each is where the corresponding verb's `--connect` is threaded when that command STARTS its daemon: `cerulion viz --connect` into the vizd one, a demanding consumer's `--connect` into the netd one. |
| `CERULION_NETD_LISTEN` / `CERULION_VIZD_LISTEN` | Optional zenoh LAN listeners; authenticated serving starts on the first live export without them. Comma/whitespace-separated zenoh locators to bind (`tcp/0.0.0.0:7447`). The `--listen` counterpart of the row above, threaded the same way. |
| `CERULION_NETD_TLS_ROOT_CA` | Absolute path of the PEM certificate(s) the peer of a `quic/` or `tls/` connect locator must chain to (graph `tls.root_ca`). Such a connect locator needs it, and it is refused when no connect locator is `quic/` or `tls/`. |
| `CERULION_NETD_TLS_CERTIFICATE` | Absolute path of the PEM certificate a `quic/` or `tls/` listen locator presents (graph `tls.certificate`). It must not be marked `CA:TRUE`. |
| `CERULION_NETD_TLS_PRIVATE_KEY` | Absolute path of the PEM private key for `CERULION_NETD_TLS_CERTIFICATE` (graph `tls.private_key`). A `quic/` or `tls/` listen locator needs both, and both are refused when no listen locator is `quic/` or `tls/`. `cerulion-netd` applies the graph-load carrier rules to these variables and to `CERULION_NETD_CONNECT` / `CERULION_NETD_LISTEN` at start-up, and refuses to start, naming the variable, on a setting that cannot work. |
| `CERULION_NETD_IDLE_GRACE_MS` | How long a consumer-less `cerulion-netd` waits before self-exiting, in ms (default **30 000**). |
| `CERULION_NETD_HARD_EXIT_MS` | Deadline for graceful shutdown before the daemon hard-exits, in ms (default **5000**). A wedged teardown must never leave a zombie holding the control socket. A network-enabled daemon in a WAN build, whether or not it is serving, adds `CERULION_REMOTED_HARD_EXIT_MS` (default 30000) plus 500 ms and `CERULION_NETD_EPOCH_SYNC_STOP_GRACE_S` (default 35) to this deadline. |
| `CERULION_NETD_BIN` | Path to the `cerulion-netd` binary, when it is not beside the `cerulion` executable. If you point this at a wrapper script, the wrapper must `exec` the daemon rather than run it as a child; the readiness wait watches the process it spawned, and a non-`exec` wrapper exits as soon as it has forked, which reads as "the daemon died". |

WSD graph and node reads include a `version` field containing the lowercase
SHA-256 digest of the exact bytes of `graphs/<graph>.yaml` or
`nodes/<node_type>/src/lib.rs`. The `graph.stage_node`, `graph.wire`, `graph.unwire`,
`graph.unstage` and `node.modify` requests may include `expect_version`. When supplied, the daemon compares it
under the shared workspace-scoped exclusive lock at
`<root>/.cerulion/workspace.lock` and returns `version_conflict` without writing
if the file changed. Successful mutations return the new file-byte version.
A staged node's `outputs:` are its DECLARED ports (name and schema, read from
`nodes/<type>/src/lib.rs`), exactly as `cerulion node stage` writes them; only
the input bindings are supplied by the client.

Three more edit verbs take the same `root`, `graph` and optional
`expect_version`, and answer with the new `raw` YAML and file `version`:

| Verb | Request fields | Effect |
|---|---|---|
| `graph.wire` | `from: {node, port}`, `to: {node, port}` | Adds one `inputs:` entry to the consuming node, `source: <node>/<port>` (the output's absolute `topic:` when it has one). |
| `graph.unwire` | `from: {node, port}`, `to: {node, port}` | Deletes the matching `inputs:` entry; the `inputs:` key goes with its last entry. |
| `graph.unstage` | `node` (a node id), optional `force` (default `false`) | Deletes the node's entry. |

`node` and `port` name a node id of the graph and a port on it. These verbs
edit the file in place: every line outside the added or removed entry keeps its
bytes, so comments, key order, quoting and the `network:` block survive, and the
prior bytes are copied to `<graph>.yaml.bak`. A layout that cannot be edited in
place (a flow-style `nodes:` or `inputs:` entry) is refused with the file
untouched. Besides the codes above, they refuse with:

- `schema_mismatch`: the output and the input name different schemas, by the
  same rule as `graph validate`. `error.data` is `{"expected": <input schema>,
  "found": <output schema>}`. When either side declares no schema name, the wire
  is accepted and `graph.validate` is the check that follows.
- `would_break`: `graph.unstage` of a node whose outputs feed other nodes.
  `error.data` is `{"wires": [{"from": {node, port}, "to": {node, port}}]}` and
  nothing is written. With `"force": true` the node and those inputs are
  removed together, and the response lists them under `removed_wires`.
- `invalid_request`: anything else the engine refuses, such as an unknown node
  or port, an input that is already wired (unwire it first), no such wire, or
  an edit that would leave the graph invalid (the last node cannot be removed).

Loops, levelization and the trigger wiring a node type requires are not
judged by these verbs (for example, unwiring a node's only trigger input
succeeds); `graph.validate` checks references, schemas and trigger wiring, and
`graph.levels` reports the levelization and rejects trigger cycles. A node named
in `process_groups` or `level_assignments` cannot be unstaged here: the edit is
refused as `invalid_request` and the file is untouched. An input that reads a
topic other nodes also publish (`multi_publisher_topics`) does not depend on
the node being unstaged. `error.data` is present only on these two
refusals. The verbs are additive: the protocol version stays 1, and a daemon
without them answers `unknown_verb`.

Every engine writer of a workspace file holds that same lock across its
check-and-write: `cerulion node create`, `cerulion node delete`, `cerulion node modify`, `node stage`,
`graph create`, `graph partition`, `graph run`'s auto-partition persist,
`ros2 attach`'s consent batch, `ros2 migrate --write`'s write batch,
`schema create/delete`, and every WSD mutation.
So cooperating daemon and CLI mutations serialize **on Unix**. The lock is a
kernel `flock(2)`: a second process waits (and logs one `warn!` naming the lock
file). On a non-Unix build every one of these writers gets a declared-weaker
no-op guard that locks nothing, so they do not serialize there at all. A READ never
creates the lock file; the first MUTATION creates `.cerulion/` and, when the
workspace already has a `.gitignore` without it, appends `.cerulion/` to it;
a workspace with no `.gitignore` gets none. **`ros2 migrate --write` is the one
exception to that append**: it takes a variant of the lock that writes no
tracked file, because a rolled-back migration promises a pristine tree. The lock
is per-directory, so two writers serialize only when they resolve to the same
root; `ros2 migrate`'s `--workspace` is a colcon workspace, which is not
necessarily your Cerulion one. Clients should still send
`expect_version` for read-modify-write operations and re-read after
`version_conflict`.

`graph.validate` runs the engine's full `graph validate`. Its network-ingress
gate needs each consuming node's library, which the daemon reads in a CHILD
process (`cerulion-wsd --inspect-node <lib>`, in its own process group, killed
after 30 s, each pipe capped at 1 MiB, the info document being the whole of the
child's stdout; the child routes load-time chatter to stderr first): a library
that aborts, hangs or floods on load fails the `network ingress` check with the
reason named; anything it spawns that stays in the child's process group dies
with it (a descendant that leaves the group with `setsid()` does not, and is
one of the holders the verdict below names), and the check fails only if the
child's stdout has still not closed 500 ms after the child is reaped. The verdict says exactly that and names the possibilities
without asserting one: the pipe may still be held (by a process outside the
group, or by one the kill could not end in time), or the reader thread was not
scheduled. The child's own copy of the document descriptor is close-on-exec, so
anything the library `exec`s cannot hold that channel; a constructor that
`fork()`s WITHOUT exec'ing (`daemon(3)`) still can, and is one of the holders
the verdict names. A stderr still open, or a stderr the child wrote to at all,
is logged and never fatal; a stderr that FLOODS past the same 1 MiB cap is a
load-time defect and does fail the check.
If the child exits non-zero having said nothing on stderr, whatever it wrote to
stdout is quoted instead, labelled as stdout. The daemon keeps serving
throughout. (`cerulion graph validate` in a terminal still loads libraries in
its own one-shot process.)

### Visualization and video

| Variable | Meaning |
|---|---|
| `CERULION_RERUN_URL` | Makes `cerulion-vizd` a CLIENT of an external Rerun gRPC endpoint instead of hosting its own proxy. **Daemon-side**, read once when the daemon starts; it is inert against an already-running daemon. |
| `CERULION_OPENH264_FETCH` | `off` keeps this desk from ever reaching Cisco's CDN for the H.264 decoder. Video still renders (the desk falls back to letting the viewer decode, slower) unless `CERULION_OPENH264_BLOB` points at a copy. |
| `CERULION_OPENH264_BLOB` | Path to an existing OpenH264 binary: the air-gapped install's answer (fetch once, distribute internally, point every desk at it). Pointing it at a file that is not a Cisco release does not break video: the load is refused, reported once, and the desk falls back to viewer-side decoding. Never a black pane, never silent. |

### Remote access and accounts

A machine serving paired remote topics can also read paired robots through
its existing device endpoint. Outbound topic mirrors use the pull protocol;
releasing a mirror preserves the machine's incoming remote service.

Graph producers expose their reliable wire queue policy in served metadata.
A full reliable queue refuses the new frame and reports `wan_refused`; it
preserves queued frames in order. Missing policy remains unverified for graph
ingress, and unsupported best-effort wire ingress is refused.

For `cerulion connect` / `login` and the WAN plane. See
`docs/remote_plane.md`.

| Variable | Meaning |
|---|---|
| `CERULION_RELAY_URL` | A self-hosted iroh relay URL, instead of the public n0 relays. Also the `--relay-url` flag on `connect` and `rcp`. |
| `CERULION_EPOCH_DIR` | Where the desk's revocation-epoch cache lives. Deliberately not `CERULION_NETD_*`-prefixed: it is a desk-wide artifact location honored by `cerulion connect`, `cerulion-netd` and the account-page cache writer alike. Default: an `epochs/` directory next to the desk key file. |
| `CERULION_CONNECTD_BIN` | Path to the `cerulion-connectd` sibling binary that `cerulion connect` spawns, for when it does not sit beside `cerulion`. The release archive, which the installer and the apt package unpack, puts it there; it is not published to crates.io, so a CLI installed with `cargo install` has none. In a source checkout `cargo build -p cerulion_connectd` builds it. |
| `CERULION_HARNESS_DIR` | The harness folder `cerulion rcp --sim` and `cerulion rcp bench` run, in place of the one beside `cerulion` or in a source checkout. Set and not empty, it is final: a value that names a missing folder, or a folder without the harness's `rcp.sh` and `install.sh`, is an error. Unset or empty, the folder beside the canonicalized `cerulion` binary is used, then `harness/` at the root of the Cerulion source checkout the binary sits in; the current directory is never searched. A release's `cerulion` needs no setting: every release package installs the harness beside the binary. Set it to run another harness folder, such as a checkout's, and for a `cerulion` installed with `cargo install`, which has no harness beside it, set it to the `harness/` folder of a clone at `v<version>`, or of the checkout it was installed from with `cargo install --path`. |
| `CERULION_ACCOUNT_SERVICE` | Base URL of the account service `cerulion login` talks to. For pointing a desk at a self-hosted or development issuer. |
| `CERULION_NETD_DESK_KEY` | ABSOLUTE path to the desk's device key file: the desk's identity and the key a robot access-lists. Automatic account and saved pairing routes use the persisted machine identity without this setting. The manual WAN route uses an ephemeral key when this is unset, which a robot without that key in its access list refuses. WAN builds only. |
| `CERULION_NETD_DEVICE_CERT` | Explicit ABSOLUTE path to the cached device cert `cerulion login` writes. Unset takes the sibling `device.cert` next to the desk key. A relative value in either variable makes `cerulion login` refuse rather than write a file `cerulion-netd`, which resolves it against its own working directory, may not read. WAN builds only. |
| `CERULION_NETD_WAN_ROBOTS` | `;`-separated `name=eid[@ip:port,...]` entries naming the robots reachable over the iroh WAN plane. Optional manual routes; automatic account and saved pairing discovery does not require this setting. Unmatched legacy demands use the zenoh LAN compatibility path. WAN builds only. |
| `CERULION_NETD_RELAY_DISABLED` | Any non-empty value disables all iroh relays (LAN direct-dial only), for a locked-down or air-gapped desk. WAN builds only. |
| `CERULION_STATE_ROOT` | The on-robot state root for `cerulion-remoted` (default `/var/lib/cerulion`). Also its `--state-root` flag. |
| `CERULION_REMOTED_HARD_EXIT_MS` | How long `cerulion-remoted` may take to stop after Ctrl-C or SIGTERM, or after its accept loop stops on its own, in ms (default **30000**), before it exits with status **4**. A set, non-blank value that is not a positive whole number is logged at start and the default is used. A second Ctrl-C or SIGTERM during the stop also exits with status 4, after at most the 100 ms it waits for its queued log lines, as the deadline does, and every other exit waits as long at most; after the accept loop stopped on its own, the first one already counts as that second one. The deadline ends the process, a full stderr included; it does not wait for the daemon's own work, but a thread blocked in an uninterruptible kernel wait, such as an fsync on a stalled disk, still holds the exit until that wait returns. No log line of the daemon's logger holds a graceful stop: a line that does not fit in its log queue, or whose write fails, is dropped and counted (`log_lines_dropped` in the `cerulion/wire/2` `status` reply). A graceful stop, also one that starts because the accept loop stopped on its own, exits 0, or 3 when a shutdown participant registered on its ops plane failed, panicked or was cancelled (`cerulion-remoted` registers none of its own); the rcpd e-stop delivery, the epoch poller and the endpoint close do not change the status, and a graceful stop that ends an ops e-stop rcpd had not answered logs that at error, and an attempt rcpd had issued an MCP session first sends rcpd that session's `DELETE`; a stop the deadline or a second signal ends may exit without that line and without the `DELETE`. systemd shows 3 and 4 under their LSB names (NOTIMPLEMENTED, NOPERMISSION); keep the deadline below the service manager's stop timeout. |

### Robot Context Protocol

For the [`cerulion-rcpd` MCP server](rcp.md), including [the RCP 2 Body](rcp.md#the-body-rcp-2-experimental).

| Variable | Meaning |
|---|---|
| `CERULION_RCP` | Selects which Robot Context Protocol behaviour `cerulion-rcpd` serves. Unset or `1` selects RCP 1 (the default); `2` selects RCP 2 (experimental and incomplete). Any other value, including the empty string, refuses to start with one stderr line naming the allowed values and the given value, and exits with status 2 before opening the manifest, the transport or the receipt lock. Read once at launch, logged at `info` level (`rcp`) and reported in the MCP `initialize` result under `capabilities.experimental["cerulion.rcp"]`. Under RCP 2 the daemon starts stopped on every start by creating `<receipts>.estop` when absent, `estop_clear` opens only the in-memory latch without deleting the file, and `limits.estop_clear: operator` refuses to start with one stderr line and exit status 2. |
| `CERULION_RCP_TOKEN` | The bearer token every streamable HTTP request must carry (`Authorization: Bearer <token>`). `--http` refuses to start when it is unset, empty or whitespace. Not read in stdio mode. |

### Multi-process execution

| Variable | Meaning |
|---|---|
| `CERULION_EXECUTION_MODE` | How the workers of a MULTI-PROCESS `graph run` coordinate their steps. Unset (or `free_run`) is the default: **free-run**, no shared barrier, each rank on its own wall-following clock. `lockstep` OPTS OUT into barrier lockstep, where every rank advances the same handed quantum per step behind a shared barrier, the shape that makes per-step boundary times EQUAL across ranks. Read ONCE per run and threaded to every consumer: the run directory's `gating` label (`recorded_wall` for a free-run run whose ranks mint their scheduler-trace rings, which is every run but `--no-rings`, where it reads `wall`; `quantum` for lockstep), every worker plan, and the `coordination` stamp of a bag `--record` writes (`free_run` / `lockstep`), so no two of them can disagree. Exact-match: any other value keeps the default and warns. **Deprecated:** the `lockstep` opt-out and the `CERULION_BARRIER_SPIN_US` and `CERULION_BARRIER_OS_SYNC` variables that tune its barrier are outside Semantic Versioning and may change or be removed in a 2.x minor release. A multi-process run already free-runs by default, so leave the variable unset. To order a split edge between two nodes on the same level, mark the edge `#[input(trigger)]` on a data-triggered consumer (the macro refuses it beside `period_ms`), or co-locate both nodes in one `process_groups:` group that runs as one executor unit (`cerulion graph plan` shows the units; a `graphs/<NAME>.costs.yaml` profile or an `isolate: true` node can split a group, and a plain `#[input]` between two units is not ordered); to keep every node in one process, run `cerulion graph run --single-process`. Replaying a bag stamped `coordination: lockstep` is not deprecated. On a run that executes no process groups (`--single-process` on a graph that is one executor unit, a non-Unix host, or an unpartitioned graph under a non-real clock; under the real clock an unpartitioned graph is auto-partitioned and free-runs like any supervisor run, and `--single-process` on a graph whose nodes split into several units runs them as one process group that free-runs unless `lockstep` makes it the monolith) there are no ranks to coordinate: the run is the one-rank lockstep timeline, an explicit `free_run` is inert there and warns, and `lockstep` is simply what that run already is (silent). A partitioned graph under `--time-source virtual` still runs the supervisor (the flag is ignored with a warning) and follows the variable; `external` is rejected outright. See [`docs/multi_process.md`](multi_process.md). |

### Android CLI and node workspaces

The CLI, `cerulion-netd` and `cerulion-wsd` build for Android. Node cdylibs
must be cross-built on a host with Rust 1.95 or newer. On
Android, graph and node runs search
`<target-directory>/<target-triple>/<profile>` when that node's cdylib is
present there, otherwise using `<target-directory>/<profile>` when its library
is present there; missing-library errors name the cargo-ndk paths. Preserve the
target-triple directory when copying a workspace to the device. When
`cerulion node build` cannot find Cargo on Android, it directs you to cross-build
the workspace on the host with `cargo ndk`.

Workspaces created by `cerulion workspace create` or `cerulion workspace init`
already carry the complete iceoryx2 family `[patch.crates-io]` block from
Cerulion's root manifest. A standalone workspace written by hand must carry
the same block, pinned to one fork revision. Otherwise node initialization
refuses an iceoryx2 build without Android shared-memory support. `cerulion viz`
is desktop-only; run it on a desktop host and connect that host to the device's
topics over the network.

On Android, netd and wsd control sockets use the abstract Unix-socket
namespace. Their configured paths become abstract names, not filesystem
entries. Each daemon drops peers whose `SO_PEERCRED` UID differs from its own
effective UID, as well as peers whose credentials cannot be verified.

### Android shared memory

| Variable | Meaning |
|---|---|
| `CERULION_SHM_DIR` | Android only. Non-empty absolute directory for named shared-memory objects. Two readers use it, each on its own: `cerulion_core::posix_shm` (Cerulion's objects) and the pinned iceoryx2 fork (iceoryx2's shared-memory segments). An absolute directory passed to `cerulion_core::posix_shm::set_shm_dir` wins over it for Cerulion's objects only; iceoryx2 never sees that call, so an app that uses `set_shm_dir` must also export `CERULION_SHM_DIR` (or an absolute `TMPDIR`) before iceoryx2 starts, or iceoryx2 uses its own fallback (`$TMPDIR/cerulion-shm`, else `/data/local/tmp/cerulion-shm`, with no app-sandbox step) and an app process gets a permission error there. Neither setting moves iceoryx2's other files (node and service state) under its root path, `/data/local/tmp/iceoryx2`, which moves only through the `[global] root-path` key in `config/iceoryx2.toml` under the process's working directory. For Cerulion's objects, when both are unset, empty, or relative, the runtime uses `$TMPDIR/cerulion-shm` if `TMPDIR` is absolute; otherwise shell and root processes use `/data/local/tmp/cerulion-shm`, while an app process (which cannot write there) uses `/data/user/<user>/<package>/cache/cerulion-shm` when its sandbox resolves, and fails the first named-object operation with `EACCES` otherwise. Use a directory only Cerulion writes to. The directory must be writable and owned by the process user and not writable by group or others; the directory itself must not be a symbolic link, even when the path ends in `/` or `/.`, and a path containing `..` is refused, while symbolic links in parent directories are followed. |

### Variables that are not part of this surface

The framework reads a handful of other `CERULION_*` variables that are
measurement seams and test fault-injection switches, not knobs. They are named
here so you can recognize one in a log line or a script and know it is not
something to reach for: they may change or disappear in any release, and
setting one can silently cost you a documented guarantee:

`CERULION_DRAIN_DISCIPLINE`, `CERULION_NOTIFY_ELISION`,
`CERULION_TOPIC_LIVENESS`, `CERULION_WAKE_AHEAD_US`,
`CERULION_MW_SINGLE_PARK`, `CERULION_MONITOR_WAIT_PRIMITIVE`,
`CERULION_MP_DRAIN_MS`, `CERULION_MP_PEER_LOSS`,
`CERULION_MP_DROP_GRACE_MS`, `CERULION_MP_TRACE_DIR`,
`CERULION_STATE_ARM_TAG`, `CERULION_H264_LAT_PROBE`,
`CERULION_NETD_STALL_SHUTDOWN_FOR_TEST`.

Two are worth a word because they change behavior this document describes:
`CERULION_DRAIN_DISCIPLINE=separate` puts every data-trigger node on the
separate drain path (and so onto legacy latest-per-set Sync delivery; see
[Per-set Sync delivery](#per-set-sync-delivery)), and
`CERULION_MP_PEER_LOSS` shadows `--peer-loss` when the flag is absent. Use the
flag.

---

## Cargo features

You generally don't set these; the CLI generates the right feature wiring per node crate. For reference:

| Feature | On `cerulion_core` | When |
|---|---|---|
| `cdylib` | n/a | Set on a node crate's `Cargo.toml`; emits stable boundary major 1 for `cerulion node run` and `cerulion graph run`. Linux, macOS and Android hosts accept nodes built by any supported Rust compiler at or above the MSRV. CLI updates retain compatibility while that boundary major remains supported. Existing Rust-boundary node libraries must be rebuilt once with `cerulion node build <TYPE>`; a different boundary major is refused loudly. |
| `debug-logging` | yes | Enables `tracing`'s `max_level_trace`. It does NOT put `debug`/`trace` back into a release build: `cerulion_core` sets `release_max_level_info` on its `tracing` dependency, `tracing` consults every `release_max_level_*` feature before any `max_level_*` one in a build without debug assertions, and Cargo unifies features across the binary, so a release binary stays capped at `info` with or without this feature, no matter what `RUST_LOG` says. To get `debug`/`trace` lines, build without cargo's `--release` (a dev-profile build has no ceiling). |
| `local-transport` | yes, opt-in | Selects an in-process transport for apps whose local publishers, subscribers, and gateway all run in one process. It preserves the zero-copy path within that process. Explicit cross-process configurations, detached pre-creation for other processes, and cdylibs with a different transport kind are refused. Do not enable it for the CLI or daemons. A `local-transport` host refuses every native cdylib node at load: each library carries its own process-local registry, so its frames cannot reach the host. Enable it only for apps whose publishers and subscribers all live in that one process; for cdylib graphs or cross-process setups, build a workspace and run it with `cerulion graph run` on the default transport. |
| `period-park` | no; a feature of `rmw_cerulion` | Builds the period-learned park into `rmw_wait` (see [ROS 2 rmw wait tuning](#ros-2-rmw-wait-tuning)) on a target that does not carry it already. Every Linux aarch64 build carries the park with or without this feature, the release packages included, and `CERULION_RMW_PERIOD_PARK=0` turns it off at run time. Elsewhere it is opt-in, and the release packages do not enable it: on x86_64 Linux it takes effect where the CPU has WAITPKG or MWAITX, and on macOS and Android the wait never takes it. Build the library with `cargo build --release --locked -p rmw_cerulion --features period-park`. |
| `test-helpers` | yes | Exposes test-only constructors and seams (`ClosureNodeEntry`, the `new_for_test` constructors). Used by integration tests; users shouldn't need it. |
| `fuzz-helpers` | yes | Fuzz-test entry points. |

---

## Python client

For a Python release listed on PyPI, run `pip install cerulion` with Python
3.10 or later. Every wheel includes `cerulion.rcp.RcpClient`. See
[Python installation](python.md#install) for wheel selection and source builds.

Building Python nodes with `cerulion_pynode` requires a Cerulion source checkout.

Python-authored nodes must declare exactly one scheduling policy: `period_ms`,
one input marked `trigger=True`, `sync_window_ms` or `unbounded_sync=True` for
synchronized trigger inputs, or `external=True` for driver nodes (which must
define `external_source()`). A `trigger=True` input is refused under
`period_ms` or `external=True`, and under `trigger=` unless it names that same
input. Consequently, `node new --lang python` requires `-T` or `--policy`, and
`node modify` updates Python nodes in place. Python nodes also support typed
`Param` declarations, injected clocks, `@cerulion.on_event` hooks, typed
`NodeError` subclasses, Flashback state (`cerulion.state`), `Accumulated`
inputs, and `ctx.raw_ingress()` for external nodes.

The native PyO3 wheels give Python processes raw and schema-aware access to
the local transport. Frames carry 40-byte wire headers plus payload bytes over
iceoryx2 shared memory. One process-wide transport lives behind `connect()`:
a Python process that loads it must not also load another module
embedding `cerulion_core`.

To build from a source checkout instead (Python 3.11 through 3.14 use the
default `abi3` feature; Python 3.10 builds a non-`abi3` extension with
`--no-default-features`):

```bash
pip install maturin
cd crates/cerulion_py && RUSTUP_TOOLCHAIN=1.95.0 maturin develop --release
```

On Python 3.10:

```bash
pip install maturin
cd crates/cerulion_py && RUSTUP_TOOLCHAIN=1.95.0 maturin develop --release --no-default-features
```

```python
import cerulion

session = cerulion.connect()                      # idempotent singleton
pub = session.publisher("/demo/raw", 0xC0DE, max_payload_len=1 << 20)
sub = session.subscriber("/demo/raw", depth=1)    # depth <= 16

pub.publish(b"bytes", timestamp_ns=5)             # single-copy publish
with pub.loan(4) as loan:                          # zero-copy publish path
    loan.payload[:] = b"data"
    loan.timestamp_ns = 7

frame = sub.receive(timeout_ms=1000)              # blocks, GIL released
frame.raw, frame.payload, frame.as_numpy()        # read-only zero-copy views
frame.to_bytes()                                   # materialised (copies)
frame.release()                                    # returns the borrowed slot
```

Typed clients load a `SchemaSet` and bind it to publishers and subscribers:

```python
schemas = cerulion.SchemaSet()
schemas.add_yaml("""
schemas:
  Point:
    fields:
      float64 x: {}
      float64 y: {}
""")
layout = schemas.layout("Point")
topic = "/demo/typed"
pub = session.publisher(topic, schema="Point", schemas=schemas)
sub = session.subscriber(topic, schema="Point", schemas=schemas)
with pub.loan() as point:                          # writable zero-copy loan
    point.x, point.y = 1.5, -2.0
frame = sub.receive(1000)
point = frame.view()                                # read-only zero-copy view
owned = point.copy()                                # materialised owned copy
frame.release()
```

`publish()` requires a contiguous buffer of single-byte items (`bytes`,
`bytearray`, `memoryview` of bytes, `np.uint8` arrays; other dtypes need
`arr.view(np.uint8)`). Received frames hold borrowed loan slots
(`sub.max_borrowed_samples`, default 2): `release()` them promptly, and
drop their views first: a live view keeps the slot borrowed. Client errors
derive from `cerulion.CerulionError` (`TransportError`, `SchemaMismatch`,
`BorrowLimitExceeded`, `ReleasedFrame`, `EncodeError`, `DecodeError`,
`SchemaError`, and `BagError`); invalid arguments raise the built-in exceptions listed in
`docs/python.md`, while a typed `publish()` payload that is not a dict or
`Message`, or has missing, extra or ill-typed fields, raises `EncodeError`.
Schema-aware clients additionally expose `SchemaSet.layout(name)`
and typed `Frame.view()`/`Publisher.loan(**lengths)` for read-only NumPy views
and writable zero-copy loans. `Publisher.publish(dict)` encodes a typed
frame straight into a loan; `Publisher.publish_frame(bytes)` is the advanced
raw complete-frame path. `cerulion.open_bag(path)` reads a finalized
`cerulion bag record` MCAP bag: `topics()` lists user channels and
`messages(topics=None)` yields `(topic, Record)` pairs whose bytes are
owned copies that can be decoded with `Record.view(T)` (a message class) or
`Record.view("pkg/Name", schemas=s)`.

Full contract, including the zero-copy wording and the interop fixture:
`docs/python.md`.

---

## What this document is NOT

- A tour of `cerulion_core`'s internal modules. Use `cargo doc --open` for the rustdoc if you need to read internals.
- A specification of the wire format. See `crates/cerulion_core/src/wire.rs` for the 40-byte header layout.
- A description of the `iceoryx2` or `zenoh` configuration surfaces. Those are framework-internal.
- A guide to writing tests against `cerulion_core::graph::*` directly. The integration-test patterns in `crates/cerulion_core/tests/` are framework-internal: they will continue to be supported but are not the path application authors take.

If something you want to do isn't possible through the surface above, open an issue rather than reaching into internals.
