# Publishing Cerulion Crates to crates.io

This document records the **verified** publishing order and the pre-publish
checklist for the Cerulion workspace.

Before publishing this workspace, complete the manual DDS fork prerequisites in
[`docs/packaging/dds-forks.md`](packaging/dds-forks.md). The release workflow
publishes only this workspace; it does not publish `cerulion-rustdds` or
`cerulion-ros2-client`.

## Publishing Order

The order is derived from the intra-workspace **normal + build** dependency
graph (dev-dependencies do not constrain publish order: path-only
dev-dependencies are stripped by `cargo package`):

| Crate | Internal normal/build deps |
|---|---|
| `cerulion_macros` | (none; external only: proc-macro2, quote, syn) |
| `cerulion_codegen` | (none; external only: serde, serde_json, serde_yaml, thiserror, tracing) |
| `cerulion_node_abi` | (none) |
| `cerulion_core` | `cerulion_codegen`, `cerulion_macros`, `cerulion_node_abi`, `cerulion_pairing` |
| `native_ros2_messages` | `cerulion_core` (dep), `cerulion_codegen` (build-dep) |
| `cerulion` | `cerulion_core`, `cerulion_macros`, `native_ros2_messages` |
| `cerulion_dds` | (none; published DDS forks are external dependencies) |
| `cerulion_discovery` | (none) |
| `cerulion_hygiene` | (none) |
| `cerulion_mdns` | `cerulion_discovery` |
| `cerulion_pairing` | (none) |
| `cerulion_link` | (none) |
| `cerulion_telemetry` | (none) |
| `cerulion_wireclient` | `cerulion_link`, `cerulion_core`, `cerulion_pairing` |
| `cerulion_bag` | `cerulion_core` |
| `cerulion_msgio` | `cerulion_core`, `native_ros2_messages` |
| `cerulion_netd` | `cerulion_core`, `cerulion_discovery`, `cerulion_hygiene`, `cerulion_mdns`, `native_ros2_messages`, `cerulion_link`, `cerulion_wireclient`, `cerulion_pairing` |
| `cerulion_bagd` | `cerulion_core`, `cerulion_bag`, `native_ros2_messages`, `cerulion_netd` |
| `cerulion_wsd` | `cerulion_core`, `cerulion_cli_engine`, `cerulion_hygiene` |
| `cerulion_cli_engine` | `cerulion_core`, `cerulion_msgio`, `native_ros2_messages`, `cerulion_dds`, `cerulion_discovery`, `cerulion_hygiene`, `cerulion_mdns`, `cerulion_pairing`, `cerulion_bag`, `cerulion_bagd`, `cerulion_netd` |
| `cerulion_cli_tui` | `cerulion_cli_engine`, `cerulion_core` |
| `cerulion_cli` | `cerulion_cli_engine`, `cerulion_cli_tui`, `cerulion_core`, `cerulion_dds`, `cerulion_bagd`, `cerulion_telemetry` |
| `cerulion_android` | `cerulion_bag`, `cerulion_bagd`, `cerulion_cli_engine`, `cerulion_core`, `cerulion_mdns` |

Publish in this order:

1. **`cerulion_node_abi`**, **`cerulion_macros`**, **`cerulion_codegen`**, **`cerulion_pairing`**, **`cerulion_discovery`**,
   **`cerulion_dds`**, **`cerulion_hygiene`**, **`cerulion_link`** and
   **`cerulion_telemetry`** (no internal dependency; independent of one another)
2. **`cerulion_core`** and **`cerulion_mdns`**
3. **`native_ros2_messages`**, **`cerulion_bag`** and **`cerulion_wireclient`**
4. **`cerulion`**, **`cerulion_netd`** and **`cerulion_msgio`**
5. **`cerulion_bagd`**
6. **`cerulion_cli_engine`**
7. **`cerulion_cli_tui`**, **`cerulion_wsd`** and **`cerulion_android`**
   (independent of one another)
8. **`cerulion_cli`**

Each step needs only crates from earlier steps. `tools/scripts/publish_crates.sh`
does not follow this list: it hands every publishable crate to Cargo, which
orders them itself. The list is for a manual publish.

> Note: the intuitive order `cerulion_core → cerulion_macros
> → cerulion_cli` is impossible: `cerulion_core` has normal
> dependencies on `cerulion_macros` and `cerulion_pairing`, so both must be
> published first. `native_ros2_messages`, the DDS platform crate, and the transport and
> recording crates must also be published before `cerulion_cli_engine`; all
> CLI crates are last.

### Dev-dependency cycles (intentional, do not "fix")

`cerulion_core` has **dev**-dependencies on `native_ros2_messages` and
`cerulion_cli_engine`, both of which depend on `cerulion_core` normally.
These dev-deps are deliberately **path-only** (no `version`): `cargo package`
strips path-only dev-dependencies, which is what breaks the cycle at publish
time. **Never add a `version` key to them**: doing so would make
`cerulion_core` unpublishable until crates that depend on it are published.

## Version Management

All publishable crates inherit `version` from `[workspace.package]` in the
root `Cargo.toml` and are released in **lockstep**. To bump:

1. Update `[workspace.package].version` in the root `Cargo.toml`.
2. Update the `version` on every internal path dependency entry under
   `[workspace.dependencies]` that has an explicit `version`, so each matches
   `[workspace.package].version`.
3. Run `bash tools/scripts/check_version_sync.sh` and confirm it exits 0.
   This script checks every `[workspace.dependencies]` entry containing both
   `path =` and `version =`, including multiline entries and dependency
   subtables, with either TOML quote style, and fails if none are found or any
   version mismatches.

## Release tags

Before tagging a release, set `CITATION.cff`'s `date-released` to a UTC
calendar date on or after the tagged commit's date and on or before the
release run date. The release workflows accept the inclusive range
`[tagged-commit-UTC-date, release-run-UTC-date]`, reject malformed or
impossible calendar dates, and reject dates in the future. This avoids making a
tag race unrelated merges whose commit dates are outside the operator's control.
Both workflows call
`tools/scripts/check_citation_release.sh` for this shared validation.

For a release being tagged today:

1. Compute the tagged commit's UTC date.
2. Set `date-released` to today's UTC date, or another valid date in the
   inclusive range beginning at the tagged commit's date.
3. Push the tag and confirm the workflow log reports the tag, version,
   tagged-commit date, release-run date, and accepted citation date.

A delayed re-tag may retain the original citation date only when that date
remains within the new tag and release-run date range.

## Pre-Publish Checklist

Run from the workspace root, in order:

- [ ] Versions bumped in lockstep (see above) and `CHANGELOG.md` updated.
- [ ] `cargo metadata --format-version 1 > /dev/null`: manifests parse and
      workspace inheritance resolves.
- [ ] `cargo fmt --all -- --check`
- [ ] `cargo clippy --workspace --all-targets -- -D warnings`
- [ ] The per-package test steps in `.github/workflows/ci.yml`, run as written
      there, for every crate the release touches. The four `cerulion_core`
      shards are `./tools/scripts/ci_test_shard.sh cerulion_core <shard> 4`;
      the script runs `cargo nextest run --profile ci`, which applies the
      serial fence in `.config/nextest.toml` to the `cerulion_core` test
      binaries it names (`crates/cerulion_core/tests/serial_discipline_test.rs`
      asserts that membership against its declared inventory), and
      `tools/scripts/install_nextest.sh` installs the pinned nextest the
      script requires. Doctests are outside nextest, so `cargo test -p
      cerulion_core --doc` is its own step. **Not `cargo test --workspace`**:
      it deadlocks on iceoryx2's shared-memory singleton, which is why the
      test steps in `ci.yml` name this workspace's packages one by one.
- [ ] For each publishable crate:
      `cargo package --list -p <crate> --allow-dirty` and verify:
  - `README.md` is present in every listing.
  - `cerulion_core`: no `fuzz/` entries (the cargo-fuzz sub-crate is
    excluded via `exclude = ["/fuzz"]`).
  - `native_ros2_messages`: all `msg/**/*.msg` files present. `build.rs`
    scans `msg/` at compile time, so a package without them builds an **empty**
    crate. To verify: `find crates/native_ros2_messages/msg -name '*.msg' | wc -l` gives the
    expected `.msg` file count; cross-check that
    `cargo package --list -p native_ros2_messages | grep -c '\.msg$'` matches.
- [ ] `cargo publish --dry-run -p <crate>` in the publish order above.
      Note: dry-run for a downstream crate fails until its upstream deps
      exist on crates.io, so the full dry-run chain can only be validated
      during an actual ordered release.
- [ ] `cerulion_dds`: confirm the crates.io owner/team before release and run
      `cargo publish --dry-run -p cerulion_dds --locked` after the DDS fork
      prerequisites are available.
- [ ] Test fixtures (`crates/test_fixtures/*`) and `crates/cerulion_core/fuzz` all carry
      `publish = false`: they must never reach crates.io.
- [ ] The shipped programs: every release archive, the Debian package and the
      Homebrew formula carry `cerulion`, `cerulion-netd`, `cerulion-connectd`,
      `cerulion-remoted` and `cerulion-rcpd`, and from 2.1.0 the agent harness tree `harness/`
      beside them, staged from the tagged tree by `tools/scripts/stage_harness.sh`,
      which leaves out its development files (its tests, its git ignore file and
      its coding-agent instruction files) and removes group and other write. `./tools/scripts/install.sh --self-test`,
      `./tools/scripts/test_render_homebrew_formula.sh`,
      `./tools/scripts/stage_harness.sh --self-test` and, on Linux,
      `./tools/scripts/test_build_deb.sh` check the lists; the install
      smoke of `release-artifacts.yml` checks the installed release, the
      harness tree byte for byte against what the tag's script stages, and
      that the installed CLI verifies the harness beside it.
- [ ] crates.io ownership: confirm publishing account / `cargo owner` team
      access for all twenty-three publishable crates listed above.
- [ ] After each `cargo publish`, wait for the crates.io index to pick up
      the new version before publishing the next crate in the order.

## Post-publish verification

`tools/scripts/publish_preflight.sh` reads `cargo package --list`, the listing
cargo would upload, and `release.yml` runs it on every publish through
`tools/scripts/publish_crates.sh`. `tools/scripts/verify_published.sh` reads the
other end: for every publishable workspace member at one version it fetches the
sparse-index entry, the version metadata and the `.crate` archive crates.io
serves, and checks each of them.

```bash
tools/scripts/verify_published.sh 1.0.0                 # every publishable member
tools/scripts/verify_published.sh 1.0.0 --crate cerulion_core --skip-docs
```

Per crate it asserts that the archive's sha256 equals both the index `cksum` and
the API `checksum`, that its byte length equals the API `crate_size`, that every
member lies under `<name>-<version>/` with no `..` segment, that none of the
in-repository tooling instruction files is anywhere inside (the script names
them), that nothing ships from a `tests/`
directory at the crate root (a `cfg(test)` module under `src/` is library source
and does ship), that the text files the packaged `license` expression requires
are present and that the expression matches the API `license`, that the packaged
description carries no tracker id, that every relative target of an inline
`](...)` link or image in the packaged README resolves inside the archive (that
is the whole README scope: reference-style definitions, autolinks and HTML
`href` attributes are not read), and that `.cargo_vcs_info.json`'s git sha1
is the commit `v<version>` points at. Each check prints one `PASS`, `FAIL` or
`WARN` line, every crate is read before the exit status is decided, and any
`FAIL` exits non-zero. docs.rs is a `WARN` line carrying the HTTP status: the
crate page answers whether or not a library was built, so it never fails a run,
and `--skip-docs` skips the request.

The `verify` job of `release.yml` runs it after `publish` on the same tag push,
with `--skip-docs`, for the tag's version. Its licence table is the one
`crates/cerulion_hygiene/tests/crate_license_texts_test.rs` matches on; an
expression neither knows is refused by both rather than passed with no text
required. `tools/scripts/test_verify_published.sh` is its offline oracle table
and runs in the `Lint` job.

## Known Caveats

- **License files**: every publishable crate carries, in its own directory and
  in its `include` list, the text its SPDX `license` field obliges it to ship.
  The field is `AGPL-3.0-only` workspace-inherited for most members, which
  obliges the root `LICENSE`; `cerulion_link` and `cerulion_pairing` override it
  with `MIT OR Apache-2.0`, which obliges both `LICENSE-MIT` and
  `LICENSE-APACHE`, and both crates carry both files.
  The copies the per-crate ones are compared against are
  `docs/legal/LICENSE-MIT` and `docs/legal/LICENSE-APACHE` for the permissive
  pair, and the repository-root `LICENSE` for the AGPL text.
  Two gates assert it: `crates/cerulion_hygiene/tests/crate_license_texts_test.rs`
  over the working tree, byte for byte against the canonical text, and the
  `licence` check of `tools/scripts/verify_published.sh` over the archive
  crates.io serves. Cargo copies no license text on its own: it auto-copies only
  `readme`/`license-file`, and `license-file` is mutually exclusive with
  `license`, so the `include` entry is what puts the file in the package.
- **MSRV** (`rust-version = "1.95"`, workspace-inherited): set by Cerulion's own
  code, `try_update` on the integer atomics in `crates/cerulion_core` (stable since
  1.95; Rust 1.99 deprecates its former name `fetch_update`). The dependency tree
  floors lower: the tree without the viz members at 1.91
  (`iroh` 1.0.2 and its companion crates declare rust-version 1.91), and the
  `rerun` 0.34 SDK pulled by the `cerulion_viz` / `cerulion-vizd` members at 1.93
  through its transitive `fixed` 1.31.0. ENFORCED: the `msrv` CI job runs
  `cargo +1.95.0 check --workspace --all-targets` on every pull request and every
  push to `main` (and on `workflow_dispatch`; it is excluded from the merge
  queue, where `main`'s push run is the control; see
  `docs/internals/ci-and-gates.md` § "CI job map"), so
  this floor is build-proven, not a survey.
- **Minimal-versions floor**: macro-emitted code calls
  `IndexMap::get_disjoint_mut` (added in indexmap 2.8); manifests
  require `indexmap = "2.8"` to match. A consumer who pins
  an older 2.x will be constrained to ≥ 2.8 by Cargo's semver resolver,
  which is the correct behavior.

## First publication: new-crate rate limit and partial publishes

Eighteen of the twenty-three publishable crates exist on crates.io; `cerulion_codegen`, `cerulion_telemetry`,
`cerulion_android`, `cerulion_msgio` and `cerulion_node_abi` are new and are published for the first time with the
release that adds them. The umbrella `cerulion` crate's name already exists on crates.io (at
`0.0.2`), so it is not a new crate name. The `0.1.0` release
published eleven of them for the first time (`cerulion_bag`, `cerulion_bagd`,
`cerulion_dds`, `cerulion_discovery`, `cerulion_hygiene`, `cerulion_link`,
`cerulion_mdns`, `cerulion_netd`, `cerulion_pairing`, `cerulion_wireclient` and
`cerulion_wsd`). The new-crate limit below therefore applies again only when a
release adds a crate name; recheck the sparse index before publishing. Two
things follow from a first publication:

- crates.io rate-limits **new** crate names per account (a small burst, then
  one every ten minutes by default). `cargo publish --workspace` does not wait
  for that window; if it is hit, the run stops mid-sequence with the crates
  before it already published. `release.yml` therefore publishes through
  `tools/scripts/publish_crates.sh`, which sleeps until the instant crates.io names
  in its 429 (plus 10 s; 300 s when that does not parse) and retries, at most
  8 attempts within 90 minutes. Asking <help@crates.io> to raise the limit
  BEFORE cutting the tag still shortens the run; confirm the
  `CRATES_IO_TOKEN` secret carries the publish-new scope either way.
- A stopped `cargo publish --workspace` cannot be re-run as a whole: cargo
  refuses the whole invocation once any selected crate's version already
  exists. The script recovers on its own: every attempt asks the sparse index
  which crates already exist at their version and passes them as
  `--exclude`, so cargo publishes only the rest, still in dependency order.
  Re-running the failed `Publish to crates.io` job resumes the same way (a
  fully published workspace is a no-op); publishing by hand with
  `cargo publish -p <crate>` in the order above is the fallback only if the
  script itself cannot run.

`release.yml` and `release-artifacts.yml` fire independently on one tag push;
both refuse for the same citation/version reasons before touching
anything, so a stale `CITATION.cff` cannot publish crates.io while
producing no release.

`release-artifacts.yml` reads release assets through the GitHub API
(`gh release download` with the workflow token), never from
`releases/download/...` (404 on a non-public repository even with a token)
nor an unauthenticated `raw.githubusercontent.com` fetch; the install smoke
serves them to `install.sh` from a loopback mirror. To re-run only that smoke
against an existing release (no build, no publish), dispatch the workflow with
`smoke_tag=vX.Y.Z`.

Every tag also publishes `cerulion-android-java-<version>.tar.gz`, the Java
facade of `cerulion_android` (the crate's `java/` tree and its `LICENSE`), which
the `android-java` job builds with `tools/scripts/package_android_java.py`. The
script fixes member order, owner, mode and time, so the tar inside is the same
for the same sources. Run at the tagged commit from a clean checkout with the
zlib of the release runner (Ubuntu 22.04), it also gives the checksum the
release's `SHA256SUMS` lists; another zlib can compress the same tar to other
bytes:

```bash
python3 tools/scripts/package_android_java.py --version "$(tools/scripts/workspace_version.sh)" --out /tmp/android-java
```

A stable tag also publishes a `stable.txt` asset holding that tag on one line,
uploaded after the archives. That is the release channel: with no `--version`,
`install.sh` reads
`https://github.com/cerulion-inc/cerulion/releases/latest/download/stable.txt`
and installs the tag it names. GitHub never marks a prerelease "latest", and a
prerelease uploads no `stable.txt`, so the redirect always names the newest
stable release and a prerelease is never installed by default. The reader is
strict: a body over 64 bytes, a body that is not exactly one line, or a line
that is not a `vX.Y.Z` tag is refused with the remedy rather than installed.
`--base-url` moves that read along with the archive downloads, so a directory
holding a `stable.txt` beside the archives serves both, which is how the
installer self-test exercises the channel offline.

Every platform archive `release-artifacts.yml` builds carries a copy of the
`tools/scripts/install_rust.sh` helper beside the binaries, and the archive
checksum covers it. Before activating any binary, `install.sh` runs that helper
while it holds the install lock, so a failed setup leaves the previously
installed binaries in place, though a partly installed Rust toolchain can remain
under rustup's own management. The helper leaves a Rust 1.95 or newer on `PATH`
or in `CARGO_HOME/bin` as it is; otherwise it adds current stable through
rustup, or installs rustup and then stable through it where there is no Rust,
showing the rustup installer's stdout only when it fails. Its floor is
the workspace `rust-version`, and `test_install_rust.sh` fails when the two
differ. An existing rustup default is kept (stable becomes the default only
where there is none), profiles and shell startup files are preserved, and a
rustup found only on `PATH` is reused by adding the missing command proxies to
`CARGO_HOME/bin` without replacing a path that already exists. A 1.x archive
pairs its helper with `rustc-version.txt`, the argument that helper takes, and
`install.sh` still passes it; an archive with that file and no helper is
refused, and an archive with neither still installs, with a warning that it
cannot set Rust up. A compiler is not enough on its own: Cargo links through the
system C toolchain, so when no `cc` is on `PATH` the installer names the command
that installs one before the user reaches a node build, on every archive shape.
`tools/scripts/test_install_rust.sh` drives the helper and the installer
transaction against a hand-written rustup fixture, and CI runs it beside the
installer self-test.

After every binary is activated and verified, `install.sh` links the
programs (`cerulion`, `cerulion-netd`, `cerulion-connectd` and, when the
archive carries them, `cerulion-remoted` and `cerulion-rcpd`) into `~/.local/bin` (and into `/usr/local/bin` when that directory is
on the PATH, writable without sudo, reachable by every account from the install
directory, neither `~/.local/bin` nor another `cerulion` is on the PATH, and no
other account can change that directory, the install directory, the directories
above them or the programs; on refusal it removes any existing `/usr/local/bin`
links that directly belong to this install when `/usr/local/bin` itself is safe
to unlink in), never replacing
a name that is not already its own link, then writes the PATH setup
that makes the install one command: `<cerulion home>/env` and a fish twin, each
prepending the install directory, and Cargo's `bin` when that run provisioned
Rust, guarded so a second source adds nothing; then one marked, idempotent line
sourcing it in `~/.profile`, in the bash startup files that already exist, in
`.zshenv` where zsh is present and in fish's `conf.d`. A profile that is a
symlink out of the home directory is left alone. `--no-modify-path` and
`CERULION_NO_MODIFY_PATH` skip the whole step, and so does an unset `HOME`; then
the PATH to set by hand is printed instead. The step runs last and its failures
are warnings, so a PATH that could not be written never fails an install whose
binaries are already in place. The last line printed says whether `cerulion`
(and Cargo, when the archive set Rust up) already resolves on the PATH the
installer inherited, and names `. <cerulion home>/env` when it does not.
`--uninstall` removes the programs, the links that point at them and, when the
env file names that install, the marked profile lines and then the env files;
it refuses a directory without the marker and leaves the rest of the cerulion
home alone.
The self-test covers the first write, the second run, both opt-outs, a
symlinked profile, an unset `HOME`, fish, a shell that already searches
`~/.local/bin`, a foreign `cerulion` there, the system bin directory and its
guards (writable or foreign-owned directories and programs, symlinked paths and
symlinked programs, macOS ACLs, old-link removal on refusal, and ignoring an
inherited reach-root variable), an archive without `cerulion-remoted` (no file and no link for
it, a downgrade that removes both, a failed downgrade that restores the
file, and an interrupted one that restores the file and the link), and `--uninstall` including a refused directory, a second copy, and uninstall through a symlink even after the install directory is removed.

## The Homebrew formula

Homebrew installs Cerulion from the tap repository `cerulion-inc/homebrew-cerulion`:
`brew tap cerulion-inc/cerulion` adds it and `brew install
cerulion-inc/cerulion/cerulion` installs the formula Homebrew reads there, `Formula/cerulion.rb` on its `main`. Homebrew reads the
default branch only, so a formula that has not reached that `main` reaches
nobody.

A release cannot carry its own formula in the tagged commit: the formula pins
the sha256 of archives that are built from that commit. So the `homebrew` job
of `release-artifacts.yml` runs after the release is published and proposes the
formula as a change to `main`:

1. It skips prerelease tags, and on a stable tag it stops with an `::error::`
   when `HOMEBREW_TAP_TOKEN` is absent, rather than passing green while
   `brew install` still serves the previous version.
2. It downloads the release's `SHA256SUMS` and renders the formula with
   `tools/scripts/render_homebrew_formula.sh`. An archive with no checksum in
   that file is refused; the formula never ships an unverified download.
3. It clones the tap repository with the token, puts the formula on a branch named
   `chore/homebrew-formula-<tag>`, commits it as `cerulion-release[bot]`, pushes,
   opens a pull request against `main`, prints its URL and merges it. Re-running the job
   updates that branch and prints the open pull request instead of opening a
   second one; the formula file itself is re-rendered each time, so an edit made
   to it by hand on that branch is replaced, while other files on the branch
   stay.

**A merge that fails fails the job loudly**, and the pull request then waits for a
hand merge. Until the rendered formula is on `main`, `brew install` serves the
formula already published there, so merging the pull request is what makes a
new release installable through Homebrew.

`HOMEBREW_TAP_TOKEN` is a fine-grained token scoped to the tap repository alone,
with contents read and write and pull requests read and write. The job keeps
`permissions: contents: read`, so the workflow token itself can write nothing:
the branch push and the pull request are the token's two jobs, and the tap's
`main` keeps its protection.

The rendered formula installs the five binaries and the agent harness tree
beside them, plus the ROS 2 Jazzy rmw and the heap hook on Linux, generates
shell completions, and carries the release's
own `install_rust.sh` in `libexec` behind a `cerulion-install-rust` command,
which installs current stable Rust (1.95 or newer). Homebrew runs installs with `HOME` pointing at
a directory it deletes, so a formula cannot provision a Rust toolchain itself;
the caveat names that one command and the `PATH` line that follows it, and it
prints unconditionally, so `brew info cerulion` carries both before anyone
installs anything. `tools/scripts/test_render_homebrew_formula.sh`
renders the formula against a hand-written checksum file and checks it, so the
shape that reaches users can be checked without cutting a release; CI runs it
beside the installer self-test.

The formula points at `releases/download` URLs, which Homebrew fetches
unauthenticated, so a green job does not mean `brew install` works until the
repository is public.
