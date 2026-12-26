# Installation details

The [README](../README.md#install) has the commands for the install script, Homebrew and crates.io, and [APT installation](packaging/apt.md#apt-installation) has the Debian and Ubuntu recipe. This page holds the rest: what the installer does to your machine, how the Rust compiler is provisioned on each route, and the cases where a node build needs care.

## What the install script does

`tools/scripts/install.sh` runs these steps in order:

1. It downloads the release archive for your platform and verifies its SHA-256 checksum.
2. It provisions Rust, as described in the next section. A failure here stops the install before any binary is touched, so an existing Cerulion install stays as it was.
3. It places `cerulion`, `cerulion-netd`, `cerulion-connectd`, `cerulion-remoted` and `cerulion-rcpd` in `CERULION_INSTALL_DIR` (default `~/.cerulion/bin`). On Linux it also places `librmw_cerulion.so` and `libcerulion_heaphook.so` beside them: the ROS 2 Jazzy rmw that `cerulion ros2 run` and `cerulion ros2 launch` use, and the heap hook they preload into ROS 2 nodes. The macOS archives carry neither, because ROS 2 Jazzy has no macOS binaries. The installer does not place a Lyrical library; for ROS 2 Lyrical, each release also publishes `cerulion-rmw-lyrical-<version>-<target>.tar.gz` for Linux x86_64 and ARM64, holding the Lyrical `librmw_cerulion.so` and the heap hook: unpack it and set `CERULION_LIB_DIR` to the versioned folder inside it, the one that holds `librmw_cerulion.so`. It is built and tested in CI but has not been run on a robot. Earlier archives predate `cerulion-rcpd` (and v1.0.0 predates `cerulion-remoted` as well). Installing an older archive places the programs it carries, and removes a `cerulion-remoted` or `cerulion-rcpd` that a later release left in the install directory along with the installer's link to it. From 2.1.0 every archive also carries `harness/`, the agent harness tree, which the installer places beside the programs, where the CLI reads it. A `cerulion` built with `cargo install` has none beside it; the [harness guide](harness.md#try-it) says how it runs one. It replaces a `harness/` that its own install marker records placing, and an archive without one removes that tree. The installer treats that folder as its own for as long as its marker records placing one, so keep your own files elsewhere; an install whose rollback cannot put the previous tree back stops recording it, or, when it cannot rewrite the marker, warns you to move that folder away before the next install. Any other `harness/` in the install directory stops the install of an archive that carries one, before anything changes, and is otherwise left alone. The tree gets no group or other write, and neither does the install directory or any folder above it that the installer creates for it; an install directory that every user can already write is left as it is with a warning, because `cerulion rcp` then does not use the harness there.
4. Last, it puts the programs on the PATH:
   - It links `cerulion`, `cerulion-netd`, `cerulion-connectd`, `cerulion-remoted` and `cerulion-rcpd` into `~/.local/bin`, creating the directory if needed. The default `~/.profile` on Debian and Ubuntu puts that directory on the PATH of a bash or sh login once it exists. When `~/.local/bin` is not on the PATH of the shell running the installer, `/usr/local/bin` is on it and you can write there without `sudo`, the programs are linked there too, unless other accounts could not follow the link into the install directory (a root install under `/root`, or a macOS home directory) or a different `cerulion` is already on the PATH. They are also not linked there when another account could change what the links run: when `/usr/local/bin`, the install directory, a directory above either, or one of the programs (including the parent directories of a symlinked program's target) is group- or world-writable (a sticky `/tmp` included), is owned by an account other than root or you, or carries a macOS ACL that allows writes. The installer then prints a warning naming that directory or program, removes any existing links in `/usr/local/bin` that directly point to this install (leaving links alone with a warning if `/usr/local/bin` itself is unsafe to unlink in), and keeps only the `~/.local/bin` links. A name already taken by a file or another link is left alone, with a warning.
   - It writes `~/.cerulion/env` (and `env.fish`), which puts the install directory and, when this run installed Rust, `~/.cargo/bin` at the front of the PATH. It then adds one marked line that sources it to `~/.profile`, to the bash startup files that already exist, to `.zshenv` when zsh is present, and to fish's `conf.d` when fish is present. A rerun finds its line and adds nothing.
   - Its last line says what to do in the terminal you ran it from. A piped installer runs as a child process and cannot change that shell's PATH, so when `cerulion` (or Cargo) is not already found there, the line names the one command that fixes it, `. ~/.cerulion/env` (`source ~/.cerulion/env.fish` in fish). The README's one-liner ends with that command, so nothing more is needed. Otherwise the line says `cerulion` is ready.

   Set `CERULION_NO_MODIFY_PATH=1` (or pass `--no-modify-path`) to leave your startup files and `~/.local/bin` alone; the installer then prints the PATH line for you to add yourself.

If you interrupt a download or Rust setup, the installer stops the running
step before it exits. If you interrupt binary replacement, it stops the
replacement before restoring the previous binaries. If a restore fails, the
error names the directory holding the backups.

<!-- humble-rmw-archive:start -->
## ROS 2 Humble rmw archive

This archive holds the `rmw_cerulion` library built for ROS 2 Humble, plus the
heap hook it preloads. It is for `cerulion` <version> on Ubuntu 22.04 with
ROS 2 Humble. Use it with the `cerulion` CLI of the same version. The Linux
release archive and the Debian package carry the ROS 2 Jazzy library, which
refuses to load on Humble.

The files are in the folder `cerulion-rmw-humble-<version>-<target>`, where
`<target>` is `x86_64-unknown-linux-gnu` on amd64 or
`aarch64-unknown-linux-gnu` on arm64.

### Install

These steps apply once the release that ships this archive is published.
Install `cerulion` <version> first, then get this archive and its checksum
file from the same release, `v<version>`. The archive and the CLI must be
the same version.

On amd64:

```bash
curl -fsSLO https://github.com/cerulion-inc/cerulion/releases/download/v<version>/cerulion-rmw-humble-<version>-x86_64-unknown-linux-gnu.tar.gz
curl -fsSLO https://github.com/cerulion-inc/cerulion/releases/download/v<version>/cerulion-rmw-humble-<version>-x86_64-unknown-linux-gnu.tar.gz.sha256
sha256sum -c cerulion-rmw-humble-<version>-x86_64-unknown-linux-gnu.tar.gz.sha256
mkdir -p humble-rmw
tar xzf cerulion-rmw-humble-<version>-x86_64-unknown-linux-gnu.tar.gz -C humble-rmw
export CERULION_LIB_DIR="$PWD/humble-rmw/cerulion-rmw-humble-<version>-x86_64-unknown-linux-gnu"
```

On arm64:

```bash
curl -fsSLO https://github.com/cerulion-inc/cerulion/releases/download/v<version>/cerulion-rmw-humble-<version>-aarch64-unknown-linux-gnu.tar.gz
curl -fsSLO https://github.com/cerulion-inc/cerulion/releases/download/v<version>/cerulion-rmw-humble-<version>-aarch64-unknown-linux-gnu.tar.gz.sha256
sha256sum -c cerulion-rmw-humble-<version>-aarch64-unknown-linux-gnu.tar.gz.sha256
mkdir -p humble-rmw
tar xzf cerulion-rmw-humble-<version>-aarch64-unknown-linux-gnu.tar.gz -C humble-rmw
export CERULION_LIB_DIR="$PWD/humble-rmw/cerulion-rmw-humble-<version>-aarch64-unknown-linux-gnu"
```

`sha256sum -c` prints `OK`. `CERULION_LIB_DIR` must name the versioned
folder that holds `librmw_cerulion.so`, not the folder you unpacked into. If
it names the parent folder, `cerulion ros2 run` stops with exit code 69 and
`required Cerulion library missing: .../librmw_cerulion.so`.

Check that the folder holds the library:

```bash
ls "$CERULION_LIB_DIR/librmw_cerulion.so"
```

### Run

```bash
source /opt/ros/humble/setup.bash
cerulion ros2 run demo_nodes_cpp talker
```

Export `CERULION_LIB_DIR` in every shell that runs `cerulion ros2 run` or
`cerulion ros2 launch` on Humble.

### When CERULION_LIB_DIR is not set

Without `CERULION_LIB_DIR`, the CLI loads the Jazzy library beside the
`cerulion` binary. On Humble that library refuses to load, and the node exits
with code 250. The error contains:

```text
rmw_cerulion: this .so was built for a DIFFERENT ROS distro than this environment
...
Rebuild rmw_cerulion inside the runtime distro (bindgen against its installed headers), or fix ROS_DISTRO. entry=rmw_init_options_init baked_ros_distro=jazzy runtime_ros_distro=humble
```

You do not need to rebuild anything. Set `CERULION_LIB_DIR` to the versioned
folder of this archive, as shown above, and run the command again.

### What was tested

On Ubuntu 22.04, on amd64 and arm64, with `cerulion` <version> and this
archive: the C++ `demo_nodes_cpp` talker and listener exchanged messages, the
Python `demo_nodes_py` talker and listener exchanged messages, a recording of
`/chatter` played back with the same message count, and delivery record and
replay of the single-threaded C++ listener reported `identical`.
<!-- humble-rmw-archive:end -->

## Uninstall

```bash
curl -fsSL https://raw.githubusercontent.com/cerulion-inc/cerulion/main/tools/scripts/install.sh | sh -s -- --uninstall
```

This removes the programs, the libraries and the harness tree the installer placed from `~/.cerulion/bin` (or from the `--dir` or `CERULION_INSTALL_DIR` you installed with, which must carry the installer's marker), the links that point at them (including `/usr/local/bin` links that name the resolved physical install directory, even after that directory has already been removed), and, when the env file names that directory, the marked line in each startup file and then the two env files. It prints `Cerulion is uninstalled` only when all of that succeeded, says so when it found nothing to remove, and otherwise names what is left. `~/.cerulion` keeps your sign-in, keys and settings, and the copies of the harness `cerulion rcp` made under `~/.cerulion/harness/<version>`, one per version, each with its simulator install of about 4 GB; delete `~/.cerulion/harness` to remove the copies, or `~/.cerulion` to remove all of it. The Rust toolchain stays with rustup (`rustup self uninstall` removes rustup and every toolchain). A new terminal no longer finds `cerulion`; in the current one, run `hash -r` (bash) or `rehash` (zsh) if it still does.

## How the install script provisions Rust

Each release archive carries `install_rust.sh`, the helper that makes Rust 1.95 or newer available for building nodes. The script runs it before it places any binary:

- When the Rust that will build nodes reports Rust 1.95 or newer and its `cargo` runs, the helper says `Rust/Cargo <version> is ready.` and changes nothing. That is the `rustc` in `${CARGO_HOME:-$HOME/.cargo}/bin` when that directory holds both programs, since the script puts it first on your PATH, and otherwise the one on your PATH. This check turns rustup's automatic toolchain install off (`RUSTUP_AUTO_INSTALL=0`), and a toolchain file in the directory you run the script from does not apply.
- When rustup is already installed, the helper adds current stable beside your existing toolchains (`rustup toolchain install stable --profile minimal`), unless the stable you have is already 1.95 or newer. Stable becomes the default only when you have no default. An older default is kept, and the helper says how to select stable: `rustup default stable`, or `RUSTUP_TOOLCHAIN=stable cerulion node build <node>` for one build.
- When rustup is on your PATH as a wrapper script that ignores its invoked name (such as Homebrew's `rustup`), the helper links `rustc` and `cargo` in `${CARGO_HOME:-$HOME/.cargo}/bin` to the sibling `rustc` and `cargo` wrappers (preferring Homebrew's version-stable `opt/<formula>/bin` path) rather than symlinking them to the `rustup` wrapper itself. Pre-existing files, links and rustup defaults are left unchanged, and a failed setup removes any proxy links it created during that run.
- When there is neither Rust nor rustup, the helper downloads the official rustup installer from `sh.rustup.rs`, which installs rustup with the minimal profile, then adds current stable through that rustup and makes it the default, so nothing further is needed. The rustup installer's stdout (its note on setting PATH, which the install script does for you, and, with rustup 1.29 on Linux, a block of Cargo build-script lines) is shown only when it fails; rustup's info, warning and error lines and the toolchain's download progress stay on your terminal.
- The Rust step honors `CARGO_HOME` and `RUSTUP_HOME`. Without `HOME`, set those two and `CERULION_INSTALL_DIR` to absolute paths first.
- When there is no rustup, a Rust that is older than 1.95 or has no working Cargo is left alone: the script stops there without replacing any binary. Upgrade it with the tool that installed it, or add [rustup](https://rustup.rs) first.
- The Rust step writes no startup file of its own; the one PATH line comes from the install script.

## Rust on the other routes

Homebrew and the Debian package do not provision Rust. Both carry `cerulion-install-rust`, which sets up Rust 1.95 or newer the same way the script does, installing current stable when none is ready; run it once, then put `${CARGO_HOME:-$HOME/.cargo}/bin` on your PATH.

An archive you unpack by hand carries the same helper as `install_rust.sh`:

```bash
sh install_rust.sh
```

The 2.1.0 and 2.0.0 release binaries are built with Rust 1.95.0 and the 1.0.0 binaries were built with Rust 1.93.0, each pinned in the [artifact build workflow](../.github/workflows/release-artifacts.yml) at the release's tag. The workspace's minimum is Rust 1.95, and a node does not need the compiler that built the CLI.

## Homebrew

```bash
brew tap cerulion-inc/cerulion
brew install cerulion-inc/cerulion/cerulion
```

The formula lives in the tap repository `cerulion-inc/homebrew-cerulion` and tracks stable releases. It installs `cerulion`, `cerulion-netd`, `cerulion-connectd`, `cerulion-remoted`, `cerulion-rcpd` and the agent harness tree from the release archive. If Homebrew refuses to load the formula from this tap, run `brew trust --formula cerulion-inc/cerulion/cerulion` and try again. `brew trust` is Homebrew's own command for formulae from a tap that Homebrew does not ship, and `brew help trust` describes it. On Linux the formula carries `rmw_cerulion`. No macOS package does, because ROS 2 Jazzy has no macOS binaries. The formula does not provision Rust: run `cerulion-install-rust` once, as [Rust on the other routes](#rust-on-the-other-routes) describes.

## What the Debian package requires and ships

The package depends on `libc6 (>= 2.31)`, `libstdc++6` and `libgcc-s1`, so it installs on Ubuntu 20.04 and later, Debian 11 and later, or another distribution with glibc 2.31 or newer; `apt` refuses the install on an older release. ROS 2 is a `Suggests` (`ros-jazzy-ros-base`), not a dependency: the rmw is loaded by a ROS 2 process and links no ROS library of its own. The rmw works where ROS 2 Jazzy works, Ubuntu 24.04 with `ros-jazzy-ros-base` installed. The rmw library is built in the ROS 2 Jazzy image and is not held to the 2.31 floor: on Ubuntu 20.04 the CLI, the daemons and the heap hook run while the packaged rmw needs a newer glibc and does not load; on Ubuntu 22.04 the packaged Jazzy rmw loads and its distro check refuses it under `ROS_DISTRO=humble`, naming the `cerulion-rmw-humble` package. On a host without ROS 2 the CLI installs, and `cerulion ros2 run` and `cerulion ros2 launch` exit with an error saying `ros2` was not found on `PATH`.

The package installs `cerulion`, `cerulion-netd`, `cerulion-connectd`, `cerulion-remoted` and `cerulion-rcpd` into `/usr/bin`, with `librmw_cerulion.so`, `libcerulion_heaphook.so`, the `cerulion-install-rust` helper and, from 2.1.0, the agent harness tree `/usr/bin/harness` beside them. Earlier packages predate `cerulion-rcpd` (and v1.0.0 predates `cerulion-remoted`). Every release archive, and the package built from it, also carries four license files, because the binaries statically link their dependency graph and most of those licenses require their text and copyright notice to travel with a binary:

| File | What it is |
|---|---|
| `LICENSE` | The AGPL-3.0-only text the combined work is under. |
| `NOTICE` | Attribution for the components a reader is most likely to care about, including the vendored ROS 2 message packages. |
| `LICENSE-BSD-3-CLAUSE` | The BSD text that seven of those message packages require. |
| `THIRD-PARTY-LICENSES.md` | The generated inventory of every crate linked into the binaries, grouped by license, with each license text reproduced once. |

In the archive the four sit at the top level beside the binaries. The package installs them into `/usr/share/doc/cerulion/`, beside a `copyright` file that names each of them by path. The [APT packaging notes](packaging/apt.md) cover how the package is built and verified.

## The C toolchain

Building nodes needs a C toolchain, installed before rustup. On Debian and Ubuntu: `sudo apt-get install -y curl git build-essential`. On macOS: `xcode-select --install`. An `apt-get install cerulion` pulls a C toolchain in through the package's Recommends; installing the `.deb` by hand with `dpkg -i` does not.

## Build nodes with a supported Rust compiler

Nodes use stable boundary major 1 and load across Rust compiler versions. Build them with Rust 1.95 or newer and the C toolchain described above. The compiler does not have to match the CLI. To move a workspace made by Cerulion 2.0, follow the migration steps in the [2.1.0 release notes](../CHANGELOG.md#210---2026-11-21); a workspace made by Cerulion 1.0 takes the steps in the [2.0.0 release notes](../CHANGELOG.md#200---2026-11-12) first. Both rebuild each node with `cerulion node build <node>`, and the 2.1.0 steps then restart `cerulion-netd`. The loader names that rebuild for any library built against an earlier node interface.

A new workspace names no compiler: `cerulion workspace create` and `cerulion workspace init` write no `rust-toolchain.toml`, so Cargo and rustup select one as they do anywhere else. A toolchain file you add, and rustup overrides, keep their usual precedence, and an existing toolchain file is left as it is.

## When Rust is missing

`cerulion workspace create`, `cerulion workspace init` and `cerulion node build` check for Rust 1.95 or newer: the `cargo` on your PATH and the compiler it uses (`RUSTC`, then `CARGO_BUILD_RUSTC`, else `rustc`), with rustup's automatic toolchain install turned off. On a terminal, where stdin and stderr are both terminals, a missing or older Rust is offered for install:

```text
Rust 1.95 or newer is needed to build nodes. Install it now? [Y/n]
```

Enter or `y` runs `cerulion-install-rust` when it is on your PATH or beside `cerulion`. Without it, the CLI adds stable through the rustup you already have, or runs the official rustup installer with `-y` and the minimal profile, leaving your shell startup files alone, and adds stable through the rustup it installed; the installer's stdout is shown only when it fails. Then it checks again and carries on with the command. When the new Cargo is only in `${CARGO_HOME:-$HOME/.cargo}/bin`, `node build` uses it from there and says how to put it on your PATH.
When your PATH has no `cargo` but one is installed in `$CARGO_HOME/bin`, or in `~/.cargo/bin` when `CARGO_HOME` is unset, `node build` uses that `cargo` the same way, even if this command did not install it. A `cargo` on your PATH still wins.

Off a terminal, or after a no, nothing is installed: the CLI prints the command that installs Rust, and `node build` then fails with the same error and exit code as without the check. Workspace creation needs no Rust itself, so it still succeeds. When no rustup is found on your PATH or in Cargo's home, an older Rust is not offered an install; the CLI says how to upgrade it. An older Rust that a `rust-toolchain.toml` (or `rust-toolchain`) in the workspace or above it selects is not offered one either: the CLI names the file, which you can make name `stable` or remove. When Cargo is installed in Cargo's home but your PATH does not include it, the CLI names the PATH line to add. A compiler that reports no release is left to Cargo's own error, except rustup with no default toolchain, which is offered stable.
