# Test a Humble rmw build from a GitHub Actions run

For contributors who test an unpublished `Release artifacts` build, such as a
manual run with `smoke_tag` empty. Users installing from a release follow
[the Humble archive steps in the install docs](../install.md#ros-2-humble-rmw-archive).
Those steps download from a GitHub Release, which does not hold a run's
artifacts.

Download the CLI and the Humble archive from the same run. The Humble archive
is built with that run's libraries, so a CLI from another run or release is
not what the run checked.

## Download

You need the GitHub CLI, signed in with `gh auth login`, and read access to
`cerulion-inc/cerulion`. Set the run id:

```bash
RUN_ID=<run id>
```

Find the version from the artifact names:

```bash
gh api "repos/cerulion-inc/cerulion/actions/runs/$RUN_ID/artifacts" --jq '.artifacts[].name'
```

The CLI is in one of two artifacts. The tarball artifact
`cerulion-<version>-x86_64-unknown-linux-gnu` holds
`cerulion-<version>-x86_64-unknown-linux-gnu.tar.gz` and its `.sha256` file.
The Debian package artifact `cerulion-<version>-x86_64-unknown-linux-gnu-deb`
holds `cerulion_<version>_amd64.deb` and its `.sha256` file. The Humble
archive is in `cerulion-rmw-humble`, which holds
`cerulion-rmw-humble-<version>-x86_64-unknown-linux-gnu.tar.gz` and
`cerulion-rmw-humble-<version>-aarch64-unknown-linux-gnu.tar.gz`, each with
its `.sha256` file. There is no `cerulion-rmw-humble` Debian package in
these artifacts.

On x86_64:

```bash
gh run download "$RUN_ID" -R cerulion-inc/cerulion -n cerulion-<version>-x86_64-unknown-linux-gnu -D cli-tar
gh run download "$RUN_ID" -R cerulion-inc/cerulion -n cerulion-<version>-x86_64-unknown-linux-gnu-deb -D cli-deb
gh run download "$RUN_ID" -R cerulion-inc/cerulion -n cerulion-rmw-humble -D humble
ls cli-tar cli-deb humble
```

Download only the CLI artifact you will install.

## Checksums

```bash
(cd cli-tar && sha256sum -c cerulion-<version>-x86_64-unknown-linux-gnu.tar.gz.sha256)
(cd cli-deb && sha256sum -c cerulion_<version>_amd64.deb.sha256)
(cd humble && sha256sum -c cerulion-rmw-humble-<version>-x86_64-unknown-linux-gnu.tar.gz.sha256)
```

Each prints `OK`. If an artifact has no `.sha256` file, record
`sha256sum <file>` in the test notes. There is no published checksum to
compare it with, so say that the checksum was not verified.

## Install the CLI

From the tarball:

```bash
mkdir -p cli
tar xzf cli-tar/cerulion-<version>-x86_64-unknown-linux-gnu.tar.gz -C cli
export PATH="$PWD/cli/cerulion-<version>-x86_64-unknown-linux-gnu:$PATH"
cerulion --version
```

From the Debian package, by local path:

```bash
sudo apt-get install -y ./cli-deb/cerulion_<version>_amd64.deb
command -v cerulion
cerulion --version
```

`apt-get install ./file.deb` installs the dependencies from the configured
apt sources. It does not need a Cerulion apt source.

## Unpack the Humble archive and run

```bash
mkdir -p humble-rmw
tar xzf humble/cerulion-rmw-humble-<version>-x86_64-unknown-linux-gnu.tar.gz -C humble-rmw
export CERULION_LIB_DIR="$PWD/humble-rmw/cerulion-rmw-humble-<version>-x86_64-unknown-linux-gnu"
ls "$CERULION_LIB_DIR/librmw_cerulion.so" "$CERULION_LIB_DIR/libcerulion_heaphook.so"
source /opt/ros/humble/setup.bash
cerulion ros2 run demo_nodes_cpp talker
```

`CERULION_LIB_DIR` must name the versioned folder that holds
`librmw_cerulion.so`. The parent folder `humble-rmw` makes
`cerulion ros2 run` exit 69. Without `CERULION_LIB_DIR`, the CLI loads the
Jazzy library installed beside it, which refuses to load on Humble and exits
250.

To see which library a running node loaded:

```bash
grep -o '/.*librmw_cerulion.so' /proc/$(pgrep -n -x talker)/maps | sort -u
sha256sum "$CERULION_LIB_DIR/librmw_cerulion.so"
```

Run this while the talker is still running; `pgrep` matches the `talker`
process itself, not the `ros2 run` wrapper. The path ends in the versioned
Humble folder. To see the heap hook load, start the talker with
`CERULION_HEAPHOOK_DEBUG=1`. It prints a
line ending in `heap hook loaded: abi v2 won_malloc=1`, and the maps of the talker
list `libcerulion_heaphook.so` from the same folder. If the archive folder has
no `libcerulion_heaphook.so`, the talker still runs and publishes, but that
line is missing and no heap hook is mapped.
