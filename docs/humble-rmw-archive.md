# ROS 2 Humble rmw archive

This archive holds the `rmw_cerulion` library built for ROS 2 Humble, plus the
heap hook it preloads. It is for `cerulion` @VERSION@ on Ubuntu 22.04 with
ROS 2 Humble. Use it with the `cerulion` CLI of the same version. The Linux
release archive and the Debian package carry the ROS 2 Jazzy library, which
refuses to load on Humble.

The files are in the folder `cerulion-rmw-humble-@VERSION@-<target>`, where
`<target>` is `x86_64-unknown-linux-gnu` on amd64 or
`aarch64-unknown-linux-gnu` on arm64.

## Install

These steps apply once the release that ships this archive is published.
Install `cerulion` @VERSION@ first, then get this archive and its checksum
file from the same release, `v@VERSION@`. The archive and the CLI must be
the same version.

On amd64:

```bash
curl -fsSLO https://github.com/cerulion-inc/cerulion/releases/download/v@VERSION@/cerulion-rmw-humble-@VERSION@-x86_64-unknown-linux-gnu.tar.gz
curl -fsSLO https://github.com/cerulion-inc/cerulion/releases/download/v@VERSION@/cerulion-rmw-humble-@VERSION@-x86_64-unknown-linux-gnu.tar.gz.sha256
sha256sum -c cerulion-rmw-humble-@VERSION@-x86_64-unknown-linux-gnu.tar.gz.sha256
mkdir -p humble-rmw
tar xzf cerulion-rmw-humble-@VERSION@-x86_64-unknown-linux-gnu.tar.gz -C humble-rmw
export CERULION_LIB_DIR="$PWD/humble-rmw/cerulion-rmw-humble-@VERSION@-x86_64-unknown-linux-gnu"
```

On arm64:

```bash
curl -fsSLO https://github.com/cerulion-inc/cerulion/releases/download/v@VERSION@/cerulion-rmw-humble-@VERSION@-aarch64-unknown-linux-gnu.tar.gz
curl -fsSLO https://github.com/cerulion-inc/cerulion/releases/download/v@VERSION@/cerulion-rmw-humble-@VERSION@-aarch64-unknown-linux-gnu.tar.gz.sha256
sha256sum -c cerulion-rmw-humble-@VERSION@-aarch64-unknown-linux-gnu.tar.gz.sha256
mkdir -p humble-rmw
tar xzf cerulion-rmw-humble-@VERSION@-aarch64-unknown-linux-gnu.tar.gz -C humble-rmw
export CERULION_LIB_DIR="$PWD/humble-rmw/cerulion-rmw-humble-@VERSION@-aarch64-unknown-linux-gnu"
```

`sha256sum -c` prints `OK`. `CERULION_LIB_DIR` must name the versioned
folder that holds `librmw_cerulion.so`, not the folder you unpacked into. If
it names the parent folder, `cerulion ros2 run` stops with exit code 69 and
`required Cerulion library missing: .../librmw_cerulion.so`.

Check that the folder holds the library:

```bash
ls "$CERULION_LIB_DIR/librmw_cerulion.so"
```

## Run

```bash
source /opt/ros/humble/setup.bash
cerulion ros2 run demo_nodes_cpp talker
```

Export `CERULION_LIB_DIR` in every shell that runs `cerulion ros2 run` or
`cerulion ros2 launch` on Humble.

## When CERULION_LIB_DIR is not set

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

## What was tested

On Ubuntu 22.04, on amd64 and arm64, with `cerulion` @VERSION@ and this
archive: the C++ `demo_nodes_cpp` talker and listener exchanged messages, the
Python `demo_nodes_py` talker and listener exchanged messages, a recording of
`/chatter` played back with the same message count, and delivery record and
replay of the single-threaded C++ listener reported `identical`.
