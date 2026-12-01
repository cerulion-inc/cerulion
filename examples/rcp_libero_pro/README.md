# rcp_libero_pro

Experimental; build from source. Uses Apple CGL offscreen rendering on macOS
and OSMesa or EGL on Linux x86-64 through the same Python 3.10 environment and
universal `sim/uv.lock`.

A pinned Franka Emika Panda arm running unmodified LIBERO-PRO benchmark cells
under MuJoCo 3.2.3 and robosuite 1.4.0, packaged as a Cerulion workspace for
RCP 2 (`cerulion-rcpd`).

```
/libero/world/joint_target  sensor_msgs/JointState (position = setpoint per named joint)
   |
   v
libero_world ---> /libero/world/joint_state     sensor_msgs/JointState, 20 Hz, sim time
     |       +--> /libero/cameras/agentview     sensor_msgs/CompressedImage, RGB PNG 256x256, 5 Hz
     |       +--> /libero/cameras/wrist         sensor_msgs/CompressedImage, RGB PNG 256x256, 5 Hz
     |       +--> /libero/cameras/wrist/depth   sensor_msgs/CompressedImage, 16-bit PNG 256x256, 5 Hz (when enabled)
     |       +--> /world/truth                  std_msgs/String, JSON task and object truth, 10 Hz
     v
MuJoCo 3.2.3 worker (Python 3.10, isolated subprocess)
```

## Design and parity

- **Default RGB-only benchmark parity.** `rcp.yaml` registers `agentview` and
  `wrist` RGB cameras only and omits `driver.depth`, matching the RGB-only
  sensor surface of the LIBERO-PRO benchmark. `/world/truth` is published on
  the local bus for external evaluation only and is excluded from both RCP
  manifests.
- **Optional wrist RGB-D.** `rcp-depth.yaml` adds `driver.depth.wrist` and
  carries its own release-fixture digest. Enable worker depth rendering with
  `CERULION_LIBERO_DEPTH=1` or graph arg `depth:=true`. Only `wrist` has static
  calibration in `body/robot-card.yaml` because `agentview` moves across LIBERO
  scene classes while `wrist` is fixed to `panda_hand`.
- **Joint names and limits.** All nine moving joints match the pinned Franka
  Panda URDF (`panda_joint1` through `panda_joint7`, `panda_finger_joint1`, and
  `panda_finger_joint2`) and match robosuite's MuJoCo joint bounds. The worker
  converts robosuite's mirrored second finger axis into URDF coordinates.
- **Pinned benchmark cells.** `scene/cells.json` indexes all 80 tasks (160
  SHA-256 pinned `.bddl` and `.pruned_init` files in
  `scene/LIBERO-PRO-data.sha256`). Select a cell with `CERULION_LIBERO_CELL`
  (default `pro_object_swap_t00_i00`). Unpinned cells, modified checkouts,
  untracked Python overrides, or digest mismatches fail closed before the
  worker announces readiness.

## Set it up

You need `uv` and Python 3 on `PATH`. Run the commands below from this
directory (`examples/rcp_libero_pro`):

```bash
python3 -I tools/fetch_assets.py --with-benchmark --install-venv
```

To reuse an existing local benchmark checkout (`LIBERO`, `LIBERO-PRO`, and the
160 dataset files) without re-downloading, pass `--bench-from DIR`. The fetcher
materializes only the pinned git commits and copies only SHA-256 verified data
files.

Build both nodes and validate the graph using the Cerulion CLI built from this
checkout:

```bash
cerulion node build libero_world
cerulion node build panda_driver
cerulion graph validate sim
```

## Run it

From `examples/rcp_libero_pro`, serve RCP 2 over stdio MCP in default RGB-only
mode:

```bash
CERULION_RCP=2 CERULION_LIBERO_CELL=pro_object_swap_t00_i00 \
  cerulion rcp --sim --workspace .
```

To run optional wrist RGB-D mode (`locate` enabled on `wrist`) from
`examples/rcp_libero_pro`, start the graph first in one terminal and wait for
`LIBERO World ready`, then start `cerulion-rcpd` in a second terminal:

```bash
CERULION_LIBERO_DEPTH=1 CERULION_LIBERO_CELL=pro_object_swap_t00_i00 \
  cerulion graph run sim --network off
CERULION_RCP=2 cerulion-rcpd --manifest rcp-depth.yaml
```

## Record and replay

`cerulion rcp --sim --workspace .` records an `.mcap` bag automatically. Verify
deterministic replay of `panda_driver` against any recorded bag:

```bash
cerulion bag play "$bag" --resim all --verify
```

Resim skips `external_source()`, starts no Python worker, and verifies
byte-identical reproduction of `/libero/rcp/outcome`, `/libero/rcp/observation`,
and `/libero/world/joint_target`.

## Upstream files and licenses

| What | Source | License |
|---|---|---|
| Franka Panda URDF and meshes (`body/robot.urdf`, `body/meshes/`) | `Gepetto/example-robot-data`, `robots/panda_description`, commit `6249cab1cdffa4fadb9a53dda964a50d79c5eaaf` | BSD-3-Clause |
| LIBERO (`assets/bx/LIBERO`) | `Lifelong-Robot-Learning/LIBERO`, commit `8f1084e3132a39270c3a13ebe37270a43ece2a01` | MIT |
| LIBERO-PRO (`assets/bx/LIBERO-PRO`) | `Zxy-MLlab/LIBERO-PRO`, commit `eafdb809426b13153aa1e4c42d6601844217dfec` | MIT |
| LIBERO-PRO task data (160 files) | Hugging Face `zhouxueyang/LIBERO-Pro`, revision `c86fc3b8293185a6f373677018ff3e37f8391602` | MIT |
| Python 3.10 runtime (`mujoco==3.2.3`, `robosuite==1.4.0`, `numpy==1.22.4`, `torch==2.14.1`) | Pinned in `sim/uv.lock` | Apache-2.0 / MIT / BSD-3-Clause |

## Tests

From `examples/rcp_libero_pro`:

```bash
python3 -I -B -m unittest discover -s tools -v
sim/.venv/bin/python -I -B -m unittest discover -s nodes/libero_world/worker -v
cargo test --manifest-path Cargo.toml -p libero_world -p panda_driver
python3 -I -B tools/verify_e2e.py
```
