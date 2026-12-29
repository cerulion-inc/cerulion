# rcp_so101

Experimental: not in any release; build from source. Measured on macOS
(Apple silicon) only.

One SO-101 arm on a kitchen table, simulated by MuJoCo 4.0.1. This workspace
holds the scene, the pinned upstream model files it needs, the Python
environment and the MuJoCo worker that runs it.

- **The scene** (`scene/kitchen.xml`) includes the MuJoCo Menagerie SO-101
  model unchanged and adds a table, a spice jar, a mug, a plate and the fixed
  `front` camera. The model's own `wrist_cam` is the second camera. The `home`
  keyframe holds the arm above the table with the gripper open.
- **Joint names** are the URDF's: `shoulder_pan`, `shoulder_lift`,
  `elbow_flex`, `wrist_flex`, `wrist_roll`, `gripper`. The scene's actuated
  joints are exactly the URDF's moving joints.
- **The worker** (`nodes/mujoco_world/worker/world.py`) steps the physics at
  the model timestep (5 ms), paced to the wall clock, with the viewer window
  open unless `--headless`. Over one socket on its stdin and stdout it sends
  the joint state every 10 ms, every free object's pose as JSON every 100 ms
  and a PNG of both cameras every 200 ms of simulation time from time 0,
  rendered on its own thread so the physics never waits for a render. It
  applies each setpoint it reads to that joint's position actuator.
  `nodes/mujoco_world/worker/wire.py` holds the byte protocol.
- **Headless** (`--headless`), the worker still renders both cameras
  offscreen, through the OpenGL backend MuJoCo reads from `MUJOCO_GL`. A
  `MUJOCO_GL` you set is kept. Otherwise macOS uses MuJoCo's default (CGL),
  Linux with a display uses MuJoCo's default (GLFW), and Linux with no display
  (`DISPLAY` and `WAYLAND_DISPLAY` unset) uses `egl`, which needs an EGL driver
  for your GPU. A headless run on Linux is not tested.

## Set it up

You need [uv](https://docs.astral.sh/uv/) and Python 3 on PATH. From this
directory:

```bash
uv sync --project sim                 # Python 3.12 environment with mujoco 4.0.1, in sim/.venv
python3 -I tools/fetch_assets.py      # the pinned model files, into assets/ and body/
```

`tools/fetch_assets.py` downloads each file that `assets.lock` names from its
upstream repository at the pinned commit and keeps it only when its sha256
matches. It validates the whole lock before changing anything. After that validation, a
pinned file that does not match its digest is removed, and if its replacement
cannot be fetched, verified or written the run exits 1. It then
copies the URDF to `body/robot.urdf` and each mesh the URDF names to
`body/assets/`, so a URDF loader opens `body/robot.urdf` as it is.

## Upstream files and licenses

Each source's license is one of the files `tools/fetch_assets.py` fetches.

| What | Source | License |
|---|---|---|
| SO-101 MJCF model and meshes (`assets/mujoco_menagerie/robotstudio_so101/`) | [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie), `robotstudio_so101`, commit `3abca2e302625cec9429c49806121ea2855cef81` | Apache-2.0 |
| SO-101 URDF and its meshes (`body/robot.urdf` and `body/assets/`, copies of the files in `assets/so_arm100/`) | [SO-ARM100](https://github.com/TheRobotStudio/SO-ARM100), `Simulation/SO101/so101_new_calib.urdf` and `Simulation/SO101/assets/`, commit `5f6d2b876a53a4872e405b991dd925556c9e38a4` | Apache-2.0 |
| MuJoCo 4.0.1 (`mujoco`, `mujoco-core`, `mujoco-studio`, `mujoco-studio-wasm`) | PyPI, pinned in `sim/uv.lock` | Apache-2.0 |
| `glfw` | PyPI, pinned in `sim/uv.lock` | MIT |
| `numpy` | PyPI, pinned in `sim/uv.lock` | BSD-3-Clause, with bundled parts under 0BSD, MIT, Zlib and CC0-1.0 |
| `pyopengl` | PyPI, pinned in `sim/uv.lock` | BSD |
| `websockets` | PyPI, pinned in `sim/uv.lock` | BSD-3-Clause |

The scene file and the worker are this repository's.

## Tests

```bash
sim/.venv/bin/python -B -I -m unittest discover -s tools -v
sim/.venv/bin/python -B -I -m unittest discover -s nodes/mujoco_world/worker -v
```

They check the asset fetcher against a local folder, that the scene includes
only files `assets.lock` pins, the worker's frames and PNG encoder against
hand-written bytes, and its headless OpenGL backend choice. With the
environment's interpreter and the fetched assets they also load the scene and
check its joints, both cameras and the three objects, load `body/robot.urdf`
with all its meshes, and run the worker headless for two seconds of
simulation time: the joint, truth and camera frames keep their cadence from
time 0 and a setpoint moves its joint. With `python3` those three tests are
skipped.
