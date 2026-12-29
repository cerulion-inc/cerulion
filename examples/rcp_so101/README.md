# rcp_so101

Experimental: not in any release; build from source. Measured on macOS
(Apple silicon) only.

One SO-101 arm on a kitchen table, simulated by MuJoCo 4.0.1, as a Cerulion
workspace. The World runs in a viewer window, publishes the arm's joints, two
camera streams and the true pose of every object on the table, and moves the
arm to the joint setpoints it receives.

```
/so101/world/joint_target  sensor_msgs/JointState (position = setpoint per named joint)
   │
   ▼
mujoco_world ──► /so101/world/joint_state  sensor_msgs/JointState, 100 Hz, stamped with simulation time
     │       ├─► /so101/cameras/front      sensor_msgs/CompressedImage, PNG 640x480, 5 Hz
     │       ├─► /so101/cameras/wrist      sensor_msgs/CompressedImage, PNG 640x480, 5 Hz
     │       └─► /world/truth              std_msgs/String, JSON object poses, 10 Hz
     ▼
MuJoCo worker (Python, its own process): physics, viewer, cameras
```

- **The scene** (`scene/kitchen.xml`) includes the MuJoCo Menagerie SO-101
  model unchanged and adds a table, a spice jar, a mug, a plate and the fixed
  `front` camera. The `wrist` output is the model's `wrist_cam`.
- **Joint names** are the URDF's: `shoulder_pan`, `shoulder_lift`,
  `elbow_flex`, `wrist_flex`, `wrist_roll`, `gripper`.
- **The worker** (`nodes/mujoco_world/worker/world.py`) steps the physics at
  the model timestep (5 ms), paced to the wall clock. It checks at start that
  the scene's actuated joints are exactly the URDF's moving joints, renders
  both cameras every 200 ms of simulation time from time 0 on its own thread
  (the physics never waits for a render), and applies each setpoint to that
  joint's position actuator. `nodes/mujoco_world/worker/wire.py` holds the
  byte protocol.
- **Headless** (`--headless`), the worker still renders both cameras
  offscreen, through the OpenGL backend MuJoCo reads from `MUJOCO_GL`. A
  `MUJOCO_GL` you set is kept. Otherwise macOS uses MuJoCo's default (CGL),
  Linux with a display uses MuJoCo's default (GLFW), and Linux with no display
  (`DISPLAY` and `WAYLAND_DISPLAY` unset) uses `egl`, which needs an EGL driver
  for your GPU. A headless run on Linux is not tested.
- **`mujoco_world`** (`nodes/mujoco_world/`) is an `external` node. Its
  `external_source()` starts the worker as a child process and hands the
  runtime its end of their socket, so each worker frame wakes the node.
- **Setpoints.** Each `joint_target` frame sets every joint it names (`name`
  and `position`, one position per name, in rad); a joint keeps its newest
  setpoint until another frame names it, and starts holding its start pose. A
  frame that names an unknown joint, names one joint twice, has a position
  count other than its name count, or carries a non-finite position is refused
  whole and logged. MuJoCo clamps a setpoint to the joint's control range. The
  World does not limit speed. It reads up to 16 frames per tick; older ones are
  dropped, counted and logged.
- **`/world/truth`** is MuJoCo's own pose of each free object:
  `{"sim_time_ns": <ns>, "objects": {"<name>": {"pos": [x, y, z], "quat": [w, x, y, z]}}}`,
  in m, world frame, objects sorted by name.

## Set it up

You need [uv](https://docs.astral.sh/uv/) and Python 3 on PATH. From this
directory:

```bash
uv sync --project sim                 # Python 3.12 environment with mujoco 4.0.1, in sim/.venv
python3 -I tools/fetch_assets.py      # the pinned model files, into assets/ and body/
cerulion node build mujoco_world --release
cerulion graph validate sim
```

`tools/fetch_assets.py` downloads each file that `assets.lock` names from its
upstream repository at the pinned commit and keeps it only when its sha256
matches. It validates the whole lock before changing anything. After that validation, a
pinned file that does not match its digest is removed, and if its replacement
cannot be fetched, verified or written the run exits 1. It then
copies the URDF to `body/robot.urdf` and each mesh the URDF names to
`body/assets/`, so a URDF loader opens `body/robot.urdf` as it is.

The node starts the worker with `sim/.venv/bin/mjpython` on macOS (the viewer
needs it) and `sim/.venv/bin/python` elsewhere. To use another interpreter
with `mujoco==4.0.1` installed, set `MUJOCO_WORLD_PYTHON` to its path before
`cerulion graph run`.

## Run it

```bash
cerulion graph run sim --release                   # viewer window; Ctrl+C stops it
cerulion graph run sim --release headless:=true    # no window
```

In a second terminal:

```bash
cerulion topic hz /so101/cameras/front
cerulion topic echo /world/truth
cerulion topic pub /so101/world/joint_target sensor_msgs/JointState \
  '{name: [shoulder_pan, gripper], position: [0.8, 0.2]}'
```

The arm turns and the gripper closes in the viewer. Closing the viewer window
stops the run. When the worker exits without that (for example the assets are
not fetched, so it cannot load the scene; its error is in the log), the run
stops by itself and `cerulion graph run` exits with status 3, naming the
`mujoco_world` error.

## Record and replay

```bash
cerulion graph run sim --release --record           # Ctrl+C stops it and finalizes the bag
cerulion bag play recordings/sim_<ts>.mcap --resim all --verify
```

A resim never calls `external_source()`, so it starts no worker and opens no
window: the World's frames are recorded inputs, fed to the nodes that read
them. With the World as the only node, nothing reads them, so the verdict
compares no topic (`0/0`) and says so in its `NOTE:` lines.

## Scope

- The simulation runs in real time on the wall clock. Two live runs with the
  same setpoints are not identical frame for frame; the recording is what a
  replay re-executes.
- When the node falls behind its worker, it publishes only the newest frame of
  each kind and counts the others (`superseded_frames` in its stop line).
- The objects are rigid primitives. The model's joint limits and actuator
  gains are Menagerie's; the URDF's effort and velocity limits are not
  enforced by the simulation.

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

The scene file, the node and the worker are this repository's.

## Tests

```bash
sim/.venv/bin/python -B -I -m unittest discover -s tools -v
sim/.venv/bin/python -B -I -m unittest discover -s nodes/mujoco_world/worker -v
cargo test -p mujoco_world --lib
```

With `python3` instead of the environment's interpreter, the tests that need
MuJoCo or the fetched assets are skipped: the scene load, the load of
`body/robot.urdf` with all its meshes, and a two-second headless run of the
worker, which checks the joint, truth and camera cadence in simulation time
and that a setpoint moves its joint. The others check the asset fetcher, the
scene against `assets.lock`, the worker's frames and its headless OpenGL
backend choice, the node's protocol decoder and setpoint rule against
hand-written bytes, the node's socket handling and what each of its four
outputs delivers against a scripted worker, and that the graph, the scene and
the node name the same topics and cameras.
