# rcp_so101

Experimental: not in any release; build from source. Measured on macOS
(Apple silicon) only.

One SO-101 arm on a kitchen table, simulated by MuJoCo 4.0.1, as a Cerulion
workspace. The World runs in a viewer window, publishes the arm's joints,
colour and depth from two cameras, and the true pose of every object on the
table. It moves the arm to the joint setpoints it receives.

```
/so101/world/joint_target  sensor_msgs/JointState (position = setpoint per named joint)
   │
   ▼
mujoco_world ──► /so101/world/joint_state  sensor_msgs/JointState, 100 Hz, stamped with simulation time
     │       ├─► /so101/cameras/front         sensor_msgs/CompressedImage, colour PNG 640x480, 5 Hz
     │       ├─► /so101/cameras/wrist         sensor_msgs/CompressedImage, colour PNG 640x480, 5 Hz
     │       ├─► /so101/cameras/front/depth   sensor_msgs/CompressedImage, 16-bit PNG 640x480, 5 Hz
     │       ├─► /so101/cameras/wrist/depth   sensor_msgs/CompressedImage, 16-bit PNG 640x480, 5 Hz
     │       └─► /world/truth                 std_msgs/String, JSON object poses, 10 Hz
     ▼
MuJoCo worker (Python, its own process): physics, viewer, cameras
```

- **The scene** (`scene/kitchen.xml`) includes the MuJoCo Menagerie SO-101
  model unchanged and adds a table, a spice jar, a mug, a plate and the fixed
  `front` camera. The `wrist` output is the model's `wrist_cam`. The scene
  enables MuJoCo's no-slip solver to prevent drift from soft friction while
  the jaws hold an object under steady squeeze.
- **Joint names** are the URDF's: `shoulder_pan`, `shoulder_lift`,
  `elbow_flex`, `wrist_flex`, `wrist_roll`, `gripper`.
- **Depth.** Each `/depth` message has format `16UC1; png compressed` and
  holds a 16-bit greyscale PNG. A pixel is the distance along the camera's
  optical axis in millimetres, rounded to the nearest integer. Zero marks
  no surface within the far clip or an invalid or out-of-range sample.
  Pixels line up with the colour image from the same camera, and both
  headers carry the simulation time of the same render step.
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
```

`tools/fetch_assets.py` downloads each file that `assets.lock` names from its
upstream repository at the pinned commit and keeps it only when its sha256
matches. On a mismatch it deletes the file at that path and exits 1. It then
copies the URDF to `body/robot.urdf` and each mesh the URDF names to
`body/assets/`, so a URDF loader opens `body/robot.urdf` as it is.

The node starts the worker with `sim/.venv/bin/mjpython` on macOS (the viewer
needs it) and `sim/.venv/bin/python` elsewhere. To use another interpreter
with `mujoco==4.0.1` installed, set `MUJOCO_WORLD_PYTHON` to its path before
`cerulion graph run`.

## Run it

Use the Cerulion CLI built from this checkout. Build both nodes, validate
the graph and open the viewer:

```bash
cerulion node build mujoco_world --release
cerulion node build so101_driver --release
cerulion graph validate sim
cerulion graph run sim --release --network off
```

Add `headless:=true` to run without a window. Ctrl+C stops the graph.

Wait for joint feedback on `/so101/rcp/observation`, then switch the echo to
`/so101/rcp/outcome`:

```bash
cerulion topic echo --local /so101/rcp/observation    # Ctrl+C after the first observation
cerulion topic echo --local /so101/rcp/outcome
```

With no Endpoint publishing commands, send one move from another terminal:

```bash
cerulion topic pub --local /so101/rcp/command std_msgs/String \
  '{"data":"{\"call_id\":1,\"tool\":\"move_joints\",\"args\":{\"targets\":{\"shoulder_pan\":{\"position\":0.35,\"speed\":0.5}},\"stop_generation\":0}}"}'
```

The arm turns in the viewer and the outcome for call 1 reports `completed`.
The driver is the only writer on `/so101/world/joint_target`.
Use `cerulion topic hz --local /so101/cameras/front` to see the front camera
rate and `cerulion topic echo --local /world/truth` to follow object poses.
Closing the viewer window stops the run. When the worker exits without that (for example the assets are
not fetched, so it cannot load the scene; its error is in the log), the run
stops by itself and `cerulion graph run` exits with status 3, naming the
`mujoco_world` error.

## Record and replay

```bash
cerulion graph run sim --release --network off --record
```

To record a move, have a publisher on `/so101/rcp/command` present when the
recorder opens the bag. If the publisher creates that service before the
graph, set its iceoryx2 `subscriber-max-borrowed-samples` to at least 3.
Send the move after the first observation. Stop the graph with Ctrl+C to
finalize the bag. Set `bag` to the printed path and verify it:

```bash
cerulion bag play "$bag" --resim all --verify
```

A resim never calls `external_source()`, so it starts no worker and opens no
window. It feeds recorded joint states and commands to the driver and
compares its three outputs byte for byte: `/so101/rcp/outcome`,
`/so101/rcp/observation` and `/so101/world/joint_target`.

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
and that a setpoint moves its joint. The depth checks compare PNG pixels to
MuJoCo ray hits. The others check the asset fetcher, the scene against
`assets.lock`, the worker's frames and its headless OpenGL backend choice,
the node's protocol decoder and setpoint rule against hand-written bytes,
what each node output delivers, and that the graph, the scene and the node
name the same topics and cameras.

## SO-101 driver

The driver holds the first measured pose. A `move_joints` command ramps each
named joint from its measured position at the requested speed, using the
simulation timestamps in `/so101/world/joint_state`. Other joints keep their
setpoints. Once every ramp reaches its target, the driver reports completion
if the commanded joints are within 0.02 rad of their targets, or every joint
is below 0.02 rad/s for five consecutive samples. The second rule lets a
gripper finish closing against an object. The outcome reports the measured
final position for each commanded joint.

`hold` and `estop` freeze the joints at the latest measured pose and preempt
the active move, even if the command names an older generation. An e-stop
rejects further moves until a clear names its current generation. If either
input loses a frame, the driver freezes at the newest measured pose, including
any feedback retained in that batch. A dropped frame or unreadable command
latches a new generation and requires a clear from a later input batch. An
unreadable command with a recoverable call ID gets a `command_unreadable`
rejection. Malformed joint state is ignored; every sample must include one
position, velocity and effort per joint.
Observations carry the measured joints and latch state every fifth sample
and on state changes.

## Check the slice end to end

Experimental (`CERULION_RCP=2`): requires a source build of `cerulion`,
`cerulion-rcpd` and `cerulion-bagd` on `PATH` (or `--cerulion` and `--rcpd`),
the Python environment, fetched assets, and both `mujoco_world` and
`so101_driver` built. From this directory:

```bash
python3 -I tools/pick_and_place.py
```

The script starts `cerulion rcp --sim --workspace` under `CERULION_RCP=2`,
prints one JSON summary line on stdout, writes the image and logs under
`.cerulion/rcp/e2e/` (`--out-dir` overrides), and exits 0 only when every check
passes:

- **Handshake and Body:** MCP `initialize` reports RCP 2; `robot://body` reports
  `confirmed_by_release` with 6 joints and complete limits.
- **Camera image:** `look` on `front` returns an `image/png` frame whose SHA-256
  matches its metadata block and saves it.
- **Pick-and-place:** clears the RCP 2 startup e-stop latch, runs the 9-step
  spice-jar sequence at 0.5 rad/s, and reads `/world/truth` via
  `cerulion topic echo /world/truth --local` to check that the jar rose more
  than 3 cm, moved more than 5 cm horizontally, and rests upright (local +Z
  within 15 deg of world +Z) at tabletop height and still over fresh
  post-retreat frames.
- **Mid-motion e-stop:** sends `estop` during a move, requires `preempted`, and
  checks via `state` that every joint slows below 0.01 rad/s within 500 ms of
  simulation time, reporting stop duration and largest drift.
- **Receipts and replay:** closes cleanly, verifies the receipt chain with
  `cerulion-rcpd --verify-receipts`, and replays the recording with
  `cerulion bag play <bag> --resim all --verify --report`, confirming that all
  three driver output topics were compared and matched byte for byte.


## Run repeated pickup trials

Use the same workspace setup as the end-to-end check. Choose the scripted
`oracle` client, or use an installed `claude` or `codex` client. Claude trials
use a separate configuration directory, so they cannot use a saved login.
Set `ANTHROPIC_API_KEY` in the environment before running a Claude trial.
For example:

```bash
python3 -I tools/llm_trial.py --agent oracle --trials 3 --out .cerulion/rcp/trials
```

Each run writes a result, transcript and check logs in its numbered trial
directory. The launcher uses the resolved daemon and your simulator settings.
For an external client, omit `--model` to use that client's default.
A passing trial leaves the jar still in position and orientation. Replay
verification requires a finalized recording and matches of all three driver
outputs unless you pass
`--skip-resim`. A trial with no robot tool calls is `invalid`: the summary
counts it separately and excludes it from the pass rate and Wilson interval.
If every trial is invalid, both statistics are null. The command exits zero
only when every requested trial passes.
