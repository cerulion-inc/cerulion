# rcp_so101

Experimental: not in any release; build from source. Measured on macOS
(Apple silicon) only.

One SO-101 arm on a kitchen table, for MuJoCo 4.0.1. This workspace holds the
scene, the pinned upstream model files it needs and the Python environment
that runs it.

- **The scene** (`scene/kitchen.xml`) includes the MuJoCo Menagerie SO-101
  model unchanged and adds a table, a spice jar, a mug, a plate and the fixed
  `front` camera. The model's own `wrist_cam` is the second camera. The `home`
  keyframe holds the arm above the table with the gripper open.
- **Joint names** are the URDF's: `shoulder_pan`, `shoulder_lift`,
  `elbow_flex`, `wrist_flex`, `wrist_roll`, `gripper`. The scene's actuated
  joints are exactly the URDF's moving joints.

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

The scene file is this repository's.

## Tests

```bash
sim/.venv/bin/python -B -I -m unittest discover -s tools -v
```

They check the asset fetcher against a local folder, and that the scene
includes only files `assets.lock` pins. With the environment's interpreter
and the fetched assets they also load the scene and check its joints, both
cameras and the three objects, and load `body/robot.urdf` with all its meshes;
with `python3` those tests are skipped.
