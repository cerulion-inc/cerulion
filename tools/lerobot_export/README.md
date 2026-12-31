# Cerulion to LeRobot v3 Exporter

Standalone exporter that converts Cerulion MCAP recordings (`.mcap`) into Hugging Face
LeRobot v3 datasets (`codebase_version: "v3.0"`) loadable by `LeRobotDataset`.

Export only (no import).

## Reader

Recordings are read through `cerulion.Bag` (`crates/cerulion_py/python/cerulion/_bag.py`):

- `sensor_msgs/JointState` (typed wire view)
- `sensor_msgs/Image` (`rgb8`, `bgr8`, `rgba8`, `bgra8`, `mono8`)
- `sensor_msgs/CompressedImage` (PNG/JPEG)
- SO-101 JSON-in-wire fallback (`SO101_JSON_SCHEMA_HASH = 0x534F3130315F4A53`)

Reserved `__cerulion/*` channels (such as `__cerulion/scheduler_trace`) are skipped.

## Causal Time-Based Pairing Rules

For each recording, streams are paired on a uniform fixed-rate grid at integer `fps` Hz over
the shared overlap window:

```text
t_start_ns = max(stream.first_ts_ns for stream in required_streams)
t_end_ns   = min(stream.last_ts_ns  for stream in required_streams)
t_k        = t_start_ns + round(k * 1_000_000_000 / fps),  t_k <= t_end_ns
```

At each output frame time `t`:

1. **State and cameras (causal):** select the latest sample with timestamp `<= t`. A sample
   after `t` is never used.
2. **Action (windowed with hold):** select the first command in the half-open window
   `[t + delay, t + delay + 1/fps)`, where `delay` comes from `--action-delay-ms` (default `0`).
   If no command falls in that window, hold the latest command strictly before `t + delay`
   (subject to `--max-action-age-ms`) and count the frame in `held_action_frames`.
3. **Maximum age at `t`:** checked at every output frame time `t` (not sample-to-sample spacing):
   - State: `--max-state-age-ms` (default `100` ms)
   - Camera: `--max-camera-age-ms` (default `150` ms)
   - Held action: `--max-action-age-ms` (default `100` ms)
4. **Gap handling (`--on-gap`):**
   - `error` (default): stop before writing any output with an error naming the stream,
     gap start time, and gap length.
   - `split`: end the current episode before the gap and start a new episode at frame 0 /
     timestamp 0 after the gap. Frames are never silently dropped mid-episode and joined
     across a gap.
5. **Late-starting streams:** if one or more streams start later than the earliest stream,
   export emits a warning naming the late stream(s) and the duration cropped from the start.

Original recording timestamps are not required to survive in the exported dataset; the export
report records `"pairing": "time"` and the count of held-action frames.

## Clock and Timestamp Rules

- **Default (`--timestamp-source log_time`):** uses MCAP `log_time` for every stream.
  `cerulion_bagd` copies `log_time` from the publisher's wire `timestamp_ns`
  (`crates/cerulion_bagd/src/lib.rs`), so it reflects publish time rather than recorder
  arrival time.
- **Opt-in (`--timestamp-source message_header`):** uses `header.stamp` from every message.
  Errors if any message has no stamp (`0.0s`). The two timestamp sources are never mixed in
  one export.
- **Clock checks:** errors if any stream's timestamps go backwards or if streams do not
  overlap. Topics published from different machines or restarted processes can run on
  different clocks; a smaller clock offset between machines cannot be detected automatically.

## Data Safety

- **Finite values:** errors on `NaN` or `Inf` in state or action, naming the topic, joint,
  and timestamp.
- **Independent joint layouts:** state and action maintain separate joint name lists so
  action-only joints (such as a gripper) are preserved in `action`.
- **Unnamed joints:** unnamed joints are never matched to named joints by position. Unnamed
  streams require an explicit mapping (`--state-joint-names` / `--action-joint-names`).
- **Aspect ratio:** `--image-size HEIGHTxWIDTH` errors if the requested size does not
  preserve the camera's aspect ratio.
- **Safe overwrite:** with `--overwrite`, inputs are validated and the replacement dataset is
  written and finalized in a sibling staging directory before replacing the target output. A
  failed export leaves the existing dataset intact.
- **CLI errors:** expected errors print a single `error: ...` line on stderr with exit code 2.

## Installation

Install the local `cerulion` Python extension and this tool into a Python >= 3.11 venv:

```bash
python -m venv /tmp/lerobot-venv
VIRTUAL_ENV=/tmp/lerobot-venv maturin develop --release -m crates/cerulion_py/Cargo.toml
/tmp/lerobot-venv/bin/pip install -e "tools/lerobot_export[dev]"
```

## Usage

```bash
cerulion-lerobot-export \
  --input episode_0.mcap \
  --output /tmp/so101_lerobot_v3 \
  --repo-id local/so101_demo \
  --robot-type so101 \
  --fps 30 \
  --action-delay-ms 0 \
  --max-state-age-ms 100 \
  --max-camera-age-ms 150 \
  --max-action-age-ms 100 \
  --on-gap error \
  --task "pick and place"
```

## Running Tests

```bash
PYTHONPATH=tools/lerobot_export /tmp/lerobot-venv/bin/python -m pytest -p no:cacheprovider tools/lerobot_export/tests -v
```
