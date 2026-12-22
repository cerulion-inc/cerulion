# Cerulion to LeRobot v3 Exporter

Standalone Python tool that exports Cerulion MCAP recordings (`.mcap`) into
[Hugging Face LeRobot v3](https://huggingface.co/docs/lerobot/lerobot-dataset-v3)
datasets. Export only; importing LeRobot datasets into Cerulion is not supported.

## Supported Cerulion MCAP schemas

The reader decodes Cerulion MCAP channels (`schema.encoding == "cerulion"`,
wire header v1 32-byte and v2 40-byte) directly in pure Python and skips
reserved `__cerulion/*` channels:

- **Joint state and action topics**:
  - `sensor_msgs/JointState` binary Cerulion wire frames (positions, optional
    velocities and efforts, aligned by joint name)
  - SO-101 JSON-in-wire-frame payloads (`SO101_JSON_SCHEMA_HASH`) emitted by
    `cerulion.so101.NativeTopicAdapter(use_typed_schema=False)`
  - Plain JSON `JointState` MCAP channels
- **Camera topics**:
  - `sensor_msgs/Image` (`rgb8`, `bgr8`, `rgba8`, `bgra8`, `mono8`)
  - `sensor_msgs/CompressedImage` (JPEG, PNG, WebP)

When `--state-topic`, `--action-topic`, or `--camera` are omitted, the reader
auto-detects standard `/so101/...` and `/go2/...` topic layouts.

## Resampling rule

Cerulion topics record asynchronously at independent rates. Exporting to
LeRobot v3 aligns all selected streams onto one deterministic fixed-rate grid:

1. **Shared overlap window (no extrapolation)**:
   - `t_start_ns = max(stream.first_timestamp_ns for stream in required_streams)`
   - `t_end_ns = min(stream.last_timestamp_ns for stream in required_streams)`
   - Recordings with no overlap (`t_end_ns < t_start_ns`) are rejected.
2. **Uniform fixed-rate grid at integer `fps` Hz**:
   - `t_k = t_start_ns + round(k * 1_000_000_000 / fps)` for `k = 0, 1, ...`
     while `t_k <= t_end_ns`.
   - Original recording timestamps are used only to align and sample the
     streams and are not required to survive in the output; LeRobot v3 writes
     uniform `timestamp = k / fps` per episode.
3. **Numeric streams (`observation.state`, `action`)**:
   - `linear` (default): piecewise linear interpolation between bracketing
     samples `t_i <= t_k <= t_{i+1}` (exact value when `t_i == t_k`).
   - `nearest`: nearest sample by `|t_sample - t_k|` (ties break to the
     earlier sample).
   - `previous`: zero-order hold (latest sample with `t_sample <= t_k`).
   - Duplicate timestamps within a stream keep the last sample before
     resampling.
   - Joint vectors are aligned by joint name across all state and action
     samples using either `--joint-names` / `ResamplingPolicy.joint_names` or
     the first state sample's order.
4. **Camera streams (`observation.images.<name>`)**:
   - Always `nearest` (nearest-neighbor frame by `|t_frame - t_k|`, ties break
     to the earlier frame). Images are never linearly blended.

## Installation

```bash
uv venv .venv --python 3.12
uv pip install --python .venv/bin/python -e "tools/lerobot_export[dev]"
```

## CLI usage

```bash
.venv/bin/python -m cerulion_lerobot_export \
  --input episode_0.mcap \
  --input episode_1.mcap \
  --output /tmp/so101_lerobot_v3 \
  --repo-id local/so101-demo \
  --fps 30 \
  --robot-type so101 \
  --task "pick and place block" \
  --state-topic /so101/joint_states \
  --action-topic /so101/joint_commands \
  --camera top=/so101/camera/top/image_raw \
  --camera wrist=/so101/camera/wrist/compressed \
  --state-resampling linear \
  --action-resampling linear
```

Pass `--no-videos` to store frames as parquet images instead of MP4 videos.

## Python API

```python
from pathlib import Path
from lerobot.datasets.lerobot_dataset import LeRobotDataset
from cerulion_lerobot_export import (
    CameraTopicSpec,
    ExportConfig,
    ResamplingPolicy,
    TopicMapping,
    export_mcap_to_lerobot,
)

result = export_mcap_to_lerobot(
    Path("episode_0.mcap"),
    ExportConfig(
        repo_id="local/so101-demo",
        output_dir=Path("/tmp/so101_lerobot_v3"),
        robot_type="so101",
        task="pick and place block",
        resampling=ResamplingPolicy(
            fps=30,
            state_mode="linear",
            action_mode="linear",
        ),
        topic_mapping=TopicMapping(
            state_topic="/so101/joint_states",
            action_topic="/so101/joint_commands",
            cameras=(
                CameraTopicSpec(name="top", topic="/so101/camera/top/image_raw"),
            ),
        ),
    ),
)

dataset = LeRobotDataset(repo_id=result.repo_id, root=result.output_dir)
print(len(dataset), dataset[0]["observation.state"], dataset[0]["action"])
```

## Running tests

```bash
.venv/bin/python -m pytest tools/lerobot_export/tests -v
```
