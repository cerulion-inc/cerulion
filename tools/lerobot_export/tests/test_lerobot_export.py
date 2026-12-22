"""Acceptance and unit tests for Cerulion MCAP -> LeRobot v3 export."""

from __future__ import annotations

import io
import json
import math
from pathlib import Path
import struct
import warnings

import cerulion
from cerulion import _typed
from cerulion.msgs import sensor_msgs
from lerobot.datasets.lerobot_dataset import CODEBASE_VERSION, LeRobotDataset
import numpy as np
from PIL import Image as PILImage
import pytest

from cerulion_lerobot_export import (
    CameraTopicSpec,
    ExportConfig,
    ExportError,
    PairingPolicy,
    TopicMapping,
    export_mcap_to_lerobot,
    read_cerulion_mcap,
    resample_recording,
)
from cerulion_lerobot_export.cli import main as cli_main
from cerulion_lerobot_export.reader import SO101_JSON_SCHEMA_HASH

SO101_JOINTS = (
    "shoulder_pan",
    "shoulder_lift",
    "elbow_flex",
    "wrist_flex",
    "wrist_roll",
    "gripper",
)

GO2_JOINTS = (
    "FL_hip_joint",
    "FL_thigh_joint",
    "FL_calf_joint",
    "FR_hip_joint",
    "FR_thigh_joint",
    "FR_calf_joint",
    "RL_hip_joint",
    "RL_thigh_joint",
    "RL_calf_joint",
    "RR_hip_joint",
    "RR_thigh_joint",
    "RR_calf_joint",
)

_JS_SCHEMAS = sensor_msgs.JointState.__cerulion_schemas__
_JS_HASH = sensor_msgs.JointState.__cerulion_schema_hash__
_IMG_SCHEMAS = sensor_msgs.Image.__cerulion_schemas__
_IMG_HASH = sensor_msgs.Image.__cerulion_schema_hash__
_CIMG_SCHEMAS = sensor_msgs.CompressedImage.__cerulion_schemas__
_CIMG_HASH = sensor_msgs.CompressedImage.__cerulion_schema_hash__


def _encode_joint_state(
    *,
    names: tuple[str, ...],
    position: list[float],
    log_time_ns: int,
    sequence: int,
    header_stamp_ns: int | None = None,
    velocity: list[float] | None = None,
    effort: list[float] | None = None,
) -> bytes:
    stamp_ns = log_time_ns if header_stamp_ns is None else header_stamp_ns
    return bytes(
        _typed._encode_message(
            _JS_SCHEMAS,
            "sensor_msgs/JointState",
            {
                "header": {
                    "stamp": {
                        "sec": stamp_ns // 1_000_000_000,
                        "nanosec": stamp_ns % 1_000_000_000,
                    },
                    "frame_id": "base_link",
                },
                "name": list(names),
                "position": position,
                "velocity": velocity if velocity is not None else [],
                "effort": effort if effort is not None else [],
            },
            log_time_ns,
            sequence=sequence,
        )
    )


def _encode_rgb_image(
    *,
    rgb: np.ndarray,
    log_time_ns: int,
    sequence: int,
    header_stamp_ns: int | None = None,
    encoding: str = "rgb8",
) -> bytes:
    stamp_ns = log_time_ns if header_stamp_ns is None else header_stamp_ns
    h, w, _ = rgb.shape
    raw = rgb[:, :, ::-1] if encoding == "bgr8" else rgb
    return bytes(
        _typed._encode_message(
            _IMG_SCHEMAS,
            "sensor_msgs/Image",
            {
                "header": {
                    "stamp": {
                        "sec": stamp_ns // 1_000_000_000,
                        "nanosec": stamp_ns % 1_000_000_000,
                    },
                    "frame_id": "camera",
                },
                "height": h,
                "width": w,
                "encoding": encoding,
                "is_bigendian": 0,
                "step": w * 3,
                "data": np.ascontiguousarray(raw, dtype=np.uint8).reshape(-1),
            },
            log_time_ns,
            sequence=sequence,
        )
    )


def _encode_compressed_png(
    *,
    rgb: np.ndarray,
    log_time_ns: int,
    sequence: int,
    header_stamp_ns: int | None = None,
) -> bytes:
    stamp_ns = log_time_ns if header_stamp_ns is None else header_stamp_ns
    buf = io.BytesIO()
    PILImage.fromarray(rgb).save(buf, format="PNG")
    png_bytes = buf.getvalue()
    return bytes(
        _typed._encode_message(
            _CIMG_SCHEMAS,
            "sensor_msgs/CompressedImage",
            {
                "header": {
                    "stamp": {
                        "sec": stamp_ns // 1_000_000_000,
                        "nanosec": stamp_ns % 1_000_000_000,
                    },
                    "frame_id": "camera",
                },
                "format": "png",
                "data": np.frombuffer(png_bytes, dtype=np.uint8),
            },
            log_time_ns,
            sequence=sequence,
        )
    )


def _encode_so101_json_frame(
    payload_dict: dict[str, object],
    *,
    timestamp_ns: int,
    sequence: int,
) -> bytes:
    payload = json.dumps(payload_dict).encode("utf-8")
    header = struct.pack(
        "<QQQQQ",
        SO101_JSON_SCHEMA_HASH,
        40 + len(payload),
        sequence,
        timestamp_ns,
        0,
    )
    return header + payload


def _solid_rgb(height: int, width: int, r: int, g: int, b: int) -> np.ndarray:
    img = np.zeros((height, width, 3), dtype=np.uint8)
    img[:, :, 0] = r
    img[:, :, 1] = g
    img[:, :, 2] = b
    return img


def _write_bag(
    path: Path,
    *,
    state_topic: str = "/so101/joint_states",
    action_topic: str = "/so101/joint_commands",
    camera_topic: str | None = "/so101/camera/top/image_raw",
    state_samples: list[tuple[int, tuple[str, ...], list[float], int | None]],
    action_samples: list[tuple[int, tuple[str, ...], list[float], int | None]],
    camera_samples: list[tuple[int, np.ndarray, int | None]] | None = None,
    compressed_camera: bool = False,
) -> Path:
    with cerulion.create_bag(str(path)) as w:
        w.register_topic(state_topic, "sensor_msgs/JointState", _JS_HASH)
        w.register_topic(action_topic, "sensor_msgs/JointState", _JS_HASH)
        if camera_topic is not None and camera_samples is not None:
            if compressed_camera:
                w.register_topic(camera_topic, "sensor_msgs/CompressedImage", _CIMG_HASH)
            else:
                w.register_topic(camera_topic, "sensor_msgs/Image", _IMG_HASH)

        for seq, (ts_ns, names, pos, hdr_ns) in enumerate(state_samples):
            w.write_message(
                state_topic,
                _encode_joint_state(
                    names=names,
                    position=pos,
                    log_time_ns=ts_ns,
                    sequence=seq,
                    header_stamp_ns=hdr_ns,
                ),
                log_time_ns=ts_ns,
            )
        for seq, (ts_ns, names, pos, hdr_ns) in enumerate(action_samples):
            w.write_message(
                action_topic,
                _encode_joint_state(
                    names=names,
                    position=pos,
                    log_time_ns=ts_ns,
                    sequence=seq,
                    header_stamp_ns=hdr_ns,
                ),
                log_time_ns=ts_ns,
            )
        if camera_topic is not None and camera_samples is not None:
            for seq, (ts_ns, rgb, hdr_ns) in enumerate(camera_samples):
                raw = (
                    _encode_compressed_png(
                        rgb=rgb, log_time_ns=ts_ns, sequence=seq, header_stamp_ns=hdr_ns
                    )
                    if compressed_camera
                    else _encode_rgb_image(
                        rgb=rgb, log_time_ns=ts_ns, sequence=seq, header_stamp_ns=hdr_ns
                    )
                )
                w.write_message(camera_topic, raw, log_time_ns=ts_ns)
    return path


def _ms(v: float) -> int:
    return int(round(v * 1_000_000))


# ---------------------------------------------------------------------------
# 1. Causal state & camera: step at 40 ms is absent from the 33 ms frame
# ---------------------------------------------------------------------------
def test_step_at_40ms_is_absent_from_state_and_camera_at_33ms_frame(tmp_path: Path) -> None:
    base = 1_000_000_000
    bag_path = _write_bag(
        tmp_path / "causal_step.mcap",
        state_samples=[
            (base + _ms(0), ("j0",), [1.0], None),
            (base + _ms(40), ("j0",), [9.0], None),
            (base + _ms(100), ("j0",), [9.0], None),
        ],
        action_samples=[
            (base + _ms(0), ("j0",), [0.1], None),
            (base + _ms(40), ("j0",), [0.2], None),
            (base + _ms(70), ("j0",), [0.3], None),
            (base + _ms(100), ("j0",), [0.4], None),
        ],
        camera_samples=[
            (base + _ms(0), _solid_rgb(16, 24, 10, 0, 0), None),
            (base + _ms(40), _solid_rgb(16, 24, 250, 0, 0), None),
            (base + _ms(100), _solid_rgb(16, 24, 250, 0, 0), None),
        ],
    )

    streams = read_cerulion_mcap(bag_path)
    episodes = resample_recording(streams, PairingPolicy(fps=30))
    assert len(episodes) == 1
    ep = episodes[0]
    # Grid at 30 fps over [0, 100ms]: t0=0ms, t1=33.333ms, t2=66.667ms, t3=100ms
    assert ep.frame_count == 4

    # Frame 1 (33.333ms) MUST still see the 0ms state (1.0) and camera (R=10), NOT the 40ms step!
    assert np.isclose(ep.state[1, 0], 1.0)
    assert int(ep.cameras["top"][1, 0, 0, 0]) == 10

    # Frame 2 (66.667ms) sees the 40ms step (9.0 and R=250).
    assert np.isclose(ep.state[2, 0], 9.0)
    assert int(ep.cameras["top"][2, 0, 0, 0]) == 250


# ---------------------------------------------------------------------------
# 2. Action window [t + delay, t + delay + 1/fps): 40 ms -> 33 ms frame, exact t -> t
# ---------------------------------------------------------------------------
def test_action_window_at_30fps_and_exact_t_and_delay(tmp_path: Path) -> None:
    base = 1_000_000_000
    t1 = base + round(1 * 1_000_000_000 / 30)  # 33_333_333 ns
    t2 = base + round(2 * 1_000_000_000 / 30)  # 66_666_667 ns
    bag_path = _write_bag(
        tmp_path / "action_window.mcap",
        state_samples=[
            (base + _ms(0), ("j0",), [0.0], None),
            (base + _ms(33), ("j0",), [1.0], None),
            (base + _ms(66), ("j0",), [2.0], None),
            (base + _ms(100), ("j0",), [3.0], None),
        ],
        action_samples=[
            (base + _ms(0), ("j0",), [10.0], None),     # exact t0 -> frame 0
            (base + _ms(40), ("j0",), [20.0], None),    # in [33.333ms, 66.667ms) -> frame 1
            (base + _ms(55), ("j0",), [99.0], None),    # second cmd in same window -> ignored
            (t2, ("j0",), [30.0], None),                # exact t2 -> frame 2
            (base + _ms(100), ("j0",), [40.0], None),   # exact t3 -> frame 3
        ],
        camera_samples=[
            (base + _ms(0), _solid_rgb(16, 24, 5, 5, 5), None),
            (base + _ms(100), _solid_rgb(16, 24, 5, 5, 5), None),
        ],
    )

    streams = read_cerulion_mcap(bag_path)
    ep = resample_recording(streams, PairingPolicy(fps=30))[0]
    assert ep.frame_count == 4
    assert ep.held_action_frames == 0
    np.testing.assert_allclose(ep.action[:, 0], [10.0, 20.0, 30.0, 40.0])

    # Verify --action-delay-ms shifts the window: with delay=10ms, frame 0 window is [10ms, 43.333ms),
    # which picks up the 40ms command (20.0)!
    ep_delayed = resample_recording(streams, PairingPolicy(fps=30, action_delay_ms=10.0))[0]
    assert np.isclose(ep_delayed.action[0, 0], 20.0)


# ---------------------------------------------------------------------------
# 3. Held action when no command in window, counted; error past held-action limit
# ---------------------------------------------------------------------------
def test_held_action_is_counted_and_errors_past_limit(tmp_path: Path) -> None:
    base = 1_000_000_000
    # At 30 fps (period ~33.33ms), actions at 0ms and 130ms:
    # t0=0ms: fresh (0ms)
    # t1=33.33ms: held (age 33.33ms <= 100ms)
    # t2=66.67ms: held (age 66.67ms <= 100ms)
    # t3=100ms: held (age 100.0ms <= 100ms) -> window [100ms, 133.33ms) HAS 130ms -> fresh!
    bag_ok = _write_bag(
        tmp_path / "held_ok.mcap",
        state_samples=[(base + _ms(t), ("j0",), [float(t)], None) for t in range(0, 160, 20)],
        action_samples=[
            (base + _ms(0), ("j0",), [7.0], None),
            (base + _ms(130), ("j0",), [8.0], None),
            (base + _ms(140), ("j0",), [9.0], None),
        ],
        camera_samples=[(base + _ms(t), _solid_rgb(16, 24, 1, 2, 3), None) for t in range(0, 160, 40)],
    )
    ep = resample_recording(read_cerulion_mcap(bag_ok), PairingPolicy(fps=30))[0]
    assert ep.held_action_frames == 2  # frames at 33.33ms and 66.67ms held 7.0
    assert np.isclose(ep.action[1, 0], 7.0)
    assert np.isclose(ep.action[2, 0], 7.0)
    assert np.isclose(ep.action[3, 0], 8.0)

    # Now make the action gap exceed max_action_age_ms (100ms):
    # Actions at 0ms and 200ms -> at t4=133.33ms, held age is 133.33ms > 100ms -> error!
    bag_stale = _write_bag(
        tmp_path / "held_stale.mcap",
        state_samples=[(base + _ms(t), ("j0",), [float(t)], None) for t in range(0, 220, 20)],
        action_samples=[
            (base + _ms(0), ("j0",), [7.0], None),
            (base + _ms(200), ("j0",), [8.0], None),
        ],
        camera_samples=[(base + _ms(t), _solid_rgb(16, 24, 1, 2, 3), None) for t in range(0, 220, 40)],
    )
    with pytest.raises(ExportError, match=r"action.*start=.*length="):
        resample_recording(read_cerulion_mcap(bag_stale), PairingPolicy(fps=30))


# ---------------------------------------------------------------------------
# 4. Offset timestamps and dropped messages: each action gets the right observation
# ---------------------------------------------------------------------------
def test_offset_timestamps_and_dropped_messages_pair_correctly(tmp_path: Path) -> None:
    base = 2_000_000_000
    # State at irregular offsets with a dropped sample (still within 100ms age)
    state_samples = [
        (base + _ms(0), ("j0",), [100.0], None),
        (base + _ms(12), ("j0",), [101.0], None),
        # dropped ~45ms sample
        (base + _ms(85), ("j0",), [102.0], None),
        (base + _ms(118), ("j0",), [103.0], None),
        (base + _ms(160), ("j0",), [104.0], None),
    ]
    # Actions at offset times
    action_samples = [
        (base + _ms(5), ("j0",), [1.0], None),    # [0, 33.33) -> frame 0
        (base + _ms(38), ("j0",), [2.0], None),   # [33.33, 66.67) -> frame 1
        # dropped command in [66.67, 100) -> frame 2 holds 2.0
        (base + _ms(105), ("j0",), [3.0], None),  # [100, 133.33) -> frame 3
        (base + _ms(140), ("j0",), [4.0], None),  # [133.33, 166.67) -> frame 4
    ]
    # Camera starts at 0ms, frames at 0, 50, 120, 160ms
    camera_samples = [
        (base + _ms(0), _solid_rgb(16, 24, 10, 0, 0), None),
        (base + _ms(50), _solid_rgb(16, 24, 20, 0, 0), None),
        (base + _ms(120), _solid_rgb(16, 24, 30, 0, 0), None),
        (base + _ms(160), _solid_rgb(16, 24, 40, 0, 0), None),
    ]
    bag_path = _write_bag(
        tmp_path / "offset_dropped.mcap",
        state_samples=state_samples,
        action_samples=action_samples,
        camera_samples=camera_samples,
    )
    # Overlap starts at 5ms (action starts 5ms late -> triggers crop warning!), ends at 140ms.
    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter("always")
        ep = resample_recording(read_cerulion_mcap(bag_path), PairingPolicy(fps=30))[0]

    assert any("cropped" in str(w.message) for w in caught)
    assert ep.warnings and "5.000ms" in ep.warnings[0]

    # Grid starting at t_start=5ms:
    # k=0: t=5ms     -> state<=5ms: 100.0; cam<=5ms: 10; action in [5, 38.33): 1.0 (5ms)
    # k=1: t=38.33ms -> state<=38.33ms: 101.0 (12ms); cam<=38.33ms: 10 (0ms); action in [38.33, 71.67): none -> held 2.0 (38ms)
    # k=2: t=71.67ms -> state<=71.67ms: 101.0 (12ms); cam<=71.67ms: 20 (50ms); action in [71.67, 105): none -> held 2.0 (38ms)
    # k=3: t=105ms   -> state<=105ms: 102.0 (85ms); cam<=105ms: 20 (50ms); action in [105, 138.33): 3.0 (105ms)
    # k=4: t=138.33ms-> state<=138.33ms: 103.0 (118ms); cam<=138.33ms: 30 (120ms); action in [138.33, 171.67): 4.0 (140ms)
    assert ep.frame_count == 5
    np.testing.assert_allclose(ep.state[:, 0], [100.0, 101.0, 101.0, 102.0, 103.0])
    np.testing.assert_allclose(ep.action[:, 0], [1.0, 2.0, 2.0, 3.0, 4.0])
    assert [int(ep.cameras["top"][i, 0, 0, 0]) for i in range(5)] == [10, 10, 20, 20, 30]
    assert ep.held_action_frames == 2


# ---------------------------------------------------------------------------
# 5. Gap errors by default; --on-gap split gives two episodes starting at 0
# ---------------------------------------------------------------------------
def test_gap_errors_by_default_and_split_creates_two_episodes_starting_at_zero(
    tmp_path: Path,
) -> None:
    base = 1_000_000_000
    # 0..100ms valid, then 250ms state gap (100ms -> 350ms), then 350..450ms valid.
    state_times = [0, 33, 66, 100, 350, 383, 416, 450]
    action_times = list(range(0, 460, 25))
    cam_times = list(range(0, 460, 33))

    bag_path = _write_bag(
        tmp_path / "gap.mcap",
        state_samples=[(base + _ms(t), ("j0",), [float(t)], None) for t in state_times],
        action_samples=[(base + _ms(t), ("j0",), [float(t)], None) for t in action_times],
        camera_samples=[(base + _ms(t), _solid_rgb(16, 24, 50, 60, 70), None) for t in cam_times],
    )

    out_err = tmp_path / "should_not_exist"
    with pytest.raises(ExportError, match=r"state \(/so101/joint_states\).*start=.*length="):
        export_mcap_to_lerobot(
            ExportConfig(
                input_paths=(bag_path,),
                output_dir=out_err,
                pairing=PairingPolicy(fps=30, on_gap="error"),
                use_videos=False,
            )
        )
    # Must fail BEFORE writing any output.
    assert not out_err.exists()

    # With on_gap="split", we get two episodes, each starting at timestamp 0.0 / frame_index 0.
    out_split = tmp_path / "split_dataset"
    result = export_mcap_to_lerobot(
        ExportConfig(
            input_paths=(bag_path,),
            output_dir=out_split,
            pairing=PairingPolicy(fps=30, on_gap="split"),
            use_videos=False,
        )
    )
    assert result.num_episodes == 2
    assert result.pairing == "time"

    ds = LeRobotDataset(repo_id=result.repo_id, root=out_split)
    assert ds.num_episodes == 2
    assert len(ds) == result.total_frames

    ep0_start = ds[0]
    ep1_start = ds[result.episode_frame_counts[0]]
    assert int(ep0_start["episode_index"]) == 0
    assert int(ep0_start["frame_index"]) == 0
    assert float(ep0_start["timestamp"]) == pytest.approx(0.0, abs=1e-6)
    assert int(ep1_start["episode_index"]) == 1
    assert int(ep1_start["frame_index"]) == 0
    assert float(ep1_start["timestamp"]) == pytest.approx(0.0, abs=1e-6)


# ---------------------------------------------------------------------------
# 6. Missing stamps error in message_header mode; backwards timestamps error
# ---------------------------------------------------------------------------
def test_missing_stamp_in_message_header_mode_and_backwards_timestamps_error(
    tmp_path: Path,
) -> None:
    base = 1_000_000_000
    # Missing header stamp (0s, 0ns) while log_time is valid:
    # log_time mode succeeds; message_header mode MUST error (never mixes sources).
    bag_nostamp = _write_bag(
        tmp_path / "nostamp.mcap",
        state_samples=[
            (base + _ms(0), ("j0",), [0.0], 0),
            (base + _ms(33), ("j0",), [1.0], 0),
        ],
        action_samples=[
            (base + _ms(0), ("j0",), [0.0], base + _ms(0)),
            (base + _ms(33), ("j0",), [1.0], base + _ms(33)),
        ],
        camera_samples=[
            (base + _ms(0), _solid_rgb(16, 24, 1, 2, 3), base + _ms(0)),
            (base + _ms(33), _solid_rgb(16, 24, 1, 2, 3), base + _ms(33)),
        ],
    )
    # Default log_time mode works cleanly.
    streams_log = read_cerulion_mcap(bag_nostamp, timestamp_source="log_time")
    assert len(streams_log.states) == 2

    # Opt-in message_header mode rejects missing stamp.
    with pytest.raises(ExportError, match=r"Missing message header stamp"):
        read_cerulion_mcap(bag_nostamp, timestamp_source="message_header")

    # Backwards timestamps in a stream MUST error.
    bag_backwards = _write_bag(
        tmp_path / "backwards.mcap",
        state_samples=[
            (base + _ms(50), ("j0",), [0.0], None),
            (base + _ms(20), ("j0",), [1.0], None),
        ],
        action_samples=[
            (base + _ms(0), ("j0",), [0.0], None),
            (base + _ms(60), ("j0",), [1.0], None),
        ],
        camera_samples=None,
        camera_topic=None,
    )
    with pytest.raises(ExportError, match=r"Timestamps went backwards"):
        read_cerulion_mcap(bag_backwards)


# ---------------------------------------------------------------------------
# 7. NaN/Inf, extra gripper joint in action, unnamed joints, failed overwrite
# ---------------------------------------------------------------------------
def test_nan_and_inf_error_names_topic_joint_and_time(tmp_path: Path) -> None:
    base = 1_000_000_000
    bag_nan = _write_bag(
        tmp_path / "nan_state.mcap",
        state_samples=[
            (base + _ms(0), ("j0", "j1"), [0.0, 1.0], None),
            (base + _ms(33), ("j0", "j1"), [0.0, math.nan], None),
        ],
        action_samples=[
            (base + _ms(0), ("j0", "j1"), [0.0, 1.0], None),
            (base + _ms(33), ("j0", "j1"), [0.0, 1.0], None),
        ],
        camera_samples=None,
        camera_topic=None,
    )
    with pytest.raises(ExportError, match=r"/so101/joint_states.*j1.*1\.033000s"):
        resample_recording(read_cerulion_mcap(bag_nan), PairingPolicy(fps=30))

    bag_inf = _write_bag(
        tmp_path / "inf_action.mcap",
        state_samples=[
            (base + _ms(0), ("j0",), [0.0], None),
            (base + _ms(33), ("j0",), [0.0], None),
        ],
        action_samples=[
            (base + _ms(0), ("j0",), [0.0], None),
            (base + _ms(33), ("j0",), [math.inf], None),
        ],
        camera_samples=None,
        camera_topic=None,
    )
    with pytest.raises(ExportError, match=r"/so101/joint_commands.*j0.*1\.033000s"):
        resample_recording(read_cerulion_mcap(bag_inf), PairingPolicy(fps=30))


def test_extra_gripper_joint_in_action_preserved_in_lerobot_dataset(tmp_path: Path) -> None:
    base = 1_000_000_000
    arm_only = SO101_JOINTS[:-1]  # 5 arm joints
    arm_plus_gripper = SO101_JOINTS  # 6 joints including gripper

    bag_path = _write_bag(
        tmp_path / "extra_gripper.mcap",
        state_samples=[
            (base + _ms(t), arm_only, [float(j) + t * 0.001 for j in range(5)], None)
            for t in range(0, 150, 20)
        ],
        action_samples=[
            (base + _ms(t), arm_plus_gripper, [float(j) + 0.5 for j in range(6)], None)
            for t in range(0, 150, 20)
        ],
        camera_samples=[
            (base + _ms(t), _solid_rgb(16, 24, 100, 120, 140), None)
            for t in range(0, 150, 33)
        ],
    )

    out_dir = tmp_path / "gripper_ds"
    result = export_mcap_to_lerobot(
        ExportConfig(
            input_paths=(bag_path,),
            output_dir=out_dir,
            robot_type="so101",
            pairing=PairingPolicy(fps=30),
            use_videos=False,
        )
    )
    assert len(result.state_feature_names) == 5
    assert len(result.action_feature_names) == 6
    assert "gripper.pos" not in result.state_feature_names
    assert "gripper.pos" in result.action_feature_names

    ds = LeRobotDataset(repo_id=result.repo_id, root=out_dir)
    assert ds[0]["observation.state"].shape == (5,)
    assert ds[0]["action"].shape == (6,)
    assert float(ds[0]["action"][5]) == pytest.approx(5.5, abs=1e-5)


def test_unnamed_joints_error_unless_explicit_mapping_provided(tmp_path: Path) -> None:
    base = 1_000_000_000
    bag_unnamed = _write_bag(
        tmp_path / "unnamed.mcap",
        state_samples=[
            (base + _ms(0), (), [0.1, 0.2], None),
            (base + _ms(33), (), [0.3, 0.4], None),
        ],
        action_samples=[
            (base + _ms(0), ("j0", "j1"), [0.5, 0.6], None),
            (base + _ms(33), ("j0", "j1"), [0.7, 0.8], None),
        ],
        camera_samples=None,
        camera_topic=None,
    )
    with pytest.raises(ExportError, match=r"unnamed joints"):
        resample_recording(read_cerulion_mcap(bag_unnamed), PairingPolicy(fps=30))

    # Explicit mapping allows unnamed joints safely.
    ep = resample_recording(
        read_cerulion_mcap(bag_unnamed),
        PairingPolicy(fps=30, state_joint_names=("j0", "j1")),
    )[0]
    assert ep.state_joint_names == ("j0", "j1")
    np.testing.assert_allclose(ep.state[0], [0.1, 0.2])


def test_failed_overwrite_leaves_existing_dataset_intact(tmp_path: Path) -> None:
    base = 1_000_000_000
    good_bag = _write_bag(
        tmp_path / "good.mcap",
        state_samples=[(base + _ms(t), ("j0",), [1.0], None) for t in range(0, 120, 20)],
        action_samples=[(base + _ms(t), ("j0",), [2.0], None) for t in range(0, 120, 20)],
        camera_samples=[(base + _ms(t), _solid_rgb(16, 24, 1, 2, 3), None) for t in range(0, 120, 33)],
    )
    bad_bag = _write_bag(
        tmp_path / "bad.mcap",
        state_samples=[(base + _ms(0), ("j0",), [math.nan], None)],
        action_samples=[(base + _ms(0), ("j0",), [2.0], None)],
        camera_samples=[(base + _ms(0), _solid_rgb(16, 24, 1, 2, 3), None)],
    )

    out_dir = tmp_path / "ds_overwrite"
    first = export_mcap_to_lerobot(
        ExportConfig(
            input_paths=(good_bag,),
            output_dir=out_dir,
            pairing=PairingPolicy(fps=30),
            use_videos=False,
        )
    )
    sentinel = out_dir / "sentinel.txt"
    sentinel.write_text("original-dataset-intact", encoding="utf-8")

    # Failed export with overwrite=True MUST leave existing output_dir untouched.
    with pytest.raises(ExportError):
        export_mcap_to_lerobot(
            ExportConfig(
                input_paths=(bad_bag,),
                output_dir=out_dir,
                pairing=PairingPolicy(fps=30),
                use_videos=False,
                overwrite=True,
            )
        )
    assert sentinel.read_text(encoding="utf-8") == "original-dataset-intact"
    ds = LeRobotDataset(repo_id=first.repo_id, root=out_dir)
    assert len(ds) == first.total_frames


# ---------------------------------------------------------------------------
# 8. Aspect ratio enforcement, SO-101/Go2/JSON-in-wire end-to-end, CLI one-line errors
# ---------------------------------------------------------------------------
def test_image_size_preserves_aspect_ratio_or_errors(tmp_path: Path) -> None:
    base = 1_000_000_000
    bag_path = _write_bag(
        tmp_path / "aspect.mcap",
        state_samples=[(base + _ms(t), ("j0",), [0.0], None) for t in range(0, 100, 20)],
        action_samples=[(base + _ms(t), ("j0",), [0.0], None) for t in range(0, 100, 20)],
        camera_samples=[(base + _ms(t), _solid_rgb(24, 32, 10, 20, 30), None) for t in range(0, 100, 33)],
    )
    # 24x32 (3:4) -> 12x16 (3:4) succeeds.
    ep = resample_recording(
        read_cerulion_mcap(bag_path), PairingPolicy(fps=30, image_size=(12, 16))
    )[0]
    assert ep.cameras["top"].shape[1:] == (12, 16, 3)

    # 24x32 -> 16x16 (1:1) distorts aspect ratio -> error.
    with pytest.raises(ExportError, match=r"aspect ratio"):
        resample_recording(
            read_cerulion_mcap(bag_path), PairingPolicy(fps=30, image_size=(16, 16))
        )


@pytest.mark.parametrize("use_videos", [True, False])
def test_so101_and_go2_export_and_load_in_lerobot_dataset(
    tmp_path: Path, use_videos: bool
) -> None:
    base = 5_000_000_000
    bag_so101 = _write_bag(
        tmp_path / f"so101_{use_videos}.mcap",
        state_samples=[
            (base + _ms(t), SO101_JOINTS, [0.1 * j + t * 0.001 for j in range(6)], None)
            for t in range(0, 350, 20)
        ],
        action_samples=[
            (base + _ms(t), SO101_JOINTS, [0.2 * j + t * 0.001 for j in range(6)], None)
            for t in range(0, 350, 20)
        ],
        camera_samples=[
            (base + _ms(t), _solid_rgb(32, 48, (t // 2) % 256, 80, 120), None)
            for t in range(0, 350, 33)
        ],
        compressed_camera=not use_videos,
    )
    out_dir = tmp_path / f"so101_ds_{use_videos}"
    result = export_mcap_to_lerobot(
        ExportConfig(
            input_paths=(bag_so101,),
            output_dir=out_dir,
            repo_id="local/so101_test",
            robot_type="so101",
            task="pick block",
            pairing=PairingPolicy(fps=30),
            use_videos=use_videos,
        )
    )
    assert result.codebase_version == CODEBASE_VERSION
    assert result.pairing == "time"

    ds = LeRobotDataset(repo_id=result.repo_id, root=out_dir)
    assert ds.meta.info.codebase_version == CODEBASE_VERSION
    assert ds.num_episodes == 1
    assert len(ds) == result.total_frames
    assert ds[0]["observation.state"].shape == (6,)
    assert ds[0]["action"].shape == (6,)
    assert ds[0]["observation.images.top"].shape == (3, 32, 48)


def test_so101_json_in_wire_fallback_reads_through_cerulion_bag(tmp_path: Path) -> None:
    base = 3_000_000_000
    bag_path = tmp_path / "so101_json.mcap"
    with cerulion.create_bag(str(bag_path)) as w:
        w.register_topic("/so101/joint_states", "cerulion/so101/JointStateJson", SO101_JSON_SCHEMA_HASH)
        w.register_topic("/so101/joint_commands", "cerulion/so101/JointCommandJson", SO101_JSON_SCHEMA_HASH)
        for seq, t in enumerate(range(0, 120, 20)):
            ts = base + _ms(t)
            w.write_message(
                "/so101/joint_states",
                _encode_so101_json_frame(
                    {"name": list(SO101_JOINTS), "position": [0.1 * j for j in range(6)]},
                    timestamp_ns=ts,
                    sequence=seq,
                ),
                log_time_ns=ts,
            )
            w.write_message(
                "/so101/joint_commands",
                _encode_so101_json_frame(
                    {"name": list(SO101_JOINTS), "position": [0.2 * j for j in range(6)]},
                    timestamp_ns=ts,
                    sequence=seq,
                ),
                log_time_ns=ts,
            )

    streams = read_cerulion_mcap(bag_path)
    ep = resample_recording(streams, PairingPolicy(fps=30))[0]
    assert ep.frame_count == 4
    np.testing.assert_allclose(ep.state[0], [0.0, 0.1, 0.2, 0.3, 0.4, 0.5])
    np.testing.assert_allclose(ep.action[0], [0.0, 0.2, 0.4, 0.6, 0.8, 1.0])


def test_cli_happy_path_and_one_line_error_without_traceback(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    base = 1_000_000_000
    bag_path = _write_bag(
        tmp_path / "cli_ok.mcap",
        state_samples=[(base + _ms(t), GO2_JOINTS, [0.1 * j for j in range(12)], None) for t in range(0, 150, 20)],
        action_samples=[(base + _ms(t), GO2_JOINTS, [0.2 * j for j in range(12)], None) for t in range(0, 150, 20)],
        camera_samples=[(base + _ms(t), _solid_rgb(16, 24, 10, 20, 30), None) for t in range(0, 150, 33)],
        state_topic="/go2/joint_states",
        action_topic="/go2/joint_commands",
        camera_topic="/go2/camera/front/image_raw",
    )
    out_dir = tmp_path / "cli_out"
    rc = cli_main(
        [
            "--input",
            str(bag_path),
            "--output",
            str(out_dir),
            "--fps",
            "30",
            "--robot-type",
            "go2",
            "--no-videos",
        ]
    )
    assert rc == 0
    report = json.loads(capsys.readouterr().out)
    assert report["pairing"] == "time"
    assert report["timestamp_source"] == "log_time"
    assert report["held_action_frames"] == 0
    assert report["num_episodes"] == 1

    # Expected CLI error: missing file -> one clear line on stderr, no traceback.
    rc_err = cli_main(
        [
            "--input",
            str(tmp_path / "does_not_exist.mcap"),
            "--output",
            str(tmp_path / "unused"),
        ]
    )
    captured = capsys.readouterr()
    assert rc_err == 2
    assert captured.out == ""
    err_lines = [line for line in captured.err.splitlines() if line.strip()]
    assert len(err_lines) == 1
    assert err_lines[0].startswith("error: ")
    assert "Traceback" not in captured.err
