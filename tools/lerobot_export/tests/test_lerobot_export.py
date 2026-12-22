"""Acceptance and unit tests for Cerulion MCAP -> LeRobot v3 export."""

from __future__ import annotations

import json
import struct
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest
import torch
from lerobot.datasets.lerobot_dataset import LeRobotDataset
from mcap.writer import CompressionType, Writer as McapWriter

from cerulion_lerobot_export import (
    CameraTopicSpec,
    ExportConfig,
    ResamplingPolicy,
    TopicMapping,
    export_mcap_to_lerobot,
    export_recordings_to_lerobot,
    inspect_mcap_topics,
    read_cerulion_mcap,
    resample_episode,
)
from cerulion_lerobot_export.wire import (
    CERULION_SCHEMA_ENCODING,
    DEFAULT_HASH_RECIPE,
    DESCRIPTOR_VERSION,
    SO101_JSON_SCHEMA_HASH,
    WIRE_HEADER_V1_SIZE,
    WIRE_HEADER_V2_SIZE,
    JointStateMessage,
    SchemaDescriptor,
    decode_joint_state_wire,
    encode_compressed_image_wire,
    encode_image_wire,
    encode_joint_state_wire,
)

SO101_JOINTS: tuple[str, ...] = (
    "shoulder_pan",
    "shoulder_lift",
    "elbow_flex",
    "wrist_flex",
    "wrist_roll",
    "gripper",
)

GO2_JOINTS: tuple[str, ...] = (
    "FL_hip",
    "FL_thigh",
    "FL_calf",
    "FR_hip",
    "FR_thigh",
    "FR_calf",
    "RL_hip",
    "RL_thigh",
    "RL_calf",
    "RR_hip",
    "RR_thigh",
    "RR_calf",
)


def _state_oracle(t_sec: float, joint_count: int) -> np.ndarray:
    """Analytical linear trajectory: q_j(t) = 0.1 * (j + 1) + 0.25 * (j + 1) * t."""
    idx = np.arange(1, joint_count + 1, dtype=np.float64)
    return 0.1 * idx + 0.25 * idx * t_sec


def _action_oracle(t_sec: float, joint_count: int) -> np.ndarray:
    """Analytical linear command trajectory: a_j(t) = -0.05 * (j + 1) + 0.4 * (j + 1) * t."""
    idx = np.arange(1, joint_count + 1, dtype=np.float64)
    return -0.05 * idx + 0.4 * idx * t_sec


def _solid_rgb(height: int, width: int, r: int, g: int, b: int) -> np.ndarray:
    img = np.empty((height, width, 3), dtype=np.uint8)
    img[:, :, 0] = r
    img[:, :, 1] = g
    img[:, :, 2] = b
    return img


def _write_so101_cerulion_mcap(
    path: Path,
    *,
    duration_s: float = 1.0,
    base_ns: int = 1_700_000_000_000_000_000,
    state_hz: int = 50,
    action_hz: int = 25,
    camera_hz: int = 20,
    reverse_action_joint_order: bool = False,
    compression: CompressionType = CompressionType.ZSTD,
) -> None:
    """Write a realistic Cerulion MCAP recording for a 6-DOF SO-101 arm with 2 cameras."""
    js_desc = SchemaDescriptor(
        descriptor_version=DESCRIPTOR_VERSION,
        hash_recipe=DEFAULT_HASH_RECIPE,
        schema_hash=0x1010_2020_3030_4040,
        wire_fixed_size=0,
        wire_header_version=2,
    ).encode()
    img_desc = SchemaDescriptor(
        descriptor_version=DESCRIPTOR_VERSION,
        hash_recipe=DEFAULT_HASH_RECIPE,
        schema_hash=0x2020_3030_4040_5050,
        wire_fixed_size=16,
        wire_header_version=2,
    ).encode()
    comp_desc = SchemaDescriptor(
        descriptor_version=DESCRIPTOR_VERSION,
        hash_recipe=DEFAULT_HASH_RECIPE,
        schema_hash=0x3030_4040_5050_6060,
        wire_fixed_size=0,
        wire_header_version=2,
    ).encode()
    sched_desc = SchemaDescriptor(
        descriptor_version=DESCRIPTOR_VERSION,
        hash_recipe=DEFAULT_HASH_RECIPE,
        schema_hash=0,
        wire_fixed_size=40,
        wire_header_version=2,
    ).encode()

    with path.open("wb") as f:
        writer = McapWriter(f, compression=compression)
        writer.start(profile="cerulion", library="cerulion_bag_test")

        js_schema_id = writer.register_schema(
            name="sensor_msgs/JointState",
            encoding=CERULION_SCHEMA_ENCODING,
            data=js_desc,
        )
        img_schema_id = writer.register_schema(
            name="sensor_msgs/Image",
            encoding=CERULION_SCHEMA_ENCODING,
            data=img_desc,
        )
        comp_schema_id = writer.register_schema(
            name="sensor_msgs/CompressedImage",
            encoding=CERULION_SCHEMA_ENCODING,
            data=comp_desc,
        )
        sched_schema_id = writer.register_schema(
            name="cerulion.SchedulerTrace",
            encoding=CERULION_SCHEMA_ENCODING,
            data=sched_desc,
        )

        state_ch = writer.register_channel(
            topic="/so101/joint_states",
            message_encoding=CERULION_SCHEMA_ENCODING,
            schema_id=js_schema_id,
        )
        action_ch = writer.register_channel(
            topic="/so101/joint_commands",
            message_encoding=CERULION_SCHEMA_ENCODING,
            schema_id=js_schema_id,
        )
        top_cam_ch = writer.register_channel(
            topic="/so101/camera/top/image_raw",
            message_encoding=CERULION_SCHEMA_ENCODING,
            schema_id=img_schema_id,
        )
        wrist_cam_ch = writer.register_channel(
            topic="/so101/camera/wrist/compressed",
            message_encoding=CERULION_SCHEMA_ENCODING,
            schema_id=comp_schema_id,
        )
        sched_ch = writer.register_channel(
            topic="__cerulion/scheduler_trace",
            message_encoding=CERULION_SCHEMA_ENCODING,
            schema_id=sched_schema_id,
        )

        # Include a reserved __cerulion/* record to verify it is ignored.
        writer.add_message(
            channel_id=sched_ch,
            log_time=base_ns,
            publish_time=base_ns,
            data=b"\x00" * 40,
        )

        # State stream at state_hz from t=0.0 to t=duration_s inclusive.
        n_state = int(round(duration_s * state_hz)) + 1
        for i in range(n_state):
            t_s = i / state_hz
            ts_ns = base_ns + round(t_s * 1_000_000_000)
            pos = _state_oracle(t_s, len(SO101_JOINTS))
            vel = np.full(len(SO101_JOINTS), 0.25, dtype=np.float64) * np.arange(1, 7)
            frame = encode_joint_state_wire(
                JointStateMessage(
                    timestamp_ns=ts_ns,
                    frame_id="so101_base",
                    names=SO101_JOINTS,
                    positions=pos,
                    velocities=vel,
                    efforts=np.zeros(len(SO101_JOINTS), dtype=np.float64),
                ),
                sequence=i,
            )
            writer.add_message(
                channel_id=state_ch,
                log_time=ts_ns,
                publish_time=ts_ns,
                data=frame,
            )

        # Action stream at action_hz from t=0.0 to t=duration_s inclusive.
        n_action = int(round(duration_s * action_hz)) + 1
        act_names = tuple(reversed(SO101_JOINTS)) if reverse_action_joint_order else SO101_JOINTS
        for i in range(n_action):
            t_s = i / action_hz
            ts_ns = base_ns + round(t_s * 1_000_000_000)
            pos = _action_oracle(t_s, len(SO101_JOINTS))
            if reverse_action_joint_order:
                pos = pos[::-1].copy()
            frame = encode_joint_state_wire(
                JointStateMessage(
                    timestamp_ns=ts_ns,
                    frame_id="so101_base",
                    names=act_names,
                    positions=pos,
                    velocities=np.empty(0, dtype=np.float64),
                    efforts=np.empty(0, dtype=np.float64),
                ),
                sequence=i,
            )
            writer.add_message(
                channel_id=action_ch,
                log_time=ts_ns,
                publish_time=ts_ns,
                data=frame,
            )

        # Camera streams at camera_hz (raw rgb8 for top, JPEG compressed for wrist).
        n_cam = int(round(duration_s * camera_hz)) + 1
        for i in range(n_cam):
            t_s = i / camera_hz
            ts_ns = base_ns + round(t_s * 1_000_000_000)
            red = min(255, 20 + i * 10)
            blue = max(0, 240 - i * 10)
            top_rgb = _solid_rgb(32, 48, red, 100, blue)
            wrist_rgb = _solid_rgb(32, 48, blue, 180, red)
            writer.add_message(
                channel_id=top_cam_ch,
                log_time=ts_ns,
                publish_time=ts_ns,
                data=encode_image_wire(
                    top_rgb,
                    timestamp_ns=ts_ns,
                    frame_id="top_cam",
                    encoding="rgb8",
                    sequence=i,
                ),
            )
            writer.add_message(
                channel_id=wrist_cam_ch,
                log_time=ts_ns,
                publish_time=ts_ns,
                data=encode_compressed_image_wire(
                    wrist_rgb,
                    timestamp_ns=ts_ns,
                    frame_id="wrist_cam",
                    image_format="jpeg",
                    sequence=i,
                ),
            )

        writer.finish()


@pytest.mark.parametrize("use_videos", [True, False])
def test_so101_mcap_exports_and_loads_in_lerobot_dataset(
    tmp_path: Path,
    use_videos: bool,
) -> None:
    mcap_path = tmp_path / "so101_episode.mcap"
    _write_so101_cerulion_mcap(
        mcap_path,
        duration_s=1.0,
        reverse_action_joint_order=True,
    )

    # Reserved __cerulion/* channels are hidden from user topic inspection.
    topics = inspect_mcap_topics(mcap_path)
    assert [t.topic for t in topics] == [
        "/so101/camera/top/image_raw",
        "/so101/camera/wrist/compressed",
        "/so101/joint_commands",
        "/so101/joint_states",
    ]

    out_dir = tmp_path / f"lerobot_so101_vid_{use_videos}"
    fps = 10
    result = export_mcap_to_lerobot(
        mcap_path,
        ExportConfig(
            repo_id="local/so101-test",
            output_dir=out_dir,
            robot_type="so101",
            task="reach target",
            use_videos=use_videos,
            resampling=ResamplingPolicy(
                fps=fps,
                state_mode="linear",
                action_mode="linear",
            ),
        ),
    )

    # 1.0s at 10 Hz inclusive of endpoints -> 11 frames (t = 0.0, 0.1, ..., 1.0).
    assert result.codebase_version == "v3.0"
    assert result.num_episodes == 1
    assert result.total_frames == 11
    assert result.episode_frame_counts == (11,)
    assert result.camera_keys == (
        "observation.images.top",
        "observation.images.wrist",
    )

    # Load back with the real Hugging Face LeRobotDataset v3 reader.
    ds = LeRobotDataset(repo_id="local/so101-test", root=out_dir)
    assert ds.meta.info.codebase_version == "v3.0"
    assert ds.meta.info.robot_type == "so101"
    assert ds.fps == fps
    assert ds.num_episodes == 1
    assert len(ds) == 11

    for k in range(len(ds)):
        sample = ds[k]
        t_s = k / fps
        expected_state = torch.tensor(
            _state_oracle(t_s, len(SO101_JOINTS)), dtype=torch.float32
        )
        expected_action = torch.tensor(
            _action_oracle(t_s, len(SO101_JOINTS)), dtype=torch.float32
        )
        assert torch.allclose(sample["observation.state"], expected_state, atol=1e-5)
        assert torch.allclose(sample["action"], expected_action, atol=1e-5)
        assert sample["episode_index"].item() == 0
        assert sample["frame_index"].item() == k
        assert sample["observation.images.top"].shape == (3, 32, 48)
        assert sample["observation.images.wrist"].shape == (3, 32, 48)

    # Verify camera channel pairing on first and last frames (top transitions red up, blue down).
    first_top = ds[0]["observation.images.top"]
    last_top = ds[10]["observation.images.top"]
    assert last_top[0].mean().item() > first_top[0].mean().item() + 0.4
    assert first_top[2].mean().item() > last_top[2].mean().item() + 0.4


def test_go2_mcap_exports_and_loads_in_lerobot_dataset(tmp_path: Path) -> None:
    """Verify a 12-DOF Go2 recording with compressed front camera loads in LeRobotDataset."""
    mcap_path = tmp_path / "go2_episode.mcap"
    base_ns = 1_800_000_000_000_000_000
    js_desc = SchemaDescriptor(2, DEFAULT_HASH_RECIPE, 0xAAAA, 0, 2).encode()
    comp_desc = SchemaDescriptor(2, DEFAULT_HASH_RECIPE, 0xBBBB, 0, 2).encode()

    with mcap_path.open("wb") as f:
        writer = McapWriter(f, compression=CompressionType.NONE)
        writer.start(profile="cerulion", library="cerulion_bag_test")
        js_sid = writer.register_schema("sensor_msgs/JointState", CERULION_SCHEMA_ENCODING, js_desc)
        cam_sid = writer.register_schema(
            "sensor_msgs/CompressedImage", CERULION_SCHEMA_ENCODING, comp_desc
        )
        st_ch = writer.register_channel("/go2/joint_states", CERULION_SCHEMA_ENCODING, js_sid)
        act_ch = writer.register_channel("/go2/joint_commands", CERULION_SCHEMA_ENCODING, js_sid)
        cam_ch = writer.register_channel(
            "/go2/camera/front/compressed", CERULION_SCHEMA_ENCODING, cam_sid
        )

        for i in range(21):  # 0.0s .. 0.5s at 40 Hz
            t_s = i / 40.0
            ts_ns = base_ns + round(t_s * 1_000_000_000)
            writer.add_message(
                st_ch,
                log_time=ts_ns,
                publish_time=ts_ns,
                data=encode_joint_state_wire(
                    JointStateMessage(
                        timestamp_ns=ts_ns,
                        frame_id="base_link",
                        names=GO2_JOINTS,
                        positions=_state_oracle(t_s, len(GO2_JOINTS)),
                        velocities=np.empty(0, dtype=np.float64),
                        efforts=np.empty(0, dtype=np.float64),
                    ),
                    schema_hash=0xAAAA,
                    sequence=i,
                ),
            )
            writer.add_message(
                act_ch,
                log_time=ts_ns,
                publish_time=ts_ns,
                data=encode_joint_state_wire(
                    JointStateMessage(
                        timestamp_ns=ts_ns,
                        frame_id="base_link",
                        names=GO2_JOINTS,
                        positions=_action_oracle(t_s, len(GO2_JOINTS)),
                        velocities=np.empty(0, dtype=np.float64),
                        efforts=np.empty(0, dtype=np.float64),
                    ),
                    schema_hash=0xAAAA,
                    sequence=i,
                ),
            )
            if i % 2 == 0:  # 20 Hz camera
                writer.add_message(
                    cam_ch,
                    log_time=ts_ns,
                    publish_time=ts_ns,
                    data=encode_compressed_image_wire(
                        _solid_rgb(32, 48, 50 + i * 5, 120, 200),
                        timestamp_ns=ts_ns,
                        frame_id="front_cam",
                        image_format="jpeg",
                        schema_hash=0xBBBB,
                        sequence=i // 2,
                    ),
                )
        writer.finish()

    out_dir = tmp_path / "lerobot_go2"
    export_mcap_to_lerobot(
        mcap_path,
        ExportConfig(
            repo_id="local/go2-walk",
            output_dir=out_dir,
            robot_type="go2",
            task="trot forward",
            resampling=ResamplingPolicy(fps=20),
        ),
    )

    ds = LeRobotDataset(repo_id="local/go2-walk", root=out_dir)
    assert ds.num_episodes == 1
    assert len(ds) == 11  # 0.5s at 20 Hz inclusive -> 11 frames
    assert ds[0]["observation.state"].shape == (12,)
    assert ds[0]["action"].shape == (12,)
    assert ds[0]["observation.images.front"].shape == (3, 32, 48)
    assert torch.allclose(
        ds[5]["observation.state"],
        torch.tensor(_state_oracle(0.25, 12), dtype=torch.float32),
        atol=1e-5,
    )
    assert torch.allclose(
        ds[5]["action"],
        torch.tensor(_action_oracle(0.25, 12), dtype=torch.float32),
        atol=1e-5,
    )


def test_so101_json_in_wire_frame_exports_cleanly(tmp_path: Path) -> None:
    """Verify compatibility with cerulion.so101.NativeTopicAdapter(use_typed_schema=False)."""
    mcap_path = tmp_path / "so101_json_wire.mcap"
    base_ns = 1_750_000_000_000_000_000
    wire_hdr = struct.Struct("<QIIIIQQ")

    def build_json_wire_frame(payload_dict: dict, ts_ns: int, seq: int) -> bytes:
        body = json.dumps(payload_dict, separators=(",", ":"), sort_keys=True).encode("utf-8")
        return (
            wire_hdr.pack(
                SO101_JSON_SCHEMA_HASH,
                WIRE_HEADER_V2_SIZE + len(body),
                0,
                0,
                seq,
                ts_ns,
                0,
            )
            + body
        )

    js_desc = SchemaDescriptor(2, DEFAULT_HASH_RECIPE, SO101_JSON_SCHEMA_HASH, 0, 2).encode()
    with mcap_path.open("wb") as f:
        writer = McapWriter(f, compression=CompressionType.NONE)
        writer.start(profile="cerulion", library="cerulion_so101_json_test")
        sid = writer.register_schema("sensor_msgs/JointState", CERULION_SCHEMA_ENCODING, js_desc)
        st_ch = writer.register_channel("/so101/joint_states", CERULION_SCHEMA_ENCODING, sid)
        act_ch = writer.register_channel("/so101/joint_commands", CERULION_SCHEMA_ENCODING, sid)

        for i in range(6):  # 0.0s .. 0.5s at 10 Hz
            t_s = i / 10.0
            ts_ns = base_ns + round(t_s * 1_000_000_000)
            writer.add_message(
                st_ch,
                log_time=ts_ns,
                publish_time=ts_ns,
                data=build_json_wire_frame(
                    {
                        "stamp_ns": ts_ns,
                        "frame_id": "so101_base",
                        "name": list(SO101_JOINTS),
                        "position": _state_oracle(t_s, 6).tolist(),
                        "velocity": [],
                        "effort": [],
                    },
                    ts_ns,
                    i,
                ),
            )
            writer.add_message(
                act_ch,
                log_time=ts_ns,
                publish_time=ts_ns,
                data=build_json_wire_frame(
                    {
                        "stamp_ns": ts_ns,
                        "frame_id": "so101_base",
                        "name": list(SO101_JOINTS),
                        "position": _action_oracle(t_s, 6).tolist(),
                        "velocity": [],
                        "effort": [],
                    },
                    ts_ns,
                    i,
                ),
            )
        writer.finish()

    out_dir = tmp_path / "lerobot_so101_json"
    result = export_mcap_to_lerobot(
        mcap_path,
        ExportConfig(
            repo_id="local/so101-json",
            output_dir=out_dir,
            use_videos=False,
            resampling=ResamplingPolicy(fps=10),
        ),
    )
    assert result.total_frames == 6
    ds = LeRobotDataset(repo_id="local/so101-json", root=out_dir)
    assert len(ds) == 6
    assert torch.allclose(
        ds[3]["observation.state"],
        torch.tensor(_state_oracle(0.3, 6), dtype=torch.float32),
        atol=1e-5,
    )
    assert torch.allclose(
        ds[3]["action"],
        torch.tensor(_action_oracle(0.3, 6), dtype=torch.float32),
        atol=1e-5,
    )


def test_multi_episode_export_preserves_episode_boundaries(tmp_path: Path) -> None:
    ep0 = tmp_path / "ep0.mcap"
    ep1 = tmp_path / "ep1.mcap"
    _write_so101_cerulion_mcap(ep0, duration_s=0.4, base_ns=1_000_000_000_000)
    _write_so101_cerulion_mcap(ep1, duration_s=0.6, base_ns=2_000_000_000_000)

    out_dir = tmp_path / "lerobot_multi"
    result = export_recordings_to_lerobot(
        [ep0, ep1],
        ExportConfig(
            repo_id="local/so101-multi",
            output_dir=out_dir,
            use_videos=False,
            resampling=ResamplingPolicy(fps=10),
        ),
        tasks=["grasp cube", "place cube"],
    )
    assert result.num_episodes == 2
    assert result.episode_frame_counts == (5, 7)
    assert result.total_frames == 12

    ds = LeRobotDataset(repo_id="local/so101-multi", root=out_dir)
    assert ds.num_episodes == 2
    assert len(ds) == 12
    assert ds[4]["episode_index"].item() == 0
    assert ds[5]["episode_index"].item() == 1
    assert ds[5]["frame_index"].item() == 0
    # First frame of episode 1 starts at local t=0.0.
    assert torch.allclose(
        ds[5]["observation.state"],
        torch.tensor(_state_oracle(0.0, 6), dtype=torch.float32),
        atol=1e-5,
    )


def test_resampling_modes_oracle_and_tie_breaking(tmp_path: Path) -> None:
    """Verify linear, nearest (tie breaks to earlier sample), and previous modes."""
    mcap_path = tmp_path / "resample_oracle.mcap"
    base_ns = 1_000_000_000
    js_desc = SchemaDescriptor(2, DEFAULT_HASH_RECIPE, 0x1111, 0, 2).encode()

    # Samples at t = 0.0s (val=0.0) and t = 0.2s (val=10.0).
    # Grid at fps=10 samples t = 0.0s, 0.1s (exact midpoint!), 0.2s.
    with mcap_path.open("wb") as f:
        writer = McapWriter(f, compression=CompressionType.NONE)
        writer.start(profile="cerulion", library="oracle")
        sid = writer.register_schema("sensor_msgs/JointState", CERULION_SCHEMA_ENCODING, js_desc)
        st_ch = writer.register_channel("/so101/joint_states", CERULION_SCHEMA_ENCODING, sid)
        act_ch = writer.register_channel("/so101/joint_commands", CERULION_SCHEMA_ENCODING, sid)

        for idx, (t_ns, st_v, act_v) in enumerate(
            [
                (base_ns, 0.0, 100.0),
                (base_ns + 200_000_000, 10.0, 200.0),
            ]
        ):
            writer.add_message(
                st_ch,
                log_time=t_ns,
                publish_time=t_ns,
                data=encode_joint_state_wire(
                    JointStateMessage(
                        timestamp_ns=t_ns,
                        frame_id="",
                        names=("j0",),
                        positions=np.array([st_v], dtype=np.float64),
                        velocities=np.empty(0, dtype=np.float64),
                        efforts=np.empty(0, dtype=np.float64),
                    ),
                    schema_hash=0x1111,
                    sequence=idx,
                ),
            )
            writer.add_message(
                act_ch,
                log_time=t_ns,
                publish_time=t_ns,
                data=encode_joint_state_wire(
                    JointStateMessage(
                        timestamp_ns=t_ns,
                        frame_id="",
                        names=("j0",),
                        positions=np.array([act_v], dtype=np.float64),
                        velocities=np.empty(0, dtype=np.float64),
                        efforts=np.empty(0, dtype=np.float64),
                    ),
                    schema_hash=0x1111,
                    sequence=idx,
                ),
            )
        writer.finish()

    streams = read_cerulion_mcap(mcap_path)

    ep_linear = resample_episode(
        streams, ResamplingPolicy(fps=10, state_mode="linear", action_mode="linear")
    )
    np.testing.assert_allclose(ep_linear.states[:, 0], [0.0, 5.0, 10.0], atol=1e-6)
    np.testing.assert_allclose(ep_linear.actions[:, 0], [100.0, 150.0, 200.0], atol=1e-6)

    ep_nearest = resample_episode(
        streams, ResamplingPolicy(fps=10, state_mode="nearest", action_mode="nearest")
    )
    # At exact midpoint t=0.1s, tie breaks deterministically to earlier sample (0.0 / 100.0).
    np.testing.assert_allclose(ep_nearest.states[:, 0], [0.0, 0.0, 10.0], atol=1e-6)
    np.testing.assert_allclose(ep_nearest.actions[:, 0], [100.0, 100.0, 200.0], atol=1e-6)

    ep_prev = resample_episode(
        streams, ResamplingPolicy(fps=10, state_mode="previous", action_mode="previous")
    )
    np.testing.assert_allclose(ep_prev.states[:, 0], [0.0, 0.0, 10.0], atol=1e-6)
    np.testing.assert_allclose(ep_prev.actions[:, 0], [100.0, 100.0, 200.0], atol=1e-6)


def test_determinism_two_exports_match_exactly(tmp_path: Path) -> None:
    mcap_path = tmp_path / "det.mcap"
    _write_so101_cerulion_mcap(mcap_path, duration_s=0.5)

    out_a = tmp_path / "det_a"
    out_b = tmp_path / "det_b"
    cfg_a = ExportConfig(
        repo_id="local/det",
        output_dir=out_a,
        use_videos=False,
        resampling=ResamplingPolicy(fps=15),
    )
    cfg_b = ExportConfig(
        repo_id="local/det",
        output_dir=out_b,
        use_videos=False,
        resampling=ResamplingPolicy(fps=15),
    )
    res_a = export_mcap_to_lerobot(mcap_path, cfg_a)
    res_b = export_mcap_to_lerobot(mcap_path, cfg_b)
    assert res_a.total_frames == res_b.total_frames

    ds_a = LeRobotDataset(repo_id="local/det", root=out_a)
    ds_b = LeRobotDataset(repo_id="local/det", root=out_b)
    assert len(ds_a) == len(ds_b)
    for k in range(len(ds_a)):
        assert torch.equal(ds_a[k]["observation.state"], ds_b[k]["observation.state"])
        assert torch.equal(ds_a[k]["action"], ds_b[k]["action"])


def test_v1_wire_header_decoding() -> None:
    """Confirm v1 32-byte wire headers decode cleanly."""
    v2_frame = encode_joint_state_wire(
        JointStateMessage(
            timestamp_ns=42_000_000,
            frame_id="arm",
            names=("a", "b"),
            positions=np.array([1.25, -2.5], dtype=np.float64),
            velocities=np.empty(0, dtype=np.float64),
            efforts=np.empty(0, dtype=np.float64),
        ),
        schema_hash=0x9999,
        sequence=7,
    )
    # Strip step_tag (bytes 32..40) and adjust total_size and offset_table_offset by -8.
    schema_hash, total_size, ot_off, ot_cnt, seq, ts_ns, _step = struct.unpack_from(
        "<QIIIIQQ", v2_frame, 0
    )
    v1_hdr = struct.pack(
        "<QIIIIQ",
        schema_hash,
        total_size - 8,
        ot_off - 8,
        ot_cnt,
        seq,
        ts_ns,
    )
    assert len(v1_hdr) == WIRE_HEADER_V1_SIZE
    v1_frame = v1_hdr + v2_frame[WIRE_HEADER_V2_SIZE:]
    decoded = decode_joint_state_wire(v1_frame, wire_header_version=1)
    assert decoded.timestamp_ns == 42_000_000
    assert decoded.frame_id == "arm"
    assert decoded.names == ("a", "b")
    np.testing.assert_allclose(decoded.positions, [1.25, -2.5])


def test_error_arms_non_overlapping_and_existing_output(tmp_path: Path) -> None:
    mcap_path = tmp_path / "disjoint.mcap"
    js_desc = SchemaDescriptor(2, DEFAULT_HASH_RECIPE, 0x2222, 0, 2).encode()
    with mcap_path.open("wb") as f:
        writer = McapWriter(f, compression=CompressionType.NONE)
        writer.start(profile="cerulion", library="err_test")
        sid = writer.register_schema("sensor_msgs/JointState", CERULION_SCHEMA_ENCODING, js_desc)
        st_ch = writer.register_channel("/so101/joint_states", CERULION_SCHEMA_ENCODING, sid)
        act_ch = writer.register_channel("/so101/joint_commands", CERULION_SCHEMA_ENCODING, sid)
        # Disjoint time ranges: state at t=1s, action at t=5s.
        writer.add_message(
            st_ch,
            log_time=1_000_000_000,
            publish_time=1_000_000_000,
            data=encode_joint_state_wire(
                JointStateMessage(1_000_000_000, "", ("j0",), np.array([0.0]), np.empty(0), np.empty(0)),
                schema_hash=0x2222,
            ),
        )
        writer.add_message(
            act_ch,
            log_time=5_000_000_000,
            publish_time=5_000_000_000,
            data=encode_joint_state_wire(
                JointStateMessage(5_000_000_000, "", ("j0",), np.array([1.0]), np.empty(0), np.empty(0)),
                schema_hash=0x2222,
            ),
        )
        writer.finish()

    with pytest.raises(ValueError, match="no overlapping time window"):
        export_mcap_to_lerobot(
            mcap_path,
            ExportConfig(repo_id="local/err", output_dir=tmp_path / "out_disjoint"),
        )

    existing_dir = tmp_path / "already_exists"
    existing_dir.mkdir()
    with pytest.raises(FileExistsError, match="already exists"):
        export_mcap_to_lerobot(
            mcap_path,
            ExportConfig(repo_id="local/err", output_dir=existing_dir, overwrite=False),
        )


def test_cli_end_to_end(tmp_path: Path) -> None:
    mcap_path = tmp_path / "cli_so101.mcap"
    _write_so101_cerulion_mcap(mcap_path, duration_s=0.4)
    out_dir = tmp_path / "cli_out"

    proc = subprocess.run(
        [
            sys.executable,
            "-m",
            "cerulion_lerobot_export",
            "--input",
            str(mcap_path),
            "--output",
            str(out_dir),
            "--repo-id",
            "local/so101-cli",
            "--fps",
            "10",
            "--robot-type",
            "so101",
            "--task",
            "cli smoke test",
            "--state-topic",
            "/so101/joint_states",
            "--action-topic",
            "/so101/joint_commands",
            "--camera",
            "top=/so101/camera/top/image_raw",
            "--no-videos",
        ],
        capture_output=True,
        text=True,
        check=True,
    )
    payload = json.loads(proc.stdout)
    assert payload["codebase_version"] == "v3.0"
    assert payload["num_episodes"] == 1
    assert payload["total_frames"] == 5
    assert payload["camera_keys"] == ["observation.images.top"]

    ds = LeRobotDataset(repo_id="local/so101-cli", root=out_dir)
    assert len(ds) == 5
    assert ds[0]["observation.images.top"].shape == (3, 32, 48)
