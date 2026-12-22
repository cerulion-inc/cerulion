"""Export Cerulion MCAP recordings to Hugging Face LeRobot v3 datasets."""

from __future__ import annotations

import shutil
from collections.abc import Sequence
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from lerobot.datasets.lerobot_dataset import CODEBASE_VERSION, LeRobotDataset

from cerulion_lerobot_export.reader import (
    TimestampSource,
    TopicMapping,
    read_cerulion_mcap,
)
from cerulion_lerobot_export.resampling import (
    ResampledEpisode,
    ResamplingPolicy,
    resample_episode,
)


@dataclass(frozen=True)
class ExportConfig:
    """Configuration for exporting Cerulion MCAP recordings to LeRobot v3."""

    repo_id: str
    output_dir: Path
    resampling: ResamplingPolicy = field(default_factory=ResamplingPolicy)
    topic_mapping: TopicMapping = field(default_factory=TopicMapping)
    task: str = "cerulion recording"
    robot_type: str = "so101"
    use_videos: bool = True
    overwrite: bool = False
    timestamp_source: TimestampSource = "message_or_log_time"

    def __post_init__(self) -> None:
        if not self.repo_id or not self.repo_id.strip():
            raise ValueError("repo_id must be a non-empty string")
        if not self.task or not self.task.strip():
            raise ValueError("task must be a non-empty string")


@dataclass(frozen=True)
class ExportResult:
    """Summary returned after a completed LeRobot v3 export."""

    output_dir: Path
    repo_id: str
    codebase_version: str
    fps: int
    num_episodes: int
    total_frames: int
    episode_frame_counts: tuple[int, ...]
    state_feature_names: tuple[str, ...]
    action_feature_names: tuple[str, ...]
    camera_keys: tuple[str, ...]


def _build_lerobot_features(
    episode: ResampledEpisode,
    *,
    use_videos: bool,
) -> dict[str, dict[str, Any]]:
    features: dict[str, dict[str, Any]] = {
        "observation.state": {
            "dtype": "float32",
            "shape": (len(episode.state_feature_names),),
            "names": list(episode.state_feature_names),
        },
        "action": {
            "dtype": "float32",
            "shape": (len(episode.action_feature_names),),
            "names": list(episode.action_feature_names),
        },
    }
    media_dtype = "video" if use_videos else "image"
    for cam_name in sorted(episode.camera_shapes):
        h, w, c = episode.camera_shapes[cam_name]
        features[f"observation.images.{cam_name}"] = {
            "dtype": media_dtype,
            "shape": (h, w, c),
            "names": ["height", "width", "channels"],
        }
    return features


def _validate_episode_compatibility(
    reference: ResampledEpisode,
    candidate: ResampledEpisode,
    source_path: Path,
) -> None:
    if candidate.state_feature_names != reference.state_feature_names:
        raise ValueError(
            f"recording {source_path} has state features {candidate.state_feature_names}, "
            f"expected {reference.state_feature_names}"
        )
    if candidate.action_feature_names != reference.action_feature_names:
        raise ValueError(
            f"recording {source_path} has action features {candidate.action_feature_names}, "
            f"expected {reference.action_feature_names}"
        )
    if candidate.camera_shapes != reference.camera_shapes:
        raise ValueError(
            f"recording {source_path} has camera shapes {candidate.camera_shapes}, "
            f"expected {reference.camera_shapes}"
        )


def export_recordings_to_lerobot(
    mcap_paths: Sequence[str | Path],
    config: ExportConfig,
    *,
    tasks: Sequence[str] | None = None,
) -> ExportResult:
    """Export one or more Cerulion MCAP recordings into one LeRobot v3 dataset.

    Each MCAP file becomes one episode in the output dataset.
    """
    paths = [Path(p) for p in mcap_paths]
    if not paths:
        raise ValueError("at least one MCAP recording path is required")
    if tasks is not None and len(tasks) != len(paths):
        raise ValueError(
            f"tasks length ({len(tasks)}) must match mcap_paths length ({len(paths)})"
        )

    output_dir = Path(config.output_dir)
    if output_dir.exists():
        if not config.overwrite:
            raise FileExistsError(
                f"output directory already exists: {output_dir} (pass overwrite=True to replace)"
            )
        shutil.rmtree(output_dir)

    resampled_episodes: list[ResampledEpisode] = []
    for path in paths:
        streams = read_cerulion_mcap(
            path,
            mapping=config.topic_mapping,
            timestamp_source=config.timestamp_source,
        )
        # Lock joint ordering across episodes to the first episode's resolved order.
        policy = config.resampling
        if resampled_episodes and policy.joint_names is None:
            policy = ResamplingPolicy(
                fps=policy.fps,
                state_mode=policy.state_mode,
                action_mode=policy.action_mode,
                camera_mode=policy.camera_mode,
                joint_names=resampled_episodes[0].joint_names,
                include_velocity=policy.include_velocity,
                include_effort=policy.include_effort,
                max_gap_s=policy.max_gap_s,
                image_size=policy.image_size,
            )
        episode = resample_episode(streams, policy)
        if resampled_episodes:
            _validate_episode_compatibility(resampled_episodes[0], episode, path)
        resampled_episodes.append(episode)

    first = resampled_episodes[0]
    features = _build_lerobot_features(first, use_videos=config.use_videos)
    has_cameras = bool(first.camera_shapes)

    dataset = LeRobotDataset.create(
        repo_id=config.repo_id,
        fps=config.resampling.fps,
        features=features,
        root=output_dir,
        robot_type=config.robot_type,
        use_videos=config.use_videos and has_cameras,
    )

    episode_frame_counts: list[int] = []
    for ep_idx, episode in enumerate(resampled_episodes):
        ep_task = tasks[ep_idx] if tasks is not None else config.task
        for frame_idx in range(episode.num_frames):
            frame: dict[str, Any] = {
                "observation.state": episode.states[frame_idx],
                "action": episode.actions[frame_idx],
                "task": ep_task,
            }
            for cam_name in sorted(episode.cameras):
                frame[f"observation.images.{cam_name}"] = episode.cameras[cam_name][frame_idx]
            dataset.add_frame(frame)
        dataset.save_episode()
        episode_frame_counts.append(episode.num_frames)

    dataset.finalize()

    return ExportResult(
        output_dir=output_dir,
        repo_id=config.repo_id,
        codebase_version=CODEBASE_VERSION,
        fps=config.resampling.fps,
        num_episodes=len(episode_frame_counts),
        total_frames=sum(episode_frame_counts),
        episode_frame_counts=tuple(episode_frame_counts),
        state_feature_names=first.state_feature_names,
        action_feature_names=first.action_feature_names,
        camera_keys=tuple(f"observation.images.{c}" for c in sorted(first.camera_shapes)),
    )


def export_mcap_to_lerobot(
    mcap_path: str | Path,
    config: ExportConfig,
) -> ExportResult:
    """Export a single Cerulion MCAP recording into a one-episode LeRobot v3 dataset."""
    return export_recordings_to_lerobot([mcap_path], config)
