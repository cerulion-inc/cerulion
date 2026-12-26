"""Export Cerulion MCAP recordings to Hugging Face LeRobot v3 datasets."""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
import shutil
import tempfile

from lerobot.datasets.lerobot_dataset import CODEBASE_VERSION, LeRobotDataset

from .reader import ExportError, TimestampSource, TopicMapping, read_cerulion_mcap
from .resampling import PairingPolicy, ResampledEpisode, resample_recording


@dataclass(frozen=True)
class ExportConfig:
    input_paths: tuple[Path, ...]
    output_dir: Path
    repo_id: str = "local/cerulion_export"
    robot_type: str = "cerulion_robot"
    task: str = "teleoperation"
    topic_mapping: TopicMapping = field(default_factory=TopicMapping)
    pairing: PairingPolicy = field(default_factory=PairingPolicy)
    timestamp_source: TimestampSource = "log_time"
    use_videos: bool = True
    overwrite: bool = False
    image_writer_threads: int = 0
    image_writer_processes: int = 0


@dataclass(frozen=True)
class ExportResult:
    output_dir: Path
    repo_id: str
    codebase_version: str
    fps: int
    pairing: str
    timestamp_source: TimestampSource
    num_episodes: int
    episode_frame_counts: tuple[int, ...]
    total_frames: int
    held_action_frames: int
    episode_held_action_frames: tuple[int, ...]
    state_feature_names: tuple[str, ...]
    action_feature_names: tuple[str, ...]
    camera_keys: tuple[str, ...]
    warnings: tuple[str, ...] = ()


def _build_features(
    episode: ResampledEpisode,
    *,
    use_videos: bool,
) -> dict[str, dict[str, object]]:
    features: dict[str, dict[str, object]] = {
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
    image_dtype = "video" if use_videos else "image"
    for cam_name, frames in episode.cameras.items():
        h, w, c = int(frames.shape[1]), int(frames.shape[2]), int(frames.shape[3])
        features[f"observation.images.{cam_name}"] = {
            "dtype": image_dtype,
            "shape": (h, w, c),
            "names": ["height", "width", "channels"],
        }
    return features


def _validate_episode_compatibility(
    reference: ResampledEpisode,
    candidate: ResampledEpisode,
    *,
    index: int,
) -> None:
    if candidate.state_feature_names != reference.state_feature_names:
        raise ExportError(
            f"Episode {index} state features {candidate.state_feature_names} do not match "
            f"episode 0 state features {reference.state_feature_names}"
        )
    if candidate.action_feature_names != reference.action_feature_names:
        raise ExportError(
            f"Episode {index} action features {candidate.action_feature_names} do not match "
            f"episode 0 action features {reference.action_feature_names}"
        )
    if set(candidate.cameras.keys()) != set(reference.cameras.keys()):
        raise ExportError(
            f"Episode {index} cameras {sorted(candidate.cameras)} do not match "
            f"episode 0 cameras {sorted(reference.cameras)}"
        )
    for cam_name, ref_frames in reference.cameras.items():
        cand_frames = candidate.cameras[cam_name]
        if cand_frames.shape[1:] != ref_frames.shape[1:]:
            raise ExportError(
                f"Episode {index} camera '{cam_name}' shape {cand_frames.shape[1:]} "
                f"does not match episode 0 shape {ref_frames.shape[1:]}"
            )


def _write_dataset(
    dataset_dir: Path,
    episodes: list[ResampledEpisode],
    config: ExportConfig,
    features: dict[str, dict[str, object]],
) -> None:
    dataset = LeRobotDataset.create(
        repo_id=config.repo_id,
        fps=config.pairing.fps,
        features=features,
        root=dataset_dir,
        robot_type=config.robot_type,
        use_videos=config.use_videos,
        image_writer_processes=config.image_writer_processes,
        image_writer_threads=config.image_writer_threads,
    )

    for episode in episodes:
        for idx in range(episode.frame_count):
            frame: dict[str, object] = {
                "observation.state": episode.state[idx],
                "action": episode.action[idx],
                "task": config.task,
            }
            for cam_name, frames in episode.cameras.items():
                frame[f"observation.images.{cam_name}"] = frames[idx]
            dataset.add_frame(frame)
        dataset.save_episode()

    dataset.finalize()


def export_mcap_to_lerobot(config: ExportConfig) -> ExportResult:
    """Convert one or more Cerulion MCAP recordings into a LeRobot v3 dataset.

    Inputs are validated and paired before any output directory is touched. When
    ``overwrite=True``, the new dataset is written and finalized in a staging
    directory before replacing ``output_dir``, leaving any existing dataset intact
    if export fails.
    """
    if not config.input_paths:
        raise ExportError("At least one input MCAP recording path is required")
    config.pairing.validate()

    output_dir = Path(config.output_dir)
    if output_dir.exists() and not config.overwrite:
        raise FileExistsError(
            f"Output directory already exists: {output_dir} (pass --overwrite to replace)"
        )

    # Read, validate, and pair all inputs before touching output_dir.
    episodes: list[ResampledEpisode] = []
    all_warnings: list[str] = []
    for input_path in config.input_paths:
        streams = read_cerulion_mcap(
            input_path,
            mapping=config.topic_mapping,
            timestamp_source=config.timestamp_source,
        )
        resampled_list = resample_recording(streams, config.pairing)
        for ep in resampled_list:
            if episodes:
                _validate_episode_compatibility(episodes[0], ep, index=len(episodes))
            episodes.append(ep)
            all_warnings.extend(ep.warnings)

    reference = episodes[0]
    features = _build_features(reference, use_videos=config.use_videos)

    # Write and finalize in a sibling staging directory, then swap atomically.
    output_dir.parent.mkdir(parents=True, exist_ok=True)
    staging_root = Path(
        tempfile.mkdtemp(prefix=f".{output_dir.name}.staging-", dir=output_dir.parent)
    )
    staging_dataset_dir = staging_root / "dataset"
    backup_dir = staging_root / "backup"

    try:
        _write_dataset(staging_dataset_dir, episodes, config, features)

        if output_dir.exists():
            output_dir.rename(backup_dir)
            try:
                staging_dataset_dir.rename(output_dir)
            except BaseException:
                if backup_dir.exists() and not output_dir.exists():
                    backup_dir.rename(output_dir)
                raise
        else:
            staging_dataset_dir.rename(output_dir)
    finally:
        shutil.rmtree(staging_root, ignore_errors=True)

    camera_keys = tuple(f"observation.images.{name}" for name in reference.cameras)
    episode_counts = tuple(ep.frame_count for ep in episodes)
    held_counts = tuple(ep.held_action_frames for ep in episodes)

    return ExportResult(
        output_dir=output_dir,
        repo_id=config.repo_id,
        codebase_version=CODEBASE_VERSION,
        fps=config.pairing.fps,
        pairing="time",
        timestamp_source=config.timestamp_source,
        num_episodes=len(episodes),
        episode_frame_counts=episode_counts,
        total_frames=sum(episode_counts),
        held_action_frames=sum(held_counts),
        episode_held_action_frames=held_counts,
        state_feature_names=reference.state_feature_names,
        action_feature_names=reference.action_feature_names,
        camera_keys=camera_keys,
        warnings=tuple(all_warnings),
    )
