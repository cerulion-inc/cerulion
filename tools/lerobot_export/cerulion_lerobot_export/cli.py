"""Command-line interface for exporting Cerulion MCAP recordings to LeRobot v3."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys
from typing import Sequence

from .exporter import ExportConfig, export_mcap_to_lerobot
from .reader import CameraTopicSpec, ExportError, TopicMapping
from .resampling import (
    DEFAULT_MAX_ACTION_AGE_MS,
    DEFAULT_MAX_CAMERA_AGE_MS,
    DEFAULT_MAX_STATE_AGE_MS,
    PairingPolicy,
)


def _parse_camera_arg(value: str) -> CameraTopicSpec:
    if "=" not in value:
        raise ExportError(
            f"Invalid --camera '{value}': expected NAME=TOPIC (e.g. top=/so101/camera/top/image_raw)"
        )
    name, topic = value.split("=", 1)
    name = name.strip()
    topic = topic.strip()
    if not name or not topic:
        raise ExportError(f"Invalid --camera '{value}': name and topic must be non-empty")
    return CameraTopicSpec(name=name, topic=topic)


def _parse_image_size(value: str) -> tuple[int, int]:
    parts = value.lower().split("x")
    if len(parts) != 2:
        raise ExportError(
            f"Invalid --image-size '{value}': expected HEIGHTxWIDTH (e.g. 480x640)"
        )
    try:
        height, width = int(parts[0]), int(parts[1])
    except ValueError as exc:
        raise ExportError(
            f"Invalid --image-size '{value}': expected integer HEIGHTxWIDTH"
        ) from exc
    if height <= 0 or width <= 0:
        raise ExportError(f"--image-size must be positive, got {height}x{width}")
    return height, width


def _parse_joint_names(value: str | None) -> tuple[str, ...] | None:
    if value is None:
        return None
    names = tuple(part.strip() for part in value.split(",") if part.strip())
    if not names:
        raise ExportError("Joint name list must not be empty")
    return names


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="cerulion-lerobot-export",
        description="Export Cerulion MCAP recordings to Hugging Face LeRobot v3 datasets.",
    )
    parser.add_argument(
        "--input",
        dest="inputs",
        action="append",
        required=True,
        help="Input Cerulion .mcap recording path (repeatable for multi-episode datasets).",
    )
    parser.add_argument(
        "--output",
        required=True,
        help="Output directory for the LeRobot v3 dataset.",
    )
    parser.add_argument(
        "--repo-id",
        default="local/cerulion_export",
        help="LeRobot dataset repo_id metadata field (default: local/cerulion_export).",
    )
    parser.add_argument(
        "--fps",
        type=int,
        default=30,
        help="Target integer frame rate in Hz (default: 30).",
    )
    parser.add_argument(
        "--state-topic",
        default=None,
        help="Joint state topic (auto-detected if omitted).",
    )
    parser.add_argument(
        "--action-topic",
        default=None,
        help="Joint command/action topic (auto-detected if omitted).",
    )
    parser.add_argument(
        "--camera",
        dest="cameras",
        action="append",
        default=[],
        help="Camera mapping NAME=TOPIC (repeatable; auto-detected if omitted).",
    )
    parser.add_argument(
        "--state-joint-names",
        default=None,
        help="Explicit comma-separated joint names for state (required for unnamed joints).",
    )
    parser.add_argument(
        "--action-joint-names",
        default=None,
        help="Explicit comma-separated joint names for action (required for unnamed joints).",
    )
    parser.add_argument(
        "--action-delay-ms",
        type=float,
        default=0.0,
        help="Action pairing window delay in ms: [t + delay, t + delay + 1/fps) (default: 0).",
    )
    parser.add_argument(
        "--max-state-age-ms",
        type=float,
        default=DEFAULT_MAX_STATE_AGE_MS,
        help=f"Maximum allowed state sample age at frame time t in ms (default: {DEFAULT_MAX_STATE_AGE_MS:g}).",
    )
    parser.add_argument(
        "--max-camera-age-ms",
        type=float,
        default=DEFAULT_MAX_CAMERA_AGE_MS,
        help=f"Maximum allowed camera frame age at frame time t in ms (default: {DEFAULT_MAX_CAMERA_AGE_MS:g}).",
    )
    parser.add_argument(
        "--max-action-age-ms",
        type=float,
        default=DEFAULT_MAX_ACTION_AGE_MS,
        help=f"Maximum allowed held-action age at frame time t in ms (default: {DEFAULT_MAX_ACTION_AGE_MS:g}).",
    )
    parser.add_argument(
        "--on-gap",
        choices=("error", "split"),
        default="error",
        help="Action when a stream exceeds its age limit: error (default) or split into a new episode.",
    )
    parser.add_argument(
        "--timestamp-source",
        choices=("log_time", "message_header"),
        default="log_time",
        help="Timestamp source for all streams: log_time (default) or message_header.",
    )
    parser.add_argument(
        "--task",
        default="teleoperation",
        help="Task label stored on every frame (default: teleoperation).",
    )
    parser.add_argument(
        "--robot-type",
        default="cerulion_robot",
        help="Robot type recorded in LeRobot meta/info.json (default: cerulion_robot).",
    )
    parser.add_argument(
        "--include-velocity",
        action="store_true",
        help="Append joint velocities to observation.state.",
    )
    parser.add_argument(
        "--include-effort",
        action="store_true",
        help="Append joint efforts to observation.state.",
    )
    parser.add_argument(
        "--image-size",
        default=None,
        help="Optional resize HEIGHTxWIDTH (must preserve aspect ratio).",
    )
    parser.add_argument(
        "--no-videos",
        action="store_true",
        help="Store camera frames inline as parquet images instead of MP4 videos.",
    )
    parser.add_argument(
        "--overwrite",
        action="store_true",
        help="Replace an existing output directory only after the new dataset finishes.",
    )
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(list(argv) if argv is not None else None)

    try:
        cameras = tuple(_parse_camera_arg(c) for c in args.cameras)
        image_size = _parse_image_size(args.image_size) if args.image_size else None
        state_joint_names = _parse_joint_names(args.state_joint_names)
        action_joint_names = _parse_joint_names(args.action_joint_names)

        config = ExportConfig(
            input_paths=tuple(Path(p) for p in args.inputs),
            output_dir=Path(args.output),
            repo_id=args.repo_id,
            robot_type=args.robot_type,
            task=args.task,
            topic_mapping=TopicMapping(
                state_topic=args.state_topic,
                action_topic=args.action_topic,
                cameras=cameras,
            ),
            pairing=PairingPolicy(
                fps=args.fps,
                action_delay_ms=args.action_delay_ms,
                max_state_age_ms=args.max_state_age_ms,
                max_camera_age_ms=args.max_camera_age_ms,
                max_action_age_ms=args.max_action_age_ms,
                on_gap=args.on_gap,
                state_joint_names=state_joint_names,
                action_joint_names=action_joint_names,
                include_velocity=args.include_velocity,
                include_effort=args.include_effort,
                image_size=image_size,
            ),
            timestamp_source=args.timestamp_source,
            use_videos=not args.no_videos,
            overwrite=args.overwrite,
        )
        result = export_mcap_to_lerobot(config)
    except (ExportError, ValueError, FileNotFoundError, FileExistsError) as exc:
        one_line = " ".join(str(exc).splitlines()).strip()
        print(f"error: {one_line}", file=sys.stderr)
        return 2

    summary = {
        "output_dir": str(result.output_dir),
        "repo_id": result.repo_id,
        "codebase_version": result.codebase_version,
        "fps": result.fps,
        "pairing": result.pairing,
        "timestamp_source": result.timestamp_source,
        "num_episodes": result.num_episodes,
        "episode_frame_counts": list(result.episode_frame_counts),
        "total_frames": result.total_frames,
        "held_action_frames": result.held_action_frames,
        "episode_held_action_frames": list(result.episode_held_action_frames),
        "state_feature_names": list(result.state_feature_names),
        "action_feature_names": list(result.action_feature_names),
        "camera_keys": list(result.camera_keys),
        "warnings": list(result.warnings),
    }
    print(json.dumps(summary, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
