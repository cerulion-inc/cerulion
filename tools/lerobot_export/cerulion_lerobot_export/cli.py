"""Command-line interface for exporting Cerulion MCAP recordings to LeRobot v3."""

from __future__ import annotations

import argparse
import json
import sys
from collections.abc import Sequence
from pathlib import Path

from cerulion_lerobot_export.exporter import ExportConfig, export_recordings_to_lerobot
from cerulion_lerobot_export.reader import CameraTopicSpec, TopicMapping
from cerulion_lerobot_export.resampling import ResamplingPolicy


def _parse_camera_arg(raw: str) -> CameraTopicSpec:
    if "=" not in raw:
        raise argparse.ArgumentTypeError(
            f"camera spec must be 'name=/topic/path', got {raw!r}"
        )
    name, topic = raw.split("=", 1)
    try:
        return CameraTopicSpec(name=name.strip(), topic=topic.strip())
    except ValueError as exc:
        raise argparse.ArgumentTypeError(str(exc)) from exc


def _parse_image_size(raw: str) -> tuple[int, int]:
    parts = raw.lower().split("x")
    if len(parts) != 2:
        raise argparse.ArgumentTypeError(
            f"image size must be 'HEIGHTxWIDTH' (e.g. 480x640), got {raw!r}"
        )
    try:
        h, w = int(parts[0]), int(parts[1])
    except ValueError as exc:
        raise argparse.ArgumentTypeError(str(exc)) from exc
    if h <= 0 or w <= 0:
        raise argparse.ArgumentTypeError("image dimensions must be positive")
    return (h, w)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="cerulion-lerobot-export",
        description="Export one or more Cerulion MCAP recordings to a LeRobot v3 dataset.",
    )
    parser.add_argument(
        "--input",
        "-i",
        dest="inputs",
        action="append",
        required=True,
        help="Input .mcap recording path (repeat for multiple episodes).",
    )
    parser.add_argument(
        "--output",
        "-o",
        required=True,
        help="Destination directory for the LeRobot v3 dataset.",
    )
    parser.add_argument(
        "--repo-id",
        required=True,
        help="LeRobot dataset repo_id (e.g. local/so101-demo).",
    )
    parser.add_argument(
        "--fps",
        type=int,
        default=30,
        help="Fixed output frame rate in Hz (default: 30).",
    )
    parser.add_argument(
        "--state-topic",
        default=None,
        help="MCAP topic for observation.state (auto-detected if omitted).",
    )
    parser.add_argument(
        "--action-topic",
        default=None,
        help="MCAP topic for action (auto-detected if omitted).",
    )
    parser.add_argument(
        "--camera",
        dest="cameras",
        action="append",
        type=_parse_camera_arg,
        default=[],
        help="Camera mapping as name=/topic/path (repeatable; auto-detected if omitted).",
    )
    parser.add_argument(
        "--task",
        default="cerulion recording",
        help="Task description string recorded in LeRobot metadata.",
    )
    parser.add_argument(
        "--robot-type",
        default="so101",
        help="Robot type metadata tag (e.g. so101, go2; default: so101).",
    )
    parser.add_argument(
        "--state-resampling",
        choices=("linear", "nearest", "previous"),
        default="linear",
        help="Resampling rule for observation.state (default: linear).",
    )
    parser.add_argument(
        "--action-resampling",
        choices=("linear", "nearest", "previous"),
        default="linear",
        help="Resampling rule for action (default: linear).",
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
        "--max-gap-s",
        type=float,
        default=None,
        help="Optional maximum allowed gap (seconds) within any input stream.",
    )
    parser.add_argument(
        "--image-size",
        type=_parse_image_size,
        default=None,
        help="Optional output camera size as HEIGHTxWIDTH (e.g. 240x320).",
    )
    parser.add_argument(
        "--timestamp-source",
        choices=("message_or_log_time", "log_time"),
        default="message_or_log_time",
        help="Which timestamp to align on (default: message_or_log_time).",
    )
    parser.add_argument(
        "--no-videos",
        action="store_true",
        help="Store camera frames as parquet images instead of MP4 videos.",
    )
    parser.add_argument(
        "--overwrite",
        action="store_true",
        help="Remove existing output directory before exporting.",
    )
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)

    config = ExportConfig(
        repo_id=args.repo_id,
        output_dir=Path(args.output),
        resampling=ResamplingPolicy(
            fps=args.fps,
            state_mode=args.state_resampling,
            action_mode=args.action_resampling,
            include_velocity=args.include_velocity,
            include_effort=args.include_effort,
            max_gap_s=args.max_gap_s,
            image_size=args.image_size,
        ),
        topic_mapping=TopicMapping(
            state_topic=args.state_topic,
            action_topic=args.action_topic,
            cameras=tuple(args.cameras),
        ),
        task=args.task,
        robot_type=args.robot_type,
        use_videos=not args.no_videos,
        overwrite=args.overwrite,
        timestamp_source=args.timestamp_source,
    )

    result = export_recordings_to_lerobot(args.inputs, config)
    summary = {
        "output_dir": str(result.output_dir),
        "repo_id": result.repo_id,
        "codebase_version": result.codebase_version,
        "fps": result.fps,
        "num_episodes": result.num_episodes,
        "total_frames": result.total_frames,
        "episode_frame_counts": list(result.episode_frame_counts),
        "state_features": list(result.state_feature_names),
        "action_features": list(result.action_feature_names),
        "camera_keys": list(result.camera_keys),
    }
    print(json.dumps(summary, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
