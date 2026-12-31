"""Cerulion MCAP bag reader backed by ``cerulion.Bag``."""

from __future__ import annotations

from dataclasses import dataclass
import io
import json
from pathlib import Path
from typing import Literal

import cerulion
from cerulion.msgs import sensor_msgs
import numpy as np
from PIL import Image as PILImage

RESERVED_TOPIC_PREFIX = "__cerulion/"
SO101_JSON_SCHEMA_HASH = 0x534F3130315F4A53

TimestampSource = Literal["log_time", "message_header"]


class ExportError(Exception):
    """Expected user-facing export error (printed as one line by the CLI)."""


@dataclass(frozen=True)
class TopicSummary:
    topic: str
    schema_name: str
    schema_hash: int
    message_count: int


@dataclass(frozen=True)
class JointStateMessage:
    timestamp_ns: int
    sequence: int
    names: tuple[str, ...]
    position: np.ndarray  # float64, shape (N,)
    velocity: np.ndarray  # float64, shape (0,) or (N,)
    effort: np.ndarray  # float64, shape (0,) or (N,)
    frame_id: str = ""


@dataclass(frozen=True)
class CameraFrameMessage:
    timestamp_ns: int
    sequence: int
    rgb: np.ndarray  # uint8, shape (H, W, 3)
    encoding: str
    frame_id: str = ""


@dataclass(frozen=True)
class CameraTopicSpec:
    name: str
    topic: str


@dataclass(frozen=True)
class TopicMapping:
    state_topic: str | None = None
    action_topic: str | None = None
    cameras: tuple[CameraTopicSpec, ...] = ()


@dataclass(frozen=True)
class RecordingStreams:
    source_path: Path
    timestamp_source: TimestampSource
    state_topic: str
    action_topic: str
    states: tuple[JointStateMessage, ...]
    actions: tuple[JointStateMessage, ...]
    cameras: dict[str, tuple[CameraFrameMessage, ...]]
    camera_topics: dict[str, str]


def _format_ns(ns: int) -> str:
    return f"{ns / 1_000_000_000:.6f}s"


def _header_stamp_ns(stamp: object, *, topic: str, sequence: int) -> int:
    sec = int(getattr(stamp, "sec", 0))
    nanosec = int(getattr(stamp, "nanosec", 0))
    if sec < 0 or nanosec < 0:
        raise ExportError(
            f"Negative message header stamp ({sec}s, {nanosec}ns) on topic "
            f"'{topic}' (sequence {sequence})"
        )
    if sec == 0 and nanosec == 0:
        raise ExportError(
            f"Missing message header stamp (0.0s) on topic '{topic}' "
            f"(sequence {sequence}) in message_header timestamp mode"
        )
    return sec * 1_000_000_000 + nanosec


def _resolve_timestamp_ns(
    rec: cerulion.Record,
    *,
    timestamp_source: TimestampSource,
    topic: str,
    header_stamp: object | None = None,
    json_stamp_ns: int | None = None,
) -> int:
    if timestamp_source == "log_time":
        if rec.log_time_ns is None:
            raise ExportError(
                f"Missing MCAP log_time on topic '{topic}' (sequence {rec.sequence})"
            )
        return int(rec.log_time_ns)
    if timestamp_source == "message_header":
        if header_stamp is not None:
            return _header_stamp_ns(header_stamp, topic=topic, sequence=int(rec.sequence))
        if json_stamp_ns is not None and json_stamp_ns > 0:
            return int(json_stamp_ns)
        raise ExportError(
            f"Missing message header stamp on topic '{topic}' "
            f"(sequence {rec.sequence}) in message_header timestamp mode"
        )
    raise ExportError(
        f"Unknown timestamp source '{timestamp_source}'; expected 'log_time' or 'message_header'"
    )


def _decode_json_joint_message(
    rec: cerulion.Record,
    *,
    topic: str,
    timestamp_source: TimestampSource,
) -> JointStateMessage:
    try:
        obj = json.loads(bytes(rec.payload).decode("utf-8"))
    except (UnicodeDecodeError, json.JSONDecodeError) as exc:
        raise ExportError(
            f"Failed to decode SO-101 JSON payload on topic '{topic}': {exc}"
        ) from exc
    if not isinstance(obj, dict):
        raise ExportError(f"SO-101 JSON payload on topic '{topic}' must be a JSON object")

    raw_names = obj.get("name", obj.get("names", ()))
    names = tuple(str(n) for n in raw_names) if raw_names else ()
    raw_pos = obj.get("position", obj.get("positions", ()))
    raw_vel = obj.get("velocity", obj.get("velocities", ()))
    raw_eff = obj.get("effort", obj.get("efforts", ()))

    json_stamp_ns: int | None = None
    header = obj.get("header")
    if isinstance(header, dict) and isinstance(header.get("stamp"), dict):
        sec = int(header["stamp"].get("sec", 0))
        nanosec = int(header["stamp"].get("nanosec", 0))
        if sec > 0 or nanosec > 0:
            json_stamp_ns = sec * 1_000_000_000 + nanosec
    elif "timestamp_ns" in obj and obj["timestamp_ns"] is not None:
        val = int(obj["timestamp_ns"])
        if val > 0:
            json_stamp_ns = val

    ts_ns = _resolve_timestamp_ns(
        rec,
        timestamp_source=timestamp_source,
        topic=topic,
        json_stamp_ns=json_stamp_ns,
    )
    frame_id = str(header.get("frame_id", "")) if isinstance(header, dict) else ""
    return JointStateMessage(
        timestamp_ns=ts_ns,
        sequence=int(rec.sequence),
        names=names,
        position=np.asarray(raw_pos, dtype=np.float64),
        velocity=np.asarray(raw_vel, dtype=np.float64),
        effort=np.asarray(raw_eff, dtype=np.float64),
        frame_id=frame_id,
    )


def _decode_joint_record(
    rec: cerulion.Record,
    *,
    topic: str,
    timestamp_source: TimestampSource,
) -> JointStateMessage:
    if rec.schema_hash == SO101_JSON_SCHEMA_HASH:
        return _decode_json_joint_message(
            rec, topic=topic, timestamp_source=timestamp_source
        )
    try:
        view = rec.view(sensor_msgs.JointState)
    except cerulion.SchemaMismatch:
        # Fallback for SO-101 JSON-in-wire recordings when schema hash differs.
        payload_bytes = bytes(rec.payload)
        if payload_bytes.lstrip().startswith(b"{"):
            return _decode_json_joint_message(
                rec, topic=topic, timestamp_source=timestamp_source
            )
        raise ExportError(
            f"Topic '{topic}' does not match sensor_msgs/JointState "
            f"(schema_hash=0x{rec.schema_hash:016x})"
        ) from None

    ts_ns = _resolve_timestamp_ns(
        rec,
        timestamp_source=timestamp_source,
        topic=topic,
        header_stamp=view.header.stamp,
    )
    return JointStateMessage(
        timestamp_ns=ts_ns,
        sequence=int(rec.sequence),
        names=tuple(str(n) for n in view.name),
        position=np.array(view.position, dtype=np.float64, copy=True),
        velocity=np.array(view.velocity, dtype=np.float64, copy=True),
        effort=np.array(view.effort, dtype=np.float64, copy=True),
        frame_id=str(view.header.frame_id),
    )


def _raw_image_to_rgb(
    data: np.ndarray, *, height: int, width: int, encoding: str, step: int, topic: str
) -> np.ndarray:
    enc = encoding.lower()
    if enc in ("rgb8", "bgr8"):
        channels = 3
    elif enc in ("rgba8", "bgra8"):
        channels = 4
    elif enc in ("mono8", "8uc1"):
        channels = 1
    else:
        raise ExportError(
            f"Unsupported raw image encoding '{encoding}' on topic '{topic}'"
        )

    row_bytes = width * channels
    stride = step if step > 0 else row_bytes
    if stride < row_bytes:
        raise ExportError(
            f"Invalid image step {stride} < row_bytes {row_bytes} on topic '{topic}'"
        )
    needed = height * stride
    if data.size < needed:
        raise ExportError(
            f"Truncated image payload on topic '{topic}': got {data.size} bytes, need {needed}"
        )
    rows = data[:needed].reshape(height, stride)[:, :row_bytes]
    if channels == 1:
        gray = rows.reshape(height, width)
        return np.repeat(gray[:, :, None], 3, axis=2)
    pixels = rows.reshape(height, width, channels)
    if enc == "rgb8":
        return np.ascontiguousarray(pixels)
    if enc == "bgr8":
        return np.ascontiguousarray(pixels[:, :, ::-1])
    if enc == "rgba8":
        return np.ascontiguousarray(pixels[:, :, :3])
    return np.ascontiguousarray(pixels[:, :, 2::-1])


def _decode_camera_record(
    rec: cerulion.Record,
    *,
    topic: str,
    schema_name: str,
    timestamp_source: TimestampSource,
) -> CameraFrameMessage:
    if schema_name == "sensor_msgs/CompressedImage" or (
        rec.schema_hash == sensor_msgs.CompressedImage.__cerulion_schema_hash__
    ):
        try:
            view = rec.view(sensor_msgs.CompressedImage)
        except cerulion.SchemaMismatch as exc:
            raise ExportError(
                f"Topic '{topic}' does not match sensor_msgs/CompressedImage: {exc}"
            ) from exc
        ts_ns = _resolve_timestamp_ns(
            rec,
            timestamp_source=timestamp_source,
            topic=topic,
            header_stamp=view.header.stamp,
        )
        raw_bytes = bytes(view.data)
        with PILImage.open(io.BytesIO(raw_bytes)) as img:
            rgb = np.asarray(img.convert("RGB"), dtype=np.uint8)
        return CameraFrameMessage(
            timestamp_ns=ts_ns,
            sequence=int(rec.sequence),
            rgb=np.ascontiguousarray(rgb),
            encoding=str(view.format),
            frame_id=str(view.header.frame_id),
        )

    try:
        view = rec.view(sensor_msgs.Image)
    except cerulion.SchemaMismatch as exc:
        raise ExportError(
            f"Topic '{topic}' does not match sensor_msgs/Image or sensor_msgs/CompressedImage: {exc}"
        ) from exc
    ts_ns = _resolve_timestamp_ns(
        rec,
        timestamp_source=timestamp_source,
        topic=topic,
        header_stamp=view.header.stamp,
    )
    rgb = _raw_image_to_rgb(
        np.asarray(view.data, dtype=np.uint8),
        height=int(view.height),
        width=int(view.width),
        encoding=str(view.encoding),
        step=int(view.step),
        topic=topic,
    )
    return CameraFrameMessage(
        timestamp_ns=ts_ns,
        sequence=int(rec.sequence),
        rgb=rgb,
        encoding=str(view.encoding),
        frame_id=str(view.header.frame_id),
    )


def inspect_cerulion_mcap(path: str | Path) -> list[TopicSummary]:
    """Return user topics and counts from a Cerulion MCAP bag."""
    bag_path = Path(path)
    if not bag_path.exists():
        raise FileNotFoundError(f"Input recording not found: {bag_path}")
    try:
        bag = cerulion.open_bag(str(bag_path))
    except cerulion.CerulionError as exc:
        raise ExportError(f"Failed to open bag '{bag_path}': {exc}") from exc
    summaries: list[TopicSummary] = []
    for info in bag.topics():
        if info.name.startswith(RESERVED_TOPIC_PREFIX):
            continue
        summaries.append(
            TopicSummary(
                topic=info.name,
                schema_name=info.schema_name,
                schema_hash=int(info.schema_hash),
                message_count=int(info.count),
            )
        )
    return sorted(summaries, key=lambda s: s.topic)


def _is_joint_topic(summary: TopicSummary) -> bool:
    return (
        summary.schema_name == "sensor_msgs/JointState"
        or summary.schema_hash == sensor_msgs.JointState.__cerulion_schema_hash__
        or summary.schema_hash == SO101_JSON_SCHEMA_HASH
        or "jointstate" in summary.schema_name.lower()
    )


def _is_camera_topic(summary: TopicSummary) -> bool:
    return (
        summary.schema_name in ("sensor_msgs/Image", "sensor_msgs/CompressedImage")
        or summary.schema_hash == sensor_msgs.Image.__cerulion_schema_hash__
        or summary.schema_hash == sensor_msgs.CompressedImage.__cerulion_schema_hash__
    )


def _derive_camera_name(topic: str, existing: set[str]) -> str:
    parts = [p for p in topic.strip("/").split("/") if p]
    generic = {"image", "image_raw", "compressed", "camera", "cameras", "rgb", "color"}
    candidate = next((p for p in reversed(parts) if p.lower() not in generic), None)
    if not candidate:
        candidate = parts[-1] if parts else "camera"
    sanitized = "".join(c if (c.isalnum() or c == "_") else "_" for c in candidate).strip("_")
    base = sanitized or "camera"
    name = base
    suffix = 2
    while name in existing:
        name = f"{base}_{suffix}"
        suffix += 1
    existing.add(name)
    return name


def resolve_topic_mapping(
    summaries: list[TopicSummary],
    mapping: TopicMapping | None = None,
) -> TopicMapping:
    """Resolve state, action, and camera topics from explicit mapping or bag schemas."""
    by_topic = {s.topic: s for s in summaries}
    mapping = mapping or TopicMapping()

    state_topic = mapping.state_topic
    action_topic = mapping.action_topic

    joint_topics = [s.topic for s in summaries if _is_joint_topic(s)]
    if state_topic is None:
        state_candidates = [
            t for t in joint_topics if "state" in t.lower() and "command" not in t.lower()
        ]
        if len(state_candidates) == 1:
            state_topic = state_candidates[0]
        elif len(joint_topics) == 2:
            state_topic = joint_topics[0]
    if action_topic is None:
        action_candidates = [
            t
            for t in joint_topics
            if any(k in t.lower() for k in ("command", "action", "cmd", "target"))
        ]
        if len(action_candidates) == 1:
            action_topic = action_candidates[0]
        elif state_topic is not None:
            remaining = [t for t in joint_topics if t != state_topic]
            if len(remaining) == 1:
                action_topic = remaining[0]

    if state_topic is None:
        raise ExportError(
            "Could not infer state topic; specify --state-topic explicitly. "
            f"Available topics: {sorted(by_topic)}"
        )
    if action_topic is None:
        raise ExportError(
            "Could not infer action topic; specify --action-topic explicitly. "
            f"Available topics: {sorted(by_topic)}"
        )
    if state_topic not in by_topic:
        raise ExportError(
            f"State topic '{state_topic}' not found in recording. "
            f"Available topics: {sorted(by_topic)}"
        )
    if action_topic not in by_topic:
        raise ExportError(
            f"Action topic '{action_topic}' not found in recording. "
            f"Available topics: {sorted(by_topic)}"
        )

    cameras: list[CameraTopicSpec] = []
    if mapping.cameras:
        seen_names: set[str] = set()
        for spec in mapping.cameras:
            if spec.topic not in by_topic:
                raise ExportError(
                    f"Camera topic '{spec.topic}' not found in recording. "
                    f"Available topics: {sorted(by_topic)}"
                )
            if spec.name in seen_names:
                raise ExportError(f"Duplicate camera name '{spec.name}'")
            seen_names.add(spec.name)
            cameras.append(spec)
    else:
        seen_names = set()
        for summary in summaries:
            if _is_camera_topic(summary):
                cameras.append(
                    CameraTopicSpec(
                        name=_derive_camera_name(summary.topic, seen_names),
                        topic=summary.topic,
                    )
                )

    return TopicMapping(
        state_topic=state_topic,
        action_topic=action_topic,
        cameras=tuple(cameras),
    )


def _check_monotonic(
    stream_label: str,
    topic: str,
    prev_ts_ns: int | None,
    ts_ns: int,
) -> int:
    if prev_ts_ns is not None and ts_ns < prev_ts_ns:
        raise ExportError(
            f"Timestamps went backwards on {stream_label} topic '{topic}': "
            f"{_format_ns(ts_ns)} < {_format_ns(prev_ts_ns)}"
        )
    return ts_ns


def read_cerulion_mcap(
    path: str | Path,
    mapping: TopicMapping | None = None,
    *,
    timestamp_source: TimestampSource = "log_time",
) -> RecordingStreams:
    """Read state, action, and camera streams from a Cerulion MCAP bag via ``cerulion.Bag``."""
    if timestamp_source not in ("log_time", "message_header"):
        raise ExportError(
            f"Invalid timestamp_source '{timestamp_source}'; "
            "expected 'log_time' or 'message_header'"
        )
    bag_path = Path(path)
    summaries = inspect_cerulion_mcap(bag_path)
    resolved = resolve_topic_mapping(summaries, mapping)
    assert resolved.state_topic is not None and resolved.action_topic is not None

    summary_by_topic = {s.topic: s for s in summaries}
    cam_by_topic: dict[str, list[str]] = {}
    for spec in resolved.cameras:
        cam_by_topic.setdefault(spec.topic, []).append(spec.name)

    selected_topics = sorted(
        {resolved.state_topic, resolved.action_topic, *cam_by_topic.keys()}
    )

    states: list[JointStateMessage] = []
    actions: list[JointStateMessage] = []
    cameras: dict[str, list[CameraFrameMessage]] = {
        spec.name: [] for spec in resolved.cameras
    }
    prev_ts: dict[str, int] = {}

    try:
        bag = cerulion.open_bag(str(bag_path))
        for topic, rec in bag.messages(topics=selected_topics):
            if topic == resolved.state_topic:
                msg = _decode_joint_record(
                    rec, topic=topic, timestamp_source=timestamp_source
                )
                prev_ts[f"state:{topic}"] = _check_monotonic(
                    "state", topic, prev_ts.get(f"state:{topic}"), msg.timestamp_ns
                )
                states.append(msg)
            if topic == resolved.action_topic:
                msg = _decode_joint_record(
                    rec, topic=topic, timestamp_source=timestamp_source
                )
                prev_ts[f"action:{topic}"] = _check_monotonic(
                    "action", topic, prev_ts.get(f"action:{topic}"), msg.timestamp_ns
                )
                actions.append(msg)
            if topic in cam_by_topic:
                schema_name = summary_by_topic[topic].schema_name
                frame = _decode_camera_record(
                    rec,
                    topic=topic,
                    schema_name=schema_name,
                    timestamp_source=timestamp_source,
                )
                prev_ts[f"camera:{topic}"] = _check_monotonic(
                    "camera", topic, prev_ts.get(f"camera:{topic}"), frame.timestamp_ns
                )
                for cam_name in cam_by_topic[topic]:
                    cameras[cam_name].append(frame)
    except cerulion.CerulionError as exc:
        raise ExportError(f"Failed reading bag '{bag_path}': {exc}") from exc

    if not states:
        raise ExportError(f"State topic '{resolved.state_topic}' has no messages")
    if not actions:
        raise ExportError(f"Action topic '{resolved.action_topic}' has no messages")
    for spec in resolved.cameras:
        if not cameras[spec.name]:
            raise ExportError(
                f"Camera '{spec.name}' topic '{spec.topic}' has no messages"
            )

    return RecordingStreams(
        source_path=bag_path,
        timestamp_source=timestamp_source,
        state_topic=resolved.state_topic,
        action_topic=resolved.action_topic,
        states=tuple(states),
        actions=tuple(actions),
        cameras={name: tuple(frames) for name, frames in cameras.items()},
        camera_topics={spec.name: spec.topic for spec in resolved.cameras},
    )
