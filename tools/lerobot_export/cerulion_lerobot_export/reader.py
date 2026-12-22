"""Read joint, action, and camera streams from Cerulion MCAP recordings."""

from __future__ import annotations

import re
from collections.abc import Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Literal

from mcap.reader import make_reader

from cerulion_lerobot_export.wire import (
    CERULION_SCHEMA_ENCODING,
    RESERVED_TOPIC_PREFIX,
    CameraFrameMessage,
    JointStateMessage,
    SchemaDescriptor,
    WireDecodeError,
    decode_compressed_image_wire,
    decode_image_wire,
    decode_joint_state_json,
    decode_joint_state_wire,
)

TimestampSource = Literal["message_or_log_time", "log_time"]

_JOINT_STATE_SCHEMAS = frozenset({"sensor_msgs/JointState", "sensor_msgs/msg/JointState"})
_IMAGE_SCHEMAS = frozenset({"sensor_msgs/Image", "sensor_msgs/msg/Image"})
_COMPRESSED_IMAGE_SCHEMAS = frozenset(
    {"sensor_msgs/CompressedImage", "sensor_msgs/msg/CompressedImage"}
)
_CAMERA_KEY_RE = re.compile(r"^[A-Za-z0-9_]+$")


@dataclass(frozen=True)
class TopicSummary:
    """Metadata for a single non-reserved MCAP channel."""

    topic: str
    schema_name: str
    schema_encoding: str
    message_encoding: str
    message_count: int
    wire_header_version: int | None


@dataclass(frozen=True)
class CameraTopicSpec:
    """Maps a camera MCAP topic to a LeRobot ``observation.images.<name>`` key."""

    name: str
    topic: str

    def __post_init__(self) -> None:
        if not self.name or not _CAMERA_KEY_RE.match(self.name):
            raise ValueError(
                f"camera name {self.name!r} must be non-empty ASCII alphanumeric/underscore"
            )
        if not self.topic:
            raise ValueError("camera topic must be non-empty")


@dataclass(frozen=True)
class TopicMapping:
    """Topic selection for state, action, and camera streams."""

    state_topic: str | None = None
    action_topic: str | None = None
    cameras: tuple[CameraTopicSpec, ...] = ()


@dataclass(frozen=True)
class RecordingStreams:
    """Decoded, timestamp-sorted streams extracted from one MCAP recording."""

    source_path: Path
    state_topic: str
    action_topic: str
    states: tuple[JointStateMessage, ...]
    actions: tuple[JointStateMessage, ...]
    cameras: dict[str, tuple[CameraFrameMessage, ...]]
    camera_topics: dict[str, str]


def _parse_wire_header_version(schema_encoding: str, schema_data: bytes) -> int | None:
    if schema_encoding != CERULION_SCHEMA_ENCODING:
        return None
    if not schema_data:
        return 2
    return SchemaDescriptor.decode(schema_data).wire_header_version


def inspect_mcap_topics(mcap_path: str | Path) -> list[TopicSummary]:
    """Return sorted metadata for every non-reserved topic in an MCAP file."""
    path = Path(mcap_path)
    counts: dict[str, int] = {}
    meta: dict[str, tuple[str, str, str, int | None]] = {}

    with path.open("rb") as f:
        reader = make_reader(f)
        for schema, channel, _message in reader.iter_messages():
            if channel.topic.startswith(RESERVED_TOPIC_PREFIX):
                continue
            counts[channel.topic] = counts.get(channel.topic, 0) + 1
            if channel.topic not in meta:
                schema_name = schema.name if schema is not None else ""
                schema_encoding = schema.encoding if schema is not None else ""
                schema_data = schema.data if schema is not None else b""
                whv = _parse_wire_header_version(schema_encoding, schema_data)
                meta[channel.topic] = (
                    schema_name,
                    schema_encoding,
                    channel.message_encoding,
                    whv,
                )

    return [
        TopicSummary(
            topic=topic,
            schema_name=meta[topic][0],
            schema_encoding=meta[topic][1],
            message_encoding=meta[topic][2],
            message_count=counts[topic],
            wire_header_version=meta[topic][3],
        )
        for topic in sorted(meta)
    ]


def _derive_camera_name(topic: str, used: set[str]) -> str:
    parts = [p for p in topic.strip("/").split("/") if p]
    generic = {"camera", "cameras", "image", "image_raw", "compressed", "rgb", "color", "so101", "go2"}
    candidates = [p for p in reversed(parts) if p.lower() not in generic]
    raw_name = candidates[0] if candidates else (parts[-1] if parts else "camera")
    clean = re.sub(r"[^A-Za-z0-9_]+", "_", raw_name).strip("_") or "camera"
    name = clean
    suffix = 2
    while name in used:
        name = f"{clean}_{suffix}"
        suffix += 1
    used.add(name)
    return name


def resolve_topic_mapping(
    topics: Sequence[TopicSummary],
    mapping: TopicMapping | None = None,
) -> tuple[str, str, tuple[CameraTopicSpec, ...]]:
    """Resolve explicit or auto-detected state, action, and camera topics."""
    by_topic = {t.topic: t for t in topics}
    mapping = mapping or TopicMapping()

    joint_topics = [t.topic for t in topics if t.schema_name in _JOINT_STATE_SCHEMAS]
    camera_topics = [
        t.topic
        for t in topics
        if t.schema_name in _IMAGE_SCHEMAS or t.schema_name in _COMPRESSED_IMAGE_SCHEMAS
    ]

    state_topic = mapping.state_topic
    if state_topic is None:
        preferred = (
            "/so101/joint_states",
            "/go2/joint_states",
            "/joint_states",
        )
        state_topic = next((p for p in preferred if p in by_topic), None)
        if state_topic is None:
            state_topic = next(
                (t for t in joint_topics if "state" in t.lower()),
                joint_topics[0] if joint_topics else None,
            )
    if state_topic is None or state_topic not in by_topic:
        raise ValueError(
            f"state topic {state_topic!r} not found in recording; "
            f"available topics: {sorted(by_topic)}"
        )

    action_topic = mapping.action_topic
    if action_topic is None:
        preferred = (
            "/so101/joint_commands",
            "/go2/joint_commands",
            "/joint_commands",
        )
        action_topic = next((p for p in preferred if p in by_topic), None)
        if action_topic is None:
            action_topic = next(
                (
                    t
                    for t in joint_topics
                    if t != state_topic
                    and any(tok in t.lower() for tok in ("command", "action", "cmd"))
                ),
                None,
            )
    if action_topic is None or action_topic not in by_topic:
        raise ValueError(
            f"action topic {action_topic!r} not found in recording; "
            f"available topics: {sorted(by_topic)}"
        )
    if action_topic == state_topic:
        raise ValueError(
            f"state_topic and action_topic must be distinct (both resolved to {state_topic!r})"
        )

    if mapping.cameras:
        cameras = mapping.cameras
        seen_names: set[str] = set()
        for spec in cameras:
            if spec.name in seen_names:
                raise ValueError(f"duplicate camera name {spec.name!r}")
            seen_names.add(spec.name)
            if spec.topic not in by_topic:
                raise ValueError(
                    f"camera topic {spec.topic!r} not found in recording; "
                    f"available topics: {sorted(by_topic)}"
                )
    else:
        used_names: set[str] = set()
        cameras = tuple(
            CameraTopicSpec(name=_derive_camera_name(topic, used_names), topic=topic)
            for topic in camera_topics
        )

    return state_topic, action_topic, cameras


def _decode_joint_message(
    data: bytes,
    *,
    schema_encoding: str,
    message_encoding: str,
    wire_header_version: int | None,
    log_time_ns: int,
    timestamp_source: TimestampSource,
) -> JointStateMessage:
    if schema_encoding == CERULION_SCHEMA_ENCODING or wire_header_version is not None:
        msg = decode_joint_state_wire(
            data,
            wire_header_version=wire_header_version or 2,
            fallback_timestamp_ns=log_time_ns,
        )
    elif message_encoding == "json" or schema_encoding == "jsonschema":
        msg = decode_joint_state_json(data, fallback_timestamp_ns=log_time_ns)
    else:
        raise WireDecodeError(
            f"unsupported JointState encoding (schema={schema_encoding!r}, "
            f"message={message_encoding!r})"
        )

    if timestamp_source == "log_time":
        return JointStateMessage(
            timestamp_ns=log_time_ns,
            frame_id=msg.frame_id,
            names=msg.names,
            positions=msg.positions,
            velocities=msg.velocities,
            efforts=msg.efforts,
        )
    return msg


def _decode_camera_message(
    data: bytes,
    *,
    schema_name: str,
    wire_header_version: int | None,
    log_time_ns: int,
    timestamp_source: TimestampSource,
) -> CameraFrameMessage:
    whv = wire_header_version or 2
    if schema_name in _IMAGE_SCHEMAS:
        msg = decode_image_wire(
            data,
            wire_header_version=whv,
            fallback_timestamp_ns=log_time_ns,
        )
    elif schema_name in _COMPRESSED_IMAGE_SCHEMAS:
        msg = decode_compressed_image_wire(
            data,
            wire_header_version=whv,
            fallback_timestamp_ns=log_time_ns,
        )
    else:
        raise WireDecodeError(f"unsupported camera schema {schema_name!r}")

    if timestamp_source == "log_time":
        return CameraFrameMessage(
            timestamp_ns=log_time_ns,
            frame_id=msg.frame_id,
            rgb=msg.rgb,
        )
    return msg


def read_cerulion_mcap(
    mcap_path: str | Path,
    *,
    mapping: TopicMapping | None = None,
    timestamp_source: TimestampSource = "message_or_log_time",
) -> RecordingStreams:
    """Read and decode state, action, and camera streams from a Cerulion MCAP file."""
    path = Path(mcap_path)
    if not path.is_file():
        raise FileNotFoundError(f"MCAP recording not found: {path}")

    topics = inspect_mcap_topics(path)
    if not topics:
        raise ValueError(f"MCAP recording contains no user topics: {path}")

    state_topic, action_topic, camera_specs = resolve_topic_mapping(topics, mapping)
    summary_by_topic = {t.topic: t for t in topics}
    cam_by_topic = {spec.topic: spec.name for spec in camera_specs}
    wanted_topics = {state_topic, action_topic, *cam_by_topic.keys()}

    state_items: list[tuple[int, int, JointStateMessage]] = []
    action_items: list[tuple[int, int, JointStateMessage]] = []
    cam_items: dict[str, list[tuple[int, int, CameraFrameMessage]]] = {
        spec.name: [] for spec in camera_specs
    }

    with path.open("rb") as f:
        reader = make_reader(f)
        for arrival_idx, (_schema, channel, message) in enumerate(
            reader.iter_messages(topics=list(wanted_topics))
        ):
            info = summary_by_topic[channel.topic]
            if channel.topic == state_topic:
                decoded = _decode_joint_message(
                    message.data,
                    schema_encoding=info.schema_encoding,
                    message_encoding=info.message_encoding,
                    wire_header_version=info.wire_header_version,
                    log_time_ns=message.log_time,
                    timestamp_source=timestamp_source,
                )
                state_items.append((decoded.timestamp_ns, arrival_idx, decoded))
            elif channel.topic == action_topic:
                decoded = _decode_joint_message(
                    message.data,
                    schema_encoding=info.schema_encoding,
                    message_encoding=info.message_encoding,
                    wire_header_version=info.wire_header_version,
                    log_time_ns=message.log_time,
                    timestamp_source=timestamp_source,
                )
                action_items.append((decoded.timestamp_ns, arrival_idx, decoded))
            elif channel.topic in cam_by_topic:
                cam_name = cam_by_topic[channel.topic]
                decoded_cam = _decode_camera_message(
                    message.data,
                    schema_name=info.schema_name,
                    wire_header_version=info.wire_header_version,
                    log_time_ns=message.log_time,
                    timestamp_source=timestamp_source,
                )
                cam_items[cam_name].append((decoded_cam.timestamp_ns, arrival_idx, decoded_cam))

    if not state_items:
        raise ValueError(f"state topic {state_topic!r} contains zero messages")
    if not action_items:
        raise ValueError(f"action topic {action_topic!r} contains zero messages")
    for spec in camera_specs:
        if not cam_items[spec.name]:
            raise ValueError(f"camera topic {spec.topic!r} contains zero messages")

    state_items.sort(key=lambda item: (item[0], item[1]))
    action_items.sort(key=lambda item: (item[0], item[1]))
    sorted_cameras: dict[str, tuple[CameraFrameMessage, ...]] = {}
    for spec in camera_specs:
        items = cam_items[spec.name]
        items.sort(key=lambda item: (item[0], item[1]))
        sorted_cameras[spec.name] = tuple(item[2] for item in items)

    return RecordingStreams(
        source_path=path,
        state_topic=state_topic,
        action_topic=action_topic,
        states=tuple(item[2] for item in state_items),
        actions=tuple(item[2] for item in action_items),
        cameras=sorted_cameras,
        camera_topics={spec.name: spec.topic for spec in camera_specs},
    )
