"""Cerulion MCAP schema descriptor and wire-frame codec.

Implements the binary layouts from ``cerulion_bag::schema`` and
``cerulion_core::wire`` so Cerulion MCAP recordings can be decoded in pure
Python without requiring the compiled native extension.
"""

from __future__ import annotations

import io
import json
import struct
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from typing import Any

import numpy as np
from PIL import Image as PilImage

CERULION_SCHEMA_ENCODING = "cerulion"
RESERVED_TOPIC_PREFIX = "__cerulion/"

DESCRIPTOR_VERSION = 2
DESCRIPTOR_LEN = 20
DESCRIPTOR_V1_LEN = 18
V1_DESCRIPTOR_WIRE_HEADER_VERSION = 1
DEFAULT_HASH_RECIPE = 4

WIRE_HEADER_V2_SIZE = 40
WIRE_HEADER_V1_SIZE = 32
_WIRE_HEADER_V2_STRUCT = struct.Struct("<QIIIIQQ")
_WIRE_HEADER_V1_STRUCT = struct.Struct("<QIIIIQ")
_OFFSET_ENTRY_STRUCT = struct.Struct("<II")
_HEADER_STAMP_STRUCT = struct.Struct("<iI")
_IMAGE_FIXED_STRUCT = struct.Struct("<IIB3xI")
_U32_STRUCT = struct.Struct("<I")

# Deterministic schema hash used by cerulion.so101.NativeTopicAdapter in JSON mode.
SO101_JSON_SCHEMA_HASH = 0x534F3130315F4A53


class WireDecodeError(ValueError):
    """Raised when a Cerulion schema descriptor or wire frame is malformed."""


@dataclass(frozen=True)
class SchemaDescriptor:
    """Decoded Cerulion MCAP Schema record ``data`` blob."""

    descriptor_version: int
    hash_recipe: int
    schema_hash: int
    wire_fixed_size: int
    wire_header_version: int

    def encode(self) -> bytes:
        return struct.pack(
            "<HIQIH",
            DESCRIPTOR_VERSION,
            self.hash_recipe,
            self.schema_hash & 0xFFFFFFFFFFFFFFFF,
            self.wire_fixed_size,
            self.wire_header_version,
        )

    @classmethod
    def decode(cls, data: bytes) -> SchemaDescriptor:
        if len(data) < 2:
            raise WireDecodeError(
                f"schema descriptor is {len(data)} bytes; expected {DESCRIPTOR_LEN} or {DESCRIPTOR_V1_LEN}"
            )
        version = struct.unpack_from("<H", data, 0)[0]
        if version == 1:
            if len(data) != DESCRIPTOR_V1_LEN:
                raise WireDecodeError(
                    f"schema descriptor v1 must be {DESCRIPTOR_V1_LEN} bytes, got {len(data)}"
                )
            _, hash_recipe, schema_hash, wire_fixed_size = struct.unpack("<HIQI", data)
            return cls(
                descriptor_version=1,
                hash_recipe=hash_recipe,
                schema_hash=schema_hash,
                wire_fixed_size=wire_fixed_size,
                wire_header_version=V1_DESCRIPTOR_WIRE_HEADER_VERSION,
            )
        if version == DESCRIPTOR_VERSION:
            if len(data) != DESCRIPTOR_LEN:
                raise WireDecodeError(
                    f"schema descriptor v2 must be {DESCRIPTOR_LEN} bytes, got {len(data)}"
                )
            _, hash_recipe, schema_hash, wire_fixed_size, wire_header_version = struct.unpack(
                "<HIQIH", data
            )
            return cls(
                descriptor_version=version,
                hash_recipe=hash_recipe,
                schema_hash=schema_hash,
                wire_fixed_size=wire_fixed_size,
                wire_header_version=wire_header_version,
            )
        raise WireDecodeError(f"unsupported Cerulion schema descriptor version {version}")


@dataclass(frozen=True)
class WireHeader:
    """Decoded Cerulion wire header (v1 32 bytes or v2 40 bytes)."""

    schema_hash: int
    total_size: int
    offset_table_offset: int
    offset_table_count: int
    sequence: int
    timestamp_ns: int
    step_tag: int


@dataclass(frozen=True)
class JointStateMessage:
    """Decoded ``sensor_msgs/JointState`` sample."""

    timestamp_ns: int
    frame_id: str
    names: tuple[str, ...]
    positions: np.ndarray  # shape (N,), float64
    velocities: np.ndarray  # shape (0,) or (N,), float64
    efforts: np.ndarray  # shape (0,) or (N,), float64


@dataclass(frozen=True)
class CameraFrameMessage:
    """Decoded RGB camera frame (H, W, 3) uint8."""

    timestamp_ns: int
    frame_id: str
    rgb: np.ndarray


def decode_wire_header(
    raw: bytes | bytearray | memoryview,
    *,
    wire_header_version: int = 2,
) -> tuple[WireHeader, memoryview]:
    """Parse a Cerulion wire header and return ``(header, payload_view)``."""
    view = memoryview(raw)
    if wire_header_version == 1:
        header_size = WIRE_HEADER_V1_SIZE
        if len(view) < header_size:
            raise WireDecodeError(
                f"v1 wire frame is {len(view)} bytes, shorter than {header_size}-byte header"
            )
        schema_hash, total_size, ot_off, ot_cnt, seq, ts_ns = _WIRE_HEADER_V1_STRUCT.unpack_from(
            view, 0
        )
        step_tag = 0
    elif wire_header_version == 2:
        header_size = WIRE_HEADER_V2_SIZE
        if len(view) < header_size:
            raise WireDecodeError(
                f"v2 wire frame is {len(view)} bytes, shorter than {header_size}-byte header"
            )
        (
            schema_hash,
            total_size,
            ot_off,
            ot_cnt,
            seq,
            ts_ns,
            step_tag,
        ) = _WIRE_HEADER_V2_STRUCT.unpack_from(view, 0)
    else:
        raise WireDecodeError(f"unsupported wire_header_version {wire_header_version}")

    if total_size != len(view):
        raise WireDecodeError(
            f"wire header total_size={total_size} does not match frame length {len(view)}"
        )

    header = WireHeader(
        schema_hash=schema_hash,
        total_size=total_size,
        offset_table_offset=ot_off,
        offset_table_count=ot_cnt,
        sequence=seq,
        timestamp_ns=ts_ns,
        step_tag=step_tag,
    )
    return header, view[header_size:]


def _read_offset_entries(
    payload: memoryview,
    table_offset_in_payload: int,
    count: int,
) -> list[tuple[int, int]]:
    table_end = table_offset_in_payload + count * _OFFSET_ENTRY_STRUCT.size
    if table_offset_in_payload < 0 or table_end > len(payload):
        raise WireDecodeError(
            f"offset table [{table_offset_in_payload}:{table_end}] exceeds payload length {len(payload)}"
        )
    entries: list[tuple[int, int]] = []
    for idx in range(count):
        pos = table_offset_in_payload + idx * _OFFSET_ENTRY_STRUCT.size
        off, length = _OFFSET_ENTRY_STRUCT.unpack_from(payload, pos)
        end = off + length
        if end > len(payload):
            raise WireDecodeError(
                f"variable field {idx} slice [{off}:{end}] exceeds payload length {len(payload)}"
            )
        entries.append((off, length))
    return entries


def _decode_ros_header_body(body: memoryview) -> tuple[int, str]:
    """Decode a nested ``std_msgs/Header`` body (stamp + 1 offset entry for frame_id)."""
    if len(body) < _HEADER_STAMP_STRUCT.size + _OFFSET_ENTRY_STRUCT.size:
        raise WireDecodeError(f"std_msgs/Header body too short: {len(body)} bytes")
    sec, nanosec = _HEADER_STAMP_STRUCT.unpack_from(body, 0)
    frame_off, frame_len = _OFFSET_ENTRY_STRUCT.unpack_from(body, _HEADER_STAMP_STRUCT.size)
    if frame_off + frame_len > len(body):
        raise WireDecodeError(
            f"std_msgs/Header frame_id slice [{frame_off}:{frame_off + frame_len}] "
            f"exceeds body length {len(body)}"
        )
    frame_id = bytes(body[frame_off : frame_off + frame_len]).decode("utf-8")
    stamp_ns = max(0, sec * 1_000_000_000 + nanosec)
    return stamp_ns, frame_id


def _encode_ros_header_body(timestamp_ns: int, frame_id: str) -> bytes:
    sec, nanosec = divmod(max(0, int(timestamp_ns)), 1_000_000_000)
    frame_bytes = frame_id.encode("utf-8")
    data_offset = _HEADER_STAMP_STRUCT.size + _OFFSET_ENTRY_STRUCT.size
    return (
        _HEADER_STAMP_STRUCT.pack(sec, nanosec)
        + _OFFSET_ENTRY_STRUCT.pack(data_offset, len(frame_bytes))
        + frame_bytes
    )


def _decode_string_array(buf: memoryview) -> tuple[str, ...]:
    if len(buf) == 0:
        return ()
    if len(buf) < 4:
        raise WireDecodeError(f"string[] buffer too short ({len(buf)} bytes)")
    (count,) = _U32_STRUCT.unpack_from(buf, 0)
    cursor = 4
    items: list[str] = []
    for idx in range(count):
        if cursor + 4 > len(buf):
            raise WireDecodeError(f"string[] truncated at element {idx} length")
        (slen,) = _U32_STRUCT.unpack_from(buf, cursor)
        cursor += 4
        if cursor + slen > len(buf):
            raise WireDecodeError(f"string[] truncated at element {idx} bytes")
        items.append(bytes(buf[cursor : cursor + slen]).decode("utf-8"))
        cursor += slen
    return tuple(items)


def _encode_string_array(names: Sequence[str]) -> bytes:
    out = bytearray(_U32_STRUCT.pack(len(names)))
    for name in names:
        raw = name.encode("utf-8")
        out.extend(_U32_STRUCT.pack(len(raw)))
        out.extend(raw)
    return bytes(out)


def _decode_f64_array(buf: memoryview) -> np.ndarray:
    if len(buf) == 0:
        return np.empty(0, dtype=np.float64)
    if len(buf) % 8 != 0:
        raise WireDecodeError(f"float64[] byte length {len(buf)} is not a multiple of 8")
    return np.frombuffer(buf, dtype="<f8").astype(np.float64, copy=True)


def _pack_wire_frame(
    *,
    schema_hash: int,
    fixed_bytes: bytes,
    variable_blobs: Sequence[bytes],
    timestamp_ns: int,
    sequence: int = 0,
    step_tag: int = 0,
) -> bytes:
    ot_offset_in_payload = len(fixed_bytes)
    ot_offset_in_frame = WIRE_HEADER_V2_SIZE + ot_offset_in_payload
    data_cursor = ot_offset_in_payload + len(variable_blobs) * _OFFSET_ENTRY_STRUCT.size

    offset_table = bytearray()
    var_data = bytearray()
    for blob in variable_blobs:
        offset_table.extend(_OFFSET_ENTRY_STRUCT.pack(data_cursor, len(blob)))
        var_data.extend(blob)
        data_cursor += len(blob)

    total_size = WIRE_HEADER_V2_SIZE + len(fixed_bytes) + len(offset_table) + len(var_data)
    header = _WIRE_HEADER_V2_STRUCT.pack(
        schema_hash & 0xFFFFFFFFFFFFFFFF,
        total_size,
        ot_offset_in_frame,
        len(variable_blobs),
        sequence & 0xFFFFFFFF,
        int(timestamp_ns) & 0xFFFFFFFFFFFFFFFF,
        step_tag & 0xFFFFFFFFFFFFFFFF,
    )
    return header + fixed_bytes + bytes(offset_table) + bytes(var_data)


def decode_joint_state_json(
    raw: bytes | bytearray | memoryview | str,
    *,
    fallback_timestamp_ns: int = 0,
) -> JointStateMessage:
    """Decode a JSON ``JointState`` payload (either SO-101 flat dict or ROS dict)."""
    text = raw if isinstance(raw, str) else bytes(raw).decode("utf-8")
    parsed: Any = json.loads(text)
    if not isinstance(parsed, Mapping):
        raise WireDecodeError("JointState JSON payload must be a JSON object")

    if "header" in parsed and isinstance(parsed["header"], Mapping):
        header = parsed["header"]
        stamp = header.get("stamp", {})
        if isinstance(stamp, Mapping):
            sec = int(stamp.get("sec", 0))
            nanosec = int(stamp.get("nanosec", 0))
            stamp_ns = sec * 1_000_000_000 + nanosec
        else:
            stamp_ns = int(fallback_timestamp_ns)
        frame_id = str(header.get("frame_id", ""))
    else:
        stamp_ns = int(parsed.get("stamp_ns", fallback_timestamp_ns))
        frame_id = str(parsed.get("frame_id", ""))

    names = tuple(str(n) for n in parsed.get("name", ()))
    positions = np.asarray(parsed.get("position", ()), dtype=np.float64)
    velocities = np.asarray(parsed.get("velocity", ()), dtype=np.float64)
    efforts = np.asarray(parsed.get("effort", ()), dtype=np.float64)

    if names and len(positions) != len(names):
        raise WireDecodeError(
            f"JointState JSON position length {len(positions)} != name length {len(names)}"
        )
    return JointStateMessage(
        timestamp_ns=stamp_ns if stamp_ns > 0 else int(fallback_timestamp_ns),
        frame_id=frame_id,
        names=names,
        positions=positions,
        velocities=velocities,
        efforts=efforts,
    )


def decode_joint_state_wire(
    raw: bytes | bytearray | memoryview,
    *,
    wire_header_version: int = 2,
    fallback_timestamp_ns: int = 0,
) -> JointStateMessage:
    """Decode a Cerulion ``sensor_msgs/JointState`` wire frame (binary or SO-101 JSON)."""
    header, payload = decode_wire_header(raw, wire_header_version=wire_header_version)
    header_size = WIRE_HEADER_V1_SIZE if wire_header_version == 1 else WIRE_HEADER_V2_SIZE

    if header.schema_hash == SO101_JSON_SCHEMA_HASH or (
        header.offset_table_count == 0 and len(payload) > 0 and payload[0] == ord("{")
    ):
        ts = header.timestamp_ns if header.timestamp_ns > 0 else fallback_timestamp_ns
        return decode_joint_state_json(payload, fallback_timestamp_ns=ts)

    if header.offset_table_count != 5:
        raise WireDecodeError(
            f"sensor_msgs/JointState expects 5 variable fields, got {header.offset_table_count}"
        )
    table_in_payload = header.offset_table_offset - header_size
    entries = _read_offset_entries(payload, table_in_payload, 5)

    hdr_off, hdr_len = entries[0]
    stamp_ns, frame_id = _decode_ros_header_body(payload[hdr_off : hdr_off + hdr_len])
    names = _decode_string_array(payload[entries[1][0] : entries[1][0] + entries[1][1]])
    positions = _decode_f64_array(payload[entries[2][0] : entries[2][0] + entries[2][1]])
    velocities = _decode_f64_array(payload[entries[3][0] : entries[3][0] + entries[3][1]])
    efforts = _decode_f64_array(payload[entries[4][0] : entries[4][0] + entries[4][1]])

    if names and len(positions) != len(names):
        raise WireDecodeError(
            f"sensor_msgs/JointState position length {len(positions)} != name length {len(names)}"
        )

    effective_ts = stamp_ns if stamp_ns > 0 else (
        header.timestamp_ns if header.timestamp_ns > 0 else int(fallback_timestamp_ns)
    )
    return JointStateMessage(
        timestamp_ns=effective_ts,
        frame_id=frame_id,
        names=names,
        positions=positions,
        velocities=velocities,
        efforts=efforts,
    )


def encode_joint_state_wire(
    msg: JointStateMessage,
    *,
    schema_hash: int = 0x1010_2020_3030_4040,
    sequence: int = 0,
    step_tag: int = 0,
) -> bytes:
    """Encode a ``JointStateMessage`` into a v2 Cerulion ``sensor_msgs/JointState`` wire frame."""
    header_blob = _encode_ros_header_body(msg.timestamp_ns, msg.frame_id)
    name_blob = _encode_string_array(msg.names)
    pos_blob = np.asarray(msg.positions, dtype="<f8").tobytes()
    vel_blob = np.asarray(msg.velocities, dtype="<f8").tobytes()
    eff_blob = np.asarray(msg.efforts, dtype="<f8").tobytes()
    return _pack_wire_frame(
        schema_hash=schema_hash,
        fixed_bytes=b"",
        variable_blobs=(header_blob, name_blob, pos_blob, vel_blob, eff_blob),
        timestamp_ns=msg.timestamp_ns,
        sequence=sequence,
        step_tag=step_tag,
    )


def _raw_image_to_rgb(
    data: memoryview,
    *,
    height: int,
    width: int,
    step: int,
    encoding: str,
) -> np.ndarray:
    enc = encoding.lower().strip()
    if enc in ("rgb8", "8uc3"):
        channels = 3
    elif enc == "bgr8":
        channels = 3
    elif enc in ("rgba8", "bgra8", "8uc4"):
        channels = 4
    elif enc in ("mono8", "8uc1"):
        channels = 1
    else:
        raise WireDecodeError(f"unsupported sensor_msgs/Image encoding {encoding!r}")

    row_bytes = width * channels
    stride = step if step > 0 else row_bytes
    if stride < row_bytes:
        raise WireDecodeError(
            f"sensor_msgs/Image step={stride} is smaller than width*channels={row_bytes}"
        )
    required = height * stride
    if len(data) < required:
        raise WireDecodeError(
            f"sensor_msgs/Image data has {len(data)} bytes, need at least {required}"
        )

    rows = np.frombuffer(data[:required], dtype=np.uint8).reshape(height, stride)
    packed = rows[:, :row_bytes]

    if channels == 1:
        gray = packed.reshape(height, width, 1)
        return np.repeat(gray, 3, axis=2).copy()

    arr = packed.reshape(height, width, channels)
    if enc == "bgr8":
        return arr[:, :, ::-1].copy()
    if enc == "bgra8":
        return arr[:, :, 2::-1].copy()
    if enc in ("rgba8", "8uc4"):
        return arr[:, :, :3].copy()
    return arr.copy()


def decode_image_wire(
    raw: bytes | bytearray | memoryview,
    *,
    wire_header_version: int = 2,
    fallback_timestamp_ns: int = 0,
) -> CameraFrameMessage:
    """Decode a Cerulion ``sensor_msgs/Image`` wire frame into an RGB ``uint8`` array."""
    header, payload = decode_wire_header(raw, wire_header_version=wire_header_version)
    header_size = WIRE_HEADER_V1_SIZE if wire_header_version == 1 else WIRE_HEADER_V2_SIZE

    if len(payload) < _IMAGE_FIXED_STRUCT.size:
        raise WireDecodeError(
            f"sensor_msgs/Image payload too short ({len(payload)} bytes)"
        )
    if header.offset_table_count != 3:
        raise WireDecodeError(
            f"sensor_msgs/Image expects 3 variable fields, got {header.offset_table_count}"
        )

    height, width, _is_bigendian, step = _IMAGE_FIXED_STRUCT.unpack_from(payload, 0)
    table_in_payload = header.offset_table_offset - header_size
    entries = _read_offset_entries(payload, table_in_payload, 3)

    stamp_ns, frame_id = _decode_ros_header_body(
        payload[entries[0][0] : entries[0][0] + entries[0][1]]
    )
    encoding = bytes(payload[entries[1][0] : entries[1][0] + entries[1][1]]).decode("utf-8")
    data_view = payload[entries[2][0] : entries[2][0] + entries[2][1]]
    rgb = _raw_image_to_rgb(
        data_view,
        height=height,
        width=width,
        step=step,
        encoding=encoding,
    )
    effective_ts = stamp_ns if stamp_ns > 0 else (
        header.timestamp_ns if header.timestamp_ns > 0 else int(fallback_timestamp_ns)
    )
    return CameraFrameMessage(timestamp_ns=effective_ts, frame_id=frame_id, rgb=rgb)


def encode_image_wire(
    rgb: np.ndarray,
    *,
    timestamp_ns: int,
    frame_id: str = "",
    encoding: str = "rgb8",
    schema_hash: int = 0x2020_3030_4040_5050,
    sequence: int = 0,
    step_tag: int = 0,
) -> bytes:
    """Encode an RGB ``(H, W, 3)`` uint8 array into a v2 Cerulion ``sensor_msgs/Image`` frame."""
    arr = np.asarray(rgb, dtype=np.uint8)
    if arr.ndim != 3 or arr.shape[2] != 3:
        raise ValueError(f"expected (H, W, 3) uint8 RGB array, got shape {arr.shape}")
    height, width, _ = arr.shape
    enc = encoding.lower().strip()
    if enc == "rgb8":
        pixel_bytes = arr.tobytes()
        step = width * 3
    elif enc == "bgr8":
        pixel_bytes = arr[:, :, ::-1].copy().tobytes()
        step = width * 3
    else:
        raise ValueError(f"encode_image_wire supports 'rgb8' or 'bgr8', got {encoding!r}")

    fixed = _IMAGE_FIXED_STRUCT.pack(height, width, 0, step)
    header_blob = _encode_ros_header_body(timestamp_ns, frame_id)
    encoding_blob = enc.encode("utf-8")
    return _pack_wire_frame(
        schema_hash=schema_hash,
        fixed_bytes=fixed,
        variable_blobs=(header_blob, encoding_blob, pixel_bytes),
        timestamp_ns=timestamp_ns,
        sequence=sequence,
        step_tag=step_tag,
    )


def decode_compressed_image_wire(
    raw: bytes | bytearray | memoryview,
    *,
    wire_header_version: int = 2,
    fallback_timestamp_ns: int = 0,
) -> CameraFrameMessage:
    """Decode a Cerulion ``sensor_msgs/CompressedImage`` wire frame into an RGB ``uint8`` array."""
    header, payload = decode_wire_header(raw, wire_header_version=wire_header_version)
    header_size = WIRE_HEADER_V1_SIZE if wire_header_version == 1 else WIRE_HEADER_V2_SIZE

    if header.offset_table_count != 3:
        raise WireDecodeError(
            f"sensor_msgs/CompressedImage expects 3 variable fields, got {header.offset_table_count}"
        )
    table_in_payload = header.offset_table_offset - header_size
    entries = _read_offset_entries(payload, table_in_payload, 3)

    stamp_ns, frame_id = _decode_ros_header_body(
        payload[entries[0][0] : entries[0][0] + entries[0][1]]
    )
    img_bytes = bytes(payload[entries[2][0] : entries[2][0] + entries[2][1]])
    with PilImage.open(io.BytesIO(img_bytes)) as img:
        rgb = np.asarray(img.convert("RGB"), dtype=np.uint8)

    effective_ts = stamp_ns if stamp_ns > 0 else (
        header.timestamp_ns if header.timestamp_ns > 0 else int(fallback_timestamp_ns)
    )
    return CameraFrameMessage(timestamp_ns=effective_ts, frame_id=frame_id, rgb=rgb)


def encode_compressed_image_wire(
    rgb: np.ndarray,
    *,
    timestamp_ns: int,
    frame_id: str = "",
    image_format: str = "jpeg",
    quality: int = 95,
    schema_hash: int = 0x3030_4040_5050_6060,
    sequence: int = 0,
    step_tag: int = 0,
) -> bytes:
    """Encode an RGB ``(H, W, 3)`` uint8 array into a v2 Cerulion ``sensor_msgs/CompressedImage`` frame."""
    arr = np.asarray(rgb, dtype=np.uint8)
    if arr.ndim != 3 or arr.shape[2] != 3:
        raise ValueError(f"expected (H, W, 3) uint8 RGB array, got shape {arr.shape}")
    fmt_lower = image_format.lower().strip()
    pil_fmt = "JPEG" if fmt_lower in ("jpg", "jpeg") else fmt_lower.upper()
    buf = io.BytesIO()
    save_kwargs: dict[str, Any] = {}
    if pil_fmt == "JPEG":
        save_kwargs["quality"] = quality
    PilImage.fromarray(arr, mode="RGB").save(buf, format=pil_fmt, **save_kwargs)

    header_blob = _encode_ros_header_body(timestamp_ns, frame_id)
    fmt_blob = fmt_lower.encode("utf-8")
    return _pack_wire_frame(
        schema_hash=schema_hash,
        fixed_bytes=b"",
        variable_blobs=(header_blob, fmt_blob, buf.getvalue()),
        timestamp_ns=timestamp_ns,
        sequence=sequence,
        step_tag=step_tag,
    )
