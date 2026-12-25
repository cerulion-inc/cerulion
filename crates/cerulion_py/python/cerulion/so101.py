"""Pure-Python SO-101 hardware bridge for Cerulion.

Implements the 6-DOF SO-101 Feetech STS3215 servo model, hardware bus protocol,
safety invariants (idle torque-off, verified per-servo torque release, joint
limit enforcement, slew-rate clamping, latched e-stop, command watchdog), and
Cerulion topic/bag adapters using only the Python 3.10+ standard library.

Importing ``cerulion.so101`` works with or without the compiled
``cerulion._native`` extension.
"""

from __future__ import annotations

import importlib
import json
import math
import struct
import sys
import threading
import time
import types
from collections import deque
from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass
from typing import Any, Literal, Protocol, runtime_checkable

SO101_JOINT_NAMES: tuple[str, ...] = (
    "shoulder_pan",
    "shoulder_lift",
    "elbow_flex",
    "wrist_flex",
    "wrist_roll",
    "gripper",
)
SO101_SERVO_IDS: tuple[int, ...] = (1, 2, 3, 4, 5, 6)

# Feetech STS3215 12-bit magnetic encoder constants.
STS3215_TICKS_PER_REV = 4096
STS3215_MAX_TICK = STS3215_TICKS_PER_REV - 1
STS3215_CENTER_TICK = STS3215_TICKS_PER_REV // 2
STS3215_RAD_PER_TICK = (2.0 * math.pi) / STS3215_TICKS_PER_REV
STS3215_DEFAULT_BAUDRATE = 1_000_000

# Feetech STS3215 memory table registers.
STS3215_REG_TORQUE_ENABLE = 0x28
STS3215_REG_GOAL_POSITION = 0x2A
STS3215_REG_PRESENT_POSITION = 0x38
STS3215_REG_PRESENT_SPEED = 0x3A
STS3215_REG_PRESENT_LOAD = 0x3C

# Feetech STS3215 packet instructions.
STS3215_HEADER = b"\xff\xff"
STS3215_BROADCAST_ID = 0xFE
STS3215_INST_PING = 0x01
STS3215_INST_READ = 0x02
STS3215_INST_WRITE = 0x03
STS3215_INST_SYNC_WRITE = 0x83

DEFAULT_JOINT_STATES_TOPIC = "/so101/joint_states"
DEFAULT_JOINT_COMMANDS_TOPIC = "/so101/joint_commands"
DEFAULT_FRAME_ID = "so101_base"
DEFAULT_RATE_HZ = 50.0
DEFAULT_COMMAND_TIMEOUT_S = 0.5
DEFAULT_TORQUE_OFF_RETRIES = 5

# Cerulion 40-byte wire header layout (<QIIIIQQ) matching cerulion._bag.Record.
SO101_WIRE_HEADER_SIZE = 40
_WIRE_HEADER_STRUCT = struct.Struct("<QIIIIQQ")

# Deterministic raw wire schema hash used when NativeTopicAdapter runs in JSON mode.
SO101_JSON_SCHEMA_HASH = 0x534F3130315F4A53

LimitMode = Literal["clamp", "reject"]


class So101Error(Exception):
    """Base error for SO-101 bridge failures."""


class So101ProtocolError(So101Error):
    """Malformed Feetech STS3215 packet, bad checksum, hardware error bit, or truncated reply."""


class So101BusError(So101Error):
    """Serial transport failure, disconnected bus, or servo I/O error."""


class So101SafetyError(So101Error):
    """Safety gate violation (non-finite target, joint limit, or latched e-stop)."""


class So101TorqueOffError(So101SafetyError):
    """One or more servos failed verified torque-off readback after retries."""

    def __init__(
        self,
        message: str,
        *,
        failed_servo_ids: Sequence[int],
        attempts: int,
    ) -> None:
        super().__init__(message)
        self.failed_servo_ids: tuple[int, ...] = tuple(int(sid) for sid in failed_servo_ids)
        self.attempts = int(attempts)


def _validate_servo_id(servo_id: int, *, allow_broadcast: bool = False) -> int:
    if isinstance(servo_id, bool) or not isinstance(servo_id, int):
        raise TypeError(f"servo_id must be an int, got {type(servo_id).__name__}")
    upper = STS3215_BROADCAST_ID if allow_broadcast else STS3215_BROADCAST_ID - 1
    if not 0 <= servo_id <= upper:
        raise ValueError(f"servo_id must be in [0, {upper}], got {servo_id}")
    return servo_id


def _validate_tick(tick: int, label: str = "tick") -> int:
    if isinstance(tick, bool) or not isinstance(tick, int):
        raise TypeError(f"{label} must be an int, got {type(tick).__name__}")
    if not 0 <= tick <= STS3215_MAX_TICK:
        raise ValueError(f"{label} must be in [0, {STS3215_MAX_TICK}], got {tick}")
    return tick


def _validate_finite_float(value: Any, label: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise So101SafetyError(f"{label} must be a finite number, got {type(value).__name__}")
    out = float(value)
    if not math.isfinite(out):
        raise So101SafetyError(f"{label} must be finite (got {out!r})")
    return out


def _validate_positive_float(value: Any, label: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise TypeError(f"{label} must be a positive number, got {type(value).__name__}")
    out = float(value)
    if not math.isfinite(out) or out <= 0.0:
        raise ValueError(f"{label} must be a finite positive number, got {value!r}")
    return out


def _validate_non_negative_int(value: Any, label: str) -> int:
    if isinstance(value, bool) or not isinstance(value, int):
        raise TypeError(f"{label} must be an int, got {type(value).__name__}")
    if value < 0:
        raise ValueError(f"{label} must be non-negative, got {value}")
    return value


def build_wire_frame(
    schema_hash: int,
    payload: bytes | bytearray | memoryview,
    *,
    sequence: int = 0,
    timestamp_ns: int = 0,
    offset_table_offset: int = 0,
    offset_table_count: int = 0,
    step_tag: int = 0,
) -> bytes:
    """Wrap ``payload`` in a 40-byte Cerulion wire header for ``BagWriter.write_message``."""
    body = bytes(payload)
    total_size = SO101_WIRE_HEADER_SIZE + len(body)
    header = _WIRE_HEADER_STRUCT.pack(
        int(schema_hash) & 0xFFFFFFFFFFFFFFFF,
        total_size,
        int(offset_table_offset),
        int(offset_table_count),
        int(sequence) & 0xFFFFFFFF,
        int(timestamp_ns) & 0xFFFFFFFFFFFFFFFF,
        int(step_tag) & 0xFFFFFFFFFFFFFFFF,
    )
    return header + body


def _is_valid_wire_frame(raw: bytes, expected_schema_hash: int | None = None) -> bool:
    if len(raw) < SO101_WIRE_HEADER_SIZE:
        return False
    schema_hash, total_size = struct.unpack_from("<QI", raw)
    if total_size != len(raw):
        return False
    if expected_schema_hash is not None and schema_hash != expected_schema_hash:
        return False
    return True


def ticks_to_rad(
    ticks: int,
    *,
    zero_tick: int = STS3215_CENTER_TICK,
    direction: int = 1,
) -> float:
    """Convert a 12-bit STS3215 encoder tick count to radians."""
    clean_ticks = _validate_tick(ticks, "ticks")
    clean_zero = _validate_tick(zero_tick, "zero_tick")
    if direction not in (-1, 1):
        raise ValueError(f"direction must be -1 or 1, got {direction!r}")
    return direction * (clean_ticks - clean_zero) * STS3215_RAD_PER_TICK


def rad_to_ticks(
    rad: float,
    *,
    zero_tick: int = STS3215_CENTER_TICK,
    direction: int = 1,
    clamp: bool = True,
) -> int:
    """Convert radians to a 12-bit STS3215 encoder tick count."""
    clean_rad = _validate_finite_float(rad, "rad")
    clean_zero = _validate_tick(zero_tick, "zero_tick")
    if direction not in (-1, 1):
        raise ValueError(f"direction must be -1 or 1, got {direction!r}")
    raw = round(clean_zero + direction * (clean_rad / STS3215_RAD_PER_TICK))
    if clamp:
        return max(0, min(STS3215_MAX_TICK, raw))
    if not 0 <= raw <= STS3215_MAX_TICK:
        raise ValueError(
            f"converted tick {raw} is outside [0, {STS3215_MAX_TICK}] for rad={clean_rad}"
        )
    return raw


def decode_sts3215_signed(raw: int, sign_bit: int) -> int:
    """Decode a Feetech sign-magnitude integer where ``sign_bit`` marks negative values."""
    if isinstance(raw, bool) or not isinstance(raw, int) or raw < 0:
        raise ValueError(f"raw must be a non-negative int, got {raw!r}")
    mask = (1 << sign_bit) - 1
    magnitude = raw & mask
    return -magnitude if (raw & (1 << sign_bit)) else magnitude


def sts3215_checksum(body: bytes | bytearray | memoryview) -> int:
    """Compute the Feetech STS3215 packet checksum over ``[id, length, inst/err, *params]``."""
    return (~sum(body)) & 0xFF


def encode_sts3215_packet(
    servo_id: int,
    instruction: int,
    params: bytes | bytearray = b"",
) -> bytes:
    """Encode a Feetech STS3215 instruction packet with header and checksum."""
    sid = _validate_servo_id(servo_id, allow_broadcast=True)
    if (
        isinstance(instruction, bool)
        or not isinstance(instruction, int)
        or not 0 <= instruction <= 0xFF
    ):
        raise ValueError(f"instruction must be in [0, 255], got {instruction!r}")
    param_bytes = bytes(params)
    length = len(param_bytes) + 2
    if length > 0xFF:
        raise ValueError(f"packet parameter payload too large ({len(param_bytes)} bytes)")
    body = bytes((sid, length, instruction)) + param_bytes
    return STS3215_HEADER + body + bytes((sts3215_checksum(body),))


@dataclass(frozen=True)
class Sts3215Packet:
    """Decoded Feetech STS3215 status packet."""

    servo_id: int
    error: int
    params: bytes


def decode_sts3215_packet(frame: bytes | bytearray | memoryview) -> Sts3215Packet:
    """Validate and decode a Feetech STS3215 status packet."""
    raw = bytes(frame)
    if len(raw) < 6:
        raise So101ProtocolError(f"STS3215 packet too short: expected >= 6 bytes, got {len(raw)}")
    if raw[:2] != STS3215_HEADER:
        raise So101ProtocolError(f"invalid STS3215 header: {raw[:2]!r}")
    servo_id = raw[2]
    length = raw[3]
    if length < 2:
        raise So101ProtocolError(f"invalid STS3215 length field: {length}")
    expected_total = length + 4
    if len(raw) != expected_total:
        raise So101ProtocolError(
            f"STS3215 packet length mismatch: header declares {expected_total} bytes, got {len(raw)}"
        )
    body = raw[2:-1]
    expected_checksum = sts3215_checksum(body)
    actual_checksum = raw[-1]
    if actual_checksum != expected_checksum:
        raise So101ProtocolError(
            f"STS3215 checksum mismatch: expected {expected_checksum:#04x}, got {actual_checksum:#04x}"
        )
    return Sts3215Packet(servo_id=servo_id, error=raw[4], params=raw[5:-1])


@dataclass(frozen=True)
class JointCalibration:
    """Per-joint calibration, soft limits, and per-step slew bound."""

    servo_id: int
    name: str
    zero_tick: int = STS3215_CENTER_TICK
    direction: int = 1
    min_rad: float = -math.pi
    max_rad: float = math.pi
    max_step_rad: float = 0.15

    def __post_init__(self) -> None:
        _validate_servo_id(self.servo_id, allow_broadcast=False)
        if not isinstance(self.name, str) or not self.name.strip():
            raise ValueError("joint name must be a non-empty string")
        _validate_tick(self.zero_tick, "zero_tick")
        if self.direction not in (-1, 1):
            raise ValueError(f"direction must be -1 or 1, got {self.direction!r}")
        min_r = _validate_finite_float(self.min_rad, "min_rad")
        max_r = _validate_finite_float(self.max_rad, "max_rad")
        if min_r >= max_r:
            raise ValueError(f"min_rad ({min_r}) must be less than max_rad ({max_r})")
        _validate_positive_float(self.max_step_rad, "max_step_rad")

    def ticks_to_rad(self, ticks: int) -> float:
        """Convert a raw encoder tick value for this joint to radians."""
        return ticks_to_rad(ticks, zero_tick=self.zero_tick, direction=self.direction)

    def rad_to_ticks(self, rad: float, *, clamp: bool = True) -> int:
        """Convert a joint angle in radians to a raw STS3215 tick value."""
        return rad_to_ticks(rad, zero_tick=self.zero_tick, direction=self.direction, clamp=clamp)

    def clamp_rad(self, rad: float) -> float:
        """Clamp ``rad`` into ``[min_rad, max_rad]`` after checking finiteness."""
        clean = _validate_finite_float(rad, f"joint {self.name!r}")
        return max(self.min_rad, min(self.max_rad, clean))


def default_so101_calibrations() -> tuple[JointCalibration, ...]:
    """Return the standard 6-DOF SO-101 joint calibrations (servo IDs 1..6)."""
    return (
        JointCalibration(
            servo_id=1,
            name="shoulder_pan",
            min_rad=-1.92,
            max_rad=1.92,
            max_step_rad=0.15,
        ),
        JointCalibration(
            servo_id=2,
            name="shoulder_lift",
            min_rad=-1.75,
            max_rad=1.75,
            max_step_rad=0.15,
        ),
        JointCalibration(
            servo_id=3,
            name="elbow_flex",
            min_rad=-1.69,
            max_rad=1.69,
            max_step_rad=0.15,
        ),
        JointCalibration(
            servo_id=4,
            name="wrist_flex",
            min_rad=-1.66,
            max_rad=1.66,
            max_step_rad=0.20,
        ),
        JointCalibration(
            servo_id=5,
            name="wrist_roll",
            min_rad=-2.74,
            max_rad=2.84,
            max_step_rad=0.25,
        ),
        JointCalibration(
            servo_id=6,
            name="gripper",
            min_rad=-0.17,
            max_rad=1.75,
            max_step_rad=0.25,
        ),
    )


def _validate_calibrations(
    calibrations: Sequence[JointCalibration],
) -> tuple[JointCalibration, ...]:
    items = tuple(calibrations)
    if not items:
        raise ValueError("calibrations must contain at least one JointCalibration")
    seen_ids: set[int] = set()
    seen_names: set[str] = set()
    for cal in items:
        if not isinstance(cal, JointCalibration):
            raise TypeError(f"expected JointCalibration, got {type(cal).__name__}")
        if cal.servo_id in seen_ids:
            raise ValueError(f"duplicate servo_id {cal.servo_id} in calibrations")
        if cal.name in seen_names:
            raise ValueError(f"duplicate joint name {cal.name!r} in calibrations")
        seen_ids.add(cal.servo_id)
        seen_names.add(cal.name)
    return items


@dataclass(frozen=True)
class JointStateSample:
    """Snapshot of joint state matching ``sensor_msgs/JointState`` semantics."""

    stamp_ns: int
    frame_id: str
    name: tuple[str, ...]
    position: tuple[float, ...]
    velocity: tuple[float, ...] = ()
    effort: tuple[float, ...] = ()

    def __post_init__(self) -> None:
        _validate_non_negative_int(self.stamp_ns, "stamp_ns")
        if not isinstance(self.frame_id, str):
            raise TypeError("frame_id must be a str")
        names = tuple(self.name)
        positions = tuple(float(v) for v in self.position)
        velocities = tuple(float(v) for v in self.velocity)
        efforts = tuple(float(v) for v in self.effort)
        if len(positions) != len(names):
            raise ValueError("position length must match name length")
        if velocities and len(velocities) != len(names):
            raise ValueError("velocity length must be empty or match name length")
        if efforts and len(efforts) != len(names):
            raise ValueError("effort length must be empty or match name length")
        object.__setattr__(self, "name", names)
        object.__setattr__(self, "position", positions)
        object.__setattr__(self, "velocity", velocities)
        object.__setattr__(self, "effort", efforts)

    def to_dict(self) -> dict[str, Any]:
        """Serialize to a plain JSON-compatible dict."""
        return {
            "stamp_ns": self.stamp_ns,
            "frame_id": self.frame_id,
            "name": list(self.name),
            "position": list(self.position),
            "velocity": list(self.velocity),
            "effort": list(self.effort),
        }

    def to_ros_dict(self) -> dict[str, Any]:
        """Serialize to a ``sensor_msgs/JointState`` field dictionary."""
        sec, nanosec = divmod(self.stamp_ns, 1_000_000_000)
        return {
            "header": {
                "stamp": {"sec": sec, "nanosec": nanosec},
                "frame_id": self.frame_id,
            },
            "name": list(self.name),
            "position": list(self.position),
            "velocity": list(self.velocity),
            "effort": list(self.effort),
        }

    def to_json(self) -> str:
        """Serialize to a compact deterministic JSON string."""
        return json.dumps(self.to_dict(), separators=(",", ":"), sort_keys=True)

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> JointStateSample:
        """Deserialize from either ``to_dict()`` or ``to_ros_dict()`` shape."""
        if "header" in data and isinstance(data["header"], Mapping):
            header = data["header"]
            stamp = header.get("stamp", {})
            sec = int(stamp.get("sec", 0)) if isinstance(stamp, Mapping) else 0
            nanosec = int(stamp.get("nanosec", 0)) if isinstance(stamp, Mapping) else 0
            stamp_ns = sec * 1_000_000_000 + nanosec
            frame_id = str(header.get("frame_id", ""))
        else:
            stamp_ns = int(data["stamp_ns"])
            frame_id = str(data.get("frame_id", ""))
        return cls(
            stamp_ns=stamp_ns,
            frame_id=frame_id,
            name=tuple(str(n) for n in data["name"]),
            position=tuple(float(v) for v in data["position"]),
            velocity=tuple(float(v) for v in data.get("velocity", ())),
            effort=tuple(float(v) for v in data.get("effort", ())),
        )

    @classmethod
    def from_json(cls, raw: str | bytes | bytearray | memoryview) -> JointStateSample:
        """Deserialize from a UTF-8 JSON string or bytes payload."""
        text = bytes(raw).decode("utf-8") if not isinstance(raw, str) else raw
        parsed = json.loads(text)
        if not isinstance(parsed, Mapping):
            raise ValueError("JointStateSample JSON payload must be an object")
        return cls.from_dict(parsed)


@dataclass(frozen=True)
class JointCommand:
    """Target joint command matching ``sensor_msgs/JointState`` semantics."""

    stamp_ns: int
    name: tuple[str, ...]
    position: tuple[float, ...]
    frame_id: str = ""
    velocity: tuple[float, ...] = ()
    effort: tuple[float, ...] = ()

    def __post_init__(self) -> None:
        _validate_non_negative_int(self.stamp_ns, "stamp_ns")
        if not isinstance(self.frame_id, str):
            raise TypeError("frame_id must be a str")
        names = tuple(self.name)
        positions = tuple(self.position)
        velocities = tuple(self.velocity)
        efforts = tuple(self.effort)
        if len(positions) != len(names):
            raise ValueError("position length must match name length")
        if velocities and len(velocities) != len(names):
            raise ValueError("velocity length must be empty or match name length")
        if efforts and len(efforts) != len(names):
            raise ValueError("effort length must be empty or match name length")
        object.__setattr__(self, "name", names)
        object.__setattr__(self, "position", positions)
        object.__setattr__(self, "velocity", velocities)
        object.__setattr__(self, "effort", efforts)

    def to_dict(self) -> dict[str, Any]:
        """Serialize to a plain JSON-compatible dict."""
        return {
            "stamp_ns": self.stamp_ns,
            "frame_id": self.frame_id,
            "name": list(self.name),
            "position": list(self.position),
            "velocity": list(self.velocity),
            "effort": list(self.effort),
        }

    def to_ros_dict(self) -> dict[str, Any]:
        """Serialize to a ``sensor_msgs/JointState`` field dictionary."""
        sec, nanosec = divmod(self.stamp_ns, 1_000_000_000)
        return {
            "header": {
                "stamp": {"sec": sec, "nanosec": nanosec},
                "frame_id": self.frame_id,
            },
            "name": list(self.name),
            "position": list(self.position),
            "velocity": list(self.velocity),
            "effort": list(self.effort),
        }

    def to_json(self) -> str:
        """Serialize to a compact deterministic JSON string."""
        return json.dumps(self.to_dict(), separators=(",", ":"), sort_keys=True)

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> JointCommand:
        """Deserialize from either ``to_dict()`` or ``to_ros_dict()`` shape."""
        if "header" in data and isinstance(data["header"], Mapping):
            header = data["header"]
            stamp = header.get("stamp", {})
            sec = int(stamp.get("sec", 0)) if isinstance(stamp, Mapping) else 0
            nanosec = int(stamp.get("nanosec", 0)) if isinstance(stamp, Mapping) else 0
            stamp_ns = sec * 1_000_000_000 + nanosec
            frame_id = str(header.get("frame_id", ""))
        else:
            stamp_ns = int(data["stamp_ns"])
            frame_id = str(data.get("frame_id", ""))
        return cls(
            stamp_ns=stamp_ns,
            frame_id=frame_id,
            name=tuple(str(n) for n in data["name"]),
            position=tuple(data["position"]),
            velocity=tuple(data.get("velocity", ())),
            effort=tuple(data.get("effort", ())),
        )

    @classmethod
    def from_json(cls, raw: str | bytes | bytearray | memoryview) -> JointCommand:
        """Deserialize from a UTF-8 JSON string or bytes payload."""
        text = bytes(raw).decode("utf-8") if not isinstance(raw, str) else raw
        parsed = json.loads(text)
        if not isinstance(parsed, Mapping):
            raise ValueError("JointCommand JSON payload must be an object")
        return cls.from_dict(parsed)


@runtime_checkable
class So101ServoBus(Protocol):
    """Hardware abstraction for a Feetech STS3215 servo bus."""

    def connect(self) -> None: ...

    def disconnect(self) -> None: ...

    @property
    def is_connected(self) -> bool: ...

    def read_present_positions(self, servo_ids: Sequence[int] | None = None) -> dict[int, int]: ...

    def read_present_velocities(
        self, servo_ids: Sequence[int] | None = None
    ) -> dict[int, float]: ...

    def read_present_loads(self, servo_ids: Sequence[int] | None = None) -> dict[int, float]: ...

    def write_goal_positions(self, ticks_by_id: Mapping[int, int]) -> None: ...

    def set_torque_enabled(self, servo_ids: Sequence[int], enabled: bool) -> None: ...

    def read_torque_enabled(self, servo_ids: Sequence[int]) -> dict[int, bool]: ...


def _disable_torque_verified_on_bus(
    bus: So101ServoBus,
    servo_ids: Sequence[int],
    *,
    max_retries: int,
    retry_delay_s: float = 0.0,
    label: str = "servo",
) -> None:
    """Disable torque on every servo with per-servo fault isolation and readback verification.

    A single silent or failing servo never prevents sending torque-off to the
    remaining servos on the bus. Unresolved or failing servos are retried up to
    ``max_retries`` times before raising ``So101TorqueOffError``.
    """
    if isinstance(max_retries, bool) or not isinstance(max_retries, int) or max_retries < 1:
        raise ValueError("max_retries must be an int >= 1")
    remaining = list(servo_ids)
    last_errors: dict[int, str] = {}
    for attempt in range(1, max_retries + 1):
        # Step 1: send torque-off to all remaining servos, isolating per-servo failures.
        try:
            bus.set_torque_enabled(remaining, False)
        except (So101BusError, So101ProtocolError):
            for sid in remaining:
                try:
                    bus.set_torque_enabled([sid], False)
                except (So101BusError, So101ProtocolError) as exc:
                    last_errors[sid] = str(exc)

        # Step 2: read back torque status, isolating per-servo failures.
        states: dict[int, bool] = {}
        try:
            states = bus.read_torque_enabled(remaining)
        except (So101BusError, So101ProtocolError):
            for sid in remaining:
                try:
                    per_servo = bus.read_torque_enabled([sid])
                    states[sid] = per_servo.get(sid, True)
                except (So101BusError, So101ProtocolError) as exc:
                    states[sid] = True
                    last_errors[sid] = str(exc)

        next_remaining: list[int] = []
        for sid in remaining:
            if states.get(sid, True):
                next_remaining.append(sid)
            else:
                last_errors.pop(sid, None)
        remaining = next_remaining
        if not remaining:
            return
        if attempt < max_retries and retry_delay_s > 0.0:
            time.sleep(retry_delay_s)

    detail = f" (errors: {last_errors})" if last_errors else ""
    raise So101TorqueOffError(
        f"failed to verify torque-off for {label}(s) {remaining} "
        f"after {max_retries} attempt(s){detail}",
        failed_servo_ids=remaining,
        attempts=max_retries,
    )


class MockSo101Bus:
    """Deterministic in-memory Feetech STS3215 simulator for tests and offline dry runs."""

    def __init__(
        self,
        servo_ids: Sequence[int] = SO101_SERVO_IDS,
        *,
        initial_positions: Mapping[int, int] | None = None,
        max_ticks_per_write: int | None = None,
        sticky_torque_off_retries: Mapping[int, int] | None = None,
    ) -> None:
        self._servo_ids: tuple[int, ...] = tuple(_validate_servo_id(s) for s in servo_ids)
        if not self._servo_ids:
            raise ValueError("servo_ids must be non-empty")
        if max_ticks_per_write is not None and (
            isinstance(max_ticks_per_write, bool)
            or not isinstance(max_ticks_per_write, int)
            or max_ticks_per_write <= 0
        ):
            raise ValueError("max_ticks_per_write must be a positive int or None")
        self._max_ticks_per_write = max_ticks_per_write
        self._connected = False
        self._positions: dict[int, int] = {
            sid: _validate_tick(
                initial_positions[sid]
                if initial_positions and sid in initial_positions
                else STS3215_CENTER_TICK,
                f"initial_positions[{sid}]",
            )
            for sid in self._servo_ids
        }
        self._goal_positions: dict[int, int] = dict(self._positions)
        self._velocities: dict[int, float] = {sid: 0.0 for sid in self._servo_ids}
        self._loads: dict[int, float] = {sid: 0.0 for sid in self._servo_ids}
        self._torque_enabled: dict[int, bool] = {sid: False for sid in self._servo_ids}

        # Fault-injection knobs for deterministic testing.
        self.sticky_torque_off_remaining: dict[int, int] = {
            int(sid): int(count) for sid, count in (sticky_torque_off_retries or {}).items()
        }
        self.fail_torque_servo_ids: set[int] = set()
        self.fail_torque_enable_on_servo: int | None = None
        self.missing_position_servo_ids: set[int] = set()
        self.fail_connect_count: int = 0
        self.fail_next_reads: int = 0
        self.fail_next_writes: int = 0
        self.disconnect_on_next_read: bool = False
        self.calls: list[tuple[str, Any]] = []

    @property
    def is_connected(self) -> bool:
        return self._connected

    @property
    def positions(self) -> dict[int, int]:
        return dict(self._positions)

    @property
    def goal_positions(self) -> dict[int, int]:
        return dict(self._goal_positions)

    @property
    def torque_states(self) -> dict[int, bool]:
        return dict(self._torque_enabled)

    def set_present_positions(self, ticks_by_id: Mapping[int, int]) -> None:
        """Directly update simulated present positions (useful for leader teleop tests)."""
        for sid, tick in ticks_by_id.items():
            if sid not in self._positions:
                raise KeyError(f"unknown servo_id {sid}")
            self._positions[sid] = _validate_tick(tick, f"ticks_by_id[{sid}]")

    def set_stale_goal_positions(self, ticks_by_id: Mapping[int, int]) -> None:
        """Plant stale goal register values without moving present positions."""
        for sid, tick in ticks_by_id.items():
            if sid not in self._goal_positions:
                raise KeyError(f"unknown servo_id {sid}")
            self._goal_positions[sid] = _validate_tick(tick, f"ticks_by_id[{sid}]")

    def inject_disconnect(self) -> None:
        """Simulate an unexpected serial cable drop."""
        self._connected = False
        self.calls.append(("inject_disconnect", None))

    def _require_connected(self) -> None:
        if not self._connected:
            raise So101BusError("mock SO-101 bus is not connected")

    def _resolve_ids(self, servo_ids: Sequence[int] | None) -> tuple[int, ...]:
        ids = self._servo_ids if servo_ids is None else tuple(servo_ids)
        for sid in ids:
            if sid not in self._positions:
                raise So101BusError(f"unknown servo_id {sid}")
        return ids

    def _apply_goal_to_position(self, sid: int) -> None:
        current = self._positions[sid]
        goal = self._goal_positions[sid]
        delta = goal - current
        if self._max_ticks_per_write is not None and abs(delta) > self._max_ticks_per_write:
            step = self._max_ticks_per_write if delta > 0 else -self._max_ticks_per_write
            next_tick = current + step
        else:
            next_tick = goal
        self._velocities[sid] = (next_tick - current) * STS3215_RAD_PER_TICK
        self._positions[sid] = next_tick

    def connect(self) -> None:
        self.calls.append(("connect", None))
        if self.fail_connect_count > 0:
            self.fail_connect_count -= 1
            raise So101BusError("injected connect failure")
        self._connected = True

    def disconnect(self) -> None:
        self.calls.append(("disconnect", None))
        self._connected = False

    def read_present_positions(self, servo_ids: Sequence[int] | None = None) -> dict[int, int]:
        self._require_connected()
        ids = self._resolve_ids(servo_ids)
        self.calls.append(("read_present_positions", ids))
        if self.disconnect_on_next_read:
            self.disconnect_on_next_read = False
            self._connected = False
            raise So101BusError("injected disconnect during position read")
        if self.fail_next_reads > 0:
            self.fail_next_reads -= 1
            raise So101BusError("injected read failure")
        return {
            sid: self._positions[sid]
            for sid in ids
            if sid not in self.missing_position_servo_ids
        }

    def read_present_velocities(
        self, servo_ids: Sequence[int] | None = None
    ) -> dict[int, float]:
        self._require_connected()
        ids = self._resolve_ids(servo_ids)
        self.calls.append(("read_present_velocities", ids))
        return {sid: self._velocities[sid] for sid in ids}

    def read_present_loads(self, servo_ids: Sequence[int] | None = None) -> dict[int, float]:
        self._require_connected()
        ids = self._resolve_ids(servo_ids)
        self.calls.append(("read_present_loads", ids))
        return {sid: self._loads[sid] for sid in ids}

    def write_goal_positions(self, ticks_by_id: Mapping[int, int]) -> None:
        self._require_connected()
        validated = {
            sid: _validate_tick(tick, f"ticks_by_id[{sid}]") for sid, tick in ticks_by_id.items()
        }
        for sid in validated:
            if sid not in self._positions:
                raise So101BusError(f"unknown servo_id {sid}")
        self.calls.append(("write_goal_positions", dict(validated)))
        if self.fail_next_writes > 0:
            self.fail_next_writes -= 1
            raise So101BusError("injected write failure")
        for sid, goal in validated.items():
            self._goal_positions[sid] = goal
            if self._torque_enabled[sid]:
                self._apply_goal_to_position(sid)

    def set_torque_enabled(self, servo_ids: Sequence[int], enabled: bool) -> None:
        self._require_connected()
        ids = self._resolve_ids(servo_ids)
        flag = bool(enabled)
        self.calls.append(("set_torque_enabled", (ids, flag)))
        failed: list[int] = []
        for sid in ids:
            if sid in self.fail_torque_servo_ids:
                failed.append(sid)
                continue
            if flag:
                if self.fail_torque_enable_on_servo == sid:
                    raise So101BusError(f"injected torque-enable failure on servo {sid}")
                was_enabled = self._torque_enabled[sid]
                self._torque_enabled[sid] = True
                if not was_enabled and self._goal_positions[sid] != self._positions[sid]:
                    # Mirror real STS3215 behavior: enabling torque moves toward goal register.
                    self._apply_goal_to_position(sid)
            else:
                sticky = self.sticky_torque_off_remaining.get(sid, 0)
                if sticky < 0:
                    # Permanently stuck ON for testing unrecoverable torque-off failure.
                    self._torque_enabled[sid] = True
                elif sticky > 0:
                    self.sticky_torque_off_remaining[sid] = sticky - 1
                    self._torque_enabled[sid] = True
                else:
                    self._torque_enabled[sid] = False
        if failed:
            raise So101BusError(f"injected torque error on servo(s) {failed}")

    def read_torque_enabled(self, servo_ids: Sequence[int]) -> dict[int, bool]:
        self._require_connected()
        ids = self._resolve_ids(servo_ids)
        self.calls.append(("read_torque_enabled", ids))
        for sid in ids:
            if sid in self.fail_torque_servo_ids:
                raise So101BusError(f"injected torque read failure on servo {sid}")
        return {sid: self._torque_enabled[sid] for sid in ids}


class FeetechSerialBus:
    """Concrete serial bus adapter for Feetech STS3215 servos.

    Imports ``pyserial`` lazily on ``connect()`` so ``cerulion.so101`` remains
    pure-stdlib at import time. Tests can inject a custom ``serial_factory``
    returning any object implementing ``write``, ``read``, ``close``, and
    optional ``reset_input_buffer``.
    """

    def __init__(
        self,
        port: str,
        *,
        baudrate: int = STS3215_DEFAULT_BAUDRATE,
        timeout_s: float = 0.05,
        servo_ids: Sequence[int] = SO101_SERVO_IDS,
        serial_factory: Callable[[str, int, float], Any] | None = None,
    ) -> None:
        if not isinstance(port, str) or not port.strip():
            raise ValueError("port must be a non-empty device path")
        if isinstance(baudrate, bool) or not isinstance(baudrate, int) or baudrate <= 0:
            raise ValueError("baudrate must be a positive int")
        self._port = port.strip()
        self._baudrate = baudrate
        self._timeout_s = _validate_positive_float(timeout_s, "timeout_s")
        self._servo_ids: tuple[int, ...] = tuple(_validate_servo_id(s) for s in servo_ids)
        self._serial_factory = serial_factory
        self._serial: Any | None = None
        self._lock = threading.Lock()

    @property
    def port(self) -> str:
        return self._port

    @property
    def baudrate(self) -> int:
        return self._baudrate

    @property
    def is_connected(self) -> bool:
        return self._serial is not None and bool(getattr(self._serial, "is_open", True))

    def connect(self) -> None:
        with self._lock:
            if self.is_connected:
                return
            if self._serial_factory is not None:
                try:
                    self._serial = self._serial_factory(
                        self._port, self._baudrate, self._timeout_s
                    )
                except Exception as exc:
                    raise So101BusError(f"failed to open serial port {self._port!r}: {exc}") from exc
                return
            try:
                serial_mod = importlib.import_module("serial")
            except ModuleNotFoundError as exc:
                raise So101BusError(
                    "pyserial is required for FeetechSerialBus; install pyserial to use hardware"
                ) from exc
            try:
                self._serial = serial_mod.Serial(
                    port=self._port,
                    baudrate=self._baudrate,
                    timeout=self._timeout_s,
                )
            except Exception as exc:
                raise So101BusError(f"failed to open serial port {self._port!r}: {exc}") from exc

    def disconnect(self) -> None:
        with self._lock:
            ser = self._serial
            self._serial = None
            if ser is not None:
                try:
                    ser.close()
                except Exception:
                    pass

    def _require_serial(self) -> Any:
        if not self.is_connected or self._serial is None:
            raise So101BusError(f"serial bus {self._port!r} is not connected")
        return self._serial

    def _transact(
        self,
        servo_id: int,
        instruction: int,
        params: bytes,
        *,
        expect_reply: bool = True,
    ) -> Sts3215Packet | None:
        ser = self._require_serial()
        packet = encode_sts3215_packet(servo_id, instruction, params)
        try:
            reset_in = getattr(ser, "reset_input_buffer", None)
            if callable(reset_in):
                reset_in()
            ser.write(packet)
            if not expect_reply or servo_id == STS3215_BROADCAST_ID:
                return None
            header = bytes(ser.read(4))
            if len(header) != 4:
                raise So101BusError(
                    f"short read from servo {servo_id}: expected 4 header bytes, got {len(header)}"
                )
            if header[:2] != STS3215_HEADER:
                raise So101ProtocolError(f"bad status header from servo {servo_id}: {header[:2]!r}")
            remaining = header[3]
            tail = bytes(ser.read(remaining))
            if len(tail) != remaining:
                raise So101BusError(
                    f"short read from servo {servo_id}: expected {remaining} tail bytes, got {len(tail)}"
                )
            reply = decode_sts3215_packet(header + tail)
            if reply.servo_id != servo_id:
                raise So101ProtocolError(
                    f"servo id mismatch: requested {servo_id}, received {reply.servo_id}"
                )
            if reply.error != 0:
                raise So101ProtocolError(
                    f"servo {servo_id} reported hardware error status {reply.error:#04x}"
                )
            return reply
        except (So101BusError, So101ProtocolError):
            raise
        except Exception as exc:
            raise So101BusError(f"serial I/O error on servo {servo_id}: {exc}") from exc

    def _read_register(self, servo_id: int, address: int, length: int) -> bytes:
        reply = self._transact(servo_id, STS3215_INST_READ, bytes((address, length)))
        if reply is None or len(reply.params) != length:
            got = 0 if reply is None else len(reply.params)
            raise So101ProtocolError(
                f"servo {servo_id} register {address:#04x} expected {length} bytes, got {got}"
            )
        return reply.params

    def _write_register(self, servo_id: int, address: int, data: bytes) -> None:
        self._transact(servo_id, STS3215_INST_WRITE, bytes((address,)) + data, expect_reply=True)

    def _resolve_ids(self, servo_ids: Sequence[int] | None) -> tuple[int, ...]:
        return (
            self._servo_ids
            if servo_ids is None
            else tuple(_validate_servo_id(s) for s in servo_ids)
        )

    def read_present_positions(self, servo_ids: Sequence[int] | None = None) -> dict[int, int]:
        ids = self._resolve_ids(servo_ids)
        with self._lock:
            result: dict[int, int] = {}
            for sid in ids:
                raw = self._read_register(sid, STS3215_REG_PRESENT_POSITION, 2)
                (ticks,) = struct.unpack("<H", raw)
                result[sid] = ticks & STS3215_MAX_TICK
            return result

    def read_present_velocities(
        self, servo_ids: Sequence[int] | None = None
    ) -> dict[int, float]:
        ids = self._resolve_ids(servo_ids)
        with self._lock:
            result: dict[int, float] = {}
            for sid in ids:
                raw = self._read_register(sid, STS3215_REG_PRESENT_SPEED, 2)
                (encoded,) = struct.unpack("<H", raw)
                ticks_per_s = decode_sts3215_signed(encoded, sign_bit=15)
                result[sid] = ticks_per_s * STS3215_RAD_PER_TICK
            return result

    def read_present_loads(self, servo_ids: Sequence[int] | None = None) -> dict[int, float]:
        ids = self._resolve_ids(servo_ids)
        with self._lock:
            result: dict[int, float] = {}
            for sid in ids:
                raw = self._read_register(sid, STS3215_REG_PRESENT_LOAD, 2)
                (encoded,) = struct.unpack("<H", raw)
                # Load register uses bit 10 for sign and bits 0..9 (0..1000) for magnitude.
                signed = decode_sts3215_signed(encoded, sign_bit=10)
                result[sid] = signed / 1000.0
            return result

    def write_goal_positions(self, ticks_by_id: Mapping[int, int]) -> None:
        if not ticks_by_id:
            return
        with self._lock:
            for sid, tick in ticks_by_id.items():
                clean_sid = _validate_servo_id(sid)
                clean_tick = _validate_tick(tick, f"ticks_by_id[{sid}]")
                self._write_register(
                    clean_sid, STS3215_REG_GOAL_POSITION, struct.pack("<H", clean_tick)
                )

    def set_torque_enabled(self, servo_ids: Sequence[int], enabled: bool) -> None:
        ids = self._resolve_ids(servo_ids)
        payload = b"\x01" if enabled else b"\x00"
        with self._lock:
            if not enabled:
                # Per-servo fault isolation: one failing servo must never skip disabling the rest.
                failed: dict[int, str] = {}
                for sid in ids:
                    try:
                        self._write_register(sid, STS3215_REG_TORQUE_ENABLE, payload)
                    except (So101BusError, So101ProtocolError) as exc:
                        failed[sid] = str(exc)
                if failed:
                    raise So101BusError(
                        f"failed to disable torque on servo(s) {sorted(failed)}: {failed}"
                    )
                return
            for sid in ids:
                self._write_register(sid, STS3215_REG_TORQUE_ENABLE, payload)

    def read_torque_enabled(self, servo_ids: Sequence[int]) -> dict[int, bool]:
        ids = self._resolve_ids(servo_ids)
        with self._lock:
            result: dict[int, bool] = {}
            failed: dict[int, str] = {}
            for sid in ids:
                try:
                    raw = self._read_register(sid, STS3215_REG_TORQUE_ENABLE, 1)
                    result[sid] = raw[0] != 0
                except (So101BusError, So101ProtocolError) as exc:
                    failed[sid] = str(exc)
            if failed:
                raise So101BusError(
                    f"failed to read torque state on servo(s) {sorted(failed)}: {failed}"
                )
            return result


@runtime_checkable
class CerulionTopicAdapter(Protocol):
    """Transport adapter for publishing joint states, publishing commands, and polling commands."""

    def publish_joint_state(self, sample: JointStateSample) -> None: ...

    def publish_joint_command(self, topic: str, command: JointCommand) -> None: ...

    def poll_joint_command(self) -> JointCommand | None: ...

    def close(self) -> None: ...


class InMemoryTopicAdapter:
    """Deterministic in-memory topic adapter for unit tests and offline recording."""

    def __init__(self) -> None:
        self.published_states: list[JointStateSample] = []
        self.published_commands: list[tuple[str, JointCommand]] = []
        self.recorded_commands: list[JointCommand] = []
        self._commands: deque[JointCommand] = deque()
        self.closed: bool = False

    def push_command(self, command: JointCommand) -> None:
        """Enqueue an incoming ``JointCommand`` for the bridge to poll."""
        self._commands.append(command)

    def publish_joint_state(self, sample: JointStateSample) -> None:
        if self.closed:
            raise So101Error("InMemoryTopicAdapter is closed")
        self.published_states.append(sample)

    def publish_joint_command(self, topic: str, command: JointCommand) -> None:
        if self.closed:
            raise So101Error("InMemoryTopicAdapter is closed")
        if not isinstance(topic, str) or not topic.strip():
            raise ValueError("topic must be a non-empty string")
        self.published_commands.append((topic, command))
        self.recorded_commands.append(command)

    def poll_joint_command(self) -> JointCommand | None:
        if self.closed or not self._commands:
            return None
        latest: JointCommand | None = None
        while self._commands:
            latest = self._commands.popleft()
            self.recorded_commands.append(latest)
        return latest

    def close(self) -> None:
        self.closed = True


def _is_sendable_native_bag_writer(writer: Any) -> bool:
    """Return ``True`` for a native ``cerulion.BagWriter``, which may move across threads.

    The native writer guards its state with a mutex, so a writer created on one
    thread can record and finalize on another. Other writer objects passed to
    ``NativeTopicAdapter`` keep the thread-affinity check.
    """
    for module_name in ("cerulion._bag", "cerulion._native"):
        module = sys.modules.get(module_name)
        cls = getattr(module, "BagWriter", None)
        if isinstance(cls, type) and type(writer) is cls:
            return True
    return False


class NativeTopicAdapter:
    """Topic adapter binding ``So101Bridge`` to ``cerulion.Session`` and optional ``BagWriter``.

    Native ``Publisher`` and ``Subscriber`` objects are thread-bound
    (``#[pyclass(unsendable)]``). This adapter creates them lazily on first use
    and records the owning thread id so cross-thread access raises a clear
    ``So101Error``. Pass an unbound ``NativeTopicAdapter`` to
    ``So101Bridge.start_background()`` so the worker thread owns the native handles.

    When ``bag_writer`` is supplied, published states and commands are written
    as complete 40-byte-header Cerulion wire frames matching ``BagWriter.write_message``.
    """

    def __init__(
        self,
        session: Any | None = None,
        *,
        state_topic: str = DEFAULT_JOINT_STATES_TOPIC,
        command_topic: str = DEFAULT_JOINT_COMMANDS_TOPIC,
        schema: Any | None = None,
        schema_hash: int = SO101_JSON_SCHEMA_HASH,
        use_typed_schema: bool = False,
        subscriber_depth: int = 4,
        bag_writer: Any | None = None,
        bag_writer_factory: Callable[[], Any] | None = None,
    ) -> None:
        if not isinstance(state_topic, str) or not state_topic.strip():
            raise ValueError("state_topic must be a non-empty string")
        if not isinstance(command_topic, str) or not command_topic.strip():
            raise ValueError("command_topic must be a non-empty string")
        if bag_writer is not None and bag_writer_factory is not None:
            raise ValueError("bag_writer and bag_writer_factory are mutually exclusive")

        self._session = session
        self._state_topic = state_topic
        self._command_topic = command_topic
        self._schema = schema
        self._use_typed_schema = bool(use_typed_schema)
        self._schema_hash = int(schema_hash)
        self._subscriber_depth = subscriber_depth
        self._bag_writer = bag_writer
        self._bag_writer_factory = bag_writer_factory
        self._bag_writer_thread_id: int | None = (
            threading.get_ident() if bag_writer is not None else None
        )
        self._owns_bag_writer = False
        self._closed = False

        # Lazily bound on first publish/poll on the owning thread.
        self._bound_thread_id: int | None = None
        self._state_pub: Any | None = None
        self._cmd_sub: Any | None = None
        self._cmd_pubs: dict[str, Any] = {}
        self._registered_bag_topics: set[str] = set()
        self._seq_by_topic: dict[str, int] = {}

    @property
    def state_topic(self) -> str:
        return self._state_topic

    @property
    def command_topic(self) -> str:
        return self._command_topic

    @property
    def is_typed(self) -> bool:
        return self._schema is not None or self._use_typed_schema

    @property
    def bound_thread_id(self) -> int | None:
        """Thread id owning the native handles, or ``None`` while unbound."""
        return self._bound_thread_id

    @property
    def bag_writer_thread_id(self) -> int | None:
        """Thread id owning the ``BagWriter``, or ``None`` if none or deferred via factory."""
        return self._bag_writer_thread_id

    def _resolve_session_and_schema(self) -> tuple[Any, Any | None]:
        session = self._session
        if session is None:
            import cerulion

            connect_fn = getattr(cerulion, "connect", None)
            if connect_fn is None:
                raise So101Error(
                    "cerulion._native is not available; pass an explicit session or use InMemoryTopicAdapter"
                )
            session = connect_fn()
            self._session = session

        if self._schema is None and self._use_typed_schema:
            import cerulion

            msgs_mod = getattr(cerulion, "msgs", None)
            sensor_msgs = getattr(msgs_mod, "sensor_msgs", None) if msgs_mod is not None else None
            resolved = getattr(sensor_msgs, "JointState", None)
            if resolved is None:
                raise So101Error(
                    "sensor_msgs.JointState schema is not available in this environment"
                )
            self._schema = resolved
        return session, self._schema

    def _register_bag_topic(self, topic: str) -> None:
        if self._bag_writer is None or topic in self._registered_bag_topics:
            return
        register_fn = getattr(self._bag_writer, "register_topic", None)
        if callable(register_fn):
            try:
                if self._schema is not None:
                    register_fn(topic, self._schema)
                else:
                    register_fn(topic, "sensor_msgs/JointState", self._schema_hash)
            except Exception as exc:
                if type(exc).__name__ != "BagError" or "duplicate topic" not in str(exc).lower():
                    raise
                if not self._duplicate_registration_matches(topic):
                    raise
        self._registered_bag_topics.add(topic)

    def _duplicate_registration_matches(self, topic: str) -> bool:
        """Return ``True`` when ``topic`` is already registered with the same registration this adapter would write."""
        writer = self._bag_writer
        lookup = getattr(writer, "_registered_topic_schema", None)
        if not callable(lookup):
            lookup = getattr(getattr(writer, "_native", None), "_registered_topic_schema", None)
        if not callable(lookup):
            return False
        registered = lookup(topic)
        if registered is None:
            return False
        from cerulion._bag import _topic_schema

        if self._schema is not None:
            expected = _topic_schema(topic, self._schema, None, 0, "NativeTopicAdapter")
        else:
            expected = _topic_schema(
                topic, "sensor_msgs/JointState", self._schema_hash, 0, "NativeTopicAdapter"
            )
        if len(registered) != len(expected):
            return False
        reg_topic, name, schema_hash, wire_fixed_size = registered
        exp_topic, expected_name, expected_hash, expected_size = expected
        return (
            reg_topic == exp_topic
            and name == expected_name
            and int(schema_hash) == int(expected_hash) & 0xFFFFFFFFFFFFFFFF
            and int(wire_fixed_size) == int(expected_size)
        )

    def _ensure_bound(self) -> None:
        current_tid = threading.get_ident()
        if self._bound_thread_id is not None:
            if self._bound_thread_id != current_tid:
                raise So101Error(
                    f"NativeTopicAdapter is bound to thread {self._bound_thread_id} "
                    f"and cannot be used from thread {current_tid}"
                )
            return

        if (
            self._bag_writer is not None
            and self._bag_writer_thread_id is not None
            and self._bag_writer_thread_id != current_tid
            and not _is_sendable_native_bag_writer(self._bag_writer)
        ):
            raise So101Error(
                f"BagWriter was created on thread {self._bag_writer_thread_id} "
                f"and cannot be used from thread {current_tid}; pass bag_writer_factory "
                "to NativeTopicAdapter for background mode"
            )

        try:
            if self._bag_writer is None and self._bag_writer_factory is not None:
                self._bag_writer = self._bag_writer_factory()
                self._bag_writer_thread_id = current_tid
                self._owns_bag_writer = True

            session, schema = self._resolve_session_and_schema()
            if schema is not None:
                self._state_pub = session.publisher(self._state_topic, schema=schema)
                self._cmd_sub = session.subscriber(
                    self._command_topic, depth=self._subscriber_depth, schema=schema
                )
                cerulion_hash = getattr(schema, "__cerulion_schema_hash__", None)
                if isinstance(cerulion_hash, int):
                    self._schema_hash = cerulion_hash
                else:
                    pub_hash = getattr(self._state_pub, "schema_hash", None)
                    if isinstance(pub_hash, int):
                        self._schema_hash = pub_hash
            else:
                self._state_pub = session.publisher(
                    self._state_topic, schema_hash=self._schema_hash
                )
                self._cmd_sub = session.subscriber(
                    self._command_topic, depth=self._subscriber_depth
                )

            self._register_bag_topic(self._state_topic)
            self._register_bag_topic(self._command_topic)
            self._bound_thread_id = current_tid
        except BaseException:
            self._state_pub = None
            self._cmd_sub = None
            self._cmd_pubs.clear()
            self._bound_thread_id = None
            self.close_owned_bag_writer()
            raise

    def _next_sequence(self, topic: str) -> int:
        seq = self._seq_by_topic.get(topic, 0)
        self._seq_by_topic[topic] = seq + 1
        return seq

    def _encode_wire_frame(
        self,
        topic: str,
        sample_or_cmd: JointStateSample | JointCommand,
        *,
        raw_payload: bytes | None = None,
    ) -> bytes:
        seq = self._next_sequence(topic)
        stamp_ns = sample_or_cmd.stamp_ns
        if self._schema is not None:
            # Real cerulion Message subclasses carry __cerulion_schemas__ and __cerulion_schema__.
            schemas_obj = getattr(self._schema, "__cerulion_schemas__", None)
            schema_name = getattr(self._schema, "__cerulion_schema__", None)
            if schemas_obj is not None and isinstance(schema_name, str):
                typed_mod: Any = importlib.import_module("cerulion._typed")
                return bytes(
                    typed_mod._encode_message(
                        schemas_obj,
                        schema_name,
                        sample_or_cmd.to_ros_dict(),
                        stamp_ns,
                        sequence=seq,
                    )
                )
            encode_fn = getattr(self._schema, "encode_frame", None)
            if callable(encode_fn):
                return bytes(
                    encode_fn(
                        sample_or_cmd.to_ros_dict(),
                        timestamp_ns=stamp_ns,
                        sequence=seq,
                    )
                )
            raise So101Error(
                "typed schema does not expose Cerulion wire-frame encoding "
                "(__cerulion_schemas__/__cerulion_schema__ or encode_frame) for BagWriter"
            )

        payload = (
            raw_payload if raw_payload is not None else sample_or_cmd.to_json().encode("utf-8")
        )
        return build_wire_frame(
            self._schema_hash,
            payload,
            sequence=seq,
            timestamp_ns=stamp_ns,
        )

    def _record_bag_frame(self, topic: str, wire_frame: bytes, stamp_ns: int) -> None:
        if self._bag_writer is None:
            return
        if getattr(self._bag_writer, "closed", False):
            return
        self._register_bag_topic(topic)
        self._bag_writer.write_message(
            topic,
            wire_frame,
            log_time_ns=stamp_ns,
            publish_time_ns=stamp_ns,
        )

    def publish_joint_state(self, sample: JointStateSample) -> None:
        if self._closed:
            raise So101Error("NativeTopicAdapter is closed")
        self._ensure_bound()
        assert self._state_pub is not None
        if self._schema is not None:
            self._state_pub.publish(sample.to_ros_dict(), timestamp_ns=sample.stamp_ns)
            if self._bag_writer is not None:
                wire = self._encode_wire_frame(self._state_topic, sample)
                self._record_bag_frame(self._state_topic, wire, sample.stamp_ns)
        else:
            raw = sample.to_json().encode("utf-8")
            self._state_pub.publish(raw, timestamp_ns=sample.stamp_ns)
            if self._bag_writer is not None:
                wire = self._encode_wire_frame(self._state_topic, sample, raw_payload=raw)
                self._record_bag_frame(self._state_topic, wire, sample.stamp_ns)

    def publish_joint_command(self, topic: str, command: JointCommand) -> None:
        if self._closed:
            raise So101Error("NativeTopicAdapter is closed")
        if not isinstance(topic, str) or not topic.strip():
            raise ValueError("topic must be a non-empty string")
        self._ensure_bound()
        assert self._session is not None
        pub = self._cmd_pubs.get(topic)
        if pub is None:
            if self._schema is not None:
                pub = self._session.publisher(topic, schema=self._schema)
            else:
                pub = self._session.publisher(topic, schema_hash=self._schema_hash)
            self._cmd_pubs[topic] = pub

        if self._schema is not None:
            pub.publish(command.to_ros_dict(), timestamp_ns=command.stamp_ns)
            if self._bag_writer is not None:
                wire = self._encode_wire_frame(topic, command)
                self._record_bag_frame(topic, wire, command.stamp_ns)
        else:
            raw = command.to_json().encode("utf-8")
            pub.publish(raw, timestamp_ns=command.stamp_ns)
            if self._bag_writer is not None:
                wire = self._encode_wire_frame(topic, command, raw_payload=raw)
                self._record_bag_frame(topic, wire, command.stamp_ns)

    def _decode_frame(self, frame: Any) -> tuple[JointCommand, bytes]:
        try:
            if self._schema is not None:
                view = frame.view(self._schema) if hasattr(frame, "view") else frame
                header = getattr(view, "header", None)
                stamp = getattr(header, "stamp", None) if header is not None else None
                if stamp is not None:
                    stamp_ns = int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)
                else:
                    stamp_ns = int(getattr(frame, "timestamp_ns", 0))
                frame_id = str(getattr(header, "frame_id", "")) if header is not None else ""
                cmd = JointCommand(
                    stamp_ns=stamp_ns,
                    frame_id=frame_id,
                    name=tuple(str(n) for n in view.name),
                    position=tuple(float(v) for v in view.position),
                    velocity=tuple(float(v) for v in getattr(view, "velocity", ())),
                    effort=tuple(float(v) for v in getattr(view, "effort", ())),
                )
                raw = bytes(frame.raw) if hasattr(frame, "raw") else b""
                if not _is_valid_wire_frame(raw, self._schema_hash):
                    raw = self._encode_wire_frame(self._command_topic, cmd)
                return cmd, raw

            if hasattr(frame, "to_bytes"):
                raw_payload = bytes(frame.to_bytes())
            elif hasattr(frame, "payload"):
                raw_payload = bytes(frame.payload)
            elif isinstance(frame, (bytes, bytearray, memoryview)):
                raw_payload = bytes(frame)
            else:
                raise So101ProtocolError(f"unsupported frame type {type(frame).__name__}")
            cmd = JointCommand.from_json(raw_payload)
            raw_for_bag = bytes(frame.raw) if hasattr(frame, "raw") else b""
            if not _is_valid_wire_frame(raw_for_bag, self._schema_hash):
                raw_for_bag = self._encode_wire_frame(
                    self._command_topic, cmd, raw_payload=raw_payload
                )
            return cmd, raw_for_bag
        finally:
            release_fn = getattr(frame, "release", None)
            if callable(release_fn):
                release_fn()

    def poll_joint_command(self) -> JointCommand | None:
        if self._closed:
            return None
        self._ensure_bound()
        assert self._cmd_sub is not None
        latest_cmd: JointCommand | None = None
        while True:
            frame = self._cmd_sub.try_receive()
            if frame is None:
                break
            cmd, wire_frame = self._decode_frame(frame)
            self._record_bag_frame(self._command_topic, wire_frame, cmd.stamp_ns)
            latest_cmd = cmd
        return latest_cmd

    def close_owned_bag_writer(self) -> None:
        """Finalize a factory-created ``BagWriter`` on its owning thread."""
        if not self._owns_bag_writer or self._bag_writer is None:
            return
        if (
            self._bag_writer_thread_id is not None
            and self._bag_writer_thread_id != threading.get_ident()
        ):
            return
        writer = self._bag_writer
        self._bag_writer = None
        self._owns_bag_writer = False
        self._bag_writer_thread_id = None
        self._registered_bag_topics.clear()
        if not getattr(writer, "closed", False):
            finalize_fn = getattr(writer, "finalize", None)
            if callable(finalize_fn):
                finalize_fn()

    def release_native_handles(self) -> bool:
        """Drop thread-bound native handles on the thread that created them.

        Native ``Publisher`` and ``Subscriber`` objects are ``#[pyclass(unsendable)]``
        and must be released on their owning thread before that thread exits.
        Returns ``True`` if handles were released (or none were bound), or
        ``False`` when called from a different thread than ``bound_thread_id``.
        """
        if self._bound_thread_id is None:
            return True
        if self._bound_thread_id != threading.get_ident():
            return False
        self._state_pub = None
        self._cmd_sub = None
        self._cmd_pubs.clear()
        self._bound_thread_id = None
        return True

    def close(self) -> None:
        self._closed = True
        self.close_owned_bag_writer()
        self.release_native_handles()


class So101Bridge:
    """Safe, deterministic control bridge between an SO-101 arm and Cerulion topics.

    Safety invariants:
    - Torque starts OFF and is never held while idle.
    - ``disable_torque_verified()`` reads back every servo's torque register with
      per-servo fault isolation and retries until all report OFF, raising
      ``So101TorqueOffError`` otherwise.
    - Non-finite (NaN/Inf) targets raise ``So101SafetyError`` before any write.
    - Joint limits are enforced in ``clamp`` or ``reject`` mode, and every step
      is slew-limited by ``JointCalibration.max_step_rad`` from fresh feedback.
    - Uncommanded joints are never energized on partial commands.
    - ``estop()`` latches immediately under a shared lock, disables torque
      verified, and blocks all goal writes until ``clear_estop()`` is called.
    - Command watchdog (``command_timeout_s``) automatically runs verified
      torque-off when commands go stale (including when invalid commands arrive).
    """

    def __init__(
        self,
        bus: So101ServoBus,
        topics: CerulionTopicAdapter,
        *,
        calibrations: Sequence[JointCalibration] | None = None,
        limit_mode: LimitMode = "clamp",
        command_timeout_s: float = DEFAULT_COMMAND_TIMEOUT_S,
        rate_hz: float = DEFAULT_RATE_HZ,
        torque_off_retries: int = DEFAULT_TORQUE_OFF_RETRIES,
        torque_off_retry_delay_s: float = 0.0,
        frame_id: str = DEFAULT_FRAME_ID,
        auto_reconnect: bool = True,
        max_reconnect_attempts: int = 3,
    ) -> None:
        if limit_mode not in ("clamp", "reject"):
            raise ValueError(f"limit_mode must be 'clamp' or 'reject', got {limit_mode!r}")
        if (
            isinstance(torque_off_retries, bool)
            or not isinstance(torque_off_retries, int)
            or torque_off_retries < 1
        ):
            raise ValueError("torque_off_retries must be an int >= 1")
        if (
            isinstance(torque_off_retry_delay_s, bool)
            or not isinstance(torque_off_retry_delay_s, (int, float))
            or not math.isfinite(torque_off_retry_delay_s)
            or torque_off_retry_delay_s < 0.0
        ):
            raise ValueError("torque_off_retry_delay_s must be a finite non-negative number")
        if (
            isinstance(max_reconnect_attempts, bool)
            or not isinstance(max_reconnect_attempts, int)
            or max_reconnect_attempts < 0
        ):
            raise ValueError("max_reconnect_attempts must be an int >= 0")

        self._bus = bus
        self._topics = topics
        self._calibrations = _validate_calibrations(
            default_so101_calibrations() if calibrations is None else calibrations
        )
        self._cal_by_name: dict[str, JointCalibration] = {c.name: c for c in self._calibrations}
        self._servo_ids: tuple[int, ...] = tuple(c.servo_id for c in self._calibrations)
        self._limit_mode: LimitMode = limit_mode
        self._command_timeout_ns = int(
            round(_validate_positive_float(command_timeout_s, "command_timeout_s") * 1_000_000_000)
        )
        self._rate_hz = _validate_positive_float(rate_hz, "rate_hz")
        self._torque_off_retries = torque_off_retries
        self._torque_off_retry_delay_s = float(torque_off_retry_delay_s)
        self._frame_id = frame_id
        self._auto_reconnect = bool(auto_reconnect)
        self._max_reconnect_attempts = max_reconnect_attempts

        self._lock = threading.RLock()
        self._started = False
        self._estopped = False
        self._estop_reason = ""
        self._torque_active = False
        self._energized_servos: set[int] = set()
        self._last_command_ns: int | None = None
        self._reconnect_count = 0

        self._bg_stop = threading.Event()
        self._bg_thread: threading.Thread | None = None
        self._bg_error: BaseException | None = None

    @property
    def calibrations(self) -> tuple[JointCalibration, ...]:
        return self._calibrations

    @property
    def servo_ids(self) -> tuple[int, ...]:
        return self._servo_ids

    @property
    def is_started(self) -> bool:
        return self._started

    @property
    def is_estopped(self) -> bool:
        with self._lock:
            return self._estopped

    @property
    def estop_reason(self) -> str:
        with self._lock:
            return self._estop_reason

    @property
    def torque_active(self) -> bool:
        with self._lock:
            return self._torque_active

    @property
    def reconnect_count(self) -> int:
        return self._reconnect_count

    @property
    def background_error(self) -> BaseException | None:
        return self._bg_error

    def disable_torque_verified(self, max_retries: int | None = None) -> None:
        """Disable torque on every servo with per-servo fault isolation and readback check."""
        retries = self._torque_off_retries if max_retries is None else max_retries
        with self._lock:
            _disable_torque_verified_on_bus(
                self._bus,
                self._servo_ids,
                max_retries=retries,
                retry_delay_s=self._torque_off_retry_delay_s,
                label="servo",
            )
            self._torque_active = False
            self._energized_servos.clear()

    def start(self) -> None:
        """Connect the servo bus and verify all servos start with torque OFF."""
        with self._lock:
            if not self._bus.is_connected:
                self._bus.connect()
            self.disable_torque_verified()
            self._last_command_ns = None
            self._started = True

    def stop(self) -> None:
        """Stop any background loop, verify torque OFF on all servos, and disconnect."""
        bg_stop_error: BaseException | None = None
        try:
            self.stop_background()
        except BaseException as exc:
            bg_stop_error = exc

        torque_error: BaseException | None = None
        with self._lock:
            try:
                if self._bus.is_connected:
                    self.disable_torque_verified()
            except BaseException as exc:
                torque_error = exc
            finally:
                self._started = False
                self._last_command_ns = None
                try:
                    if self._bus.is_connected:
                        self._bus.disconnect()
                finally:
                    self._topics.close()
        if torque_error is not None:
            raise torque_error
        if bg_stop_error is not None:
            raise bg_stop_error

    def __enter__(self) -> So101Bridge:
        self.start()
        return self

    def __exit__(
        self,
        exc_type: type[BaseException] | None,
        exc_val: BaseException | None,
        exc_tb: types.TracebackType | None,
    ) -> None:
        try:
            self.stop()
        except So101Error:
            if exc_type is None:
                raise

    def estop(self, reason: str = "") -> None:
        """Engage the latched e-stop under the bridge lock and immediately disable torque."""
        with self._lock:
            self._estopped = True
            self._estop_reason = reason
            self._last_command_ns = None
            if self._bus.is_connected:
                self.disable_torque_verified()
            else:
                self._torque_active = False
                self._energized_servos.clear()

    def clear_estop(self) -> None:
        """Clear the latched e-stop. Torque remains OFF until a fresh valid command."""
        with self._lock:
            self._estopped = False
            self._estop_reason = ""
            self._last_command_ns = None

    def _try_reconnect(self) -> None:
        if not self._auto_reconnect or self._max_reconnect_attempts == 0:
            raise So101BusError("bus disconnected and auto_reconnect is disabled")
        last_exc: BaseException | None = None
        for _ in range(self._max_reconnect_attempts):
            try:
                self._bus.disconnect()
                self._bus.connect()
                self.disable_torque_verified()
                self._last_command_ns = None
                self._reconnect_count += 1
                return
            except So101TorqueOffError:
                raise
            except So101BusError as exc:
                last_exc = exc
        raise So101BusError(
            f"failed to reconnect SO-101 bus after {self._max_reconnect_attempts} attempt(s): {last_exc}"
        ) from last_exc

    def _read_state_sample(self, now_ns: int) -> tuple[JointStateSample, dict[int, int]]:
        raw_pos = self._bus.read_present_positions(self._servo_ids)
        raw_vel = self._bus.read_present_velocities(self._servo_ids)
        raw_load = self._bus.read_present_loads(self._servo_ids)
        names: list[str] = []
        positions: list[float] = []
        velocities: list[float] = []
        efforts: list[float] = []
        for cal in self._calibrations:
            if cal.servo_id not in raw_pos:
                raise So101BusError(f"missing position reading for servo {cal.servo_id}")
            pos_rad = cal.ticks_to_rad(raw_pos[cal.servo_id])
            names.append(cal.name)
            positions.append(pos_rad)
            velocities.append(cal.direction * float(raw_vel.get(cal.servo_id, 0.0)))
            efforts.append(float(raw_load.get(cal.servo_id, 0.0)))
        sample = JointStateSample(
            stamp_ns=now_ns,
            frame_id=self._frame_id,
            name=tuple(names),
            position=tuple(positions),
            velocity=tuple(velocities),
            effort=tuple(efforts),
        )
        return sample, raw_pos

    def _validate_and_plan_ticks(
        self,
        command: JointCommand,
        current_rad_by_id: Mapping[int, float],
    ) -> dict[int, int]:
        if self._estopped:
            detail = f" ({self._estop_reason})" if self._estop_reason else ""
            raise So101SafetyError(f"e-stop is latched{detail}; call clear_estop() to resume")
        if not command.name:
            raise So101SafetyError("command must specify at least one joint")

        seen_joints: set[str] = set()
        ticks_by_id: dict[int, int] = {}
        for joint_name, raw_target in zip(command.name, command.position, strict=True):
            if joint_name in seen_joints:
                raise So101SafetyError(f"duplicate joint {joint_name!r} in command")
            seen_joints.add(joint_name)
            cal = self._cal_by_name.get(joint_name)
            if cal is None:
                raise So101SafetyError(f"unknown joint {joint_name!r}")
            if cal.servo_id not in current_rad_by_id:
                raise So101BusError(
                    f"missing fresh position feedback for servo {cal.servo_id} ({joint_name!r})"
                )
            target = _validate_finite_float(raw_target, f"command[{joint_name!r}]")
            # 1. Enforce soft limits on the requested target FIRST.
            if target < cal.min_rad or target > cal.max_rad:
                if self._limit_mode == "reject":
                    raise So101SafetyError(
                        f"joint {joint_name!r} target {target:.4f} rad outside "
                        f"[{cal.min_rad:.4f}, {cal.max_rad:.4f}]"
                    )
                target = cal.clamp_rad(target)
            # 2. Slew-limit from fresh present position toward clamped target.
            # Never re-clamp after slew: if present_rad is outside soft limits,
            # stepping by max_step_rad toward the safe region prevents an abrupt jump.
            current = current_rad_by_id[cal.servo_id]
            delta = target - current
            if abs(delta) > cal.max_step_rad:
                target = current + (cal.max_step_rad if delta > 0.0 else -cal.max_step_rad)
            ticks_by_id[cal.servo_id] = cal.rad_to_ticks(target, clamp=True)
        return ticks_by_id

    def _enforce_watchdog_locked(self, ts_ns: int) -> None:
        if self._torque_active:
            if (
                self._last_command_ns is None
                or (ts_ns - self._last_command_ns) >= self._command_timeout_ns
            ):
                self.disable_torque_verified()
                self._last_command_ns = None

    def apply_command(
        self,
        command: JointCommand,
        *,
        now_ns: int | None = None,
        _fresh_positions_ticks: Mapping[int, int] | None = None,
    ) -> dict[int, int]:
        """Validate, limit, slew-clamp from fresh feedback, and write a ``JointCommand``."""
        ts_ns = (
            time.monotonic_ns()
            if now_ns is None
            else _validate_non_negative_int(now_ns, "now_ns")
        )
        with self._lock:
            if not self._bus.is_connected:
                raise So101BusError("cannot apply command while SO-101 bus is disconnected")
            if self._estopped:
                detail = f" ({self._estop_reason})" if self._estop_reason else ""
                raise So101SafetyError(f"e-stop is latched{detail}; call clear_estop() to resume")

            # Always plan slew against fresh present positions, never stale cached state.
            raw_pos = (
                dict(_fresh_positions_ticks)
                if _fresh_positions_ticks is not None
                else self._bus.read_present_positions(self._servo_ids)
            )
            current_rad_by_id = {
                cal.servo_id: cal.ticks_to_rad(raw_pos[cal.servo_id])
                for cal in self._calibrations
                if cal.servo_id in raw_pos
            }
            ticks_by_id = self._validate_and_plan_ticks(command, current_rad_by_id)

            # Only energize commanded servos; seed their goal registers with fresh
            # present positions BEFORE enabling torque so stale goals never cause a jump.
            newly_energized = [
                sid for sid in ticks_by_id if sid not in self._energized_servos
            ]
            try:
                if newly_energized:
                    seed_present = {sid: raw_pos[sid] for sid in newly_energized}
                    self._bus.write_goal_positions(seed_present)
                    self._torque_active = True
                    self._energized_servos.update(newly_energized)
                    self._bus.set_torque_enabled(newly_energized, True)
                self._bus.write_goal_positions(ticks_by_id)
            except BaseException as exc:
                if self._bus.is_connected:
                    try:
                        self.disable_torque_verified()
                    except So101TorqueOffError as torque_err:
                        raise torque_err from exc
                    except BaseException:
                        pass
                raise

            self._last_command_ns = ts_ns
            return ticks_by_id

    def step(
        self,
        *,
        now_ns: int | None = None,
        command: JointCommand | None = None,
        poll_command: bool = True,
    ) -> JointStateSample:
        """Execute one deterministic control cycle: read state, publish, apply/poll or watchdog.

        When ``command`` is provided, it is applied directly without polling the
        command topic. When ``poll_command`` is ``False`` and ``command`` is
        ``None``, no command is polled and only state publishing and watchdog
        enforcement run.
        """
        ts_ns = (
            time.monotonic_ns()
            if now_ns is None
            else _validate_non_negative_int(now_ns, "now_ns")
        )
        with self._lock:
            watchdog_checked = False
            try:
                try:
                    sample, raw_pos = self._read_state_sample(ts_ns)
                except So101BusError:
                    self._try_reconnect()
                    sample, raw_pos = self._read_state_sample(ts_ns)

                self._topics.publish_joint_state(sample)

                cmd = command
                if cmd is None and poll_command:
                    cmd = self._topics.poll_joint_command()
                if cmd is not None:
                    if self._estopped:
                        if self._torque_active:
                            self.disable_torque_verified()
                        return sample
                    try:
                        self.apply_command(cmd, now_ns=ts_ns, _fresh_positions_ticks=raw_pos)
                    except So101BusError:
                        self._try_reconnect()
                        raise
                    return sample

                # Idle / watchdog enforcement: never hold torque after command_timeout_s.
                watchdog_checked = True
                self._enforce_watchdog_locked(ts_ns)
                return sample
            except BaseException as exc:
                # Enforce the torque watchdog on every error exit (state read,
                # publish/recording, command poll/decode, or command rejection).
                # If verified torque-off fails, surface So101TorqueOffError with
                # the original error chained as __cause__ so a caller loop
                # catching command errors never misses an energized arm.
                if not watchdog_checked and self._bus.is_connected:
                    try:
                        self._enforce_watchdog_locked(ts_ns)
                    except So101TorqueOffError as torque_err:
                        raise torque_err from exc
                    except BaseException:
                        pass
                raise

    def start_background(self) -> None:
        """Start a background thread stepping the bridge at ``rate_hz``."""
        if self._bg_thread is not None and self._bg_thread.is_alive():
            return
        bound_tid = getattr(self._topics, "bound_thread_id", None)
        if bound_tid is not None:
            raise So101Error(
                f"topic adapter is already bound to thread {bound_tid}; "
                "pass an unbound NativeTopicAdapter to start_background()"
            )
        bag_tid = getattr(self._topics, "bag_writer_thread_id", None)
        if bag_tid is not None and not _is_sendable_native_bag_writer(
            getattr(self._topics, "_bag_writer", None)
        ):
            raise So101Error(
                f"topic adapter holds a BagWriter created on thread {bag_tid}; "
                "pass bag_writer_factory to NativeTopicAdapter instead of bag_writer "
                "when using start_background()"
            )
        if not self._started:
            self.start()
        self._bg_stop.clear()
        self._bg_error = None
        period_s = 1.0 / self._rate_hz

        def _loop() -> None:
            try:
                while not self._bg_stop.is_set():
                    tick_start = time.monotonic()
                    self.step()
                    remaining = period_s - (time.monotonic() - tick_start)
                    if remaining > 0.0:
                        self._bg_stop.wait(timeout=remaining)
            except BaseException as exc:
                self._bg_error = exc
            finally:
                with self._lock:
                    if self._bus.is_connected and self._torque_active:
                        try:
                            self.disable_torque_verified()
                        except BaseException as exc:
                            if self._bg_error is None:
                                self._bg_error = exc
                    close_owned = getattr(self._topics, "close_owned_bag_writer", None)
                    if callable(close_owned):
                        try:
                            close_owned()
                        except BaseException as exc:
                            if self._bg_error is None:
                                self._bg_error = exc
                    release_handles = getattr(self._topics, "release_native_handles", None)
                    if callable(release_handles):
                        try:
                            release_handles()
                        except BaseException as exc:
                            if self._bg_error is None:
                                self._bg_error = exc

        self._bg_thread = threading.Thread(
            target=_loop, name="cerulion-so101-bridge", daemon=True
        )
        self._bg_thread.start()

    def stop_background(self, *, timeout_s: float = 2.0) -> None:
        """Stop the background loop thread if running; keeps handle if join times out."""
        self._bg_stop.set()
        thread = self._bg_thread
        if thread is None:
            return
        if thread is threading.current_thread():
            return
        if thread.is_alive():
            thread.join(timeout=timeout_s)
        if thread.is_alive():
            raise So101Error(
                f"SO-101 background thread did not stop within {timeout_s:.3f}s"
            )
        self._bg_thread = None


class So101TeleopBridge:
    """Leader-follower teleoperation bridge for paired SO-101 arms.

    Keeps the leader arm's torque strictly OFF (verified on startup and checked
    on every step) while mirroring calibrated leader joint positions to a
    follower ``So101Bridge`` (which enforces follower limits, slew-rate clamps,
    e-stop, and state/command topic recording for Flashback/MCAP).
    """

    def __init__(
        self,
        leader_bus: So101ServoBus,
        follower: So101Bridge,
        *,
        leader_calibrations: Sequence[JointCalibration] | None = None,
        leader_topics: CerulionTopicAdapter | None = None,
        command_topic: str = DEFAULT_JOINT_COMMANDS_TOPIC,
        leader_frame_id: str = "so101_leader_base",
        torque_off_retries: int = DEFAULT_TORQUE_OFF_RETRIES,
    ) -> None:
        if (
            isinstance(torque_off_retries, bool)
            or not isinstance(torque_off_retries, int)
            or torque_off_retries < 1
        ):
            raise ValueError("torque_off_retries must be an int >= 1")
        if not isinstance(command_topic, str) or not command_topic.strip():
            raise ValueError("command_topic must be a non-empty string")
        self._leader_bus = leader_bus
        self._follower = follower
        self._leader_calibrations = _validate_calibrations(
            follower.calibrations if leader_calibrations is None else leader_calibrations
        )
        self._leader_servo_ids: tuple[int, ...] = tuple(
            c.servo_id for c in self._leader_calibrations
        )
        self._leader_topics = leader_topics
        self._command_topic = command_topic
        self._leader_frame_id = leader_frame_id
        self._torque_off_retries = torque_off_retries
        self._lock = threading.RLock()
        self._started = False

    @property
    def is_started(self) -> bool:
        return self._started

    @property
    def follower(self) -> So101Bridge:
        return self._follower

    def disable_leader_torque_verified(self, max_retries: int | None = None) -> None:
        """Verify that every leader servo has torque OFF with per-servo fault isolation."""
        retries = self._torque_off_retries if max_retries is None else max_retries
        with self._lock:
            _disable_torque_verified_on_bus(
                self._leader_bus,
                self._leader_servo_ids,
                max_retries=retries,
                label="leader servo",
            )

    def start(self) -> None:
        """Connect leader and follower, verifying torque OFF on both."""
        with self._lock:
            if not self._leader_bus.is_connected:
                self._leader_bus.connect()
            self.disable_leader_torque_verified()
            if not self._follower.is_started:
                self._follower.start()
            self._started = True

    def stop(self) -> None:
        """Stop follower FIRST, then leader; always attempt both even if one raises."""
        errors: list[BaseException] = []
        with self._lock:
            try:
                self._follower.stop()
            except BaseException as exc:
                errors.append(exc)
            try:
                if self._leader_bus.is_connected:
                    self.disable_leader_torque_verified()
            except BaseException as exc:
                errors.append(exc)
            finally:
                try:
                    if self._leader_bus.is_connected:
                        self._leader_bus.disconnect()
                finally:
                    if self._leader_topics is not None:
                        self._leader_topics.close()
            self._started = False
        if errors:
            raise errors[0]

    def __enter__(self) -> So101TeleopBridge:
        self.start()
        return self

    def __exit__(
        self,
        exc_type: type[BaseException] | None,
        exc_val: BaseException | None,
        exc_tb: types.TracebackType | None,
    ) -> None:
        try:
            self.stop()
        except So101Error:
            if exc_type is None:
                raise

    def estop(self, reason: str = "") -> None:
        """Engage follower e-stop FIRST, then re-verify leader torque OFF."""
        errors: list[BaseException] = []
        with self._lock:
            try:
                self._follower.estop(reason=reason)
            except BaseException as exc:
                errors.append(exc)
            try:
                if self._leader_bus.is_connected:
                    self.disable_leader_torque_verified()
            except BaseException as exc:
                errors.append(exc)
        if errors:
            raise errors[0]

    def clear_estop(self) -> None:
        """Clear follower e-stop."""
        with self._lock:
            self._follower.clear_estop()

    def step(self, *, now_ns: int | None = None) -> tuple[JointStateSample, JointStateSample]:
        """Read leader state, ensure leader torque stays OFF, and mirror to follower."""
        ts_ns = (
            time.monotonic_ns()
            if now_ns is None
            else _validate_non_negative_int(now_ns, "now_ns")
        )
        with self._lock:
            try:
                leader_torque = self._leader_bus.read_torque_enabled(self._leader_servo_ids)
                if any(leader_torque.get(sid, False) for sid in self._leader_servo_ids):
                    self.disable_leader_torque_verified()

                raw_pos = self._leader_bus.read_present_positions(self._leader_servo_ids)
                raw_vel = self._leader_bus.read_present_velocities(self._leader_servo_ids)
                raw_load = self._leader_bus.read_present_loads(self._leader_servo_ids)

                names: list[str] = []
                positions: list[float] = []
                velocities: list[float] = []
                efforts: list[float] = []
                for cal in self._leader_calibrations:
                    if cal.servo_id not in raw_pos:
                        raise So101BusError(f"missing leader position for servo {cal.servo_id}")
                    names.append(cal.name)
                    positions.append(cal.ticks_to_rad(raw_pos[cal.servo_id]))
                    velocities.append(cal.direction * float(raw_vel.get(cal.servo_id, 0.0)))
                    efforts.append(float(raw_load.get(cal.servo_id, 0.0)))

                leader_sample = JointStateSample(
                    stamp_ns=ts_ns,
                    frame_id=self._leader_frame_id,
                    name=tuple(names),
                    position=tuple(positions),
                    velocity=tuple(velocities),
                    effort=tuple(efforts),
                )
                cmd = JointCommand(
                    stamp_ns=ts_ns,
                    frame_id=self._leader_frame_id,
                    name=leader_sample.name,
                    position=leader_sample.position,
                )
                if self._leader_topics is not None:
                    self._leader_topics.publish_joint_state(leader_sample)
                    self._leader_topics.publish_joint_command(self._command_topic, cmd)
                else:
                    self._follower._topics.publish_joint_command(self._command_topic, cmd)

                if not self._follower.is_estopped:
                    self._follower.apply_command(cmd, now_ns=ts_ns)
                # Skip polling in follower.step() so the teleop command we just published
                # and applied is never polled back and executed a second time in the same cycle.
                follower_sample = self._follower.step(now_ns=ts_ns, poll_command=False)
                return leader_sample, follower_sample
            except BaseException as exc:
                # Any leader fault (including So101TorqueOffError), publish failure, or
                # follower error must release follower torque immediately. If follower
                # torque-off itself fails, surface So101TorqueOffError with the
                # original fault chained as __cause__.
                if self._follower.torque_active:
                    try:
                        self._follower.disable_torque_verified()
                    except So101TorqueOffError as torque_err:
                        raise torque_err from exc
                    except BaseException:
                        pass
                raise


__all__ = [
    "DEFAULT_COMMAND_TIMEOUT_S",
    "DEFAULT_FRAME_ID",
    "DEFAULT_JOINT_COMMANDS_TOPIC",
    "DEFAULT_JOINT_STATES_TOPIC",
    "DEFAULT_RATE_HZ",
    "DEFAULT_TORQUE_OFF_RETRIES",
    "SO101_JOINT_NAMES",
    "SO101_JSON_SCHEMA_HASH",
    "SO101_SERVO_IDS",
    "SO101_WIRE_HEADER_SIZE",
    "STS3215_BROADCAST_ID",
    "STS3215_CENTER_TICK",
    "STS3215_DEFAULT_BAUDRATE",
    "STS3215_HEADER",
    "STS3215_INST_PING",
    "STS3215_INST_READ",
    "STS3215_INST_SYNC_WRITE",
    "STS3215_INST_WRITE",
    "STS3215_MAX_TICK",
    "STS3215_RAD_PER_TICK",
    "STS3215_REG_GOAL_POSITION",
    "STS3215_REG_PRESENT_LOAD",
    "STS3215_REG_PRESENT_POSITION",
    "STS3215_REG_PRESENT_SPEED",
    "STS3215_REG_TORQUE_ENABLE",
    "STS3215_TICKS_PER_REV",
    "CerulionTopicAdapter",
    "FeetechSerialBus",
    "InMemoryTopicAdapter",
    "JointCalibration",
    "JointCommand",
    "JointStateSample",
    "LimitMode",
    "MockSo101Bus",
    "NativeTopicAdapter",
    "So101Bridge",
    "So101BusError",
    "So101Error",
    "So101ProtocolError",
    "So101SafetyError",
    "So101ServoBus",
    "So101TeleopBridge",
    "So101TorqueOffError",
    "Sts3215Packet",
    "build_wire_frame",
    "decode_sts3215_packet",
    "decode_sts3215_signed",
    "default_so101_calibrations",
    "encode_sts3215_packet",
    "rad_to_ticks",
    "sts3215_checksum",
    "ticks_to_rad",
]
