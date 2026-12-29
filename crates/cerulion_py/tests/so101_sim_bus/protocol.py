"""Independent Feetech STS3215 (SCS/STS) wire-protocol implementation for simulation.

Written directly from the published Feetech STS3215 serial bus specification
without importing ``cerulion.so101``, so test assertions do not share encoding,
decoding, or register-layout assumptions with the driver under test.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

# Packet framing constants (published Feetech SCS/STS protocol).
FRAME_PREAMBLE = b"\xff\xff"
BROADCAST_ID = 0xFE
MAX_SERVO_ID = 0xFD
MIN_FRAME_BYTES = 6

# Published Feetech STS3215 instruction opcodes.
INST_PING = 0x01
INST_READ = 0x02
INST_WRITE = 0x03
INST_REG_WRITE = 0x04
INST_ACTION = 0x05
INST_SYNC_READ = 0x82
INST_SYNC_WRITE = 0x83

# Published Feetech STS3215 hardware status error bits.
ERR_VOLTAGE = 0x01
ERR_ANGLE_SENSOR = 0x02
ERR_OVERHEAT = 0x04
ERR_OVERCURRENT = 0x08
ERR_OVERLOAD = 0x20

# Published Feetech STS3215 memory table addresses (RAM + EEPROM subset).
REG_MODEL_NUMBER = 0x03        # 2B (R)
REG_ID = 0x05                  # 1B (R/W)
REG_BAUD_RATE = 0x06           # 1B (R/W)
REG_RETURN_DELAY = 0x07        # 1B (R/W)
REG_RESPONSE_LEVEL = 0x08      # 1B (R/W)
REG_MIN_ANGLE_LIMIT = 0x09     # 2B (R/W)
REG_MAX_ANGLE_LIMIT = 0x0B     # 2B (R/W)
REG_TORQUE_ENABLE = 0x28       # 1B (R/W)
REG_ACCELERATION = 0x29        # 1B (R/W)
REG_GOAL_POSITION = 0x2A       # 2B (R/W)
REG_GOAL_TIME = 0x2C           # 2B (R/W)
REG_GOAL_SPEED = 0x2E          # 2B (R/W)
REG_TORQUE_LIMIT = 0x30        # 2B (R/W)
REG_PRESENT_POSITION = 0x38    # 2B (R)
REG_PRESENT_SPEED = 0x3A       # 2B (R)
REG_PRESENT_LOAD = 0x3C        # 2B (R)
REG_PRESENT_VOLTAGE = 0x3E     # 1B (R)
REG_PRESENT_TEMPERATURE = 0x3F # 1B (R)
REG_HW_ERROR_STATUS = 0x41     # 1B (R)
REG_MOVING = 0x42              # 1B (R)
REGISTER_TABLE_SIZE = 0x50

# 12-bit magnetic encoder constants.
ENCODER_STEPS = 4096
ENCODER_MAX_STEP = ENCODER_STEPS - 1
ENCODER_MID_STEP = ENCODER_STEPS // 2
RAD_PER_STEP = (2.0 * math.pi) / ENCODER_STEPS

# UART 8N1 framing: 1 start bit + 8 data bits + 1 stop bit = 10 bits per byte.
UART_BITS_PER_BYTE = 10


class SimProtocolError(ValueError):
    """Raised when a simulated wire frame violates the STS3215 specification."""


@dataclass(frozen=True)
class WireFrame:
    """Decoded Feetech STS3215 instruction or status frame."""

    servo_id: int
    code: int  # Instruction opcode on TX, hardware error bitmask on RX.
    params: bytes
    checksum: int


def compute_checksum(servo_id: int, length: int, code: int, params: bytes) -> int:
    """Compute ``~(ID + Length + Code + sum(Params)) & 0xFF``."""
    total = (servo_id + length + code + sum(params)) & 0xFF
    return (~total) & 0xFF


def pack_frame(servo_id: int, code: int, params: bytes = b"") -> bytes:
    """Serialize an STS3215 instruction or status frame."""
    if not 0 <= servo_id <= BROADCAST_ID:
        raise SimProtocolError(f"servo_id out of range: {servo_id}")
    if not 0 <= code <= 0xFF:
        raise SimProtocolError(f"code out of range: {code}")
    payload = bytes(params)
    length = len(payload) + 2
    if length > 0xFF:
        raise SimProtocolError(f"payload too long for STS3215 frame: {len(payload)} bytes")
    crc = compute_checksum(servo_id, length, code, payload)
    return FRAME_PREAMBLE + bytes((servo_id, length, code)) + payload + bytes((crc,))


def unpack_frame(raw: bytes | bytearray | memoryview) -> WireFrame:
    """Parse and validate a single complete STS3215 frame."""
    buf = bytes(raw)
    if len(buf) < MIN_FRAME_BYTES:
        raise SimProtocolError(f"frame shorter than {MIN_FRAME_BYTES} bytes: {len(buf)}")
    if buf[0] != 0xFF or buf[1] != 0xFF:
        raise SimProtocolError(f"invalid preamble: {buf[:2]!r}")
    servo_id = buf[2]
    length = buf[3]
    if length < 2:
        raise SimProtocolError(f"invalid length byte: {length}")
    expected_len = length + 4
    if len(buf) != expected_len:
        raise SimProtocolError(f"frame size {len(buf)} does not match declared {expected_len}")
    code = buf[4]
    params = buf[5:-1]
    actual_crc = buf[-1]
    expected_crc = compute_checksum(servo_id, length, code, params)
    if actual_crc != expected_crc:
        raise SimProtocolError(
            f"checksum mismatch: expected {expected_crc:#04x}, got {actual_crc:#04x}"
        )
    return WireFrame(servo_id=servo_id, code=code, params=params, checksum=actual_crc)


def encode_sign_magnitude(value: int, sign_bit: int) -> int:
    """Encode a signed integer into Feetech sign-magnitude format."""
    max_mag = (1 << sign_bit) - 1
    mag = min(abs(int(value)), max_mag)
    if value < 0 and mag > 0:
        return (1 << sign_bit) | mag
    return mag


def decode_sign_magnitude(raw: int, sign_bit: int) -> int:
    """Decode a Feetech sign-magnitude integer."""
    mask = (1 << sign_bit) - 1
    mag = raw & mask
    return -mag if (raw & (1 << sign_bit)) else mag


def build_ping(servo_id: int) -> bytes:
    """Build a PING (0x01) instruction packet."""
    return pack_frame(servo_id, INST_PING)


def build_read(servo_id: int, address: int, count: int) -> bytes:
    """Build a READ (0x02) instruction packet."""
    return pack_frame(servo_id, INST_READ, bytes((address & 0xFF, count & 0xFF)))


def build_write(servo_id: int, address: int, data: bytes) -> bytes:
    """Build a WRITE (0x03) instruction packet."""
    return pack_frame(servo_id, INST_WRITE, bytes((address & 0xFF,)) + bytes(data))


def build_sync_read(address: int, count: int, servo_ids: tuple[int, ...] | list[int]) -> bytes:
    """Build a broadcast SYNC READ (0x82) instruction packet."""
    params = bytes((address & 0xFF, count & 0xFF)) + bytes(int(s) & 0xFF for s in servo_ids)
    return pack_frame(BROADCAST_ID, INST_SYNC_READ, params)


def build_sync_write(address: int, data_len: int, items: list[tuple[int, bytes]]) -> bytes:
    """Build a broadcast SYNC WRITE (0x83) instruction packet."""
    payload = bytearray((address & 0xFF, data_len & 0xFF))
    for sid, chunk in items:
        if len(chunk) != data_len:
            raise SimProtocolError(
                f"SYNC WRITE chunk for servo {sid} has length {len(chunk)}, expected {data_len}"
            )
        payload.append(int(sid) & 0xFF)
        payload.extend(chunk)
    return pack_frame(BROADCAST_ID, INST_SYNC_WRITE, bytes(payload))
