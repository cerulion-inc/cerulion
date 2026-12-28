"""Simulated Feetech STS3215 half-duplex serial servo bus with fault injection.

Implements a pyserial-compatible port factory that can be passed directly to
``cerulion.so101.FeetechSerialBus(..., serial_factory=bus.serial_factory)`` as
well as exercised directly at the raw wire level for PING, READ, WRITE,
SYNC READ, and SYNC WRITE instructions.
"""

from __future__ import annotations

import struct
from collections import deque
from collections.abc import Sequence
from dataclasses import dataclass, field

from .joint_model import So101JointModel
from .protocol import (
    BROADCAST_ID,
    ENCODER_MAX_STEP,
    ENCODER_MID_STEP,
    INST_PING,
    INST_READ,
    INST_SYNC_READ,
    INST_SYNC_WRITE,
    INST_WRITE,
    REG_BAUD_RATE,
    REG_GOAL_POSITION,
    REG_HW_ERROR_STATUS,
    REG_ID,
    REG_MAX_ANGLE_LIMIT,
    REG_MIN_ANGLE_LIMIT,
    REG_MODEL_NUMBER,
    REG_MOVING,
    REG_PRESENT_LOAD,
    REG_PRESENT_POSITION,
    REG_PRESENT_SPEED,
    REG_PRESENT_TEMPERATURE,
    REG_PRESENT_VOLTAGE,
    REG_RESPONSE_LEVEL,
    REG_RETURN_DELAY,
    REG_TORQUE_ENABLE,
    REG_TORQUE_LIMIT,
    REGISTER_TABLE_SIZE,
    UART_BITS_PER_BYTE,
    SimProtocolError,
    pack_frame,
    unpack_frame,
)


@dataclass(frozen=True)
class SimTransaction:
    """Audit record of one instruction frame written to the simulated bus."""

    tx_time_s: float
    tx_bytes: bytes
    servo_id: int | None
    instruction: int | None
    rx_frames: tuple[bytes, ...]
    tx_valid: bool


@dataclass
class SimulatedSts3215Servo:
    """Single Feetech STS3215 servo register table and fault state."""

    servo_id: int
    registers: bytearray = field(default_factory=lambda: bytearray(REGISTER_TABLE_SIZE))
    silent: bool = False
    error_flags: int = 0
    sticky_torque_off_remaining: int = 0
    extra_delay_s: float = 0.0
    corrupt_checksum_remaining: int = 0
    corrupt_header_remaining: int = 0
    wrong_reply_id: int | None = None
    truncate_reply_bytes: int | None = None

    def __post_init__(self) -> None:
        struct.pack_into("<H", self.registers, REG_MODEL_NUMBER, 0x0309)
        self.registers[REG_ID] = self.servo_id & 0xFF
        self.registers[REG_BAUD_RATE] = 0
        self.registers[REG_RETURN_DELAY] = 0
        self.registers[REG_RESPONSE_LEVEL] = 1
        struct.pack_into("<H", self.registers, REG_MIN_ANGLE_LIMIT, 0)
        struct.pack_into("<H", self.registers, REG_MAX_ANGLE_LIMIT, ENCODER_MAX_STEP)
        self.registers[REG_TORQUE_ENABLE] = 0
        struct.pack_into("<H", self.registers, REG_GOAL_POSITION, ENCODER_MID_STEP)
        struct.pack_into("<H", self.registers, REG_TORQUE_LIMIT, 1000)
        struct.pack_into("<H", self.registers, REG_PRESENT_POSITION, ENCODER_MID_STEP)
        struct.pack_into("<H", self.registers, REG_PRESENT_SPEED, 0)
        struct.pack_into("<H", self.registers, REG_PRESENT_LOAD, 0)
        self.registers[REG_PRESENT_VOLTAGE] = 74
        self.registers[REG_PRESENT_TEMPERATURE] = 32
        self.registers[REG_HW_ERROR_STATUS] = 0
        self.registers[REG_MOVING] = 0

    def read_u16(self, address: int) -> int:
        (val,) = struct.unpack_from("<H", self.registers, address)
        return val

    def write_u16(self, address: int, value: int) -> None:
        struct.pack_into("<H", self.registers, address, value & 0xFFFF)

    def set_error_flags(self, flags: int) -> None:
        clean = int(flags) & 0xFF
        self.error_flags = clean
        self.registers[REG_HW_ERROR_STATUS] = clean

    def build_status_frame(self, params: bytes = b"") -> bytes:
        reply_id = self.servo_id if self.wrong_reply_id is None else self.wrong_reply_id
        frame = bytearray(pack_frame(reply_id, self.error_flags, params))
        if self.corrupt_header_remaining > 0:
            self.corrupt_header_remaining -= 1
            frame[0] = 0xFE
        if self.corrupt_checksum_remaining > 0:
            self.corrupt_checksum_remaining -= 1
            frame[-1] ^= 0xFF
        if self.truncate_reply_bytes is not None:
            return bytes(frame[: self.truncate_reply_bytes])
        return bytes(frame)


class SimulatedSerialPort:
    """Pyserial-compatible handle attached to a ``SimulatedSts3215Bus``."""

    def __init__(
        self,
        bus: SimulatedSts3215Bus,
        port: str,
        baudrate: int,
        timeout_s: float,
    ) -> None:
        self._bus = bus
        self.port = port
        self.baudrate = baudrate
        self.timeout = timeout_s
        self.is_open = True
        self._rx: deque[tuple[float, int]] = deque()

    @property
    def in_waiting(self) -> int:
        now = self._bus.virtual_time_s
        return sum(1 for arrival, _ in self._rx if arrival <= now)

    def reset_input_buffer(self) -> None:
        # A real input reset discards bytes already received. It cannot cancel
        # a reply the servo has not sent yet, so keep future arrivals scheduled.
        now = self._bus.virtual_time_s
        self._rx = deque(
            (arrival, byte_val) for arrival, byte_val in self._rx if arrival > now
        )

    def write(self, data: bytes | bytearray | memoryview) -> int:
        if not self.is_open or self._bus.disconnected:
            raise OSError(f"serial port {self.port!r} is disconnected")
        if self._bus.disconnect_on_next_write:
            self._bus.disconnect_on_next_write = False
            self._bus.disconnected = True
            self.is_open = False
            raise OSError(f"simulated cable drop during write on {self.port!r}")

        raw = bytes(data)
        if (
            self._bus.disconnect_on_next_instruction is not None
            and len(raw) >= 5
            and raw[4] == self._bus.disconnect_on_next_instruction
        ):
            self._bus.disconnect_on_next_instruction = None
            self._bus.disconnected = True
            self.is_open = False
            raise OSError(
                f"simulated cable drop on instruction {raw[4]:#04x} on {self.port!r}"
            )
        byte_time_s = UART_BITS_PER_BYTE / float(self.baudrate)
        self._bus.virtual_time_s += len(raw) * byte_time_s
        tx_end_s = self._bus.virtual_time_s

        replies = self._bus._process_tx_frame(raw, tx_end_s)
        cursor_s = tx_end_s
        for delay_s, frame in replies:
            cursor_s += self._bus.turnaround_delay_s + delay_s
            for b in frame:
                cursor_s += byte_time_s
                self._rx.append((cursor_s, b))
        # A later request can schedule a reply that arrives before one already
        # queued, so keep the receive queue ordered by arrival time.
        self._rx = deque(sorted(self._rx, key=lambda item: item[0]))
        return len(raw)

    def read(self, size: int = 1) -> bytes:
        if not self.is_open or self._bus.disconnected:
            raise OSError(f"serial port {self.port!r} is disconnected")
        if self._bus.disconnect_on_next_read:
            self._bus.disconnect_on_next_read = False
            self._bus.disconnected = True
            self.is_open = False
            raise OSError(f"simulated cable drop during read on {self.port!r}")
        if size <= 0:
            return b""

        deadline_s = self._bus.virtual_time_s + float(self.timeout)
        out = bytearray()
        while len(out) < size and self._rx:
            arrival_s, byte_val = self._rx[0]
            if arrival_s > deadline_s:
                break
            self._rx.popleft()
            if arrival_s > self._bus.virtual_time_s:
                self._bus.virtual_time_s = arrival_s
            out.append(byte_val)

        if len(out) < size:
            # Timed out waiting for the remaining bytes.
            if deadline_s > self._bus.virtual_time_s:
                self._bus.virtual_time_s = deadline_s
        return bytes(out)

    def close(self) -> None:
        self.is_open = False


class SimulatedSts3215Bus:
    """In-silico Feetech STS3215 serial bus coupled to a 6-DOF SO-101 joint model."""

    def __init__(
        self,
        servo_ids: Sequence[int] = (1, 2, 3, 4, 5, 6),
        *,
        joint_model: So101JointModel | None = None,
        turnaround_delay_s: float = 50e-6,
    ) -> None:
        self.joint_model: So101JointModel = (
            So101JointModel() if joint_model is None else joint_model
        )
        self.servos: dict[int, SimulatedSts3215Servo] = {
            int(sid): SimulatedSts3215Servo(int(sid)) for sid in servo_ids
        }
        self.turnaround_delay_s: float = float(turnaround_delay_s)
        self.virtual_time_s: float = 0.0

        # Transport-level fault injection controls.
        self.disconnected: bool = False
        self.disconnect_on_next_read: bool = False
        self.disconnect_on_next_write: bool = False
        self.disconnect_on_next_instruction: int | None = None
        self.fail_connect_count: int = 0
        self.connect_count: int = 0
        self.active_ports: list[SimulatedSerialPort] = []
        self.transactions: list[SimTransaction] = []

        self.sync_registers_from_model()

    def serial_factory(self, port: str, baudrate: int, timeout_s: float) -> SimulatedSerialPort:
        """Factory compatible with ``FeetechSerialBus(..., serial_factory=...)``."""
        if self.fail_connect_count > 0:
            self.fail_connect_count -= 1
            raise OSError(f"simulated connect failure on {port!r}")
        self.disconnected = False
        self.connect_count += 1
        handle = SimulatedSerialPort(self, port, baudrate, timeout_s)
        self.active_ports.append(handle)
        return handle

    def inject_disconnect(self) -> None:
        """Simulate an unexpected USB-serial cable drop across open handles."""
        self.disconnected = True
        for handle in self.active_ports:
            handle.is_open = False

    def sync_registers_from_model(self) -> None:
        """Mirror continuous joint-model state into servo telemetry registers."""
        for sid, servo in self.servos.items():
            if sid not in self.joint_model.servo_ids:
                continue
            joint = self.joint_model.joint(sid)
            servo.write_u16(REG_PRESENT_POSITION, joint.present_position_tick())
            servo.write_u16(REG_PRESENT_SPEED, joint.present_speed_raw())
            servo.write_u16(REG_PRESENT_LOAD, joint.present_load_raw())
            servo.registers[REG_MOVING] = 1 if joint.is_moving() else 0

    def step_physics(self, dt_s: float, *, substeps: int = 4) -> None:
        """Advance the coupled 6-DOF joint model and refresh servo registers."""
        self.joint_model.step(dt_s, substeps=substeps)
        self.sync_registers_from_model()

    def set_joint_position_tick(self, servo_id: int, tick: int) -> None:
        """Place a joint at a specific encoder tick (for initial-condition setup)."""
        if servo_id in self.joint_model.servo_ids:
            self.joint_model.joint(servo_id).set_position_tick(tick)
        self.servos[servo_id].write_u16(REG_PRESENT_POSITION, tick & ENCODER_MAX_STEP)

    def _apply_register_write(self, servo: SimulatedSts3215Servo, addr: int, data: bytes) -> None:
        end = addr + len(data)
        if addr < 0 or end > REGISTER_TABLE_SIZE:
            return
        for offset, byte_val in enumerate(data):
            reg = addr + offset
            if reg == REG_TORQUE_ENABLE:
                requested_on = byte_val != 0
                if not requested_on:
                    sticky = servo.sticky_torque_off_remaining
                    if sticky < 0:
                        # Permanently stuck ON.
                        servo.registers[REG_TORQUE_ENABLE] = 1
                        continue
                    if sticky > 0:
                        servo.sticky_torque_off_remaining = sticky - 1
                        servo.registers[REG_TORQUE_ENABLE] = 1
                        continue
                servo.registers[REG_TORQUE_ENABLE] = 1 if requested_on else 0
                if servo.servo_id in self.joint_model.servo_ids:
                    self.joint_model.joint(servo.servo_id).torque_enabled = requested_on
            else:
                servo.registers[reg] = byte_val

        # Update joint model goal when goal position bytes are written.
        if addr <= REG_GOAL_POSITION + 1 and end > REG_GOAL_POSITION:
            goal_tick = servo.read_u16(REG_GOAL_POSITION) & ENCODER_MAX_STEP
            if servo.servo_id in self.joint_model.servo_ids:
                self.joint_model.joint(servo.servo_id).set_goal_tick(goal_tick)

    def _process_tx_frame(
        self, raw: bytes, tx_end_s: float
    ) -> list[tuple[float, bytes]]:
        try:
            frame = unpack_frame(raw)
        except SimProtocolError:
            # Real STS3215 servos silently drop frames with bad header/length/checksum.
            self.transactions.append(
                SimTransaction(
                    tx_time_s=tx_end_s,
                    tx_bytes=raw,
                    servo_id=None,
                    instruction=None,
                    rx_frames=(),
                    tx_valid=False,
                )
            )
            return []

        replies: list[tuple[float, bytes]] = []
        inst = frame.code
        sid = frame.servo_id
        params = frame.params

        if inst == INST_PING:
            if sid != BROADCAST_ID and sid in self.servos:
                servo = self.servos[sid]
                if not servo.silent:
                    replies.append((servo.extra_delay_s, servo.build_status_frame(b"")))

        elif inst == INST_READ:
            if sid != BROADCAST_ID and sid in self.servos and len(params) == 2:
                servo = self.servos[sid]
                addr, count = params[0], params[1]
                if not servo.silent and addr + count <= REGISTER_TABLE_SIZE:
                    payload = bytes(servo.registers[addr : addr + count])
                    replies.append((servo.extra_delay_s, servo.build_status_frame(payload)))

        elif inst == INST_WRITE:
            if len(params) >= 2:
                addr = params[0]
                payload = params[1:]
                targets = (
                    list(self.servos.values())
                    if sid == BROADCAST_ID
                    else ([self.servos[sid]] if sid in self.servos else [])
                )
                for servo in targets:
                    if servo.silent:
                        continue
                    self._apply_register_write(servo, addr, payload)
                    if sid != BROADCAST_ID and servo.registers[REG_RESPONSE_LEVEL] != 0:
                        replies.append((servo.extra_delay_s, servo.build_status_frame(b"")))

        elif inst == INST_SYNC_READ:
            # Broadcast SYNC READ (0x82): params = [addr, count, id1, id2, ...].
            # Each responding servo replies strictly in the requested ID order.
            if sid == BROADCAST_ID and len(params) >= 3:
                addr, count = params[0], params[1]
                requested_ids = params[2:]
                if addr + count <= REGISTER_TABLE_SIZE:
                    for target_id in requested_ids:
                        servo = self.servos.get(target_id)
                        if servo is None or servo.silent:
                            continue
                        payload = bytes(servo.registers[addr : addr + count])
                        replies.append((servo.extra_delay_s, servo.build_status_frame(payload)))

        elif inst == INST_SYNC_WRITE:
            # Broadcast SYNC WRITE (0x83): params = [addr, data_len, id1, d1..., id2, d2...].
            # No status replies are sent for SYNC WRITE.
            if sid == BROADCAST_ID and len(params) >= 2:
                addr, data_len = params[0], params[1]
                cursor = 2
                stride = 1 + data_len
                if data_len > 0:
                    while cursor + stride <= len(params):
                        target_id = params[cursor]
                        chunk = params[cursor + 1 : cursor + stride]
                        cursor += stride
                        servo = self.servos.get(target_id)
                        if servo is not None and not servo.silent:
                            self._apply_register_write(servo, addr, chunk)

        self.transactions.append(
            SimTransaction(
                tx_time_s=tx_end_s,
                tx_bytes=raw,
                servo_id=sid,
                instruction=inst,
                rx_frames=tuple(f for _, f in replies),
                tx_valid=True,
            )
        )
        return replies
