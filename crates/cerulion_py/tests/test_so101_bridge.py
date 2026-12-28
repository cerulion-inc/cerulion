"""Unit and integration tests for the pure-Python ``cerulion.so101`` SO-101 bridge."""

from __future__ import annotations

import math
import os
import struct
import subprocess
import sys
import threading
from collections import deque
from dataclasses import dataclass, field
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import cerulion
import pytest
from cerulion.so101 import (
    DEFAULT_JOINT_COMMANDS_TOPIC,
    DEFAULT_JOINT_STATES_TOPIC,
    SO101_JOINT_NAMES,
    SO101_JSON_SCHEMA_HASH,
    SO101_SERVO_IDS,
    SO101_WIRE_HEADER_SIZE,
    STS3215_CENTER_TICK,
    STS3215_INST_PING,
    STS3215_INST_READ,
    STS3215_INST_WRITE,
    STS3215_MAX_TICK,
    STS3215_RAD_PER_TICK,
    STS3215_REG_GOAL_POSITION,
    STS3215_REG_PRESENT_LOAD,
    STS3215_REG_PRESENT_POSITION,
    STS3215_REG_PRESENT_SPEED,
    STS3215_REG_TORQUE_ENABLE,
    CerulionTopicAdapter,
    FeetechSerialBus,
    InMemoryTopicAdapter,
    JointCalibration,
    JointCommand,
    JointStateSample,
    MockSo101Bus,
    NativeTopicAdapter,
    So101Bridge,
    So101BusError,
    So101Error,
    So101ProtocolError,
    So101SafetyError,
    So101ServoBus,
    So101TeleopBridge,
    So101TorqueOffError,
    Sts3215Packet,
    build_wire_frame,
    decode_sts3215_packet,
    decode_sts3215_signed,
    default_so101_calibrations,
    encode_sts3215_packet,
    rad_to_ticks,
    sts3215_checksum,
    ticks_to_rad,
)


def _assert_valid_wire_frame(
    raw: bytes,
    *,
    expected_schema_hash: int,
    expected_timestamp_ns: int,
    expected_sequence: int | None = None,
) -> bytes:
    """Assert ``raw`` is a valid 40-byte-header Cerulion wire frame and return its payload."""
    assert len(raw) >= SO101_WIRE_HEADER_SIZE
    schema_hash, total_size, _off_tbl, _off_cnt, seq, ts_ns, step_tag = struct.unpack_from(
        "<QIIIIQQ", raw
    )
    assert schema_hash == expected_schema_hash
    assert total_size == len(raw)
    assert ts_ns == expected_timestamp_ns
    assert step_tag == 0
    if expected_sequence is not None:
        assert seq == expected_sequence
    return raw[SO101_WIRE_HEADER_SIZE:]


def test_exports_and_pure_python_import_without_native() -> None:
    assert cerulion.So101Bridge is So101Bridge
    assert cerulion.So101TeleopBridge is So101TeleopBridge
    assert cerulion.So101TorqueOffError is So101TorqueOffError
    assert issubclass(So101ProtocolError, So101Error)
    assert issubclass(So101BusError, So101Error)
    assert issubclass(So101SafetyError, So101Error)
    assert issubclass(So101TorqueOffError, So101SafetyError)
    assert isinstance(MockSo101Bus(), So101ServoBus)
    assert isinstance(InMemoryTopicAdapter(), CerulionTopicAdapter)

    py_src = Path(__file__).resolve().parents[1] / "python"
    env = dict(os.environ)
    env["PYTHONPATH"] = str(py_src)
    code = (
        "import sys\n"
        "sys.modules['cerulion._native'] = None\n"
        "import cerulion\n"
        "from cerulion.so101 import So101Bridge, So101TeleopBridge, So101TorqueOffError\n"
        "assert cerulion.So101Bridge is So101Bridge\n"
        "assert cerulion.So101TeleopBridge is So101TeleopBridge\n"
        "assert cerulion.So101TorqueOffError is So101TorqueOffError\n"
        "assert 'so101' in cerulion.__all__\n"
        "print('so101-pure-ok')\n"
    )
    proc = subprocess.run(
        [sys.executable, "-c", code],
        check=False,
        capture_output=True,
        text=True,
        cwd="/tmp",
        env=env,
        timeout=15,
    )
    assert proc.returncode == 0, proc.stderr
    assert proc.stdout.strip() == "so101-pure-ok"


def test_encoder_math_and_calibration_direction_offset() -> None:
    assert ticks_to_rad(STS3215_CENTER_TICK) == pytest.approx(0.0)
    assert ticks_to_rad(3072) == pytest.approx(math.pi / 2.0)
    assert ticks_to_rad(1024) == pytest.approx(-math.pi / 2.0)
    assert ticks_to_rad(3072, direction=-1) == pytest.approx(-math.pi / 2.0)

    assert rad_to_ticks(0.0) == STS3215_CENTER_TICK
    assert rad_to_ticks(math.pi / 2.0) == 3072
    assert rad_to_ticks(-math.pi / 2.0) == 1024
    assert rad_to_ticks(math.pi / 2.0, direction=-1) == 1024
    assert rad_to_ticks(100.0, clamp=True) == STS3215_MAX_TICK
    assert rad_to_ticks(-100.0, clamp=True) == 0

    with pytest.raises(ValueError, match="outside"):
        rad_to_ticks(100.0, clamp=False)
    with pytest.raises(So101SafetyError, match="finite"):
        rad_to_ticks(float("nan"))

    cal = JointCalibration(
        servo_id=2,
        name="shoulder_lift",
        zero_tick=2100,
        direction=-1,
        min_rad=-1.5,
        max_rad=1.5,
        max_step_rad=0.1,
    )
    assert cal.ticks_to_rad(2100) == pytest.approx(0.0)
    expected_tick = cal.rad_to_ticks(0.5)
    assert expected_tick < 2100
    assert cal.ticks_to_rad(expected_tick) == pytest.approx(0.5, abs=STS3215_RAD_PER_TICK)
    assert cal.clamp_rad(2.5) == pytest.approx(1.5)
    assert cal.clamp_rad(-2.5) == pytest.approx(-1.5)

    cals = default_so101_calibrations()
    assert tuple(c.name for c in cals) == SO101_JOINT_NAMES
    assert tuple(c.servo_id for c in cals) == SO101_SERVO_IDS


def test_sts3215_packet_encode_decode_checksum_and_signed() -> None:
    ping = encode_sts3215_packet(1, STS3215_INST_PING)
    assert ping == bytes((0xFF, 0xFF, 0x01, 0x02, 0x01, 0xFB))
    assert sts3215_checksum(bytes((0x01, 0x02, 0x01))) == 0xFB

    body = bytes((0x03, 0x04, 0x00, 0x00, 0x08))
    frame = b"\xff\xff" + body + bytes((sts3215_checksum(body),))
    decoded = decode_sts3215_packet(frame)
    assert decoded == Sts3215Packet(servo_id=3, error=0, params=b"\x00\x08")

    bad_crc = frame[:-1] + bytes((frame[-1] ^ 0xFF,))
    with pytest.raises(So101ProtocolError, match="checksum mismatch"):
        decode_sts3215_packet(bad_crc)

    with pytest.raises(So101ProtocolError, match="header"):
        decode_sts3215_packet(b"\x00\xff\x01\x02\x00\xfc")
    with pytest.raises(So101ProtocolError, match="too short"):
        decode_sts3215_packet(b"\xff\xff\x01")
    with pytest.raises(So101ProtocolError, match="length mismatch"):
        decode_sts3215_packet(frame + b"\x00")

    assert decode_sts3215_signed(250, sign_bit=15) == 250
    assert decode_sts3215_signed((1 << 15) | 250, sign_bit=15) == -250
    assert decode_sts3215_signed(500, sign_bit=10) == 500
    assert decode_sts3215_signed((1 << 10) | 500, sign_bit=10) == -500


class _FakeSerialPort:
    """In-memory Feetech STS3215 responder for testing ``FeetechSerialBus``."""

    def __init__(self) -> None:
        self.is_open = True
        self.closed = False
        self.silent_servo_ids: set[int] = set()
        self.error_bits_by_servo: dict[int, int] = {}
        self.registers: dict[int, bytearray] = {
            sid: bytearray(0x50) for sid in SO101_SERVO_IDS
        }
        for sid in SO101_SERVO_IDS:
            struct.pack_into("<H", self.registers[sid], STS3215_REG_PRESENT_POSITION, 2048)
            struct.pack_into("<H", self.registers[sid], STS3215_REG_PRESENT_SPEED, (1 << 15) | 128)
            struct.pack_into("<H", self.registers[sid], STS3215_REG_PRESENT_LOAD, 250)
            self.registers[sid][STS3215_REG_TORQUE_ENABLE] = 0
        self._rx = bytearray()

    def reset_input_buffer(self) -> None:
        self._rx.clear()

    def write(self, data: bytes) -> int:
        pkt = decode_sts3215_packet(data)
        if pkt.servo_id in self.silent_servo_ids:
            return len(data)
        inst = pkt.error
        err_byte = self.error_bits_by_servo.get(pkt.servo_id, 0x00)
        reg_mem = self.registers[pkt.servo_id]
        if inst == STS3215_INST_READ:
            addr, length = pkt.params[0], pkt.params[1]
            reply_params = bytes(reg_mem[addr : addr + length])
            reply = encode_sts3215_packet(pkt.servo_id, err_byte, reply_params)
            self._rx.extend(reply)
        elif inst == STS3215_INST_WRITE:
            addr = pkt.params[0]
            payload = pkt.params[1:]
            reg_mem[addr : addr + len(payload)] = payload
            if addr == STS3215_REG_GOAL_POSITION and len(payload) == 2:
                reg_mem[STS3215_REG_PRESENT_POSITION : STS3215_REG_PRESENT_POSITION + 2] = payload
            reply = encode_sts3215_packet(pkt.servo_id, err_byte, b"")
            self._rx.extend(reply)
        return len(data)

    def read(self, size: int) -> bytes:
        chunk = bytes(self._rx[:size])
        del self._rx[:size]
        return chunk

    def close(self) -> None:
        self.is_open = False
        self.closed = True


def test_feetech_serial_bus_framing_error_byte_and_fault_isolation() -> None:
    fake_port = _FakeSerialPort()
    bus = FeetechSerialBus(
        "/dev/tty.fake-so101",
        serial_factory=lambda port, baud, timeout: fake_port,
    )
    assert bus.is_connected is False
    bus.connect()
    assert bus.is_connected is True

    assert bus.read_present_positions([1, 2]) == {1: 2048, 2: 2048}
    assert bus.read_present_velocities([1])[1] == pytest.approx(-128 * STS3215_RAD_PER_TICK)
    assert bus.read_present_loads([1])[1] == pytest.approx(0.25)

    bus.set_torque_enabled([1, 2, 3], True)
    assert bus.read_torque_enabled([1, 2, 3]) == {1: True, 2: True, 3: True}
    bus.write_goal_positions({1: 2200, 2: 1900})
    assert bus.read_present_positions([1, 2]) == {1: 2200, 2: 1900}

    # Regression [G12]: non-zero servo hardware error bit must raise So101ProtocolError.
    fake_port.error_bits_by_servo[1] = 0x04
    with pytest.raises(So101ProtocolError, match="servo 1.*0x04"):
        bus.read_present_positions([1])
    fake_port.error_bits_by_servo.clear()

    # Regression [G2/D2]: one silent servo during torque-off must not skip disabling the others.
    fake_port.silent_servo_ids.add(2)
    with pytest.raises(So101BusError, match="2"):
        bus.set_torque_enabled([1, 2, 3], False)
    assert fake_port.registers[1][STS3215_REG_TORQUE_ENABLE] == 0
    assert fake_port.registers[3][STS3215_REG_TORQUE_ENABLE] == 0

    bus.disconnect()
    assert bus.is_connected is False
    assert fake_port.closed is True


def test_joint_sample_and_command_serialization_roundtrip() -> None:
    sample = JointStateSample(
        stamp_ns=1_234_567_890,
        frame_id="so101_base",
        name=("shoulder_pan", "gripper"),
        position=(0.25, 0.5),
        velocity=(0.01, -0.02),
        effort=(0.1, 0.2),
    )
    assert JointStateSample.from_json(sample.to_json()) == sample
    assert JointStateSample.from_dict(sample.to_ros_dict()) == sample

    cmd = JointCommand(
        stamp_ns=2_000_000_000,
        frame_id="teleop",
        name=("shoulder_pan", "gripper"),
        position=(0.3, 0.4),
    )
    assert JointCommand.from_json(cmd.to_json()) == cmd
    assert JointCommand.from_dict(cmd.to_ros_dict()) == cmd


def test_state_publish_command_poll_limits_slew_and_non_finite_rejection() -> None:
    bus = MockSo101Bus()
    topics = InMemoryTopicAdapter()
    with So101Bridge(bus, topics, limit_mode="clamp") as bridge:
        assert bridge.torque_active is False
        assert all(not v for v in bus.torque_states.values())

        s0 = bridge.step(now_ns=1_000_000_000)
        assert s0.name == SO101_JOINT_NAMES
        assert len(topics.published_states) == 1
        assert bridge.torque_active is False

        topics.push_command(
            JointCommand(
                stamp_ns=1_020_000_000,
                name=("shoulder_pan",),
                position=(10.0,),
            )
        )
        bridge.step(now_ns=1_020_000_000)
        assert bridge.torque_active is True
        pan_cal = bridge.calibrations[0]
        pan_pos_rad = pan_cal.ticks_to_rad(bus.positions[1])
        assert pan_pos_rad == pytest.approx(pan_cal.max_step_rad, abs=STS3215_RAD_PER_TICK)

        prev_writes = [c for c in bus.calls if c[0] == "write_goal_positions"]
        for bad_val in (float("nan"), float("inf"), float("-inf"), True):
            with pytest.raises(So101SafetyError):
                bridge.apply_command(
                    JointCommand(
                        stamp_ns=1_040_000_000,
                        name=("shoulder_pan",),
                        position=(bad_val,),
                    ),
                    now_ns=1_040_000_000,
                )
        assert len([c for c in bus.calls if c[0] == "write_goal_positions"]) == len(prev_writes)

    assert all(not v for v in bus.torque_states.values())
    assert bus.is_connected is False


def test_stale_goal_never_moves_uncommanded_joints_on_torque_enable() -> None:
    """Regression [G3/D3]: partial command must not energize or jump uncommanded joints."""
    bus = MockSo101Bus()
    # Plant stale goal registers far from present (2048) on servos 1 and 2 while torque is OFF.
    bus.set_stale_goal_positions({1: 3500, 2: 3500})
    topics = InMemoryTopicAdapter()
    with So101Bridge(bus, topics, limit_mode="clamp") as bridge:
        bridge.apply_command(
            JointCommand(stamp_ns=100, name=("shoulder_pan",), position=(0.05,)),
            now_ns=100,
        )
        # Servo 1 moved safely to ~0.05 rad (NOT stale 3500).
        pan_cal = bridge.calibrations[0]
        assert bus.positions[1] == pan_cal.rad_to_ticks(0.05)
        assert bus.torque_states[1] is True
        # Uncommanded servo 2 stayed OFF and stayed at 2048 (never jumped to stale 3500).
        assert bus.torque_states[2] is False
        assert bus.positions[2] == STS3215_CENTER_TICK


def test_slew_plans_from_fresh_feedback_and_rejects_missing_feedback() -> None:
    """Regression [G4/D8]: apply_command reads fresh positions and rejects missing joints."""
    bus = MockSo101Bus()
    topics = InMemoryTopicAdapter()
    with So101Bridge(bus, topics, limit_mode="clamp") as bridge:
        # Externally move joint 1 to 1.0 rad without calling step().
        pan_cal = bridge.calibrations[0]
        bus.set_present_positions({1: pan_cal.rad_to_ticks(1.0)})
        bridge.apply_command(
            JointCommand(stamp_ns=100, name=("shoulder_pan",), position=(1.5,)),
            now_ns=100,
        )
        # Must slew from fresh 1.0 rad by max_step_rad (0.15) -> 1.15 rad, NOT from stale 0.0 -> 0.15.
        assert pan_cal.ticks_to_rad(bus.positions[1]) == pytest.approx(
            1.15, abs=STS3215_RAD_PER_TICK
        )

        # Missing feedback for a commanded joint must raise, not fall back to target.
        bus.missing_position_servo_ids.add(1)
        with pytest.raises(So101BusError, match="missing fresh position feedback"):
            bridge.apply_command(
                JointCommand(stamp_ns=200, name=("shoulder_pan",), position=(1.2,)),
                now_ns=200,
            )


def test_soft_limit_clamp_never_overrides_slew_bound() -> None:
    """Regression [G5]: starting outside soft limits must step by max_step_rad, not jump."""
    bus = MockSo101Bus()
    pan_cal = default_so101_calibrations()[0]  # min_rad=-1.92, max_step_rad=0.15
    bus.set_present_positions({1: pan_cal.rad_to_ticks(-2.5)})
    topics = InMemoryTopicAdapter()
    with So101Bridge(bus, topics, limit_mode="clamp") as bridge:
        bridge.apply_command(
            JointCommand(stamp_ns=100, name=("shoulder_pan",), position=(0.0,)),
            now_ns=100,
        )
        # Must move from -2.5 toward 0.0 by +0.15 => -2.35 rad, NOT jump to -1.92 rad.
        actual_rad = pan_cal.ticks_to_rad(bus.positions[1])
        assert actual_rad == pytest.approx(-2.35, abs=STS3215_RAD_PER_TICK)


def test_failed_torque_enable_disables_already_energized_servos() -> None:
    """Regression [G6]: mid-enable failure must immediately disable torque on all servos."""
    bus = MockSo101Bus()
    bus.fail_torque_enable_on_servo = 2
    topics = InMemoryTopicAdapter()
    with So101Bridge(bus, topics) as bridge:
        with pytest.raises(So101BusError, match="injected torque-enable failure on servo 2"):
            bridge.apply_command(
                JointCommand(
                    stamp_ns=100,
                    name=("shoulder_pan", "shoulder_lift"),
                    position=(0.05, 0.05),
                ),
                now_ns=100,
            )
        assert bridge.torque_active is False
        assert all(not v for v in bus.torque_states.values())


def test_strict_limit_mode_rejects_out_of_range_and_unknown_joints() -> None:
    bus = MockSo101Bus()
    topics = InMemoryTopicAdapter()
    with So101Bridge(bus, topics, limit_mode="reject") as bridge:
        with pytest.raises(So101SafetyError, match="outside"):
            bridge.apply_command(
                JointCommand(stamp_ns=100, name=("shoulder_pan",), position=(5.0,)),
                now_ns=100,
            )
        with pytest.raises(So101SafetyError, match="unknown joint"):
            bridge.apply_command(
                JointCommand(stamp_ns=100, name=("nonexistent",), position=(0.0,)),
                now_ns=100,
            )
        with pytest.raises(So101SafetyError, match="duplicate joint"):
            bridge.apply_command(
                JointCommand(
                    stamp_ns=100,
                    name=("shoulder_pan", "shoulder_pan"),
                    position=(0.0, 0.1),
                ),
                now_ns=100,
            )
        assert bridge.torque_active is False
        assert all(not v for v in bus.torque_states.values())


def test_verified_torque_off_retries_sticky_and_isolates_failing_servo() -> None:
    """Tests sticky retries, stuck error, and [G2/D2] per-servo fault isolation."""
    bus = MockSo101Bus(sticky_torque_off_retries={3: 2, 5: 1})
    topics = InMemoryTopicAdapter()
    bus.connect()
    bus.set_torque_enabled(SO101_SERVO_IDS, True)

    bridge = So101Bridge(bus, topics, torque_off_retries=4)
    bridge.disable_torque_verified()
    assert all(not v for v in bus.torque_states.values())

    torque_off_calls = [
        ids
        for op, (ids, enabled) in (
            (name, arg) for name, arg in bus.calls if name == "set_torque_enabled"
        )
        if not enabled
    ]
    assert torque_off_calls == [SO101_SERVO_IDS, (3, 5), (3,)]

    # Permanently stuck servo raises So101TorqueOffError.
    stuck_bus = MockSo101Bus(sticky_torque_off_retries={4: -1})
    stuck_bus.connect()
    stuck_bus.set_torque_enabled(SO101_SERVO_IDS, True)
    stuck_bridge = So101Bridge(stuck_bus, InMemoryTopicAdapter(), torque_off_retries=3)
    with pytest.raises(So101TorqueOffError) as exc_info:
        stuck_bridge.disable_torque_verified()
    assert exc_info.value.failed_servo_ids == (4,)
    assert exc_info.value.attempts == 3

    # [G2/D2] Faulting servo 2 must not prevent disabling servos 1, 3, 4, 5, 6.
    fault_bus = MockSo101Bus()
    fault_bus.connect()
    fault_bus.set_torque_enabled(SO101_SERVO_IDS, True)
    fault_bus.fail_torque_servo_ids.add(2)
    fault_bridge = So101Bridge(fault_bus, InMemoryTopicAdapter(), torque_off_retries=2)
    with pytest.raises(So101TorqueOffError) as fault_exc:
        fault_bridge.disable_torque_verified()
    assert fault_exc.value.failed_servo_ids == (2,)
    for sid in (1, 3, 4, 5, 6):
        assert fault_bus.torque_states[sid] is False


def test_watchdog_timeout_including_when_invalid_commands_are_rejected() -> None:
    """Tests idle watchdog and regression [D7] (rejected commands must not skip watchdog)."""
    bus = MockSo101Bus()
    topics = InMemoryTopicAdapter()
    with So101Bridge(bus, topics, limit_mode="reject", command_timeout_s=0.2) as bridge:
        topics.push_command(
            JointCommand(stamp_ns=1_000_000_000, name=("shoulder_pan",), position=(0.05,))
        )
        bridge.step(now_ns=1_000_000_000)
        assert bridge.torque_active is True
        assert bus.torque_states[1] is True

        # Within 200ms watchdog window: torque stays active.
        bridge.step(now_ns=1_150_000_000)
        assert bridge.torque_active is True

        # [D7] At +250ms, push an invalid command (out-of-range in reject mode).
        # The command is rejected AND the watchdog still disables torque!
        topics.push_command(
            JointCommand(stamp_ns=1_250_000_000, name=("shoulder_pan",), position=(9.9,))
        )
        with pytest.raises(So101SafetyError, match="outside"):
            bridge.step(now_ns=1_250_000_000)
        assert bridge.torque_active is False
        assert all(not v for v in bus.torque_states.values())


def test_latched_estop_blocks_writes_and_serializes_against_concurrent_commands() -> None:
    """Tests latched e-stop and regression [G1/D1] (lock prevents estop vs command race)."""
    bus = MockSo101Bus()
    topics = InMemoryTopicAdapter()
    with So101Bridge(bus, topics) as bridge:
        topics.push_command(
            JointCommand(stamp_ns=100, name=("shoulder_pan",), position=(0.1,))
        )
        bridge.step(now_ns=100)
        assert bridge.torque_active is True

        bridge.estop(reason="operator button")
        assert bridge.is_estopped is True
        assert bridge.estop_reason == "operator button"
        assert bridge.torque_active is False
        assert all(not v for v in bus.torque_states.values())

        with pytest.raises(So101SafetyError, match="e-stop is latched"):
            bridge.apply_command(
                JointCommand(stamp_ns=200, name=("shoulder_pan",), position=(0.2,)),
                now_ns=200,
            )

        topics.push_command(
            JointCommand(stamp_ns=300, name=("shoulder_pan",), position=(0.2,))
        )
        bridge.step(now_ns=300)
        assert bridge.torque_active is False
        assert all(not v for v in bus.torque_states.values())

        bridge.clear_estop()
        assert bridge.is_estopped is False
        assert bridge.torque_active is False

        # [G1/D1] Deterministic barrier-driven overlap between in-flight apply_command() and estop().
        in_flight_entered = threading.Event()
        release_in_flight = threading.Event()
        estop_started = threading.Event()
        pause_once = [True]
        orig_write = bus.write_goal_positions

        def _blocking_write(ticks_by_id: Any) -> None:
            if pause_once[0]:
                pause_once[0] = False
                in_flight_entered.set()
                assert release_in_flight.wait(timeout=60)
            orig_write(ticks_by_id)

        setattr(bus, "write_goal_positions", _blocking_write)
        cmd_errors: list[BaseException] = []
        estop_errors: list[BaseException] = []

        def _run_in_flight_command() -> None:
            try:
                bridge.apply_command(
                    JointCommand(stamp_ns=500, name=("shoulder_pan",), position=(0.1,)),
                    now_ns=500,
                )
            except BaseException as exc:
                cmd_errors.append(exc)

        def _run_estop() -> None:
            try:
                estop_started.set()
                bridge.estop(reason="concurrent halt")
            except BaseException as exc:
                estop_errors.append(exc)

        cmd_thread = threading.Thread(target=_run_in_flight_command, daemon=True)
        estop_thread = threading.Thread(target=_run_estop, daemon=True)
        cmd_thread.start()
        try:
            assert in_flight_entered.wait(timeout=60)
            estop_thread.start()
            assert estop_started.wait(timeout=60)
        finally:
            release_in_flight.set()

        cmd_thread.join(timeout=60)
        estop_thread.join(timeout=60)
        assert not cmd_thread.is_alive()
        assert not estop_thread.is_alive()
        assert cmd_errors == []
        assert estop_errors == []

        assert bridge.is_estopped is True
        assert bridge.torque_active is False
        assert all(not v for v in bus.torque_states.values())

        # Any subsequent command after estop must be rejected and never re-energize torque.
        with pytest.raises(So101SafetyError, match="e-stop is latched"):
            bridge.apply_command(
                JointCommand(stamp_ns=501, name=("shoulder_pan",), position=(0.12,)),
                now_ns=501,
            )
        assert bridge.torque_active is False
        assert all(not v for v in bus.torque_states.values())


def test_disconnect_reconnect_background_loop_and_stop_timeout_keeps_thread() -> None:
    """Tests reconnect recovery, background loop, and regression [G11]."""
    bus = MockSo101Bus()
    topics = InMemoryTopicAdapter()
    with So101Bridge(bus, topics, auto_reconnect=True, max_reconnect_attempts=2) as bridge:
        bus.disconnect_on_next_read = True
        sample = bridge.step(now_ns=500)
        assert bridge.reconnect_count == 1
        assert bus.is_connected is True
        assert bridge.torque_active is False
        assert len(sample.position) == 6

        bus.disconnect_on_next_read = True
        bus.fail_connect_count = 3
        with pytest.raises(So101BusError, match="failed to reconnect"):
            bridge.step(now_ns=600)

    # [G11] If stop_background() times out while worker is still alive, keep _bg_thread.
    entered_read = threading.Event()
    release_read = threading.Event()

    class _BlockingMockBus(MockSo101Bus):
        def read_present_positions(self, servo_ids: Any = None) -> dict[int, int]:
            entered_read.set()
            release_read.wait(timeout=60)
            return super().read_present_positions(servo_ids)

    class _BlockingBridge(So101Bridge):
        def stop_background(self, *, timeout_s: float = 60) -> None:
            # Keep stop() responsible for joining the worker.
            super().stop_background(timeout_s=timeout_s)

    blk_bus = _BlockingMockBus()
    blk_topics = InMemoryTopicAdapter()
    blk_bridge = _BlockingBridge(blk_bus, blk_topics, rate_hz=100.0)
    blk_bridge.start()
    try:
        blk_bridge.start_background()
        assert entered_read.wait(timeout=60)
        first_thread = blk_bridge._bg_thread
        assert first_thread is not None

        with pytest.raises(So101Error, match="did not stop"):
            blk_bridge.stop_background(timeout_s=0.02)
        # Handle must NOT have been dropped, and start_background() must not spawn a second worker.
        assert blk_bridge._bg_thread is first_thread
        blk_bridge.start_background()
        assert blk_bridge._bg_thread is first_thread

        release_read.set()
        blk_bridge.stop()
        assert blk_bridge._bg_thread is None
        assert blk_bus.is_connected is False
    finally:
        release_read.set()
        if blk_bridge._bg_thread is not None:
            blk_bridge.stop_background()


def test_teleop_bridge_safety_fault_order_leader_drop_and_command_publishing() -> None:
    """Tests teleop mirroring plus regressions [G7/D4], [G8], and [G13]."""
    leader_bus = MockSo101Bus()
    follower_bus = MockSo101Bus()
    leader_topics = InMemoryTopicAdapter()
    follower_topics = InMemoryTopicAdapter()
    follower = So101Bridge(follower_bus, follower_topics, limit_mode="clamp")

    with So101TeleopBridge(
        leader_bus,
        follower,
        leader_topics=leader_topics,
    ) as teleop:
        assert all(not v for v in leader_bus.torque_states.values())
        assert all(not v for v in follower_bus.torque_states.values())

        # Simulate external fault toggling leader torque ON while leader arm is at 3500.
        leader_bus.set_torque_enabled([1], True)
        leader_bus.set_present_positions({1: 3500})

        leader_sample, follower_sample = teleop.step(now_ns=10_000)
        assert all(not v for v in leader_bus.torque_states.values())
        assert follower.torque_active is True
        pan_cal = follower.calibrations[0]
        assert follower_sample.position[0] == pytest.approx(
            pan_cal.max_step_rad, abs=STS3215_RAD_PER_TICK
        )
        assert leader_sample.position[0] > follower_sample.position[0]

        # [G13] Teleop command published via CerulionTopicAdapter.publish_joint_command().
        assert len(leader_topics.published_states) == 1
        assert len(leader_topics.published_commands) == 1
        assert leader_topics.published_commands[0][0] == DEFAULT_JOINT_COMMANDS_TOPIC

        # [G8] Leader read failure must immediately release follower torque.
        leader_bus.fail_next_reads = 1
        with pytest.raises(So101BusError):
            teleop.step(now_ns=20_000)
        assert follower.torque_active is False
        assert all(not v for v in follower_bus.torque_states.values())

        # Re-energize follower, then inject leader torque-off fault for [G7/D4].
        teleop.step(now_ns=30_000)
        assert follower.torque_active is True
        leader_bus.fail_torque_servo_ids.add(1)
        with pytest.raises(So101TorqueOffError):
            teleop.estop("teleop halt")
        # Follower MUST be estopped and de-energized even though leader failed!
        assert follower.is_estopped is True
        assert follower.torque_active is False
        assert all(not v for v in follower_bus.torque_states.values())
        leader_bus.fail_torque_servo_ids.clear()

    assert leader_bus.is_connected is False
    assert follower_bus.is_connected is False


@dataclass
class _FakeFrame:
    raw_bytes: bytes
    timestamp_ns: int = 0
    typed_view: Any = None
    released: bool = False

    @property
    def raw(self) -> bytes:
        return self.raw_bytes

    def to_bytes(self) -> bytes:
        return self.raw_bytes

    def view(self, schema: Any) -> Any:
        return self.typed_view

    def release(self) -> None:
        self.released = True


class _FakePublisher:
    def __init__(self, topic: str, *, schema: Any = None, schema_hash: int | None = None) -> None:
        self.topic = topic
        self.schema = schema
        self.schema_hash = schema_hash if schema_hash is not None else 0x1122334455667788
        self.published: list[tuple[Any, int | None]] = []

    def publish(self, payload: Any, timestamp_ns: int | None = None) -> None:
        self.published.append((payload, timestamp_ns))


class _FakeSubscriber:
    def __init__(self, topic: str, depth: int = 1, *, schema: Any = None) -> None:
        self.topic = topic
        self.depth = depth
        self.schema = schema
        self.queue: deque[_FakeFrame] = deque()

    def try_receive(self) -> _FakeFrame | None:
        return self.queue.popleft() if self.queue else None


@dataclass
class _FakeSession:
    publishers: dict[str, _FakePublisher] = field(default_factory=dict)
    subscribers: dict[str, _FakeSubscriber] = field(default_factory=dict)

    def publisher(
        self,
        topic: str,
        schema_hash: int | None = None,
        *,
        schema: Any = None,
    ) -> _FakePublisher:
        pub = _FakePublisher(topic, schema=schema, schema_hash=schema_hash)
        self.publishers[topic] = pub
        return pub

    def subscriber(
        self,
        topic: str,
        depth: int = 1,
        *,
        schema: Any = None,
    ) -> _FakeSubscriber:
        sub = _FakeSubscriber(topic, depth=depth, schema=schema)
        self.subscribers[topic] = sub
        return sub


@dataclass
class _FakeBagWriter:
    closed: bool = False
    registered: list[tuple[Any, ...]] = field(default_factory=list)
    messages: list[tuple[str, bytes, int | None, int | None]] = field(default_factory=list)

    def register_topic(self, *args: Any) -> int:
        self.registered.append(args)
        return len(self.registered)

    def write_message(
        self,
        topic: str,
        frame: bytes,
        *,
        log_time_ns: int | None = None,
        publish_time_ns: int | None = None,
    ) -> None:
        self.messages.append((topic, bytes(frame), log_time_ns, publish_time_ns))


def test_native_topic_adapter_raw_wire_frames_and_teleop_recording() -> None:
    """Tests raw NativeTopicAdapter plus regressions [G9/D6] and [G13]."""
    session = _FakeSession()
    bag = _FakeBagWriter()
    adapter = NativeTopicAdapter(session, bag_writer=bag)
    assert adapter.state_topic == DEFAULT_JOINT_STATES_TOPIC
    assert adapter.command_topic == DEFAULT_JOINT_COMMANDS_TOPIC
    assert adapter.is_typed is False
    # Lazily unbound until first use.
    assert adapter.bound_thread_id is None

    bus = MockSo101Bus()
    with So101Bridge(bus, adapter) as bridge:
        # First step binds native handles on this thread.
        bridge.step(now_ns=1_000)
        assert adapter.bound_thread_id == threading.get_ident()
        assert session.publishers[DEFAULT_JOINT_STATES_TOPIC].schema_hash == SO101_JSON_SCHEMA_HASH

        sub = session.subscribers[DEFAULT_JOINT_COMMANDS_TOPIC]
        stale_json = JointCommand(stamp_ns=1_500, name=("shoulder_pan",), position=(0.02,)).to_json().encode()
        latest_json = JointCommand(stamp_ns=2_000, name=("shoulder_pan",), position=(0.10,)).to_json().encode()
        stale = _FakeFrame(stale_json)
        latest = _FakeFrame(latest_json)
        sub.queue.append(stale)
        sub.queue.append(latest)

        bridge.step(now_ns=2_000)
        assert stale.released is True
        assert latest.released is True
        assert bus.positions[1] == bridge.calibrations[0].rad_to_ticks(0.10)

        # [G9/D6] Every message written to BagWriter must be a valid 40-byte wire frame.
        assert len(bag.messages) == 4  # 2 states + 2 polled commands
        state_topic, state_wire, state_log_ns, state_pub_ns = bag.messages[0]
        assert state_topic == DEFAULT_JOINT_STATES_TOPIC
        assert state_log_ns == 1_000 and state_pub_ns == 1_000
        state_payload = _assert_valid_wire_frame(
            state_wire,
            expected_schema_hash=SO101_JSON_SCHEMA_HASH,
            expected_timestamp_ns=1_000,
            expected_sequence=0,
        )
        assert JointStateSample.from_json(state_payload).stamp_ns == 1_000

        cmd_topic, cmd_wire, cmd_log_ns, _ = bag.messages[-1]
        assert cmd_topic == DEFAULT_JOINT_COMMANDS_TOPIC
        assert cmd_log_ns == 2_000
        cmd_payload = _assert_valid_wire_frame(
            cmd_wire,
            expected_schema_hash=SO101_JSON_SCHEMA_HASH,
            expected_timestamp_ns=2_000,
        )
        assert JointCommand.from_json(cmd_payload).position == (0.10,)

        # [G13] publish_joint_command writes wire frame to BagWriter and publishes on Session.
        teleop_cmd = JointCommand(stamp_ns=3_000, name=("gripper",), position=(0.5,))
        adapter.publish_joint_command("/teleop/commands", teleop_cmd)
        assert "/teleop/commands" in session.publishers
        t_topic, t_wire, t_log_ns, _ = bag.messages[-1]
        assert t_topic == "/teleop/commands"
        assert t_log_ns == 3_000
        t_payload = _assert_valid_wire_frame(
            t_wire,
            expected_schema_hash=SO101_JSON_SCHEMA_HASH,
            expected_timestamp_ns=3_000,
            expected_sequence=0,
        )
        assert JointCommand.from_json(t_payload) == teleop_cmd


def test_native_topic_adapter_typed_wire_frames_and_thread_affinity() -> None:
    """Tests typed NativeTopicAdapter plus regressions [G9/D6] and [G10/D5]."""
    typed_hash = 0x1122334455667788

    class _FakeJointStateSchema:
        @staticmethod
        def encode_frame(
            ros_dict: dict[str, Any], *, timestamp_ns: int, sequence: int
        ) -> bytes:
            return build_wire_frame(
                typed_hash,
                f"typed:{ros_dict['name'][0]}".encode(),
                sequence=sequence,
                timestamp_ns=timestamp_ns,
            )

    session = _FakeSession()
    bag = _FakeBagWriter()
    adapter = NativeTopicAdapter(
        session,
        state_topic="/arm/joint_states",
        command_topic="/arm/joint_commands",
        schema=_FakeJointStateSchema,
        bag_writer=bag,
    )
    assert adapter.is_typed is True

    sample = JointStateSample(
        stamp_ns=5_000_000_250,
        frame_id="so101_base",
        name=("shoulder_pan",),
        position=(0.0,),
    )
    adapter.publish_joint_state(sample)
    published_dict, ts = session.publishers["/arm/joint_states"].published[0]
    assert ts == 5_000_000_250
    assert published_dict["header"]["stamp"] == {"sec": 5, "nanosec": 250}
    state_payload = _assert_valid_wire_frame(
        bag.messages[0][1],
        expected_schema_hash=typed_hash,
        expected_timestamp_ns=5_000_000_250,
        expected_sequence=0,
    )
    assert state_payload == b"typed:shoulder_pan"

    typed_view = SimpleNamespace(
        header=SimpleNamespace(
            stamp=SimpleNamespace(sec=5, nanosec=250),
            frame_id="so101_base",
        ),
        name=["shoulder_pan"],
        position=[0.08],
        velocity=[],
        effort=[],
    )
    valid_wire = build_wire_frame(
        typed_hash, b"typed-cmd-body", sequence=7, timestamp_ns=5_000_000_250
    )
    frame = _FakeFrame(raw_bytes=valid_wire, typed_view=typed_view)
    session.subscribers["/arm/joint_commands"].queue.append(frame)

    polled = adapter.poll_joint_command()
    assert frame.released is True
    assert polled == JointCommand(
        stamp_ns=5_000_000_250,
        frame_id="so101_base",
        name=("shoulder_pan",),
        position=(0.08,),
    )
    assert bag.messages[-1] == ("/arm/joint_commands", valid_wire, 5_000_000_250, 5_000_000_250)

    # [G10/D5] Already-bound NativeTopicAdapter must be rejected by start_background().
    with pytest.raises(So101Error, match="already bound"):
        So101Bridge(MockSo101Bus(), adapter).start_background()

    # [G10/D5] Unbound NativeTopicAdapter binds cleanly to the worker thread,
    # rejects cross-thread calls while bound, and releases handles on worker exit.
    published_event = threading.Event()

    class _SignalingSession(_FakeSession):
        def publisher(
            self,
            topic: str,
            schema_hash: int | None = None,
            *,
            schema: Any = None,
        ) -> _FakePublisher:
            class _SignalingPub(_FakePublisher):
                def publish(self, payload: Any, timestamp_ns: int | None = None) -> None:
                    super().publish(payload, timestamp_ns)
                    published_event.set()

            pub = _SignalingPub(topic, schema=schema, schema_hash=schema_hash)
            self.publishers[topic] = pub
            return pub

    bg_session = _SignalingSession()
    bg_adapter = NativeTopicAdapter(bg_session)
    bg_bus = MockSo101Bus()
    with So101Bridge(bg_bus, bg_adapter, rate_hz=100.0) as bg_bridge:
        bg_bridge.start_background()
        assert published_event.wait(timeout=60)
        worker_tid = bg_adapter.bound_thread_id
        assert worker_tid is not None
        assert worker_tid != threading.get_ident()
        with pytest.raises(So101Error, match="bound to thread"):
            bg_adapter.publish_joint_state(sample)
        bg_bridge.stop_background(timeout_s=60)
        assert bg_bridge.background_error is None
        assert bg_adapter.bound_thread_id is None


def test_deterministic_replay_matches_hand_computed_oracle_values() -> None:
    """Tests determinism plus regression [G14] (independently derived oracle ticks)."""
    # Hand-computed oracle for 12-bit STS3215 (4096 ticks/rev, center=2048, max_ticks_per_write=50):
    # shoulder_pan (id=1, max_step_rad=0.15):
    #   step 0: target=0.10 rad -> round(2048 + 0.10 / (2*pi/4096)) = 2048 + 65 = 2113;
    #           slew-limited by MockSo101Bus max_ticks_per_write=50 -> pos=2098 (0.0767 rad)
    #   step 1: target=0.20 rad -> delta=0.1233 <= 0.15 -> goal=round(2048 + 130.38)=2178;
    #           bus slews 2098+50 -> pos=2148 (0.1534 rad)
    #   step 2: target=0.30 rad -> delta=0.1466 <= 0.15 -> goal=round(2048 + 195.57)=2244;
    #           bus slews 2148+50 -> pos=2198 (0.2301 rad)
    # elbow_flex (id=3, max_step_rad=0.15):
    #   step 0: target=-0.05 rad -> goal=round(2048 - 32.59)=2015; |delta|=33 <= 50 -> pos=2015
    #   step 1: target=-0.10 rad -> goal=round(2048 - 65.19)=1983; |delta|=32 <= 50 -> pos=1983
    #   step 2: target=-0.15 rad -> goal=round(2048 - 97.78)=1950; |delta|=33 <= 50 -> pos=1950
    # gripper (id=6, max_step_rad=0.25):
    #   step 0: target=0.20 rad -> goal=round(2048 + 130.38)=2178; bus slews +50 -> pos=2098
    #   step 1: target=0.40 rad -> current=0.0767, delta=0.3233 > 0.25 -> clamped=0.3267 -> goal=2261;
    #           bus slews 2098+50 -> pos=2148
    #   step 2: target=0.60 rad -> current=0.1534, delta=0.4466 > 0.25 -> clamped=0.4034 -> goal=2311;
    #           bus slews 2148+50 -> pos=2198
    expected_final_ticks = {
        1: 2198,
        2: 2048,
        3: 1950,
        4: 2048,
        5: 2048,
        6: 2198,
    }

    def _run_once() -> tuple[list[str], dict[int, int]]:
        bus = MockSo101Bus(max_ticks_per_write=50)
        topics = InMemoryTopicAdapter()
        with So101Bridge(bus, topics, command_timeout_s=0.1) as bridge:
            for i in range(5):
                ts = (i + 1) * 20_000_000
                if i < 3:
                    topics.push_command(
                        JointCommand(
                            stamp_ns=ts,
                            name=("shoulder_pan", "elbow_flex", "gripper"),
                            position=(0.1 * (i + 1), -0.05 * (i + 1), 0.2 * (i + 1)),
                        )
                    )
                bridge.step(now_ns=ts)
            bridge.step(now_ns=400_000_000)
        return [s.to_json() for s in topics.published_states], bus.positions

    run_a = _run_once()
    run_b = _run_once()
    assert run_a == run_b
    assert run_a[1] == expected_final_ticks
    last_sample = JointStateSample.from_json(run_a[0][-1])
    assert last_sample.position[0] == pytest.approx(
        (2198 - 2048) * STS3215_RAD_PER_TICK
    )
    assert last_sample.position[2] == pytest.approx(
        (1950 - 2048) * STS3215_RAD_PER_TICK
    )
    assert last_sample.position[5] == pytest.approx(
        (2198 - 2048) * STS3215_RAD_PER_TICK
    )


def test_teleop_step_applies_command_once_even_on_shared_loopback_adapters() -> None:
    """Regression [4991398247]: teleop command must execute ONCE per step, not twice."""

    class _LoopbackInMemoryAdapter(InMemoryTopicAdapter):
        def publish_joint_command(self, topic: str, command: JointCommand) -> None:
            super().publish_joint_command(topic, command)
            # Simulate real pub/sub loopback where publishing also enqueues for subscriber.
            self.push_command(command)

    # (a) Shared loopback InMemoryTopicAdapter.
    leader_bus_a = MockSo101Bus()
    follower_bus_a = MockSo101Bus()
    shared_mem = _LoopbackInMemoryAdapter()
    follower_a = So101Bridge(follower_bus_a, shared_mem, limit_mode="clamp")
    with So101TeleopBridge(leader_bus_a, follower_a) as teleop_a:
        leader_bus_a.set_present_positions({1: 3500})
        _, follower_sample_a = teleop_a.step(now_ns=1_000)
        pan_cal = follower_a.calibrations[0]
        # Must move by ONLY ONE max_step_rad (0.15 rad), NOT two (0.30 rad).
        assert follower_sample_a.position[0] == pytest.approx(
            pan_cal.max_step_rad, abs=STS3215_RAD_PER_TICK
        )
        assert len(shared_mem.published_commands) == 1

    # (b) Shared loopback NativeTopicAdapter on a FakeSession delivering pub -> sub.
    class _LoopbackSession(_FakeSession):
        def publisher(
            self,
            topic: str,
            schema_hash: int | None = None,
            *,
            schema: Any = None,
        ) -> _FakePublisher:
            session_ref = self

            class _LoopbackPub(_FakePublisher):
                def publish(self, payload: Any, timestamp_ns: int | None = None) -> None:
                    super().publish(payload, timestamp_ns)
                    sub = session_ref.subscribers.get(self.topic)
                    if sub is not None and isinstance(payload, bytes):
                        sub.queue.append(_FakeFrame(payload, timestamp_ns=timestamp_ns or 0))

            pub = _LoopbackPub(topic, schema=schema, schema_hash=schema_hash)
            self.publishers[topic] = pub
            return pub

    leader_bus_b = MockSo101Bus()
    follower_bus_b = MockSo101Bus()
    loop_session = _LoopbackSession()
    loop_bag = _FakeBagWriter()
    native_adapter = NativeTopicAdapter(loop_session, bag_writer=loop_bag)
    follower_b = So101Bridge(follower_bus_b, native_adapter, limit_mode="clamp")
    with So101TeleopBridge(leader_bus_b, follower_b) as teleop_b:
        leader_bus_b.set_present_positions({1: 3500})
        _, follower_sample_b = teleop_b.step(now_ns=2_000)
        pan_cal = follower_b.calibrations[0]
        assert follower_sample_b.position[0] == pytest.approx(
            pan_cal.max_step_rad, abs=STS3215_RAD_PER_TICK
        )
        cmd_bag_msgs = [m for m in loop_bag.messages if m[0] == DEFAULT_JOINT_COMMANDS_TOPIC]
        assert len(cmd_bag_msgs) == 1


def test_bag_writer_thread_affinity_rejects_precreated_and_supports_factory() -> None:
    """Regression [4991398252]: BagWriter is thread-bound; factory creates/finalizes on worker."""
    session = _FakeSession()
    main_bag = _FakeBagWriter()

    with pytest.raises(ValueError, match="mutually exclusive"):
        NativeTopicAdapter(session, bag_writer=main_bag, bag_writer_factory=lambda: _FakeBagWriter())

    # (a) Unbound adapter holding a main-thread BagWriter must be rejected by start_background().
    precreated_adapter = NativeTopicAdapter(session, bag_writer=main_bag)
    assert precreated_adapter.bound_thread_id is None
    assert precreated_adapter.bag_writer_thread_id == threading.get_ident()
    with pytest.raises(So101Error, match="bag_writer_factory"):
        So101Bridge(MockSo101Bus(), precreated_adapter).start_background()

    # (b) bag_writer_factory creates, writes, and finalizes BagWriter on the worker thread.
    created_tids: list[int] = []
    finalized_tids: list[int] = []
    worker_bags: list[_FakeBagWriter] = []
    two_recorded = threading.Event()

    class _ThreadCheckedBagWriter(_FakeBagWriter):
        def __init__(self) -> None:
            super().__init__()
            self.owner_tid = threading.get_ident()
            created_tids.append(self.owner_tid)

        def write_message(
            self,
            topic: str,
            frame: bytes,
            *,
            log_time_ns: int | None = None,
            publish_time_ns: int | None = None,
        ) -> None:
            assert threading.get_ident() == self.owner_tid
            super().write_message(
                topic, frame, log_time_ns=log_time_ns, publish_time_ns=publish_time_ns
            )
            if len(self.messages) >= 2:
                two_recorded.set()

        def finalize(self) -> None:
            assert threading.get_ident() == self.owner_tid
            self.closed = True
            finalized_tids.append(threading.get_ident())

    def _make_bag() -> _ThreadCheckedBagWriter:
        w = _ThreadCheckedBagWriter()
        worker_bags.append(w)
        return w

    bg_adapter = NativeTopicAdapter(_FakeSession(), bag_writer_factory=_make_bag)
    assert bg_adapter.bag_writer_thread_id is None
    bg_bus = MockSo101Bus()
    with So101Bridge(bg_bus, bg_adapter, rate_hz=100.0) as bg_bridge:
        bg_bridge.start_background()
        assert two_recorded.wait(timeout=60)
        bg_bridge.stop_background(timeout_s=60)
        assert bg_bridge.background_error is None

    assert len(created_tids) == 1
    assert created_tids[0] != threading.get_ident()
    assert finalized_tids == [created_tids[0]]
    assert bg_adapter.bound_thread_id is None
    assert bg_adapter.bag_writer_thread_id is None
    assert worker_bags[0].closed is True
    assert len(worker_bags[0].messages) >= 2


def test_background_accepts_native_bag_writer_created_on_main_thread(tmp_path: Path) -> None:
    """A native BagWriter is sendable, so a pre-created one may record on the worker thread."""
    path = tmp_path / "precreated.mcap"
    writer = cerulion.create_bag(path)
    assert type(writer).__module__ == "cerulion._bag"
    adapter = NativeTopicAdapter(_FakeSession(), bag_writer=writer)
    assert adapter.bag_writer_thread_id == threading.get_ident()
    with So101Bridge(MockSo101Bus(), adapter, rate_hz=100.0) as bridge:
        bridge.start_background()
        threading.Event().wait(0.3)
        bridge.stop_background()
        assert bridge.background_error is None
    writer.finalize()
    with cerulion.open_bag(path) as bag:
        counts = {topic.name: topic.count for topic in bag.topics()}
    assert counts.get(DEFAULT_JOINT_STATES_TOPIC, 0) >= 1


def test_background_accepts_native_bag_writer_with_preregistered_bridge_topic(
    tmp_path: Path,
) -> None:
    """A pre-created native BagWriter with the bridge topic already registered records cleanly."""
    path = tmp_path / "preregistered.mcap"
    writer = cerulion.create_bag(
        path, [(DEFAULT_JOINT_STATES_TOPIC, "sensor_msgs/JointState", SO101_JSON_SCHEMA_HASH, 0)]
    )
    adapter = NativeTopicAdapter(_FakeSession(), bag_writer=writer)
    with So101Bridge(MockSo101Bus(), adapter, rate_hz=100.0) as bridge:
        bridge.start_background()
        threading.Event().wait(0.3)
        bridge.stop_background()
        assert bridge.background_error is None
    writer.finalize()
    with cerulion.open_bag(path) as bag:
        counts = {topic.name: topic.count for topic in bag.topics()}
    assert counts.get(DEFAULT_JOINT_STATES_TOPIC, 0) >= 1


def test_background_refuses_a_preregistered_bridge_topic_with_another_schema(
    tmp_path: Path,
) -> None:
    """A bridge topic pre-registered under another schema name is not reused."""
    path = tmp_path / "preregistered-other-schema.mcap"
    writer = cerulion.create_bag(
        path, [(DEFAULT_JOINT_STATES_TOPIC, "example/Other", SO101_JSON_SCHEMA_HASH, 0)]
    )
    adapter = NativeTopicAdapter(_FakeSession(), bag_writer=writer)
    with So101Bridge(MockSo101Bus(), adapter, rate_hz=100.0) as bridge:
        bridge.start_background()
        threading.Event().wait(0.3)
        bridge.stop_background()
        assert bridge.background_error is not None
        assert "duplicate topic" in str(bridge.background_error)
    writer.finalize()
    with cerulion.open_bag(path) as bag:
        counts = {topic.name: topic.count for topic in bag.topics()}
    assert counts.get(DEFAULT_JOINT_STATES_TOPIC, 0) == 0


def test_background_refuses_a_preregistered_bridge_topic_with_another_wire_size(
    tmp_path: Path,
) -> None:
    """A bridge topic pre-registered with another wire_fixed_size is not reused."""
    path = tmp_path / "preregistered-other-wire-size.mcap"
    writer = cerulion.create_bag(
        path, [(DEFAULT_JOINT_STATES_TOPIC, "sensor_msgs/JointState", SO101_JSON_SCHEMA_HASH, 1)]
    )
    adapter = NativeTopicAdapter(_FakeSession(), bag_writer=writer)
    with So101Bridge(MockSo101Bus(), adapter, rate_hz=100.0) as bridge:
        bridge.start_background()
        threading.Event().wait(0.3)
        bridge.stop_background()
        assert bridge.background_error is not None
        assert "duplicate topic" in str(bridge.background_error)
    writer.finalize()
    with cerulion.open_bag(path) as bag:
        counts = {topic.name: topic.count for topic in bag.topics()}
    assert counts.get(DEFAULT_JOINT_STATES_TOPIC, 0) == 0


def test_native_topic_adapter_uses_real_cerulion_message_schema_attributes(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Regression [4991365915]: typed mode uses __cerulion_schemas__/__cerulion_schema__."""
    expected_hash = 0xAABBCCDDEEFF0011
    fake_schemas = object()
    recorded_calls: list[tuple[Any, ...]] = []

    def _fake_encode_message(
        schemas: Any,
        name: str,
        values: dict[str, Any],
        timestamp_ns: int,
        sequence: int = 0,
    ) -> bytearray:
        recorded_calls.append((schemas, name, values, timestamp_ns, sequence))
        return bytearray(
            build_wire_frame(
                expected_hash,
                b"\x01\x02\x03\x04typed-binary-body",
                sequence=sequence,
                timestamp_ns=timestamp_ns,
                offset_table_offset=40,
                offset_table_count=4,
            )
        )

    fake_typed_mod = SimpleNamespace(_encode_message=_fake_encode_message)
    monkeypatch.setitem(sys.modules, "cerulion._typed", fake_typed_mod)

    class _RealLikeJointState:
        __cerulion_schemas__ = fake_schemas
        __cerulion_schema__ = "sensor_msgs/JointState"
        __cerulion_schema_hash__ = expected_hash

    session = _FakeSession()
    bag = _FakeBagWriter()
    adapter = NativeTopicAdapter(session, schema=_RealLikeJointState, bag_writer=bag)
    sample = JointStateSample(
        stamp_ns=9_000_000_042,
        frame_id="so101_base",
        name=("shoulder_pan",),
        position=(0.12,),
    )
    adapter.publish_joint_state(sample)

    assert len(recorded_calls) == 1
    assert recorded_calls[0][0] is fake_schemas
    assert recorded_calls[0][1] == "sensor_msgs/JointState"
    assert recorded_calls[0][3] == 9_000_000_042
    assert recorded_calls[0][4] == 0

    raw_wire = bag.messages[0][1]
    schema_hash, total_size, off_tbl, off_cnt, seq, ts_ns, step_tag = struct.unpack_from(
        "<QIIIIQQ", raw_wire
    )
    assert schema_hash == expected_hash
    assert total_size == len(raw_wire)
    assert off_tbl == 40
    assert off_cnt == 4
    assert seq == 0
    assert ts_ns == 9_000_000_042
    assert step_tag == 0
    assert raw_wire[SO101_WIRE_HEADER_SIZE:] == b"\x01\x02\x03\x04typed-binary-body"

    # A typed schema without Cerulion wire encoding must fail loudly rather than writing JSON.
    class _UnencodableSchema:
        pass

    bad_adapter = NativeTopicAdapter(_FakeSession(), schema=_UnencodableSchema, bag_writer=_FakeBagWriter())
    with pytest.raises(So101Error, match="wire-frame encoding"):
        bad_adapter.publish_joint_state(sample)


def test_poll_decode_error_still_enforces_watchdog_torque_release() -> None:
    """Regression [so101.py:1910]: poll/decode errors must not bypass the torque watchdog."""

    class _FailingPollAdapter(InMemoryTopicAdapter):
        def __init__(self) -> None:
            super().__init__()
            self.fail_poll = False

        def poll_joint_command(self) -> JointCommand | None:
            if self.fail_poll:
                raise ValueError("malformed command payload")
            return super().poll_joint_command()

    bus = MockSo101Bus()
    topics = _FailingPollAdapter()
    with So101Bridge(bus, topics, command_timeout_s=0.2) as bridge:
        topics.push_command(
            JointCommand(stamp_ns=1_000_000_000, name=("shoulder_pan",), position=(0.05,))
        )
        bridge.step(now_ns=1_000_000_000)
        assert bridge.torque_active is True
        assert bus.torque_states[1] is True

        # Within watchdog window: poll error propagates and torque stays active.
        topics.fail_poll = True
        with pytest.raises(ValueError, match="malformed command payload"):
            bridge.step(now_ns=1_100_000_000)
        assert bridge.torque_active is True

        # Past command_timeout_s: poll error still propagates AND torque is released verified.
        with pytest.raises(ValueError, match="malformed command payload"):
            bridge.step(now_ns=1_250_000_000)
        assert bridge.torque_active is False
        assert all(not v for v in bus.torque_states.values())


def test_background_worker_releases_native_handles_on_owning_thread() -> None:
    """Regression [so101.py:1975]: worker drops thread-bound native handles before exit."""
    created_tids: dict[str, int] = {}
    dropped_tids: dict[str, int] = {}
    published_once = threading.Event()

    class _TrackedHandle:
        def __init__(self, kind: str) -> None:
            self._kind = kind
            created_tids[kind] = threading.get_ident()

        def __del__(self) -> None:
            dropped_tids[self._kind] = threading.get_ident()

    class _TrackedPub(_TrackedHandle):
        def __init__(self) -> None:
            super().__init__("pub")
            self.schema_hash = SO101_JSON_SCHEMA_HASH

        def publish(self, payload: Any, timestamp_ns: int | None = None) -> None:
            published_once.set()

    class _TrackedSub(_TrackedHandle):
        def __init__(self) -> None:
            super().__init__("sub")

        def try_receive(self) -> Any:
            return None

    class _NonRetainingSession:
        """Does not keep strong refs so refcount hits 0 when adapter releases handles."""

        def publisher(
            self,
            topic: str,
            schema_hash: int | None = None,
            *,
            schema: Any = None,
        ) -> _TrackedPub:
            return _TrackedPub()

        def subscriber(
            self,
            topic: str,
            depth: int = 1,
            *,
            schema: Any = None,
        ) -> _TrackedSub:
            return _TrackedSub()

    adapter = NativeTopicAdapter(_NonRetainingSession())
    bus = MockSo101Bus()
    with So101Bridge(bus, adapter, rate_hz=100.0) as bridge:
        bridge.start_background()
        assert published_once.wait(timeout=60)
        # Calling release_native_handles() from the wrong thread must refuse (return False).
        assert adapter.release_native_handles() is False
        bridge.stop_background(timeout_s=60)
        assert bridge.background_error is None

    main_tid = threading.get_ident()
    assert set(created_tids) == {"pub", "sub"}
    assert set(dropped_tids) == {"pub", "sub"}
    assert created_tids["pub"] != main_tid
    assert dropped_tids["pub"] == created_tids["pub"]
    assert dropped_tids["sub"] == created_tids["sub"]
    assert adapter.bound_thread_id is None
    assert adapter._state_pub is None
    assert adapter._cmd_sub is None
    assert adapter._cmd_pubs == {}


def test_background_restart_registers_topics_on_new_factory_bag_writer() -> None:
    """Regression [so101.py:1508]: restarting background loop registers topics on new BagWriter."""
    writers: list[Any] = []
    recorded_events: list[threading.Event] = [threading.Event(), threading.Event()]

    class _StrictBagWriter:
        def __init__(self, idx: int) -> None:
            self.idx = idx
            self.registered_topics: set[str] = set()
            self.messages: list[tuple[str, bytes]] = []
            self.closed = False

        def register_topic(self, topic: str, *args: Any) -> int:
            if topic in self.registered_topics:
                raise RuntimeError(f"topic {topic!r} already registered")
            self.registered_topics.add(topic)
            return len(self.registered_topics)

        def write_message(
            self,
            topic: str,
            frame: bytes,
            *,
            log_time_ns: int | None = None,
            publish_time_ns: int | None = None,
        ) -> None:
            if topic not in self.registered_topics:
                raise RuntimeError(f"unregistered topic {topic!r}")
            self.messages.append((topic, bytes(frame)))
            recorded_events[self.idx].set()

        def finalize(self) -> None:
            self.closed = True

    def _factory() -> _StrictBagWriter:
        w = _StrictBagWriter(len(writers))
        writers.append(w)
        return w

    adapter = NativeTopicAdapter(_FakeSession(), bag_writer_factory=_factory)
    bus = MockSo101Bus()
    with So101Bridge(bus, adapter, rate_hz=100.0) as bridge:
        # First background run.
        bridge.start_background()
        assert recorded_events[0].wait(timeout=60)
        bridge.stop_background(timeout_s=60)
        assert bridge.background_error is None
        assert len(writers) == 1
        assert writers[0].closed is True

        # Second background run: factory creates a new writer whose topics must be registered.
        bridge.start_background()
        assert recorded_events[1].wait(timeout=60)
        bridge.stop_background(timeout_s=60)
        assert bridge.background_error is None
        assert len(writers) == 2
        assert DEFAULT_JOINT_STATES_TOPIC in writers[1].registered_topics
        assert DEFAULT_JOINT_COMMANDS_TOPIC in writers[1].registered_topics
        assert len(writers[1].messages) >= 1
        assert writers[1].closed is True


def test_sync_stop_and_partial_bind_failure_release_native_handles_on_owning_thread() -> None:
    """Regression [so101.py:2000]: sync close and mid-bind errors both drop handles on owning thread."""
    created_tids: list[int] = []
    dropped_tids: list[int] = []

    class _TrackedPub:
        def __init__(self) -> None:
            self.schema_hash = SO101_JSON_SCHEMA_HASH
            created_tids.append(threading.get_ident())

        def publish(self, payload: Any, timestamp_ns: int | None = None) -> None:
            return None

        def __del__(self) -> None:
            dropped_tids.append(threading.get_ident())

    class _TrackedSub:
        def __init__(self) -> None:
            created_tids.append(threading.get_ident())

        def try_receive(self) -> Any:
            return None

        def __del__(self) -> None:
            dropped_tids.append(threading.get_ident())

    class _SyncSession:
        def publisher(self, topic: str, schema_hash: int | None = None, *, schema: Any = None) -> _TrackedPub:
            return _TrackedPub()

        def subscriber(self, topic: str, depth: int = 1, *, schema: Any = None) -> _TrackedSub:
            return _TrackedSub()

    # (a) Synchronous caller-thread bridge releases handles on stop().
    main_tid = threading.get_ident()
    sync_adapter = NativeTopicAdapter(_SyncSession())
    with So101Bridge(MockSo101Bus(), sync_adapter) as bridge:
        bridge.step(now_ns=1_000)
        assert sync_adapter.bound_thread_id == main_tid
    assert sync_adapter.bound_thread_id is None
    assert sync_adapter._state_pub is None
    assert sync_adapter._cmd_sub is None
    assert dropped_tids == [main_tid, main_tid]

    # (b) Mid-bind failure (publisher created, subscriber raises) cleans up publisher on worker thread.
    created_tids.clear()
    dropped_tids.clear()
    failed_event = threading.Event()

    class _FailSubSession:
        def publisher(self, topic: str, schema_hash: int | None = None, *, schema: Any = None) -> _TrackedPub:
            return _TrackedPub()

        def subscriber(self, topic: str, depth: int = 1, *, schema: Any = None) -> Any:
            failed_event.set()
            raise RuntimeError("subscriber creation failed")

    fail_adapter = NativeTopicAdapter(_FailSubSession())
    with So101Bridge(MockSo101Bus(), fail_adapter, rate_hz=100.0) as fail_bridge:
        fail_bridge.start_background()
        assert failed_event.wait(timeout=60)
        fail_bridge.stop_background(timeout_s=60)
        assert isinstance(fail_bridge.background_error, RuntimeError)
    assert len(created_tids) == 1
    assert created_tids[0] != main_tid
    assert dropped_tids == [created_tids[0]]
    assert fail_adapter._state_pub is None
    assert fail_adapter.bound_thread_id is None


def test_state_read_and_publish_errors_still_enforce_watchdog_torque_release() -> None:
    """State-read (So101ProtocolError, So101BusError) and publish/recording failures enforce watchdog."""

    class _FaultingReadBus(MockSo101Bus):
        def __init__(self) -> None:
            super().__init__()
            self.read_error: Exception | None = None

        def read_present_positions(self, servo_ids: Any = None) -> dict[int, int]:
            if self.read_error is not None:
                raise self.read_error
            return super().read_present_positions(servo_ids)

    class _FaultingPublishAdapter(InMemoryTopicAdapter):
        def __init__(self) -> None:
            super().__init__()
            self.publish_error: Exception | None = None

        def publish_joint_state(self, sample: JointStateSample) -> None:
            if self.publish_error is not None:
                raise self.publish_error
            super().publish_joint_state(sample)

    # (a) Repeated So101ProtocolError on state read: stays energized before timeout, releases at timeout.
    bus_a = _FaultingReadBus()
    topics_a = _FaultingPublishAdapter()
    with So101Bridge(bus_a, topics_a, command_timeout_s=0.2) as bridge_a:
        topics_a.push_command(
            JointCommand(stamp_ns=1_000_000_000, name=("shoulder_pan",), position=(0.05,))
        )
        bridge_a.step(now_ns=1_000_000_000)
        assert bridge_a.torque_active is True

        bus_a.read_error = So101ProtocolError("bad checksum on servo 1")
        with pytest.raises(So101ProtocolError, match="bad checksum"):
            bridge_a.step(now_ns=1_100_000_000)
        assert bridge_a.torque_active is True

        with pytest.raises(So101ProtocolError, match="bad checksum"):
            bridge_a.step(now_ns=1_200_000_000)
        assert bridge_a.torque_active is False
        assert all(not v for v in bus_a.torque_states.values())

    # (b) Repeated So101BusError on state read with auto_reconnect=False: releases at timeout.
    bus_b = _FaultingReadBus()
    topics_b = _FaultingPublishAdapter()
    with So101Bridge(bus_b, topics_b, command_timeout_s=0.2, auto_reconnect=False) as bridge_b:
        topics_b.push_command(
            JointCommand(stamp_ns=2_000_000_000, name=("shoulder_pan",), position=(0.05,))
        )
        bridge_b.step(now_ns=2_000_000_000)
        assert bridge_b.torque_active is True

        bus_b.read_error = So101BusError("transient bus read error")
        with pytest.raises(So101BusError):
            bridge_b.step(now_ns=2_150_000_000)
        assert bridge_b.torque_active is True

        with pytest.raises(So101BusError):
            bridge_b.step(now_ns=2_250_000_000)
        assert bridge_b.torque_active is False
        assert all(not v for v in bus_b.torque_states.values())

    # (c) Repeated publish/recording failure: stays energized before timeout, releases at timeout.
    bus_c = _FaultingReadBus()
    topics_c = _FaultingPublishAdapter()
    with So101Bridge(bus_c, topics_c, command_timeout_s=0.2) as bridge_c:
        topics_c.push_command(
            JointCommand(stamp_ns=3_000_000_000, name=("shoulder_pan",), position=(0.05,))
        )
        bridge_c.step(now_ns=3_000_000_000)
        assert bridge_c.torque_active is True

        topics_c.publish_error = RuntimeError("bag write disk full")
        with pytest.raises(RuntimeError, match="bag write disk full"):
            bridge_c.step(now_ns=3_100_000_000)
        assert bridge_c.torque_active is True

        with pytest.raises(RuntimeError, match="bag write disk full"):
            bridge_c.step(now_ns=3_200_000_000)
        assert bridge_c.torque_active is False
        assert all(not v for v in bus_c.torque_states.values())


def test_teleop_leader_torque_off_error_and_generic_fault_release_follower_torque() -> None:
    """Leader So101TorqueOffError and generic read/publish faults immediately release follower torque."""
    # (a) Leader torque unexpectedly turns ON and refuses to turn OFF (So101TorqueOffError).
    leader_bus = MockSo101Bus()
    follower_bus = MockSo101Bus()
    follower = So101Bridge(follower_bus, InMemoryTopicAdapter(), limit_mode="clamp")
    with So101TeleopBridge(leader_bus, follower, leader_topics=InMemoryTopicAdapter()) as teleop:
        leader_bus.set_present_positions({1: 2200})
        teleop.step(now_ns=1_000_000_000)
        assert follower.torque_active is True
        assert follower_bus.torque_states[1] is True

        # Engage leader torque and make servo 1 permanently stuck ON.
        leader_bus.set_torque_enabled([1], True)
        leader_bus.sticky_torque_off_remaining[1] = -1
        with pytest.raises(So101TorqueOffError):
            teleop.step(now_ns=1_020_000_000)
        assert follower.torque_active is False
        assert all(not v for v in follower_bus.torque_states.values())
        leader_bus.sticky_torque_off_remaining[1] = 0

    # (b) Generic unexpected exception during leader read also releases follower torque immediately.
    class _RuntimeErrorLeaderBus(MockSo101Bus):
        def __init__(self) -> None:
            super().__init__()
            self.boom = False

        def read_present_positions(self, servo_ids: Any = None) -> dict[int, int]:
            if self.boom:
                raise RuntimeError("unexpected serial driver crash")
            return super().read_present_positions(servo_ids)

    leader_bus_b = _RuntimeErrorLeaderBus()
    follower_bus_b = MockSo101Bus()
    follower_b = So101Bridge(follower_bus_b, InMemoryTopicAdapter(), limit_mode="clamp")
    with So101TeleopBridge(leader_bus_b, follower_b, leader_topics=InMemoryTopicAdapter()) as teleop_b:
        leader_bus_b.set_present_positions({1: 2200})
        teleop_b.step(now_ns=2_000_000_000)
        assert follower_b.torque_active is True

        leader_bus_b.boom = True
        with pytest.raises(RuntimeError, match="unexpected serial driver crash"):
            teleop_b.step(now_ns=2_020_000_000)
        assert follower_b.torque_active is False
        assert all(not v for v in follower_bus_b.torque_states.values())
        leader_bus_b.boom = False


def test_watchdog_torque_off_failure_surfaces_with_original_error_chained() -> None:
    """Failed verified torque-off on step error surfaces So101TorqueOffError from original error."""

    class _FailingPollAdapter(InMemoryTopicAdapter):
        def __init__(self) -> None:
            super().__init__()
            self.fail_poll = False

        def poll_joint_command(self) -> JointCommand | None:
            if self.fail_poll:
                raise ValueError("malformed command JSON")
            return super().poll_joint_command()

    # (a) Rejected command (So101SafetyError) past timeout + stuck servo -> So101TorqueOffError
    #     with original So101SafetyError attached as __cause__.
    bus_a = MockSo101Bus()
    topics_a = _FailingPollAdapter()
    with So101Bridge(bus_a, topics_a, limit_mode="reject", command_timeout_s=0.2) as bridge_a:
        topics_a.push_command(
            JointCommand(stamp_ns=1_000_000_000, name=("shoulder_pan",), position=(0.05,))
        )
        bridge_a.step(now_ns=1_000_000_000)
        assert bridge_a.torque_active is True

        bus_a.sticky_torque_off_remaining[1] = -1
        topics_a.push_command(
            JointCommand(stamp_ns=1_250_000_000, name=("shoulder_pan",), position=(9.9,))
        )
        with pytest.raises(So101TorqueOffError) as exc_info_a:
            bridge_a.step(now_ns=1_250_000_000)
        assert exc_info_a.value.failed_servo_ids == (1,)
        assert isinstance(exc_info_a.value.__cause__, So101SafetyError)
        assert "outside" in str(exc_info_a.value.__cause__)
        bus_a.sticky_torque_off_remaining[1] = 0

    # (b) Malformed polled command past timeout + stuck servo -> So101TorqueOffError
    #     with original ValueError attached as __cause__; when torque-off succeeds,
    #     original ValueError propagates.
    bus_b = MockSo101Bus()
    topics_b = _FailingPollAdapter()
    with So101Bridge(bus_b, topics_b, command_timeout_s=0.2) as bridge_b:
        topics_b.push_command(
            JointCommand(stamp_ns=2_000_000_000, name=("shoulder_pan",), position=(0.05,))
        )
        bridge_b.step(now_ns=2_000_000_000)

        bus_b.sticky_torque_off_remaining[1] = -1
        topics_b.fail_poll = True
        with pytest.raises(So101TorqueOffError) as exc_info_b:
            bridge_b.step(now_ns=2_250_000_000)
        assert exc_info_b.value.failed_servo_ids == (1,)
        assert isinstance(exc_info_b.value.__cause__, ValueError)
        assert "malformed command JSON" in str(exc_info_b.value.__cause__)

        # Once the servo can release, the original ValueError propagates and torque is OFF.
        bus_b.sticky_torque_off_remaining[1] = 0
        with pytest.raises(ValueError, match="malformed command JSON"):
            bridge_b.step(now_ns=2_300_000_000)
        assert bridge_b.torque_active is False
        assert all(not v for v in bus_b.torque_states.values())


def test_teleop_follower_torque_off_failure_surfaces_with_leader_error_chained() -> None:
    """When leader faults and follower torque-off fails, So101TorqueOffError chains leader error."""
    leader_bus = MockSo101Bus()
    follower_bus = MockSo101Bus()
    follower = So101Bridge(follower_bus, InMemoryTopicAdapter(), limit_mode="clamp")
    with So101TeleopBridge(leader_bus, follower, leader_topics=InMemoryTopicAdapter()) as teleop:
        leader_bus.set_present_positions({1: 2200})
        teleop.step(now_ns=1_000_000_000)
        assert follower.torque_active is True

        leader_bus.fail_next_reads = 1
        follower_bus.sticky_torque_off_remaining[1] = -1
        with pytest.raises(So101TorqueOffError) as exc_info:
            teleop.step(now_ns=1_020_000_000)
        assert exc_info.value.failed_servo_ids == (1,)
        assert isinstance(exc_info.value.__cause__, So101BusError)
        assert "injected read failure" in str(exc_info.value.__cause__)
        follower_bus.sticky_torque_off_remaining[1] = 0
