"""Unit and integration tests for the pure-Python ``cerulion.so101`` SO-101 bridge."""

from __future__ import annotations

import math
import os
import struct
import subprocess
import sys
import time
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
    decode_sts3215_packet,
    decode_sts3215_signed,
    default_so101_calibrations,
    encode_sts3215_packet,
    rad_to_ticks,
    sts3215_checksum,
    ticks_to_rad,
)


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
    # Hand-computed PING packet for servo 1: FF FF 01 02 01 FB
    ping = encode_sts3215_packet(1, STS3215_INST_PING)
    assert ping == bytes((0xFF, 0xFF, 0x01, 0x02, 0x01, 0xFB))
    assert sts3215_checksum(bytes((0x01, 0x02, 0x01))) == 0xFB

    # Hand-computed status packet from servo 3 returning 2 bytes [0x00, 0x08] (tick 2048).
    body = bytes((0x03, 0x04, 0x00, 0x00, 0x08))
    frame = b"\xff\xff" + body + bytes((sts3215_checksum(body),))
    decoded = decode_sts3215_packet(frame)
    assert decoded == Sts3215Packet(servo_id=3, error=0, params=b"\x00\x08")

    # Corrupted checksum must be rejected.
    bad_crc = frame[:-1] + bytes((frame[-1] ^ 0xFF,))
    with pytest.raises(So101ProtocolError, match="checksum mismatch"):
        decode_sts3215_packet(bad_crc)

    # Bad header and truncated frames must be rejected.
    with pytest.raises(So101ProtocolError, match="header"):
        decode_sts3215_packet(b"\x00\xff\x01\x02\x00\xfc")
    with pytest.raises(So101ProtocolError, match="too short"):
        decode_sts3215_packet(b"\xff\xff\x01")
    with pytest.raises(So101ProtocolError, match="length mismatch"):
        decode_sts3215_packet(frame + b"\x00")

    # Sign-magnitude decoding for Feetech speed (bit 15) and load (bit 10).
    assert decode_sts3215_signed(250, sign_bit=15) == 250
    assert decode_sts3215_signed((1 << 15) | 250, sign_bit=15) == -250
    assert decode_sts3215_signed(500, sign_bit=10) == 500
    assert decode_sts3215_signed((1 << 10) | 500, sign_bit=10) == -500


class _FakeSerialPort:
    """In-memory Feetech STS3215 responder for testing ``FeetechSerialBus``."""

    def __init__(self) -> None:
        self.is_open = True
        self.closed = False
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
        # Note: in instruction packets, pkt.error holds the instruction byte.
        inst = pkt.error
        reg_mem = self.registers[pkt.servo_id]
        if inst == STS3215_INST_READ:
            addr, length = pkt.params[0], pkt.params[1]
            reply_params = bytes(reg_mem[addr : addr + length])
            reply = encode_sts3215_packet(pkt.servo_id, 0x00, reply_params)
            self._rx.extend(reply)
        elif inst == STS3215_INST_WRITE:
            addr = pkt.params[0]
            payload = pkt.params[1:]
            reg_mem[addr : addr + len(payload)] = payload
            if addr == STS3215_REG_GOAL_POSITION and len(payload) == 2:
                reg_mem[STS3215_REG_PRESENT_POSITION : STS3215_REG_PRESENT_POSITION + 2] = payload
            reply = encode_sts3215_packet(pkt.servo_id, 0x00, b"")
            self._rx.extend(reply)
        return len(data)

    def read(self, size: int) -> bytes:
        chunk = bytes(self._rx[:size])
        del self._rx[:size]
        return chunk

    def close(self) -> None:
        self.is_open = False
        self.closed = True


def test_feetech_serial_bus_framing_and_port_release() -> None:
    fake_port = _FakeSerialPort()
    bus = FeetechSerialBus(
        "/dev/tty.fake-so101",
        serial_factory=lambda port, baud, timeout: fake_port,
    )
    assert bus.is_connected is False
    bus.connect()
    assert bus.is_connected is True

    assert bus.read_present_positions([1, 2]) == {1: 2048, 2: 2048}
    vels = bus.read_present_velocities([1])
    assert vels[1] == pytest.approx(-128 * STS3215_RAD_PER_TICK)
    loads = bus.read_present_loads([1])
    assert loads[1] == pytest.approx(0.25)

    bus.set_torque_enabled([1, 2], True)
    assert bus.read_torque_enabled([1, 2]) == {1: True, 2: True}
    bus.write_goal_positions({1: 2200, 2: 1900})
    assert bus.read_present_positions([1, 2]) == {1: 2200, 2: 1900}

    bus.set_torque_enabled([1, 2], False)
    assert bus.read_torque_enabled([1, 2]) == {1: False, 2: False}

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
        # Torque must start OFF while idle.
        assert bridge.torque_active is False
        assert all(not v for v in bus.torque_states.values())

        # Step with no command keeps torque OFF and publishes state.
        s0 = bridge.step(now_ns=1_000_000_000)
        assert s0.name == SO101_JOINT_NAMES
        assert len(topics.published_states) == 1
        assert bridge.torque_active is False

        # Push an out-of-range target: clamp mode clamps to max_rad and then slew-clamps to max_step_rad.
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
        # Started at 0.0 rad, max_step_rad=0.15 => moved by at most 0.15 rad.
        assert pan_pos_rad == pytest.approx(pan_cal.max_step_rad, abs=STS3215_RAD_PER_TICK)

        # NaN, +Inf, -Inf, and bool targets must be rejected before any bus write.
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

    # Context-manager exit verifies torque OFF and disconnects.
    assert all(not v for v in bus.torque_states.values())
    assert bus.is_connected is False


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
        # Never enabled torque because every command was rejected pre-write.
        assert bridge.torque_active is False
        assert all(not v for v in bus.torque_states.values())


def test_verified_torque_off_retries_sticky_servo_and_raises_on_stuck() -> None:
    # Servo 3 requires 2 extra torque-off writes before reading False; servo 5 requires 1.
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
    # Attempt 1: all 6; Attempt 2: (3, 5); Attempt 3: (3,)
    assert torque_off_calls == [SO101_SERVO_IDS, (3, 5), (3,)]

    # Now simulate a permanently stuck servo (-1) and verify So101TorqueOffError.
    stuck_bus = MockSo101Bus(sticky_torque_off_retries={4: -1})
    stuck_bus.connect()
    stuck_bus.set_torque_enabled(SO101_SERVO_IDS, True)
    stuck_bridge = So101Bridge(stuck_bus, InMemoryTopicAdapter(), torque_off_retries=3)
    with pytest.raises(So101TorqueOffError) as exc_info:
        stuck_bridge.disable_torque_verified()
    assert exc_info.value.failed_servo_ids == (4,)
    assert exc_info.value.attempts == 3


def test_watchdog_timeout_auto_disables_torque_verified() -> None:
    bus = MockSo101Bus()
    topics = InMemoryTopicAdapter()
    with So101Bridge(bus, topics, command_timeout_s=0.2) as bridge:
        topics.push_command(
            JointCommand(stamp_ns=1_000_000_000, name=("shoulder_pan",), position=(0.05,))
        )
        bridge.step(now_ns=1_000_000_000)
        assert bridge.torque_active is True
        assert all(bus.torque_states.values())

        # Within 200ms watchdog window: torque stays active.
        bridge.step(now_ns=1_150_000_000)
        assert bridge.torque_active is True

        # At 200ms elapsed with no new command: watchdog disables torque verified.
        bridge.step(now_ns=1_200_000_000)
        assert bridge.torque_active is False
        assert all(not v for v in bus.torque_states.values())


def test_latched_estop_blocks_writes_until_explicit_clear() -> None:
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

        # Direct apply_command raises So101SafetyError while latched.
        with pytest.raises(So101SafetyError, match="e-stop is latched"):
            bridge.apply_command(
                JointCommand(stamp_ns=200, name=("shoulder_pan",), position=(0.2,)),
                now_ns=200,
            )

        # Polled commands during step() are ignored and torque remains OFF.
        topics.push_command(
            JointCommand(stamp_ns=300, name=("shoulder_pan",), position=(0.2,))
        )
        bridge.step(now_ns=300)
        assert bridge.torque_active is False
        assert all(not v for v in bus.torque_states.values())

        # Clearing e-stop unlatches but does NOT turn torque back on until a fresh command.
        bridge.clear_estop()
        assert bridge.is_estopped is False
        assert bridge.torque_active is False

        topics.push_command(
            JointCommand(stamp_ns=400, name=("shoulder_pan",), position=(0.12,))
        )
        bridge.step(now_ns=400)
        assert bridge.torque_active is True


def test_disconnect_reconnect_recovery_and_background_loop() -> None:
    bus = MockSo101Bus()
    topics = InMemoryTopicAdapter()
    with So101Bridge(bus, topics, auto_reconnect=True, max_reconnect_attempts=2) as bridge:
        bus.disconnect_on_next_read = True
        sample = bridge.step(now_ns=500)
        assert bridge.reconnect_count == 1
        assert bus.is_connected is True
        assert bridge.torque_active is False
        assert len(sample.position) == 6

        # If reconnect attempts are exhausted, So101BusError propagates.
        bus.disconnect_on_next_read = True
        bus.fail_connect_count = 3
        with pytest.raises(So101BusError, match="failed to reconnect"):
            bridge.step(now_ns=600)

    # Background loop runs and cleanly shuts down with torque OFF.
    bg_bus = MockSo101Bus()
    bg_topics = InMemoryTopicAdapter()
    with So101Bridge(bg_bus, bg_topics, rate_hz=100.0) as bg_bridge:
        bg_bridge.start_background()
        deadline = time.monotonic() + 1.0
        while len(bg_topics.published_states) < 2 and time.monotonic() < deadline:
            time.sleep(0.01)
        bg_bridge.stop_background()
        assert bg_bridge.background_error is None
        assert len(bg_topics.published_states) >= 2
    assert all(not v for v in bg_bus.torque_states.values())
    assert bg_bus.is_connected is False


def test_teleop_bridge_keeps_leader_torque_off_and_mirrors_with_limits() -> None:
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

        # Move leader shoulder_pan well past one step (and even past soft limit).
        leader_bus.set_present_positions({1: 3500})
        # Even if something externally toggles leader torque ON, step() enforces OFF.
        leader_bus.set_torque_enabled([1], True)

        leader_sample, follower_sample = teleop.step(now_ns=10_000)
        assert all(not v for v in leader_bus.torque_states.values())
        assert follower.torque_active is True
        # Follower slew-clamped its first step toward the leader.
        pan_cal = follower.calibrations[0]
        assert follower_sample.position[0] == pytest.approx(
            pan_cal.max_step_rad, abs=STS3215_RAD_PER_TICK
        )
        assert leader_sample.position[0] > follower_sample.position[0]

        # Both leader and follower topics recorded samples for Flashback/MCAP.
        assert len(leader_topics.published_states) == 1
        assert len(leader_topics.recorded_commands) == 1
        assert len(follower_topics.published_states) == 1

        # E-stop freezes follower and keeps leader torque OFF.
        teleop.estop("teleop halt")
        assert follower.is_estopped is True
        assert all(not v for v in follower_bus.torque_states.values())
        assert all(not v for v in leader_bus.torque_states.values())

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
        self.schema_hash = schema_hash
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


def test_native_topic_adapter_raw_json_and_bag_recording() -> None:
    session = _FakeSession()
    bag = _FakeBagWriter()
    adapter = NativeTopicAdapter(session, bag_writer=bag)
    assert adapter.state_topic == DEFAULT_JOINT_STATES_TOPIC
    assert adapter.command_topic == DEFAULT_JOINT_COMMANDS_TOPIC
    assert adapter.is_typed is False
    assert session.publishers[DEFAULT_JOINT_STATES_TOPIC].schema_hash == SO101_JSON_SCHEMA_HASH
    assert len(bag.registered) == 2

    bus = MockSo101Bus()
    with So101Bridge(bus, adapter) as bridge:
        sub = session.subscribers[DEFAULT_JOINT_COMMANDS_TOPIC]
        stale = _FakeFrame(
            JointCommand(stamp_ns=1_000, name=("shoulder_pan",), position=(0.02,)).to_json().encode()
        )
        latest = _FakeFrame(
            JointCommand(stamp_ns=2_000, name=("shoulder_pan",), position=(0.10,)).to_json().encode()
        )
        sub.queue.append(stale)
        sub.queue.append(latest)

        bridge.step(now_ns=2_000)

        # Both frames released (no BorrowLimitExceeded leak) and latest command won.
        assert stale.released is True
        assert latest.released is True
        pub = session.publishers[DEFAULT_JOINT_STATES_TOPIC]
        assert len(pub.published) == 1
        assert pub.published[0][1] == 2_000
        # Bag recorded 1 state + 2 polled commands.
        assert [m[0] for m in bag.messages] == [
            DEFAULT_JOINT_STATES_TOPIC,
            DEFAULT_JOINT_COMMANDS_TOPIC,
            DEFAULT_JOINT_COMMANDS_TOPIC,
        ]
        assert bus.positions[1] == bridge.calibrations[0].rad_to_ticks(0.10)


def test_native_topic_adapter_typed_sensor_msgs_joint_state_contract() -> None:
    class _FakeJointStateSchema:
        pass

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
    assert session.publishers["/arm/joint_states"].schema is _FakeJointStateSchema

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
    frame = _FakeFrame(raw_bytes=b"wire-frame-bytes", typed_view=typed_view)
    session.subscribers["/arm/joint_commands"].queue.append(frame)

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
    assert published_dict["name"] == ["shoulder_pan"]

    polled = adapter.poll_joint_command()
    assert frame.released is True
    assert polled == JointCommand(
        stamp_ns=5_000_000_250,
        frame_id="so101_base",
        name=("shoulder_pan",),
        position=(0.08,),
    )
    assert bag.messages[-1] == ("/arm/joint_commands", b"wire-frame-bytes", 5_000_000_250, 5_000_000_250)


def test_deterministic_replay_two_runs_bit_identical() -> None:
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
            # Trigger deterministic watchdog torque-off at +200ms.
            bridge.step(now_ns=400_000_000)
        return [s.to_json() for s in topics.published_states], bus.positions

    run_a = _run_once()
    run_b = _run_once()
    assert run_a == run_b
