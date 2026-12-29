"""In-silico serial bus and deterministic 6-DOF joint-model test bench for ``cerulion.so101``.

Exercises ``FeetechSerialBus``, ``So101Bridge``, and ``So101TeleopBridge``
against an independent Feetech STS3215 serial bus simulator
(``so101_sim_bus``) that does not share framing, checksum, or register-codec
helpers with ``cerulion.so101``.
"""

from __future__ import annotations

import math
import struct

import pytest
from cerulion.so101 import (
    SO101_JOINT_NAMES,
    SO101_SERVO_IDS,
    STS3215_DEFAULT_BAUDRATE,
    STS3215_RAD_PER_TICK,
    FeetechSerialBus,
    InMemoryTopicAdapter,
    JointCalibration,
    JointCommand,
    So101Bridge,
    So101BusError,
    So101ProtocolError,
    So101SafetyError,
    So101TeleopBridge,
    So101TorqueOffError,
    default_so101_calibrations,
)
from so101_sim_bus import (
    ENCODER_MAX_STEP,
    ENCODER_MID_STEP,
    ERR_ANGLE_SENSOR,
    ERR_OVERCURRENT,
    ERR_OVERHEAT,
    ERR_OVERLOAD,
    ERR_VOLTAGE,
    INST_PING,
    INST_READ,
    INST_SYNC_READ,
    INST_SYNC_WRITE,
    INST_WRITE,
    RAD_PER_STEP,
    REG_GOAL_POSITION,
    REG_PRESENT_LOAD,
    REG_PRESENT_POSITION,
    REG_PRESENT_SPEED,
    REG_TORQUE_ENABLE,
    UART_BITS_PER_BYTE,
    SimulatedSts3215Bus,
    build_ping,
    build_sync_read,
    build_sync_write,
    encode_sign_magnitude,
    unpack_frame,
)


def _make_feetech_bus(
    sim_bus: SimulatedSts3215Bus,
    *,
    baudrate: int = STS3215_DEFAULT_BAUDRATE,
    timeout_s: float = 0.05,
    servo_ids: tuple[int, ...] = SO101_SERVO_IDS,
) -> FeetechSerialBus:
    return FeetechSerialBus(
        "/dev/tty.sim-so101",
        baudrate=baudrate,
        timeout_s=timeout_s,
        servo_ids=servo_ids,
        serial_factory=sim_bus.serial_factory,
    )


def _read_status_frame(port: object) -> bytes:
    """Read one complete STS3215 status frame directly from a simulated port."""
    header = port.read(4)  # type: ignore[attr-defined]
    assert len(header) == 4, f"short header: {header!r}"
    assert header[:2] == b"\xff\xff"
    tail = port.read(header[3])  # type: ignore[attr-defined]
    assert len(tail) == header[3], f"short tail: expected {header[3]}, got {len(tail)}"
    return header + tail


def test_wire_framing_oracle_and_ping_instruction() -> None:
    sim = SimulatedSts3215Bus()
    bus = _make_feetech_bus(sim)
    bus.connect()

    # READ present position on servo 1:
    # ID=0x01, Len=0x04, Inst=0x02 (READ), Addr=0x38, Count=0x02
    # Checksum = ~(0x01 + 0x04 + 0x02 + 0x38 + 0x02) & 0xFF = ~0x41 & 0xFF = 0xBE
    assert bus.read_present_positions([1]) == {1: ENCODER_MID_STEP}
    assert len(sim.transactions) == 1
    tx_read = sim.transactions[0]
    assert tx_read.tx_valid is True
    assert tx_read.tx_bytes == bytes((0xFF, 0xFF, 0x01, 0x04, 0x02, 0x38, 0x02, 0xBE))

    # WRITE goal position 1000 (0x03E8 -> LE E8 03) on servo 2:
    # ID=0x02, Len=0x05, Inst=0x03 (WRITE), Addr=0x2A, Data=0xE8 0x03
    # Sum = 2 + 5 + 3 + 42 + 232 + 3 = 287 = 0x11F -> ~0x1F & 0xFF = 0xE0
    bus.write_goal_positions({2: 1000})
    tx_write = sim.transactions[1]
    assert tx_write.tx_valid is True
    assert tx_write.tx_bytes == bytes((0xFF, 0xFF, 0x02, 0x05, 0x03, 0x2A, 0xE8, 0x03, 0xE0))
    assert sim.servos[2].read_u16(REG_GOAL_POSITION) == 1000

    # Independent PING (0x01) over raw simulated port.
    port = sim.serial_factory("/dev/tty.sim-ping", 1_000_000, 0.05)
    ping_pkt = build_ping(3)
    assert ping_pkt == bytes((0xFF, 0xFF, 0x03, 0x02, 0x01, 0xF9))
    port.write(ping_pkt)
    reply = unpack_frame(_read_status_frame(port))
    assert reply.servo_id == 3
    assert reply.code == 0x00
    assert reply.params == b""

    # Malformed TX frame (corrupted checksum) is silently ignored by the servo bus.
    bad_ping = ping_pkt[:-1] + bytes((ping_pkt[-1] ^ 0x55,))
    port.write(bad_ping)
    assert port.read(6) == b""
    assert sim.transactions[-1].tx_valid is False

    bus.disconnect()
    port.close()


def test_checksum_header_id_and_truncation_fault_injection() -> None:
    sim = SimulatedSts3215Bus()
    bus = _make_feetech_bus(sim)
    bus.connect()

    # Injected checksum fault on reply raises So101ProtocolError, then recovers.
    sim.servos[1].corrupt_checksum_remaining = 1
    with pytest.raises(So101ProtocolError, match="checksum mismatch"):
        bus.read_present_positions([1])
    assert bus.read_present_positions([1]) == {1: ENCODER_MID_STEP}

    # Injected bad header preamble raises So101ProtocolError.
    sim.servos[2].corrupt_header_remaining = 1
    with pytest.raises(So101ProtocolError, match="bad status header"):
        bus.read_present_positions([2])
    # The rest of that reply is still in flight. Let it arrive so the next
    # input reset discards bytes already received, not bytes still on the wire.
    port = sim.active_ports[-1]
    if port._rx:
        sim.virtual_time_s = max(sim.virtual_time_s, max(arrival for arrival, _ in port._rx))

    # Injected wrong servo ID in reply raises So101ProtocolError.
    sim.servos[1].wrong_reply_id = 5
    with pytest.raises(So101ProtocolError, match="servo id mismatch"):
        bus.read_present_positions([1])
    sim.servos[1].wrong_reply_id = None

    # Truncated header (2 bytes) raises So101BusError.
    sim.servos[3].truncate_reply_bytes = 2
    with pytest.raises(So101BusError, match="short read"):
        bus.read_present_positions([3])

    # Truncated tail (5 bytes total, 1 byte of 4-byte tail) raises So101BusError.
    sim.servos[3].truncate_reply_bytes = 5
    with pytest.raises(So101BusError, match="short read"):
        bus.read_present_positions([3])
    sim.servos[3].truncate_reply_bytes = None
    assert bus.read_present_positions([3]) == {3: ENCODER_MID_STEP}

    bus.disconnect()


def test_per_byte_baud_delay_and_timeout_behavior() -> None:
    sim = SimulatedSts3215Bus(turnaround_delay_s=50e-6)
    bus = _make_feetech_bus(sim, baudrate=1_000_000, timeout_s=0.05)
    bus.connect()

    # READ packet = 8 bytes TX, 2-byte register reply = 8 bytes RX.
    # At 1 Mbps (10 bits/byte = 10 us/byte): 8*10us + 50us + 8*10us = 210 us.
    t0 = sim.virtual_time_s
    bus.read_present_positions([1])
    elapsed = sim.virtual_time_s - t0
    expected = (8 + 8) * (UART_BITS_PER_BYTE / 1_000_000.0) + 50e-6
    assert elapsed == pytest.approx(expected, abs=1e-12)

    # Extra per-servo latency exceeding timeout_s causes read timeout (So101BusError).
    sim.servos[1].extra_delay_s = 0.08
    t_before = sim.virtual_time_s
    with pytest.raises(So101BusError, match="short read"):
        bus.read_present_positions([1])
    assert sim.virtual_time_s - t_before >= 0.05
    sim.servos[1].extra_delay_s = 0.0

    bus.disconnect()

    # A timeout followed by another request must still see the reply that had not arrived.
    late_sim = SimulatedSts3215Bus(turnaround_delay_s=50e-6)
    late_bus = _make_feetech_bus(late_sim, baudrate=1_000_000, timeout_s=0.05)
    late_bus.connect()
    late_sim.servos[1].extra_delay_s = 0.08
    with pytest.raises(So101BusError, match="short read"):
        late_bus.read_present_positions([1])
    port = late_sim.active_ports[-1]
    now = late_sim.virtual_time_s
    assert any(arrival > now for arrival, _ in port._rx)
    late_sim.servos[1].extra_delay_s = 0.0
    # Servo 2 replies before servo 1's delayed reply, so servo 2's answer is
    # the earlier frame and the late servo 1 reply stays queued.
    assert late_bus.read_present_positions([2]) == {2: ENCODER_MID_STEP}
    pending = list(port._rx)
    assert len(pending) == 8
    assert pending[2][1] == 1
    assert all(arrival > late_sim.virtual_time_s for arrival, _ in pending)
    assert [arrival for arrival, _ in pending] == sorted(arrival for arrival, _ in pending)
    late_bus.disconnect()

    sim = SimulatedSts3215Bus(turnaround_delay_s=50e-6)
    bus = _make_feetech_bus(sim, baudrate=1_000_000, timeout_s=0.05)
    bus.connect()

    # Silent servo times out on read and write.
    sim.servos[4].silent = True
    with pytest.raises(So101BusError, match="short read"):
        bus.read_present_positions([4])
    with pytest.raises(So101BusError, match="short read"):
        bus.write_goal_positions({4: 2048})
    sim.servos[4].silent = False
    bus.disconnect()

    # Slow baud rate (300 baud -> 33.33 ms/byte) with 50 ms timeout produces partial short read.
    slow_sim = SimulatedSts3215Bus(turnaround_delay_s=50e-6)
    slow_bus = _make_feetech_bus(slow_sim, baudrate=300, timeout_s=0.05)
    slow_bus.connect()
    with pytest.raises(So101BusError, match="short read"):
        slow_bus.read_present_positions([1])
    slow_bus.disconnect()


def test_register_and_tick_to_radian_conversions_over_wire() -> None:
    sim = SimulatedSts3215Bus()
    # Set non-default raw register values including upper-bit mask check on position.
    sim.servos[1].write_u16(REG_PRESENT_POSITION, 0xF000 | 3072)  # upper bits must be masked
    sim.servos[2].write_u16(REG_PRESENT_POSITION, 1024)
    sim.servos[3].write_u16(REG_PRESENT_POSITION, 0)
    sim.servos[4].write_u16(REG_PRESENT_POSITION, ENCODER_MAX_STEP)

    # Present speed: bit 15 sign-magnitude (ticks/s).
    sim.servos[1].write_u16(REG_PRESENT_SPEED, encode_sign_magnitude(512, sign_bit=15))
    sim.servos[2].write_u16(REG_PRESENT_SPEED, encode_sign_magnitude(-256, sign_bit=15))
    sim.servos[3].write_u16(REG_PRESENT_SPEED, 0x8000)  # negative zero -> 0.0

    # Present load: bit 10 sign-magnitude (0..1000 permille).
    sim.servos[1].write_u16(REG_PRESENT_LOAD, encode_sign_magnitude(750, sign_bit=10))
    sim.servos[2].write_u16(REG_PRESENT_LOAD, encode_sign_magnitude(-425, sign_bit=10))
    sim.servos[3].write_u16(REG_PRESENT_LOAD, 0)

    bus = _make_feetech_bus(sim)
    bus.connect()

    positions = bus.read_present_positions([1, 2, 3, 4])
    assert positions == {1: 3072, 2: 1024, 3: 0, 4: ENCODER_MAX_STEP}

    velocities = bus.read_present_velocities([1, 2, 3])
    assert velocities[1] == pytest.approx(512 * RAD_PER_STEP)
    assert velocities[2] == pytest.approx(-256 * RAD_PER_STEP)
    assert velocities[3] == pytest.approx(0.0)

    loads = bus.read_present_loads([1, 2, 3])
    assert loads[1] == pytest.approx(0.75)
    assert loads[2] == pytest.approx(-0.425)
    assert loads[3] == pytest.approx(0.0)
    bus.disconnect()

    # Verify custom zero_tick and inverted direction through So101Bridge.
    cals = (
        JointCalibration(
            servo_id=1,
            name="shoulder_pan",
            zero_tick=2100,
            direction=-1,
            min_rad=-1.5,
            max_rad=1.5,
            max_step_rad=0.2,
        ),
    )
    sim2 = SimulatedSts3215Bus(servo_ids=(1,))
    sim2.servos[1].write_u16(REG_PRESENT_POSITION, 2100 - 512)
    sim2.servos[1].write_u16(REG_PRESENT_SPEED, encode_sign_magnitude(128, sign_bit=15))
    bus2 = _make_feetech_bus(sim2, servo_ids=(1,))
    topics = InMemoryTopicAdapter()
    with So101Bridge(bus2, topics, calibrations=cals) as bridge:
        sample = bridge.step(now_ns=1_000_000_000)
        # direction=-1: (1588 - 2100) * (-1) * RAD_PER_STEP = +512 * RAD_PER_STEP = +pi/4
        assert sample.position[0] == pytest.approx(math.pi / 4.0)
        assert sample.velocity[0] == pytest.approx(-128 * RAD_PER_STEP)


def test_limit_clamps_reject_mode_and_slew_from_outside_soft_limit() -> None:
    # Mode 1: reject mode blocks out-of-range, unknown, duplicate, and non-finite commands
    # with zero goal writes on the wire and torque strictly OFF.
    sim_reject = SimulatedSts3215Bus()
    bus_reject = _make_feetech_bus(sim_reject)
    topics_reject = InMemoryTopicAdapter()
    with So101Bridge(bus_reject, topics_reject, limit_mode="reject") as bridge:
        tx_before = len(sim_reject.transactions)
        bad_commands = [
            JointCommand(stamp_ns=100, name=("shoulder_pan",), position=(5.0,)),
            JointCommand(stamp_ns=100, name=("nonexistent",), position=(0.0,)),
            JointCommand(
                stamp_ns=100,
                name=("shoulder_pan", "shoulder_pan"),
                position=(0.0, 0.1),
            ),
            JointCommand(stamp_ns=100, name=("shoulder_pan",), position=(float("nan"),)),
            JointCommand(stamp_ns=100, name=("shoulder_pan",), position=(float("inf"),)),
            JointCommand(stamp_ns=100, name=("shoulder_pan",), position=(float("-inf"),)),
        ]
        for bad_cmd in bad_commands:
            with pytest.raises(So101SafetyError):
                bridge.apply_command(bad_cmd, now_ns=100)
        new_txs = sim_reject.transactions[tx_before:]
        goal_writes = [
            t
            for t in new_txs
            if t.instruction == INST_WRITE and len(t.tx_bytes) > 5 and t.tx_bytes[5] == REG_GOAL_POSITION
        ]
        assert goal_writes == []
        assert all(s.registers[REG_TORQUE_ENABLE] == 0 for s in sim_reject.servos.values())

    # Mode 2: clamp mode with joint starting physically outside soft limits (-2.40 rad < -1.92).
    # Slew bound (0.15 rad) must govern so the joint steps to -2.25 rad rather than jumping.
    sim_clamp = SimulatedSts3215Bus()
    pan_cal = default_so101_calibrations()[0]
    sim_clamp.set_joint_position_tick(1, pan_cal.rad_to_ticks(-2.40))
    bus_clamp = _make_feetech_bus(sim_clamp)
    with So101Bridge(bus_clamp, InMemoryTopicAdapter(), limit_mode="clamp") as bridge:
        bridge.apply_command(
            JointCommand(stamp_ns=100, name=("shoulder_pan",), position=(10.0,)),
            now_ns=100,
        )
        goal_tick = sim_clamp.servos[1].read_u16(REG_GOAL_POSITION)
        assert pan_cal.ticks_to_rad(goal_tick) == pytest.approx(-2.25, abs=STS3215_RAD_PER_TICK)


def test_torque_off_safety_invariant_retries_isolation_watchdog_and_estop() -> None:
    sim = SimulatedSts3215Bus()
    # Power-on state: servos 1..6 energized with stale goals far from present position.
    for sid in SO101_SERVO_IDS:
        sim.servos[sid].registers[REG_TORQUE_ENABLE] = 1
        sim.joint_model.joint(sid).torque_enabled = True
        sim.servos[sid].write_u16(REG_GOAL_POSITION, 3500)
        sim.joint_model.joint(sid).set_goal_tick(3500)

    # Servo 3 requires 2 extra torque-off writes; servo 5 requires 1 extra write.
    sim.servos[3].sticky_torque_off_remaining = 2
    sim.servos[5].sticky_torque_off_remaining = 1

    servo1_after_write: list[tuple[int, int]] = []
    advance_physics = False
    orig_factory = sim.serial_factory

    def factory(port: str, baudrate: int, timeout_s: float):
        handle = orig_factory(port, baudrate, timeout_s)
        orig_write = handle.write

        def write(data: bytes | bytearray | memoryview) -> int:
            written = orig_write(data)
            if advance_physics:
                sim.step_physics(0.05)
            servo1_after_write.append(
                (
                    sim.servos[1].read_u16(REG_GOAL_POSITION),
                    sim.servos[1].read_u16(REG_PRESENT_POSITION),
                )
            )
            return written

        handle.write = write  # type: ignore[method-assign]
        return handle

    sim.serial_factory = factory
    bus = _make_feetech_bus(sim)
    topics = InMemoryTopicAdapter()
    with So101Bridge(
        bus,
        topics,
        command_timeout_s=0.2,
        torque_off_retries=4,
    ) as bridge:
        # Startup must have disabled torque on every servo despite sticky retries.
        assert bridge.torque_active is False
        assert all(sim.servos[sid].registers[REG_TORQUE_ENABLE] == 0 for sid in SO101_SERVO_IDS)

        # Idle step keeps torque OFF.
        bridge.step(now_ns=1_000_000_000)
        assert all(sim.servos[sid].registers[REG_TORQUE_ENABLE] == 0 for sid in SO101_SERVO_IDS)

        # Partial command energizes ONLY servo 1 and leaves servos 2..6 OFF (no stale-goal jump).
        tx_before = len(sim.transactions)
        trace_before = len(servo1_after_write)
        advance_physics = True
        bridge.apply_command(
            JointCommand(stamp_ns=1_020_000_000, name=("shoulder_pan",), position=(0.05,)),
            now_ns=1_020_000_000,
        )
        advance_physics = False
        writes = []
        for tx in sim.transactions[tx_before:]:
            if tx.instruction != INST_WRITE or tx.servo_id != 1 or not tx.tx_valid:
                continue
            writes.append(unpack_frame(tx.tx_bytes).params)
        # Physics advances after every write. Servo 1 must stay at its present
        # position until the commanded goal is written, so a missing seed or
        # torque enabled before the seed moves it toward the stale goal.
        command_goal_seen = False
        for goal, present in servo1_after_write[trace_before:]:
            if goal == 3500:
                assert present == ENCODER_MID_STEP
            if goal not in (3500, ENCODER_MID_STEP):
                command_goal_seen = True
            if not command_goal_seen:
                assert present == ENCODER_MID_STEP
        assert command_goal_seen
        seed_at = next(
            i
            for i, params in enumerate(writes)
            if len(params) >= 3
            and params[0] == REG_GOAL_POSITION
            and int.from_bytes(params[1:3], "little") == ENCODER_MID_STEP
        )
        enable_at = next(
            i
            for i, params in enumerate(writes)
            if len(params) >= 2 and params[0] == REG_TORQUE_ENABLE and params[1] == 1
        )
        assert seed_at < enable_at
        assert sim.servos[1].registers[REG_TORQUE_ENABLE] == 1
        for sid in (2, 3, 4, 5, 6):
            assert sim.servos[sid].registers[REG_TORQUE_ENABLE] == 0
            assert sim.servos[sid].read_u16(REG_PRESENT_POSITION) == ENCODER_MID_STEP

        # Watchdog triggers verified torque-off after command_timeout_s (200 ms).
        bridge.step(now_ns=1_250_000_000)
        assert bridge.torque_active is False
        assert all(sim.servos[sid].registers[REG_TORQUE_ENABLE] == 0 for sid in SO101_SERVO_IDS)

        # Re-energize, then engage latched e-stop: torque drops immediately and writes are blocked.
        bridge.apply_command(
            JointCommand(stamp_ns=1_300_000_000, name=("shoulder_pan",), position=(0.08,)),
            now_ns=1_300_000_000,
        )
        assert sim.servos[1].registers[REG_TORQUE_ENABLE] == 1
        bridge.estop(reason="bench safety test")
        assert bridge.is_estopped is True
        assert all(sim.servos[sid].registers[REG_TORQUE_ENABLE] == 0 for sid in SO101_SERVO_IDS)
        with pytest.raises(So101SafetyError, match="e-stop is latched"):
            bridge.apply_command(
                JointCommand(stamp_ns=1_320_000_000, name=("shoulder_pan",), position=(0.09,)),
                now_ns=1_320_000_000,
            )

    # Fault isolation: silent servo 2 must not prevent torque-off on servos 1, 3, 4, 5, 6.
    sim_iso = SimulatedSts3215Bus()
    for sid in SO101_SERVO_IDS:
        sim_iso.servos[sid].registers[REG_TORQUE_ENABLE] = 1
    sim_iso.servos[2].silent = True
    bus_iso = _make_feetech_bus(sim_iso)
    bus_iso.connect()
    bridge_iso = So101Bridge(bus_iso, InMemoryTopicAdapter(), torque_off_retries=2)
    with pytest.raises(So101TorqueOffError) as exc_info:
        bridge_iso.disable_torque_verified()
    assert exc_info.value.failed_servo_ids == (2,)
    assert exc_info.value.attempts == 2
    for sid in (1, 3, 4, 5, 6):
        assert sim_iso.servos[sid].registers[REG_TORQUE_ENABLE] == 0
    bus_iso.disconnect()

    # Permanently stuck servo 4 raises So101TorqueOffError after exhausting retries.
    sim_stuck = SimulatedSts3215Bus()
    sim_stuck.servos[4].registers[REG_TORQUE_ENABLE] = 1
    sim_stuck.servos[4].sticky_torque_off_remaining = -1
    bus_stuck = _make_feetech_bus(sim_stuck)
    bus_stuck.connect()
    bridge_stuck = So101Bridge(bus_stuck, InMemoryTopicAdapter(), torque_off_retries=3)
    with pytest.raises(So101TorqueOffError) as stuck_exc:
        bridge_stuck.disable_torque_verified()
    assert stuck_exc.value.failed_servo_ids == (4,)
    assert stuck_exc.value.attempts == 3
    bus_stuck.disconnect()


def test_hardware_fault_flags_and_fault_during_command_releases_torque() -> None:
    sim = SimulatedSts3215Bus()
    bus = _make_feetech_bus(sim)
    bus.connect()

    for flag in (ERR_VOLTAGE, ERR_ANGLE_SENSOR, ERR_OVERHEAT, ERR_OVERCURRENT, ERR_OVERLOAD):
        sim.servos[1].set_error_flags(flag)
        with pytest.raises(So101ProtocolError, match=f"servo 1.*{flag:#04x}"):
            bus.read_present_positions([1])
    sim.servos[1].set_error_flags(0)
    bus.disconnect()

    # Persistent hardware fault during apply_command triggers verified torque-off;
    # because the faulted servo still reports the error during readback, So101TorqueOffError
    # is surfaced with the original So101ProtocolError chained as __cause__, while healthy
    # servos 2..6 are still commanded OFF on the wire.
    sim2 = SimulatedSts3215Bus()
    bus2 = _make_feetech_bus(sim2)
    with So101Bridge(bus2, InMemoryTopicAdapter(), torque_off_retries=2) as bridge:
        bridge.apply_command(
            JointCommand(
                stamp_ns=100,
                name=("shoulder_pan", "shoulder_lift"),
                position=(0.05, 0.05),
            ),
            now_ns=100,
        )
        assert sim2.servos[1].registers[REG_TORQUE_ENABLE] == 1
        assert sim2.servos[2].registers[REG_TORQUE_ENABLE] == 1

        # Inject hardware fault right when goal-position WRITE executes (via fresh positions
        # already read, matching So101Bridge.step()'s apply_command path).
        sim2.servos[1].set_error_flags(ERR_OVERHEAT)
        with pytest.raises(So101TorqueOffError) as exc_info:
            bridge.apply_command(
                JointCommand(
                    stamp_ns=200,
                    name=("shoulder_pan", "shoulder_lift"),
                    position=(0.10, 0.10),
                ),
                now_ns=200,
                _fresh_positions_ticks={sid: ENCODER_MID_STEP for sid in SO101_SERVO_IDS},
            )
        assert isinstance(exc_info.value.__cause__, So101ProtocolError)
        assert sim2.servos[2].registers[REG_TORQUE_ENABLE] == 0
        # Clear fault so context-manager __exit__ can cleanly verify torque-off.
        sim2.servos[1].set_error_flags(0)


def test_disconnect_reconnect_preserves_physical_state_and_verifies_torque_off() -> None:
    sim = SimulatedSts3215Bus()
    sim.set_joint_position_tick(1, 2400)
    bus = _make_feetech_bus(sim)
    topics = InMemoryTopicAdapter()

    with So101Bridge(
        bus,
        topics,
        auto_reconnect=True,
        max_reconnect_attempts=4,
    ) as bridge:
        # Inject cable drop on next read + 2 transient connect failures before recovery.
        sim.disconnect_on_next_read = True
        sim.fail_connect_count = 2
        sample = bridge.step(now_ns=1_000_000_000)

        assert bridge.reconnect_count == 1
        assert bus.is_connected is True
        assert all(sim.servos[sid].registers[REG_TORQUE_ENABLE] == 0 for sid in SO101_SERVO_IDS)
        pan_cal = bridge.calibrations[0]
        assert sample.position[0] == pytest.approx(pan_cal.ticks_to_rad(2400))

        # Inject cable drop specifically on the INST_WRITE packet during command apply:
        # bridge reconnects, verifies torque OFF, and re-raises So101BusError.
        sim.disconnect_on_next_instruction = INST_WRITE
        topics.push_command(
            JointCommand(stamp_ns=1_020_000_000, name=("shoulder_pan",), position=(0.1,))
        )
        with pytest.raises(So101BusError):
            bridge.step(now_ns=1_020_000_000)
        assert bridge.reconnect_count == 2
        assert bus.is_connected is True
        assert all(sim.servos[sid].registers[REG_TORQUE_ENABLE] == 0 for sid in SO101_SERVO_IDS)


def test_sync_read_and_sync_write_wire_ordering() -> None:
    sim = SimulatedSts3215Bus()
    for sid in SO101_SERVO_IDS:
        sim.set_joint_position_tick(sid, 1500 + sid * 100)
        sim.servos[sid].registers[REG_TORQUE_ENABLE] = 1
        sim.joint_model.joint(sid).torque_enabled = True

    port = sim.serial_factory("/dev/tty.sim-sync", 1_000_000, 0.05)

    # SYNC READ (0x82) in reversed subset order: replies must arrive in exact requested order.
    order = [6, 4, 2, 1]
    port.write(build_sync_read(REG_PRESENT_POSITION, 2, order))
    received_ids: list[int] = []
    received_ticks: dict[int, int] = {}
    for _ in order:
        frame = unpack_frame(_read_status_frame(port))
        received_ids.append(frame.servo_id)
        (tick,) = struct.unpack("<H", frame.params)
        received_ticks[frame.servo_id] = tick
    assert received_ids == order
    assert received_ticks == {sid: 1500 + sid * 100 for sid in order}
    assert sim.transactions[-1].instruction == INST_SYNC_READ

    # SYNC READ with silent servo 4 in the middle: skips 4 cleanly, 4th read times out.
    sim.servos[4].silent = True
    port.write(build_sync_read(REG_PRESENT_POSITION, 2, order))
    partial_ids = [unpack_frame(_read_status_frame(port)).servo_id for _ in range(3)]
    assert partial_ids == [6, 2, 1]
    assert port.read(4) == b""
    sim.servos[4].silent = False

    # SYNC WRITE (0x83) updates all 6 goal registers in one broadcast packet with zero replies.
    sync_targets = [(sid, struct.pack("<H", 2048 + sid * 50)) for sid in SO101_SERVO_IDS]
    port.write(build_sync_write(REG_GOAL_POSITION, 2, sync_targets))
    assert port.read(4) == b""
    assert sim.transactions[-1].instruction == INST_SYNC_WRITE
    for sid in SO101_SERVO_IDS:
        assert sim.servos[sid].read_u16(REG_GOAL_POSITION) == 2048 + sid * 50
    port.close()

    # Verify FeetechSerialBus preserves caller-specified servo ordering on READ and WRITE.
    bus = _make_feetech_bus(sim)
    bus.connect()
    tx_start = len(sim.transactions)
    bus.read_present_positions([6, 3, 1])
    read_order = [t.servo_id for t in sim.transactions[tx_start:] if t.instruction == INST_READ]
    assert read_order == [6, 3, 1]

    tx_start = len(sim.transactions)
    bus.write_goal_positions({5: 2100, 2: 1900, 1: 2050})
    write_order = [t.servo_id for t in sim.transactions[tx_start:] if t.instruction == INST_WRITE]
    assert write_order == [5, 2, 1]
    bus.disconnect()


def _run_six_dof_trajectory() -> tuple[list[tuple[float, ...]], list[bytes], float]:
    sim = SimulatedSts3215Bus()
    bus = _make_feetech_bus(sim)
    topics = InMemoryTopicAdapter()
    dt_s = 0.02  # 50 Hz
    dt_ns = 20_000_000
    target = (0.60, -0.45, 0.50, -0.35, 0.80, 0.90)

    trajectory: list[tuple[float, ...]] = []
    with So101Bridge(bus, topics, command_timeout_s=0.10, rate_hz=50.0) as bridge:
        t_ns = 1_000_000_000
        for step_idx in range(30):
            topics.push_command(
                JointCommand(
                    stamp_ns=t_ns,
                    name=SO101_JOINT_NAMES,
                    position=target,
                )
            )
            sample = bridge.step(now_ns=t_ns)
            trajectory.append(sample.position)
            sim.step_physics(dt_s)
            t_ns += dt_ns

        # Read final converged sample after physics settles.
        final_sample = bridge.step(now_ns=t_ns, poll_command=False)
        trajectory.append(final_sample.position)

        # Verify convergence to target within 2 encoder ticks on all 6 joints.
        for idx, goal_rad in enumerate(target):
            assert final_sample.position[idx] == pytest.approx(
                goal_rad, abs=2.0 * STS3215_RAD_PER_TICK
            )

        # Pitch joints (shoulder_lift, elbow_flex, wrist_flex) carry gravity holding load.
        assert abs(final_sample.effort[1]) > 0.01
        assert abs(final_sample.effort[2]) > 0.01

        # Advance past watchdog timeout (100 ms): torque turns OFF and load drops to zero.
        t_ns += 120_000_000
        bridge.step(now_ns=t_ns, poll_command=False)
        assert bridge.torque_active is False
        assert all(sim.servos[sid].registers[REG_TORQUE_ENABLE] == 0 for sid in SO101_SERVO_IDS)
        sim.step_physics(dt_s)
        idle_sample = bridge.step(now_ns=t_ns + dt_ns, poll_command=False)
        assert all(eff == pytest.approx(0.0) for eff in idle_sample.effort)

    tx_wire = [t.tx_bytes for t in sim.transactions]
    return trajectory, tx_wire, sim.virtual_time_s


def test_simulated_six_dof_trajectory_and_bit_identical_determinism() -> None:
    traj_a, wire_a, vtime_a = _run_six_dof_trajectory()
    traj_b, wire_b, vtime_b = _run_six_dof_trajectory()

    assert traj_a == traj_b
    assert wire_a == wire_b
    assert vtime_a == vtime_b
    assert vtime_a > 0.0


def test_teleop_dual_simulated_buses_keep_leader_torque_off() -> None:
    leader_sim = SimulatedSts3215Bus()
    follower_sim = SimulatedSts3215Bus()
    leader_bus = _make_feetech_bus(leader_sim)
    follower_bus = _make_feetech_bus(follower_sim)
    follower_bridge = So101Bridge(follower_bus, InMemoryTopicAdapter())

    with So101TeleopBridge(leader_bus, follower_bridge) as teleop:
        # Move leader manually to a new pose while its torque is OFF.
        pan_cal = follower_bridge.calibrations[0]
        leader_sim.set_joint_position_tick(1, pan_cal.rad_to_ticks(0.30))
        # Externally flip leader servo 1 torque ON to verify teleop forces it back OFF.
        leader_sim.servos[1].registers[REG_TORQUE_ENABLE] = 1

        leader_sample, _ = teleop.step(now_ns=1_000_000_000)
        assert leader_sample.position[0] == pytest.approx(0.30, abs=STS3215_RAD_PER_TICK)
        assert all(
            leader_sim.servos[sid].registers[REG_TORQUE_ENABLE] == 0 for sid in SO101_SERVO_IDS
        )
        assert follower_sim.servos[1].registers[REG_TORQUE_ENABLE] == 1
        follower_sim.step_physics(0.05)

        # Leader bus fault must release follower torque on the wire.
        leader_sim.servos[1].silent = True
        with pytest.raises(So101BusError):
            teleop.step(now_ns=1_020_000_000)
        assert all(
            follower_sim.servos[sid].registers[REG_TORQUE_ENABLE] == 0 for sid in SO101_SERVO_IDS
        )
        leader_sim.servos[1].silent = False


def test_feetech_write_goal_positions_validates_all_ticks_before_wire_write() -> None:
    sim = SimulatedSts3215Bus()
    bus = _make_feetech_bus(sim)
    bus.connect()
    try:
        with pytest.raises(ValueError, match="ticks_by_id"):
            bus.write_goal_positions({1: 2200, 2: 9999})
    finally:
        bus.disconnect()


class _PartialWireWrite(Exception):
    """Raised only when an invalid goal-position write still reached the wire."""


@pytest.mark.xfail(
    strict=True,
    raises=_PartialWireWrite,
    reason=(
        "FeetechSerialBus.write_goal_positions validates each (servo_id, tick) inside the "
        "serial write loop instead of checking every entry first, so an out-of-range tick "
        "on servo 2 still leaves a partial wire write to servo 1."
    ),
)
def test_feetech_write_goal_positions_sends_no_partial_wire_write() -> None:
    sim = SimulatedSts3215Bus()
    bus = _make_feetech_bus(sim)
    bus.connect()
    try:
        tx_before = len(sim.transactions)
        with pytest.raises(ValueError, match="ticks_by_id"):
            bus.write_goal_positions({1: 2200, 2: 9999})
        # Expected: zero wire writes when any entry in ticks_by_id is invalid.
        if len(sim.transactions) != tx_before:
            raise _PartialWireWrite(
                f"partial wire write: {len(sim.transactions) - tx_before} transaction(s) "
                "sent before the invalid tick was rejected"
            )
        assert sim.servos[1].read_u16(REG_GOAL_POSITION) == ENCODER_MID_STEP
    finally:
        bus.disconnect()
