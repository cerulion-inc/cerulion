"""Deterministic 6-DOF SO-101 joint dynamics model for in-silico bus testing.

Used when MuJoCo is not installed in the test environment. Models 6 independent
revolute joints (servo IDs 1..6) with mechanical hard stops, viscous damping,
gravity holding load on pitch joints, bounded angular speed, PD tracking when
torque is enabled, and free coasting when torque is disabled.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from .protocol import (
    ENCODER_MAX_STEP,
    ENCODER_MID_STEP,
    RAD_PER_STEP,
    encode_sign_magnitude,
)


@dataclass
class JointDynamics:
    """Continuous-time state and physical parameters for one SO-101 joint."""

    servo_id: int
    name: str
    zero_tick: int = ENCODER_MID_STEP
    direction: int = 1
    hard_min_rad: float = -math.pi
    hard_max_rad: float = math.pi
    max_speed_rad_s: float = 5.0
    kp: float = 18.0
    kd: float = 2.5
    passive_damping: float = 12.0
    gravity_coeff: float = 0.0

    position_rad: float = 0.0
    velocity_rad_s: float = 0.0
    load_normalized: float = 0.0
    goal_rad: float = 0.0
    torque_enabled: bool = False

    def tick_to_rad(self, tick: int) -> float:
        return self.direction * (tick - self.zero_tick) * RAD_PER_STEP

    def rad_to_tick(self, rad: float) -> int:
        raw = round(self.zero_tick + self.direction * (rad / RAD_PER_STEP))
        return max(0, min(ENCODER_MAX_STEP, raw))

    def set_goal_tick(self, tick: int) -> None:
        self.goal_rad = self.tick_to_rad(tick & ENCODER_MAX_STEP)

    def set_position_tick(self, tick: int) -> None:
        clamped_tick = max(0, min(ENCODER_MAX_STEP, int(tick)))
        self.position_rad = max(
            self.hard_min_rad,
            min(self.hard_max_rad, self.tick_to_rad(clamped_tick)),
        )
        self.velocity_rad_s = 0.0

    def present_position_tick(self) -> int:
        return self.rad_to_tick(self.position_rad)

    def present_speed_raw(self) -> int:
        # Motor-frame speed in ticks/s (sign-magnitude bit 15).
        motor_vel_rad_s = self.direction * self.velocity_rad_s
        ticks_per_s = round(motor_vel_rad_s / RAD_PER_STEP)
        return encode_sign_magnitude(ticks_per_s, sign_bit=15)

    def present_load_raw(self) -> int:
        # Load register uses bit 10 for sign and bits 0..9 for 0..1000 permille.
        permille = round(max(-1.0, min(1.0, self.load_normalized)) * 1000.0)
        return encode_sign_magnitude(permille, sign_bit=10)

    def is_moving(self) -> bool:
        return abs(self.velocity_rad_s) > (2.0 * RAD_PER_STEP)

    def step(self, dt_s: float) -> None:
        if dt_s <= 0.0:
            return
        if not self.torque_enabled:
            # Passive viscous damping with zero motor torque.
            decay = math.exp(-self.passive_damping * dt_s)
            self.velocity_rad_s *= decay
            if abs(self.velocity_rad_s) < 1e-6:
                self.velocity_rad_s = 0.0
            next_pos = self.position_rad + self.velocity_rad_s * dt_s
            self.position_rad = max(self.hard_min_rad, min(self.hard_max_rad, next_pos))
            if self.position_rad in (self.hard_min_rad, self.hard_max_rad):
                self.velocity_rad_s = 0.0
            self.load_normalized = 0.0
            return

        err = self.goal_rad - self.position_rad
        if abs(err) <= 0.5 * RAD_PER_STEP and abs(self.velocity_rad_s) <= 2.0 * RAD_PER_STEP:
            self.position_rad = max(self.hard_min_rad, min(self.hard_max_rad, self.goal_rad))
            self.velocity_rad_s = 0.0
            gravity_hold = self.gravity_coeff * math.sin(self.position_rad)
            self.load_normalized = max(-1.0, min(1.0, gravity_hold))
            return

        # PD velocity target bounded by servo max angular speed.
        desired_vel = self.kp * err - self.kd * self.velocity_rad_s * 0.1
        desired_vel = max(-self.max_speed_rad_s, min(self.max_speed_rad_s, desired_vel))

        # Prevent overshoot across a discrete substep.
        max_step_vel = abs(err) / dt_s
        if abs(desired_vel) > max_step_vel:
            desired_vel = math.copysign(max_step_vel, err)

        next_pos = self.position_rad + desired_vel * dt_s
        clamped_pos = max(self.hard_min_rad, min(self.hard_max_rad, next_pos))
        actual_vel = (clamped_pos - self.position_rad) / dt_s
        self.position_rad = clamped_pos
        self.velocity_rad_s = actual_vel

        # Normalized load combines tracking effort and gravity holding torque.
        tracking_effort = max(-0.8, min(0.8, (self.kp * err) / (self.max_speed_rad_s * 4.0)))
        gravity_hold = self.gravity_coeff * math.sin(self.position_rad)
        self.load_normalized = max(-1.0, min(1.0, tracking_effort + gravity_hold))


class So101JointModel:
    """Deterministic 6-DOF SO-101 arm dynamics model (servo IDs 1..6)."""

    def __init__(self, joints: list[JointDynamics] | None = None) -> None:
        if joints is None:
            joints = [
                JointDynamics(
                    servo_id=1,
                    name="shoulder_pan",
                    hard_min_rad=-2.60,
                    hard_max_rad=2.60,
                    max_speed_rad_s=4.5,
                    gravity_coeff=0.0,
                ),
                JointDynamics(
                    servo_id=2,
                    name="shoulder_lift",
                    hard_min_rad=-2.20,
                    hard_max_rad=2.20,
                    max_speed_rad_s=4.0,
                    gravity_coeff=0.18,
                ),
                JointDynamics(
                    servo_id=3,
                    name="elbow_flex",
                    hard_min_rad=-2.20,
                    hard_max_rad=2.20,
                    max_speed_rad_s=4.5,
                    gravity_coeff=0.12,
                ),
                JointDynamics(
                    servo_id=4,
                    name="wrist_flex",
                    hard_min_rad=-2.20,
                    hard_max_rad=2.20,
                    max_speed_rad_s=5.0,
                    gravity_coeff=0.05,
                ),
                JointDynamics(
                    servo_id=5,
                    name="wrist_roll",
                    hard_min_rad=-3.00,
                    hard_max_rad=3.05,
                    max_speed_rad_s=6.0,
                    gravity_coeff=0.0,
                ),
                JointDynamics(
                    servo_id=6,
                    name="gripper",
                    hard_min_rad=-0.40,
                    hard_max_rad=2.10,
                    max_speed_rad_s=6.0,
                    gravity_coeff=0.0,
                ),
            ]
        self._joints: dict[int, JointDynamics] = {j.servo_id: j for j in joints}
        self._sim_time_s: float = 0.0

    @property
    def sim_time_s(self) -> float:
        return self._sim_time_s

    @property
    def servo_ids(self) -> tuple[int, ...]:
        return tuple(self._joints.keys())

    def joint(self, servo_id: int) -> JointDynamics:
        return self._joints[servo_id]

    def step(self, dt_s: float, *, substeps: int = 4) -> None:
        """Advance all 6 joints deterministically by ``dt_s`` seconds."""
        if dt_s <= 0.0:
            return
        n = max(1, int(substeps))
        sub_dt = dt_s / n
        for _ in range(n):
            for j in self._joints.values():
                j.step(sub_dt)
        self._sim_time_s += dt_s

    def positions_rad(self) -> dict[int, float]:
        return {sid: j.position_rad for sid, j in self._joints.items()}

    def velocities_rad_s(self) -> dict[int, float]:
        return {sid: j.velocity_rad_s for sid, j in self._joints.items()}

    def loads(self) -> dict[int, float]:
        return {sid: j.load_normalized for sid, j in self._joints.items()}
