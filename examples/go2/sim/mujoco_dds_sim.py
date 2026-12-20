#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-only
"""Deterministic headless MuJoCo + CycloneDDS simulator for Unitree Go2 and G1.

Builds self-contained MJCF models in memory via `mujoco.MjModel.from_xml_string`
(no external meshes, no GPU/EGL context required), steps rigid-body physics with
gravity and a PD standing controller, and publishes real CycloneDDS CDR messages
on `rt/sportmodestate` and `rt/lowstate` over loopback `127.0.0.1`.

Usage:
    python3 examples/go2/sim/mujoco_dds_sim.py --robot go2 --domain-id 71
    python3 examples/go2/sim/mujoco_dds_sim.py --robot g1  --domain-id 72
"""

import argparse
import math
import os
import signal
import sys
import time
from dataclasses import dataclass

# Configure loopback CycloneDDS BEFORE importing cyclonedds so the C runtime
# binds 127.0.0.1 deterministically on multi-homed hosts and CI runners.
def _configure_cyclonedds_loopback(iface: str) -> None:
    if "CYCLONEDDS_URI" in os.environ:
        return
    os.environ["CYCLONEDDS_URI"] = (
        "<CycloneDDS><Domain><General>"
        "<Interfaces>"
        f'<NetworkInterface address="{iface}" multicast="true"/>'
        "</Interfaces>"
        "<AllowMulticast>true</AllowMulticast>"
        "</General></Domain></CycloneDDS>"
    )


# ---------------------------------------------------------------------------
# Self-contained MJCF models (no external assets, headless CPU physics)
# ---------------------------------------------------------------------------

def _go2_mjcf() -> str:
    legs = [
        ("FR", 0.19, -0.05, -0.08),
        ("FL", 0.19, 0.05, 0.08),
        ("RR", -0.19, -0.05, -0.08),
        ("RL", -0.19, 0.05, 0.08),
    ]
    leg_bodies = []
    actuators = []
    foot_sensors = []
    for name, hx, hy, hip_off in legs:
        leg_bodies.append(
            f"""
            <body name="{name}_hip" pos="{hx} {hy} 0">
              <inertial pos="0 0 0" mass="0.6" diaginertia="0.002 0.002 0.002"/>
              <joint name="{name}_hip_joint" type="hinge" axis="1 0 0" range="-0.8 0.8" damping="0.5"/>
              <geom type="capsule" fromto="0 0 0 0 {hip_off} 0" size="0.03" rgba="0.3 0.3 0.3 1"/>
              <body name="{name}_thigh" pos="0 {hip_off} 0">
                <inertial pos="0 0 -0.10" mass="1.1" diaginertia="0.005 0.005 0.002"/>
                <joint name="{name}_thigh_joint" type="hinge" axis="0 1 0" range="-1.5 2.5" damping="0.5"/>
                <geom type="capsule" fromto="0 0 0 0 0 -0.21" size="0.025" rgba="0.4 0.4 0.4 1"/>
                <body name="{name}_calf" pos="0 0 -0.21">
                  <inertial pos="0 0 -0.10" mass="0.3" diaginertia="0.002 0.002 0.001"/>
                  <joint name="{name}_calf_joint" type="hinge" axis="0 1 0" range="-2.7 -0.5" damping="0.5"/>
                  <geom type="capsule" fromto="0 0 0 0 0 -0.21" size="0.018" rgba="0.5 0.5 0.5 1"/>
                  <body name="{name}_foot" pos="0 0 -0.21">
                    <geom name="{name}_foot_geom" type="sphere" size="0.022" friction="1.0 0.005 0.0001"/>
                    <site name="{name}_foot_site" pos="0 0 0" size="0.024"/>
                  </body>
                </body>
              </body>
            </body>
            """
        )
        actuators.append(f'<motor name="{name}_hip_act" joint="{name}_hip_joint" ctrlrange="-25 25"/>')
        actuators.append(f'<motor name="{name}_thigh_act" joint="{name}_thigh_joint" ctrlrange="-35 35"/>')
        actuators.append(f'<motor name="{name}_calf_act" joint="{name}_calf_joint" ctrlrange="-45 45"/>')
        foot_sensors.append(f'<touch name="{name}_touch" site="{name}_foot_site"/>')

    return f"""
    <mujoco model="unitree_go2_headless">
      <compiler angle="radian"/>
      <option timestep="0.005" gravity="0 0 -9.81" integrator="implicitfast"/>
      <worldbody>
        <geom name="floor" type="plane" size="10 10 0.1" friction="1.0 0.005 0.0001"/>
        <body name="trunk" pos="0 0 0.36">
          <freejoint name="root"/>
          <inertial pos="0 0 0" mass="7.0" diaginertia="0.08 0.25 0.28"/>
          <geom type="box" size="0.18 0.09 0.05" rgba="0.2 0.2 0.2 1"/>
          <site name="imu" pos="0 0 0" size="0.01"/>
          {"".join(leg_bodies)}
        </body>
      </worldbody>
      <actuator>
        {"".join(actuators)}
      </actuator>
      <sensor>
        <framequat name="imu_quat" objtype="site" objname="imu"/>
        <gyro name="imu_gyro" site="imu"/>
        <accelerometer name="imu_accel" site="imu"/>
        {"".join(foot_sensors)}
      </sensor>
    </mujoco>
    """


def _g1_mjcf() -> str:
    # 29 actuated revolute joints:
    #   0..5   left leg  (hip_pitch, hip_roll, hip_yaw, knee, ankle_pitch, ankle_roll)
    #   6..11  right leg (hip_pitch, hip_roll, hip_yaw, knee, ankle_pitch, ankle_roll)
    #   12..14 waist     (yaw, roll, pitch)
    #   15..21 left arm  (shoulder_pitch, shoulder_roll, shoulder_yaw, elbow, wrist_roll, wrist_pitch, wrist_yaw)
    #   22..28 right arm (shoulder_pitch, shoulder_roll, shoulder_yaw, elbow, wrist_roll, wrist_pitch, wrist_yaw)
    def leg_xml(side: str, y_sign: float) -> str:
        hy = 0.10 * y_sign
        return f"""
        <body name="{side}_hip_pitch_link" pos="0 {hy} -0.05">
          <inertial pos="0 0 -0.05" mass="1.2" diaginertia="0.005 0.005 0.005"/>
          <joint name="{side}_hip_pitch" type="hinge" axis="0 1 0" range="-1.5 1.5" damping="1.5"/>
          <body name="{side}_hip_roll_link" pos="0 0 0">
            <inertial pos="0 0 -0.05" mass="0.8" diaginertia="0.003 0.003 0.003"/>
            <joint name="{side}_hip_roll" type="hinge" axis="1 0 0" range="-0.6 0.6" damping="1.5"/>
            <body name="{side}_hip_yaw_link" pos="0 0 -0.05">
              <inertial pos="0 0 -0.15" mass="2.2" diaginertia="0.015 0.015 0.005"/>
              <joint name="{side}_hip_yaw" type="hinge" axis="0 0 1" range="-0.8 0.8" damping="1.0"/>
              <geom type="capsule" fromto="0 0 0 0 0 -0.32" size="0.045"/>
              <body name="{side}_knee_link" pos="0 0 -0.32">
                <inertial pos="0 0 -0.16" mass="1.8" diaginertia="0.012 0.012 0.004"/>
                <joint name="{side}_knee" type="hinge" axis="0 1 0" range="-0.1 2.2" damping="1.5"/>
                <geom type="capsule" fromto="0 0 0 0 0 -0.32" size="0.038"/>
                <body name="{side}_ankle_pitch_link" pos="0 0 -0.32">
                  <inertial pos="0 0 -0.02" mass="0.4" diaginertia="0.002 0.002 0.002"/>
                  <joint name="{side}_ankle_pitch" type="hinge" axis="0 1 0" range="-0.8 0.8" damping="1.0"/>
                  <body name="{side}_foot_link" pos="0 0 -0.03">
                    <inertial pos="0.02 0 0" mass="0.7" diaginertia="0.004 0.004 0.004"/>
                    <joint name="{side}_ankle_roll" type="hinge" axis="1 0 0" range="-0.4 0.4" damping="1.0"/>
                    <geom type="box" pos="0.02 0 -0.015" size="0.11 0.055 0.015" friction="1.2 0.01 0.001"/>
                  </body>
                </body>
              </body>
            </body>
          </body>
        </body>
        """

    def arm_xml(side: str, y_sign: float) -> str:
        sy = 0.16 * y_sign
        return f"""
        <body name="{side}_shoulder_pitch_link" pos="0 {sy} 0.28">
          <inertial pos="0 0 0" mass="0.5" diaginertia="0.002 0.002 0.002"/>
          <joint name="{side}_shoulder_pitch" type="hinge" axis="0 1 0" range="-2.5 2.5" damping="0.5"/>
          <body name="{side}_shoulder_roll_link" pos="0 0 0">
            <inertial pos="0 0 0" mass="0.4" diaginertia="0.002 0.002 0.002"/>
            <joint name="{side}_shoulder_roll" type="hinge" axis="1 0 0" range="-1.5 1.5" damping="0.5"/>
            <body name="{side}_shoulder_yaw_link" pos="0 0 -0.05">
              <inertial pos="0 0 -0.10" mass="0.7" diaginertia="0.004 0.004 0.002"/>
              <joint name="{side}_shoulder_yaw" type="hinge" axis="0 0 1" range="-1.5 1.5" damping="0.4"/>
              <geom type="capsule" fromto="0 0 0 0 0 -0.20" size="0.028"/>
              <body name="{side}_elbow_link" pos="0 0 -0.20">
                <inertial pos="0 0 -0.09" mass="0.5" diaginertia="0.003 0.003 0.001"/>
                <joint name="{side}_elbow" type="hinge" axis="0 1 0" range="-2.0 0.5" damping="0.4"/>
                <geom type="capsule" fromto="0 0 0 0 0 -0.18" size="0.024"/>
                <body name="{side}_wrist_roll_link" pos="0 0 -0.18">
                  <inertial pos="0 0 0" mass="0.15" diaginertia="0.0005 0.0005 0.0005"/>
                  <joint name="{side}_wrist_roll" type="hinge" axis="1 0 0" range="-1.5 1.5" damping="0.2"/>
                  <body name="{side}_wrist_pitch_link" pos="0 0 -0.02">
                    <inertial pos="0 0 0" mass="0.15" diaginertia="0.0005 0.0005 0.0005"/>
                    <joint name="{side}_wrist_pitch" type="hinge" axis="0 1 0" range="-1.0 1.0" damping="0.2"/>
                    <body name="{side}_wrist_yaw_link" pos="0 0 -0.02">
                      <inertial pos="0 0 0" mass="0.15" diaginertia="0.0005 0.0005 0.0005"/>
                      <joint name="{side}_wrist_yaw" type="hinge" axis="0 0 1" range="-1.0 1.0" damping="0.2"/>
                      <geom type="sphere" size="0.025"/>
                    </body>
                  </body>
                </body>
              </body>
            </body>
          </body>
        </body>
        """

    joint_names = [
        "L_hip_pitch", "L_hip_roll", "L_hip_yaw", "L_knee", "L_ankle_pitch", "L_ankle_roll",
        "R_hip_pitch", "R_hip_roll", "R_hip_yaw", "R_knee", "R_ankle_pitch", "R_ankle_roll",
        "waist_yaw", "waist_roll", "waist_pitch",
        "L_shoulder_pitch", "L_shoulder_roll", "L_shoulder_yaw", "L_elbow",
        "L_wrist_roll", "L_wrist_pitch", "L_wrist_yaw",
        "R_shoulder_pitch", "R_shoulder_roll", "R_shoulder_yaw", "R_elbow",
        "R_wrist_roll", "R_wrist_pitch", "R_wrist_yaw",
    ]
    actuators = [
        f'<motor name="{jn}_act" joint="{jn}" ctrlrange="-120 120"/>'
        for jn in joint_names
    ]

    return f"""
    <mujoco model="unitree_g1_headless">
      <compiler angle="radian"/>
      <option timestep="0.005" gravity="0 0 -9.81" integrator="implicitfast"/>
      <worldbody>
        <geom name="floor" type="plane" size="10 10 0.1" friction="1.2 0.01 0.001"/>
        <body name="pelvis" pos="0 0 0.79">
          <freejoint name="root"/>
          <inertial pos="0 0 0" mass="5.0" diaginertia="0.06 0.06 0.05"/>
          <geom type="box" size="0.09 0.12 0.06"/>
          <site name="imu" pos="0 0 0" size="0.01"/>
          {leg_xml("L", 1.0)}
          {leg_xml("R", -1.0)}
          <body name="waist_yaw_link" pos="0 0 0.06">
            <inertial pos="0 0 0.02" mass="1.0" diaginertia="0.005 0.005 0.005"/>
            <joint name="waist_yaw" type="hinge" axis="0 0 1" range="-1.0 1.0" damping="1.0"/>
            <body name="waist_roll_link" pos="0 0 0.03">
              <inertial pos="0 0 0.02" mass="1.0" diaginertia="0.005 0.005 0.005"/>
              <joint name="waist_roll" type="hinge" axis="1 0 0" range="-0.4 0.4" damping="1.0"/>
              <body name="torso_link" pos="0 0 0.03">
                <inertial pos="0 0 0.16" mass="8.0" diaginertia="0.12 0.10 0.08"/>
                <joint name="waist_pitch" type="hinge" axis="0 1 0" range="-0.5 0.5" damping="1.0"/>
                <geom type="box" pos="0 0 0.16" size="0.09 0.13 0.16"/>
                {arm_xml("L", 1.0)}
                {arm_xml("R", -1.0)}
              </body>
            </body>
          </body>
        </body>
      </worldbody>
      <actuator>
        {"".join(actuators)}
      </actuator>
      <sensor>
        <framequat name="imu_quat" objtype="site" objname="imu"/>
        <gyro name="imu_gyro" site="imu"/>
        <accelerometer name="imu_accel" site="imu"/>
      </sensor>
    </mujoco>
    """


def _quat_to_rpy(w: float, x: float, y: float, z: float) -> list[float]:
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (w * y - z * x)
    pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return [float(roll), float(pitch), float(yaw)]


def _rotate_world_to_body(quat_wxyz: list[float], vec_world: list[float]) -> list[float]:
    """Rotate a 3D vector from world coordinates into body coordinates (R(q)^T @ v)."""
    w, x, y, z = quat_wxyz
    norm = math.sqrt(w * w + x * x + y * y + z * z)
    if norm > 0.0:
        w, x, y, z = w / norm, x / norm, y / norm, z / norm
    # Conjugate quaternion q^-1 = (w, -x, -y, -z)
    ux, uy, uz = -x, -y, -z
    vx, vy, vz = vec_world
    tx = 2.0 * (uy * vz - uz * vy)
    ty = 2.0 * (uz * vx - ux * vz)
    tz = 2.0 * (ux * vy - uy * vx)
    bx = vx + w * tx + (uy * tz - uz * ty)
    by = vy + w * ty + (uz * tx - ux * tz)
    bz = vz + w * tz + (ux * ty - uy * tx)
    return [float(bx), float(by), float(bz)]


def main() -> int:
    parser = argparse.ArgumentParser(description="Headless MuJoCo + CycloneDDS Unitree simulator")
    parser.add_argument("--robot", choices=["go2", "g1"], required=True)
    parser.add_argument("--domain-id", type=int, default=0)
    parser.add_argument("--iface", type=str, default="127.0.0.1")
    parser.add_argument("--rate", type=float, default=50.0, help="Publish rate in Hz")
    parser.add_argument("--duration", type=float, default=0.0, help="Seconds to run (0 = until signal)")
    args = parser.parse_args()

    _configure_cyclonedds_loopback(args.iface)

    import mujoco
    from cyclonedds.core import Policy, Qos
    from cyclonedds.domain import DomainParticipant
    from cyclonedds.idl import IdlStruct
    import cyclonedds.idl.types as t
    from cyclonedds.pub import DataWriter
    from cyclonedds.topic import Topic

    # -----------------------------------------------------------------------
    # CycloneDDS IDL structs (exact Unitree ROS 2 wire type names & layouts)
    # -----------------------------------------------------------------------
    @dataclass
    class TimeSpec_(IdlStruct, typename="unitree_go::msg::dds_::TimeSpec_"):
        sec: t.int32
        nanosec: t.uint32

    @dataclass
    class Go2IMUState_(IdlStruct, typename="unitree_go::msg::dds_::IMUState_"):
        quaternion: t.array[t.float32, 4]
        gyroscope: t.array[t.float32, 3]
        accelerometer: t.array[t.float32, 3]
        rpy: t.array[t.float32, 3]
        temperature: t.int8

    @dataclass
    class SportModeState_(IdlStruct, typename="unitree_go::msg::dds_::SportModeState_"):
        stamp: TimeSpec_
        error_code: t.uint32
        imu_state: Go2IMUState_
        mode: t.uint8
        progress: t.float32
        gait_type: t.uint8
        foot_raise_height: t.float32
        position: t.array[t.float32, 3]
        body_height: t.float32
        velocity: t.array[t.float32, 3]
        yaw_speed: t.float32
        range_obstacle: t.array[t.float32, 4]
        foot_force: t.array[t.int16, 4]
        foot_position_body: t.array[t.float32, 12]
        foot_speed_body: t.array[t.float32, 12]

    @dataclass
    class Go2MotorState_(IdlStruct, typename="unitree_go::msg::dds_::MotorState_"):
        mode: t.uint8
        q: t.float32
        dq: t.float32
        ddq: t.float32
        tau_est: t.float32
        q_raw: t.float32
        dq_raw: t.float32
        ddq_raw: t.float32
        temperature: t.int8
        lost: t.uint32
        reserve: t.array[t.uint32, 2]

    @dataclass
    class Go2BmsState_(IdlStruct, typename="unitree_go::msg::dds_::BmsState_"):
        version_high: t.uint8
        version_low: t.uint8
        status: t.uint8
        soc: t.uint8
        current: t.int32
        cycle: t.uint16
        bq_ntc: t.array[t.int8, 2]
        mcu_ntc: t.array[t.int8, 2]
        cell_vol: t.array[t.uint16, 15]

    @dataclass
    class Go2LowState_(IdlStruct, typename="unitree_go::msg::dds_::LowState_"):
        head: t.array[t.uint8, 2]
        level_flag: t.uint8
        frame_reserve: t.uint8
        sn: t.array[t.uint32, 2]
        version: t.array[t.uint32, 2]
        bandwidth: t.uint16
        imu_state: Go2IMUState_
        motor_state: t.array[Go2MotorState_, 20]
        bms_state: Go2BmsState_
        foot_force: t.array[t.int16, 4]
        foot_force_est: t.array[t.int16, 4]
        tick: t.uint32
        wireless_remote: t.array[t.uint8, 40]
        bit_flag: t.uint8
        adc_reel: t.float32
        temperature_ntc1: t.int8
        temperature_ntc2: t.int8
        power_v: t.float32
        power_a: t.float32
        fan_frequency: t.array[t.uint16, 4]
        reserve: t.uint32
        crc: t.uint32

    @dataclass
    class HgIMUState_(IdlStruct, typename="unitree_hg::msg::dds_::IMUState_"):
        quaternion: t.array[t.float32, 4]
        gyroscope: t.array[t.float32, 3]
        accelerometer: t.array[t.float32, 3]
        rpy: t.array[t.float32, 3]
        temperature: t.int16

    @dataclass
    class HgMotorState_(IdlStruct, typename="unitree_hg::msg::dds_::MotorState_"):
        mode: t.uint8
        q: t.float32
        dq: t.float32
        ddq: t.float32
        tau_est: t.float32
        temperature: t.array[t.int16, 2]
        vol: t.float32
        sensor: t.array[t.uint32, 2]
        motorstate: t.uint32
        reserve: t.array[t.uint32, 4]

    @dataclass
    class HgLowState_(IdlStruct, typename="unitree_hg::msg::dds_::LowState_"):
        version: t.array[t.uint32, 2]
        mode_pr: t.uint8
        mode_machine: t.uint8
        tick: t.uint32
        imu_state: HgIMUState_
        motor_state: t.array[HgMotorState_, 35]
        wireless_remote: t.array[t.uint8, 40]
        reserve: t.array[t.uint32, 4]
        crc: t.uint32

    # -----------------------------------------------------------------------
    # Build MuJoCo model & standing controller targets
    # -----------------------------------------------------------------------
    if args.robot == "go2":
        model = mujoco.MjModel.from_xml_string(_go2_mjcf())
        n_act = 12
        q_target = [0.0, 0.75, -1.45] * 4
        kp = [45.0, 60.0, 70.0] * 4
        kd = [2.5, 3.5, 4.0] * 4
    else:
        model = mujoco.MjModel.from_xml_string(_g1_mjcf())
        n_act = 29
        q_target = [0.0] * n_act
        # Slight natural knee/hip bend for stable upright stance
        q_target[0] = -0.15  # L_hip_pitch
        q_target[3] = 0.30   # L_knee
        q_target[4] = -0.15  # L_ankle_pitch
        q_target[6] = -0.15  # R_hip_pitch
        q_target[9] = 0.30   # R_knee
        q_target[10] = -0.15 # R_ankle_pitch
        kp = [140.0] * 12 + [120.0] * 3 + [40.0] * 14
        kd = [10.0] * 12 + [8.0] * 3 + [3.0] * 14

    data = mujoco.MjData(model)
    assert model.nu == n_act, f"expected {n_act} actuators, got {model.nu}"
    for i in range(n_act):
        jnt_id = int(model.actuator_trnid[i, 0])
        if bool(model.jnt_limited[jnt_id]):
            lo, hi = float(model.jnt_range[jnt_id, 0]), float(model.jnt_range[jnt_id, 1])
            assert lo <= q_target[i] <= hi, (
                f"standing target q_target[{i}]={q_target[i]} outside joint {jnt_id} "
                f"range [{lo}, {hi}]"
            )
        data.qpos[7 + i] = q_target[i]
    mujoco.mj_forward(model, data)

    # -----------------------------------------------------------------------
    # CycloneDDS participant & writers (BestEffort to match bridge config)
    # -----------------------------------------------------------------------
    qos = Qos(Policy.Reliability.BestEffort)
    participant = DomainParticipant(args.domain_id)
    sport_topic = Topic(participant, "rt/sportmodestate", SportModeState_, qos=qos)
    sport_writer = DataWriter(participant, sport_topic, qos=qos)

    if args.robot == "go2":
        low_topic = Topic(participant, "rt/lowstate", Go2LowState_, qos=qos)
    else:
        low_topic = Topic(participant, "rt/lowstate", HgLowState_, qos=qos)
    low_writer = DataWriter(participant, low_topic, qos=qos)

    stop = False

    def _handle_sig(_signum: int, _frame: object) -> None:
        nonlocal stop
        stop = True

    signal.signal(signal.SIGINT, _handle_sig)
    signal.signal(signal.SIGTERM, _handle_sig)

    print(
        f"READY robot={args.robot} domain={args.domain_id} iface={args.iface}",
        flush=True,
    )

    dt = float(model.opt.timestep)
    pub_period = 1.0 / max(args.rate, 1.0)
    steps_per_pub = max(1, int(round(pub_period / dt)))
    t0 = time.monotonic()
    next_tick = t0 + pub_period
    tick = 0

    while not stop:
        for _ in range(steps_per_pub):
            for i in range(n_act):
                q = float(data.qpos[7 + i])
                dq = float(data.qvel[6 + i])
                tau = kp[i] * (q_target[i] - q) - kd[i] * dq
                lo, hi = float(model.actuator_ctrlrange[i, 0]), float(model.actuator_ctrlrange[i, 1])
                data.ctrl[i] = max(lo, min(hi, tau))
            mujoco.mj_step(model, data)

        # Recompute kinematics, accelerations, and sensors at the post-step
        # state so qpos, qvel, qacc, sensordata, and data.time all come from
        # the exact same integrated timestep.
        mujoco.mj_forward(model, data)

        tick += 1
        sim_sec = int(data.time)
        sim_nsec = int((data.time - sim_sec) * 1e9)

        # Sensor reads: framequat (4), gyro (3), accel (3), plus 4 foot touch for go2
        quat = [float(data.sensordata[i]) for i in range(4)]
        gyro = [float(data.sensordata[4 + i]) for i in range(3)]
        accel = [float(data.sensordata[7 + i]) for i in range(3)]
        rpy = _quat_to_rpy(quat[0], quat[1], quat[2], quat[3])

        if args.robot == "go2":
            foot_force = [int(max(-32768, min(32767, round(float(data.sensordata[10 + i]))))) for i in range(4)]
        else:
            foot_force = [0, 0, 0, 0]

        pos = [float(data.qpos[0]), float(data.qpos[1]), float(data.qpos[2])]
        vel_world = [float(data.qvel[0]), float(data.qvel[1]), float(data.qvel[2])]
        vel = _rotate_world_to_body(quat, vel_world)
        yaw_speed = float(data.qvel[5])

        go2_imu = Go2IMUState_(
            quaternion=quat,
            gyroscope=gyro,
            accelerometer=accel,
            rpy=rpy,
            temperature=30,
        )

        sport_msg = SportModeState_(
            stamp=TimeSpec_(sec=sim_sec, nanosec=sim_nsec),
            error_code=0,
            imu_state=go2_imu,
            mode=1,
            progress=0.0,
            gait_type=0,
            foot_raise_height=0.0,
            position=pos,
            body_height=pos[2],
            velocity=vel,
            yaw_speed=yaw_speed,
            range_obstacle=[0.0, 0.0, 0.0, 0.0],
            foot_force=foot_force,
            foot_position_body=[0.0] * 12,
            foot_speed_body=[0.0] * 12,
        )
        sport_writer.write(sport_msg)

        if args.robot == "go2":
            motors = []
            for i in range(20):
                if i < 12:
                    motors.append(
                        Go2MotorState_(
                            mode=1,
                            q=float(data.qpos[7 + i]),
                            dq=float(data.qvel[6 + i]),
                            ddq=float(data.qacc[6 + i]),
                            tau_est=float(data.ctrl[i]),
                            q_raw=float(data.qpos[7 + i]),
                            dq_raw=float(data.qvel[6 + i]),
                            ddq_raw=float(data.qacc[6 + i]),
                            temperature=32,
                            lost=0,
                            reserve=[0, 0],
                        )
                    )
                else:
                    motors.append(
                        Go2MotorState_(
                            mode=0,
                            q=0.0,
                            dq=0.0,
                            ddq=0.0,
                            tau_est=0.0,
                            q_raw=0.0,
                            dq_raw=0.0,
                            ddq_raw=0.0,
                            temperature=0,
                            lost=0,
                            reserve=[0, 0],
                        )
                    )
            low_msg = Go2LowState_(
                head=[0xFE, 0xEF],
                level_flag=0xFF,
                frame_reserve=0,
                sn=[1, 0],
                version=[1, 0],
                bandwidth=0,
                imu_state=go2_imu,
                motor_state=motors,
                bms_state=Go2BmsState_(
                    version_high=1,
                    version_low=0,
                    status=2,
                    soc=95,
                    current=-1000,
                    cycle=10,
                    bq_ntc=[28, 28],
                    mcu_ntc=[29, 29],
                    cell_vol=[3900] * 15,
                ),
                foot_force=foot_force,
                foot_force_est=foot_force,
                tick=tick,
                wireless_remote=[0] * 40,
                bit_flag=0,
                adc_reel=0.0,
                temperature_ntc1=30,
                temperature_ntc2=30,
                power_v=29.6,
                power_a=3.5,
                fan_frequency=[1000, 1000, 1000, 1000],
                reserve=0,
                crc=0,
            )
            low_writer.write(low_msg)
        else:
            hg_imu = HgIMUState_(
                quaternion=quat,
                gyroscope=gyro,
                accelerometer=accel,
                rpy=rpy,
                temperature=310,
            )
            motors = []
            for i in range(35):
                if i < 29:
                    motors.append(
                        HgMotorState_(
                            mode=1,
                            q=float(data.qpos[7 + i]),
                            dq=float(data.qvel[6 + i]),
                            ddq=float(data.qacc[6 + i]),
                            tau_est=float(data.ctrl[i]),
                            temperature=[32, 33],
                            vol=48.0,
                            sensor=[0, 0],
                            motorstate=0,
                            reserve=[0, 0, 0, 0],
                        )
                    )
                else:
                    motors.append(
                        HgMotorState_(
                            mode=0,
                            q=0.0,
                            dq=0.0,
                            ddq=0.0,
                            tau_est=0.0,
                            temperature=[0, 0],
                            vol=0.0,
                            sensor=[0, 0],
                            motorstate=0,
                            reserve=[0, 0, 0, 0],
                        )
                    )
            low_msg = HgLowState_(
                version=[2, 0],
                mode_pr=0,
                mode_machine=5,
                tick=tick,
                imu_state=hg_imu,
                motor_state=motors,
                wireless_remote=[0] * 40,
                reserve=[0, 0, 0, 0],
                crc=0,
            )
            low_writer.write(low_msg)

        if args.duration > 0.0 and (time.monotonic() - t0) >= args.duration:
            break
        now = time.monotonic()
        sleep_s = next_tick - now
        if sleep_s > 0.0:
            time.sleep(sleep_s)
        next_tick += pub_period
        if next_tick < now:
            next_tick = now + pub_period

    return 0


if __name__ == "__main__":
    sys.exit(main())
