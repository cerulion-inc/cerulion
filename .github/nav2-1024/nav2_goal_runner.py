#!/usr/bin/env python3
"""Drive Nav2 TB3 simulation from the stock spawn (-2.0, -0.5) to (-0.5, -0.5).

Order: wait for odom, wait for amcl active, publish /initialpose at the stock
spawn point until AMCL answers on /amcl_pose, then wait for planner_server,
controller_server and bt_navigator active, then send the goal.
Prints DRIVER_STEP lines and one GOAL_RESULT line.
"""
import math
import sys
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node


STATUS_NAMES = {
    GoalStatus.STATUS_UNKNOWN: "UNKNOWN",
    GoalStatus.STATUS_ACCEPTED: "ACCEPTED",
    GoalStatus.STATUS_EXECUTING: "EXECUTING",
    GoalStatus.STATUS_CANCELING: "CANCELING",
    GoalStatus.STATUS_SUCCEEDED: "SUCCEEDED",
    GoalStatus.STATUS_CANCELED: "CANCELED",
    GoalStatus.STATUS_ABORTED: "ABORTED",
}

SPAWN = (-2.0, -0.5)


class Nav2GoalDriver(Node):
    def __init__(self):
        super().__init__("nav2_goal_driver")
        self.odom = None
        self.amcl = None
        self.create_subscription(Odometry, "/odom", self._on_odom, 10)
        self.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self._on_amcl, 10)
        self.init_pub = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
        self.nav_client = ActionClient(self, NavigateToPose, "navigate_to_pose")

    def _on_odom(self, msg):
        self.odom = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    def _on_amcl(self, msg):
        self.amcl = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    def wait_active(self, node_name, timeout_s=60.0):
        cli = self.create_client(GetState, f"/{node_name}/get_state")
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            if cli.wait_for_service(timeout_sec=1.0):
                fut = cli.call_async(GetState.Request())
                rclpy.spin_until_future_complete(self, fut, timeout_sec=3.0)
                if fut.done() and fut.result() is not None:
                    if fut.result().current_state.id == 3:
                        return True
            rclpy.spin_once(self, timeout_sec=0.2)
        return False

    def publish_initial_pose(self):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = SPAWN[0]
        msg.pose.pose.position.y = SPAWN[1]
        msg.pose.pose.orientation.w = 1.0
        msg.pose.covariance[0] = 0.25
        msg.pose.covariance[7] = 0.25
        msg.pose.covariance[35] = 0.0685
        self.init_pub.publish(msg)


def step(msg):
    print(f"DRIVER_STEP t={time.strftime('%H:%M:%S')} {msg}", flush=True)


def result(run_id, text):
    print(f"GOAL_RESULT run={run_id} {text}", flush=True)


def main():
    run_id = sys.argv[1] if len(sys.argv) > 1 else "1"
    goal_x, goal_y = -0.5, -0.5

    rclpy.init()
    node = Nav2GoalDriver()

    t0 = time.monotonic()
    while node.odom is None and time.monotonic() - t0 < 60.0:
        rclpy.spin_once(node, timeout_sec=0.2)
    if node.odom is None:
        result(run_id, f"status=NO_ODOM elapsed={time.monotonic()-t0:.1f}s")
        rclpy.shutdown()
        sys.exit(2)
    step(f"odom received odom=({node.odom[0]:.3f},{node.odom[1]:.3f})")

    if not node.wait_active("amcl", timeout_s=60.0):
        result(run_id, f"status=LIFECYCLE_NOT_ACTIVE node=amcl elapsed={time.monotonic()-t0:.1f}s")
        rclpy.shutdown()
        sys.exit(3)
    step("amcl active")

    # initial pose at the stock spawn point, repeated until AMCL answers
    t_init = time.monotonic()
    pubs = 0
    while node.amcl is None and time.monotonic() - t_init < 40.0:
        node.publish_initial_pose()
        pubs += 1
        end = time.monotonic() + 0.5
        while node.amcl is None and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
    if node.amcl is None:
        result(run_id, f"status=NO_AMCL_POSE initial_pose_published={pubs} elapsed={time.monotonic()-t0:.1f}s")
        rclpy.shutdown()
        sys.exit(8)
    step(f"amcl_pose received after {pubs} initial pose publishes amcl=({node.amcl[0]:.3f},{node.amcl[1]:.3f})")

    for ln in ("planner_server", "controller_server", "bt_navigator"):
        if not node.wait_active(ln, timeout_s=60.0):
            result(run_id, f"status=LIFECYCLE_NOT_ACTIVE node={ln} elapsed={time.monotonic()-t0:.1f}s")
            rclpy.shutdown()
            sys.exit(3)
        step(f"{ln} active")

    start_odom = node.odom
    start_amcl = node.amcl

    if not node.nav_client.wait_for_server(timeout_sec=30.0):
        result(run_id, f"status=NO_ACTION_SERVER elapsed={time.monotonic()-t0:.1f}s")
        rclpy.shutdown()
        sys.exit(4)

    goal = NavigateToPose.Goal()
    goal.pose = PoseStamped()
    goal.pose.header.frame_id = "map"
    goal.pose.header.stamp = node.get_clock().now().to_msg()
    goal.pose.pose.position.x = goal_x
    goal.pose.pose.position.y = goal_y
    goal.pose.pose.orientation.w = 1.0

    t_goal = time.monotonic()
    step(f"sending goal ({goal_x},{goal_y})")
    send_fut = node.nav_client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, send_fut, timeout_sec=15.0)
    if not send_fut.done() or send_fut.result() is None:
        result(run_id, f"status=SEND_TIMEOUT elapsed={time.monotonic()-t_goal:.1f}s")
        rclpy.shutdown()
        sys.exit(5)

    gh = send_fut.result()
    if not gh.accepted:
        result(run_id, f"status=REJECTED elapsed={time.monotonic()-t_goal:.1f}s")
        rclpy.shutdown()
        sys.exit(6)
    step("goal accepted")

    res_fut = gh.get_result_async()
    deadline = time.monotonic() + 120.0
    while not res_fut.done() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.2)

    elapsed = time.monotonic() - t_goal
    if not res_fut.done() or res_fut.result() is None:
        fo = node.odom or (float("nan"), float("nan"))
        result(run_id, f"status=RESULT_TIMEOUT elapsed={elapsed:.1f}s last_odom=({fo[0]:.3f},{fo[1]:.3f})")
        rclpy.shutdown()
        sys.exit(7)

    code = res_fut.result().status
    sname = STATUS_NAMES.get(code, f"CODE_{code}")
    final_odom = node.odom or (float("nan"), float("nan"))
    final_amcl = node.amcl
    dist_odom = math.hypot(final_odom[0] - goal_x, final_odom[1] - goal_y)
    amcl_txt = "none" if final_amcl is None else f"({final_amcl[0]:.3f},{final_amcl[1]:.3f})"
    dist_amcl = float("nan") if final_amcl is None else math.hypot(final_amcl[0] - goal_x, final_amcl[1] - goal_y)

    result(
        run_id,
        f"status={sname} code={code} elapsed={elapsed:.1f}s "
        f"start_odom=({start_odom[0]:.3f},{start_odom[1]:.3f}) "
        f"final_odom=({final_odom[0]:.3f},{final_odom[1]:.3f}) dist_odom={dist_odom:.3f}m "
        f"start_amcl=({start_amcl[0]:.3f},{start_amcl[1]:.3f}) final_amcl={amcl_txt} dist_amcl={dist_amcl:.3f}m",
    )
    rclpy.shutdown()
    sys.exit(0 if code == GoalStatus.STATUS_SUCCEEDED else 1)


if __name__ == "__main__":
    main()
