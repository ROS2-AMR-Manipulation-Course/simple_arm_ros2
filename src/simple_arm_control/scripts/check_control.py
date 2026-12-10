#!/usr/bin/env python3
"""Lesson 4 check: controllers active, valid goal reached, out-of-limit goal NOT reported as success.

Needs the fake bring-up running:  ros2 launch simple_arm_control fake.launch.py rviz:=false
It sends goals to /joint_trajectory_controller/follow_joint_trajectory and ends by returning to zero.
"""
import os
import sys
import time

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import ListControllers
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

JOINTS = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"]
ACTION = "/joint_trajectory_controller/follow_joint_trajectory"
GOOD = [0.5, 0.3, -0.4, 0.2, 0.3, 0.1]          # inside every limit
TOL = 0.02                                       # rad, a bit looser than the controller goal tolerance 0.01
fails = []


def report(ok, text):
    print(("  OK    " if ok else "  FAIL  ") + text)
    if not ok:
        fails.append(text)


class Check(Node):
    def __init__(self):
        super().__init__("check_control")
        self.pos = {}
        self.max_abs = {j: 0.0 for j in JOINTS}
        self.create_subscription(JointState, "/joint_states", self.on_js, 10)
        self.cm = self.create_client(ListControllers, "/controller_manager/list_controllers")
        self.ac = ActionClient(self, FollowJointTrajectory, ACTION)

    def on_js(self, msg):
        for n, p in zip(msg.name, msg.position):
            self.pos[n] = p
            if n in self.max_abs:
                self.max_abs[n] = max(self.max_abs[n], abs(p))

    def wait(self, fut, timeout):
        rclpy.spin_until_future_complete(self, fut, timeout_sec=timeout)
        return fut.result() if fut.done() else None

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def send(self, positions, seconds):
        """Return (accepted, error_code or None). error_code 0 = SUCCESSFUL."""
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = JOINTS
        pt = JointTrajectoryPoint()
        pt.positions = [float(v) for v in positions]
        pt.time_from_start = Duration(sec=int(seconds))
        goal.trajectory.points = [pt]
        handle = self.wait(self.ac.send_goal_async(goal), 5.0)
        if handle is None or not handle.accepted:
            return False, None
        res = self.wait(handle.get_result_async(), seconds + 10.0)
        return True, (res.result.error_code if res else None)


def main():
    rclpy.init()
    n = Check()

    print("1. Controllers")
    ready = n.cm.wait_for_service(timeout_sec=10.0)
    report(ready, "controller_manager service is up (is fake.launch.py running?)")
    if not ready:
        sys.exit(1)
    res = n.wait(n.cm.call_async(ListControllers.Request()), 5.0)
    states = {c.name: c.state for c in res.controller} if res else {}
    for name in ("joint_state_broadcaster", "joint_trajectory_controller"):
        report(states.get(name) == "active", f"{name} is {states.get(name, 'missing')}")
    report(n.ac.wait_for_server(timeout_sec=5.0), f"action server {ACTION} is up")
    n.spin_for(1.0)

    print("2. Valid goal is reached")
    accepted, code = n.send(GOOD, 3)
    report(accepted and code == FollowJointTrajectory.Result.SUCCESSFUL, f"goal accepted and SUCCESSFUL (error_code={code})")
    n.spin_for(0.5)
    err = max(abs(n.pos.get(j, 9.9) - t) for j, t in zip(JOINTS, GOOD))
    report(err <= TOL, f"/joint_states match the target, worst error {err:.4f} rad (tolerance {TOL})")

    print("3. Out-of-limit goal is not reported as success")
    share = get_package_share_directory("simple_arm_description")
    with open(os.path.join(share, "robots", "simple_arm", "joint.yaml")) as f:
        limit = float(yaml.safe_load(f)["joint_1"]["limit"]["upper"])
    n.max_abs["joint_1"] = 0.0
    bad = [limit + 2.0, 0, 0, 0, 0, 0]
    accepted, code = n.send(bad, 3)
    ok = (not accepted) or code != FollowJointTrajectory.Result.SUCCESSFUL
    report(ok, f"joint_1 = {bad[0]:.3f} rad (limit {limit:.3f}): accepted={accepted}, error_code={code}, not SUCCESSFUL")
    report(n.max_abs["joint_1"] <= limit + 0.01, f"joint_1 never went past its limit (max seen {n.max_abs['joint_1']:.3f} rad)")

    print("4. Back to zero")
    accepted, code = n.send([0.0] * 6, 4)
    report(accepted and code == FollowJointTrajectory.Result.SUCCESSFUL, f"returned to zero (error_code={code})")

    print("RESULT: PASS" if not fails else f"RESULT: FAIL ({len(fails)} problem(s))")
    n.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if not fails else 1)


if __name__ == "__main__":
    main()
