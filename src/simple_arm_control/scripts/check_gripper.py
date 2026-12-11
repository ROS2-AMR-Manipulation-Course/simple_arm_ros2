#!/usr/bin/env python3
"""Gripper check: gripper_controller active, open / partial / over-limit goals, the mimic finger follows, the arm still moves.

Needs the fake bring-up WITH the gripper:  ros2 launch simple_arm_control fake.launch.py rviz:=false gripper:=true
Sends goals to /gripper_controller/gripper_cmd (control_msgs/action/ParallelGripperCommand) and ends with the gripper closed.
Finger limits come from the URDF (joint.yaml), not from this file. The fake gripper has no physics: it copies the command.
"""
import sys
import time
import xml.etree.ElementTree as ET

import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory, ParallelGripperCommand
from controller_manager_msgs.srv import ListControllers
from rclpy.action import ActionClient
from rclpy.node import Node
from rcl_interfaces.srv import GetParameters
from rclpy.qos import QoSProfile, DurabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectoryPoint

LEFT, RIGHT = "finger_left_joint", "finger_right_joint"
TOL = 0.003            # m: a little looser than the controller goal tolerance (0.002 m)
fails = []


def report(ok, text):
    print(("  OK    " if ok else "  FAIL  ") + text)
    if not ok:
        fails.append(text)


class Check(Node):
    def __init__(self):
        super().__init__("check_gripper")
        self.pos = {}
        self.urdf = None
        self.create_subscription(JointState, "/joint_states", self.on_js, 10)
        self.create_subscription(String, "/robot_description", lambda m: setattr(self, "urdf", m.data),
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.grip = ActionClient(self, ParallelGripperCommand, "/gripper_controller/gripper_cmd")
        self.arm = ActionClient(self, FollowJointTrajectory, "/joint_trajectory_controller/follow_joint_trajectory")
        self.lc = self.create_client(ListControllers, "/controller_manager/list_controllers")

    def on_js(self, m):
        self.pos.update(dict(zip(m.name, m.position)))

    def spin(self, secs):
        t0 = time.time()
        while time.time() - t0 < secs:
            rclpy.spin_once(self, timeout_sec=0.05)

    def wait(self, fut, timeout=15.0):
        t0 = time.time()
        while not fut.done() and time.time() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.05)
        return fut.result() if fut.done() else None

    def move(self, opening):
        """Send a ParallelGripperCommand; returns (reached_goal, stalled, final position) or None."""
        g = ParallelGripperCommand.Goal()
        g.command.name = [LEFT]
        g.command.position = [float(opening)]
        h = self.wait(self.grip.send_goal_async(g))
        if h is None or not h.accepted:
            return None
        res = self.wait(h.get_result_async())
        if res is None:
            return None
        self.spin(0.3)
        return res.result.reached_goal, res.result.stalled, res.result.state.position


def main():
    rclpy.init()
    n = Check()
    print("1. Controllers and URDF")
    if not n.lc.wait_for_service(timeout_sec=10.0) or not n.grip.wait_for_server(timeout_sec=10.0):
        print("  FAIL  no controller_manager or /gripper_controller/gripper_cmd (start fake.launch.py with gripper:=true, same ROS_DOMAIN_ID)")
        sys.exit(1)
    states = {c.name: c.state for c in n.wait(n.lc.call_async(ListControllers.Request())).controller}
    report(all(states.get(k) == "active" for k in ("joint_state_broadcaster", "joint_trajectory_controller", "gripper_controller")),
           f"three controllers active ({states})")
    n.spin(1.0)
    root = ET.fromstring(n.urdf) if n.urdf else None
    lo = hi = None
    if root is not None:
        joints = {j.get("name"): j for j in root.findall("joint")}
        lim = joints[LEFT].find("limit")
        lo, hi = float(lim.get("lower")), float(lim.get("upper"))
        mimic = joints[RIGHT].find("mimic")
        report(mimic is not None and mimic.get("joint") == LEFT and float(mimic.get("multiplier")) == 1.0,
               f"{RIGHT} mimics {LEFT} (multiplier 1) in the URDF")
        report(joints[LEFT].get("type") == "prismatic" and lo < hi, f"{LEFT} is prismatic, limits [{lo:g}, {hi:g}] m (from joint.yaml)")
    else:
        report(False, "/robot_description not received")
        sys.exit(1)

    print("2. Open, partial, closed")
    for name, target in (("fully open", hi), ("half open", hi / 2.0), ("closed", lo)):
        r = n.move(target)
        if r is None:
            report(False, f"{name}: goal {target:.3f} m not accepted / no result")
            continue
        reached, stalled, _ = r
        left, right = n.pos.get(LEFT, 9.0), n.pos.get(RIGHT, 9.0)
        report(reached and abs(left - target) < TOL and abs(right - target) < TOL,
               f"{name}: goal {target:.3f} m -> left {left:.4f}, right {right:.4f}, reached_goal={reached}")

    print("3. Goal beyond the limit must not move the fingers beyond the limit")
    r = n.move(hi + 0.03)
    left, right = n.pos.get(LEFT, 9.0), n.pos.get(RIGHT, 9.0)
    print(f"      goal {hi + 0.03:.3f} m (limit {hi:.3f}): result {r[:2] if r else None}, left {left:.4f}, right {right:.4f}")
    report(left <= hi + 1e-3 and right <= hi + 1e-3, f"fingers stay within the limit {hi:g} m")
    n.move(lo)

    print("4. The arm still moves with the gripper fitted")
    n.spin(0.5)
    if not n.arm.wait_for_server(timeout_sec=5.0):
        report(False, "no arm action server")
    else:
        g = FollowJointTrajectory.Goal()
        g.trajectory.joint_names = [f"joint_{i}" for i in range(1, 7)]
        p = JointTrajectoryPoint()
        p.positions = [0.5, 0.3, -0.4, 0.2, 0.3, 0.1]
        p.time_from_start = Duration(sec=3)
        g.trajectory.points = [p]
        h = n.wait(n.arm.send_goal_async(g))
        res = n.wait(h.get_result_async(), 20.0) if h and h.accepted else None
        report(res is not None and res.result.error_code == 0, f"arm goal SUCCESSFUL (error_code {res.result.error_code if res else None})")
        g.trajectory.points[0].positions = [0.0] * 6
        h = n.wait(n.arm.send_goal_async(g))
        if h and h.accepted:
            n.wait(h.get_result_async(), 20.0)

    print("RESULT: PASS" if not fails else f"RESULT: FAIL ({len(fails)} problem(s))")
    n.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if not fails else 1)


if __name__ == "__main__":
    main()
