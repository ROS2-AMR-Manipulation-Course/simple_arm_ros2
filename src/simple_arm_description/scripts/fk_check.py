#!/usr/bin/env python3
"""Lesson 2: compare hand-derived forward kinematics with the TF tree.

For each test pose the script publishes /joint_states, reads the transform base_link -> tool_tcp
from TF (robot_state_publisher) and compares it with the closed-form formula in fk_hand().
Lengths come from joint.yaml (single source of truth). Pass = every pose within 1 mm.
Needs robot_state_publisher running: ros2 launch simple_arm_description fk_check.launch.py
"""
import math
import os
import sys
import time

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformListener

JOINTS = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"]
TOL_M = 0.001  # 1 mm

# name, joint angles in degrees (q1..q6). Chosen inside the joint limits.
POSES = [
    ("P0 zero pose",            [0, 0, 0, 0, 0, 0]),
    ("P1 arm horizontal",       [0, 90, 0, 0, 0, 0]),
    ("P2 elbow up, forearm up", [0, 90, -90, 0, 0, 0]),
    ("P3 yaw 90",               [90, 45, 45, 0, 0, 0]),
    ("P4 general, all joints",  [30, 30, 60, 45, -45, 90]),
]


def load_lengths():
    """Read the four lengths used by the formula from joint.yaml."""
    share = get_package_share_directory("simple_arm_description")
    with open(os.path.join(share, "robots", "simple_arm", "joint.yaml")) as f:
        j = yaml.safe_load(f)

    def z(name):
        return float(j[name]["origin"]["xyz"].split()[2])

    return {
        "d1": z("joint_1") + z("joint_2"),    # floor -> joint_2 (base + turret)
        "L2": z("joint_3"),                   # upper arm
        "L3": z("joint_4") + z("joint_5"),    # forearm + joint_4 -> joint_5
        "L4": z("joint_6") + z("tool_tcp_joint"),  # joint_5 -> tool_tcp
    }


def fk_hand(q_deg, L):
    """Closed-form position of tool_tcp in base_link. joint_6 does not move the tool point.

    Rotation about +y by a turns +z into (sin a, 0, cos a). Work in the arm plane, then yaw by q1.
    """
    q1, q2, q3, q4, q5, _q6 = [math.radians(v) for v in q_deg]
    a = q2 + q3                                   # forearm angle from vertical
    # tool vector (length L4) in the link_3 frame: joint_4 rolls about z, joint_5 pitches about y
    vx = L["L4"] * math.sin(q5) * math.cos(q4)
    vy = L["L4"] * math.sin(q5) * math.sin(q4)
    vz = L["L4"] * math.cos(q5)
    px = L["L2"] * math.sin(q2) + L["L3"] * math.sin(a) + vx * math.cos(a) + vz * math.sin(a)
    py = vy
    pz = (L["d1"] + L["L2"] * math.cos(q2) + L["L3"] * math.cos(a)
          - vx * math.sin(a) + vz * math.cos(a))
    return (px * math.cos(q1) - py * math.sin(q1),
            px * math.sin(q1) + py * math.cos(q1),
            pz)


class FkCheck(Node):
    def __init__(self):
        super().__init__("fk_check")
        self.pub = self.create_publisher(JointState, "joint_states", 10)
        self.buf = Buffer()
        self.listener = TransformListener(self.buf, self)

    def go_to(self, q_deg, seconds=1.0):
        """Publish the pose for a while so robot_state_publisher and TF settle."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            msg = JointState()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.name = JOINTS
            msg.position = [math.radians(v) for v in q_deg]
            self.pub.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.05)

    def tcp(self):
        t = self.buf.lookup_transform("base_link", "tool_tcp", Time()).transform.translation
        return (t.x, t.y, t.z)


def main():
    rclpy.init()
    node = FkCheck()
    L = load_lengths()
    print("lengths from joint.yaml: " + ", ".join(f"{k}={v:.3f}" for k, v in L.items()))
    print(f"{'pose':26s} {'hand x y z (m)':28s} {'TF x y z (m)':28s} err_mm")
    ok = True
    for name, q in POSES:
        node.go_to(q)
        try:
            tf = node.tcp()
        except Exception as e:  # TF not available: robot_state_publisher not running
            print(f"{name:26s} TF lookup failed: {e}")
            ok = False
            continue
        hand = fk_hand(q, L)
        err = math.dist(hand, tf)
        good = err <= TOL_M
        ok &= good
        print(f"{name:26s} {hand[0]:8.4f} {hand[1]:8.4f} {hand[2]:8.4f}  "
              f"{tf[0]:8.4f} {tf[1]:8.4f} {tf[2]:8.4f}  {err * 1000:6.3f} {'OK' if good else 'FAIL'}")
    print("RESULT: PASS (all poses within 1 mm)" if ok else "RESULT: FAIL")
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
