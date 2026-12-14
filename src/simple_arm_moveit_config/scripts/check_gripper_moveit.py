#!/usr/bin/env python3
"""Gripper in MoveIt: group `gripper`, states open/closed, end effector, collision model with fingers.
Needs: ros2 launch simple_arm_moveit_config demo.launch.py rviz:=false gripper:=true   (fake hardware)
The last step EXECUTES through MoveIt: gripper_controller serves control_msgs/GripperCommand, which MoveIt's controller manager drives.
Expected: RESULT: PASS."""
import sys
import time
import xml.etree.ElementTree as ET

import rclpy
from geometry_msgs.msg import Pose
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import CollisionObject, Constraints, JointConstraint, MotionPlanRequest, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene, GetStateValidity
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import String

fails = []
ARM = [f"joint_{i}" for i in range(1, 7)]
GRIPPER_LINKS = {"gripper_base", "finger_left", "finger_right"}


def check(ok, text):
    print(("  PASS  " if ok else "  FAIL  ") + text, flush=True)
    if not ok:
        fails.append(text)


class T(Node):
    def __init__(self):
        super().__init__("check_gripper_moveit")
        self.srdf = None
        self.pos = {}
        self.create_subscription(JointState, "/joint_states", lambda m: self.pos.update(zip(m.name, m.position)), 10)
        self.create_subscription(String, "/robot_description_semantic", lambda m: setattr(self, "srdf", m.data),
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        self.valid = self.create_client(GetStateValidity, "/check_state_validity")
        self.scene = self.create_client(ApplyPlanningScene, "/apply_planning_scene")
        self.mg = ActionClient(self, MoveGroup, "/move_action")

    def wait(self, fut, s=20.0):
        t0 = time.time()
        while not fut.done() and time.time() - t0 < s:
            rclpy.spin_once(self, timeout_sec=0.05)
        return fut.result() if fut.done() else None

    def state_valid(self, arm_q, finger):
        r = GetStateValidity.Request(group_name="arm")
        r.robot_state.joint_state.name = ARM + ["finger_left_joint"]
        r.robot_state.joint_state.position = list(arm_q) + [finger]
        x = self.wait(self.valid.call_async(r))
        return x.valid, sorted({b for c in x.contacts for b in (c.contact_body_1, c.contact_body_2)})

    def box(self, name, center, edge):
        o = CollisionObject(id=name)
        o.header.frame_id = "base_link"
        o.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[edge] * 3)]
        o.pose = Pose()
        o.pose.position.x, o.pose.position.y, o.pose.position.z = center
        o.pose.orientation.w = 1.0
        o.operation = CollisionObject.ADD
        ps = PlanningScene(is_diff=True)
        ps.world.collision_objects = [o]
        x = self.wait(self.scene.call_async(ApplyPlanningScene.Request(scene=ps)))
        return x is not None and x.success

    def remove(self, name):
        o = CollisionObject(id=name)
        o.operation = CollisionObject.REMOVE
        ps = PlanningScene(is_diff=True)
        ps.world.collision_objects = [o]
        self.wait(self.scene.call_async(ApplyPlanningScene.Request(scene=ps)))

    def plan(self, group, joints, execute=False):
        req = MotionPlanRequest(group_name=group, planner_id="", num_planning_attempts=1, allowed_planning_time=5.0,
                                max_velocity_scaling_factor=0.5, max_acceleration_scaling_factor=0.5)
        c = Constraints()
        for n, v in joints.items():
            c.joint_constraints.append(JointConstraint(joint_name=n, position=float(v), tolerance_above=1e-3, tolerance_below=1e-3, weight=1.0))
        req.goal_constraints = [c]
        goal = MoveGroup.Goal(request=req)
        goal.planning_options.plan_only = not execute
        gh = self.wait(self.mg.send_goal_async(goal))
        if gh is None or not gh.accepted:
            return None
        return self.wait(gh.get_result_async(), 30.0)


def main():
    rclpy.init()
    t = T()
    t0 = time.time()
    while (t.srdf is None or not t.valid.service_is_ready() or not t.mg.server_is_ready()) and time.time() - t0 < 30:
        rclpy.spin_once(t, timeout_sec=0.1)
    check(t.srdf is not None and t.valid.service_is_ready() and t.mg.server_is_ready(),
          "move_group is up (start demo.launch.py gripper:=true)")
    if fails:
        sys.exit(1)

    print("SRDF (as published by move_group)")
    root = ET.fromstring(t.srdf[t.srdf.index("<robot"):])
    check(any(g.get("name") == "gripper" and [j.get("name") for j in g.findall("joint")] == ["finger_left_joint"] for g in root.findall("group")),
          "group gripper = joint finger_left_joint (finger_right_joint follows by mimic)")
    states = {gs.get("name"): float(gs.find("joint").get("value")) for gs in root.findall("group_state") if gs.get("group") == "gripper"}
    check(states == {"open": 0.03, "closed": 0.0}, f"group states of gripper: {states}")
    check(any(e.get("parent_link") == "link_6" and e.get("group") == "gripper" for e in root.findall("end_effector")),
          "end effector gripper on link_6")

    print("state validity (arm at home, 'tool_tcp' flange at 0.82 m)")
    home = [0.0] * 6
    for f, name in ((0.03, "open 0.03"), (0.0, "closed 0.0")):
        ok, _ = t.state_valid(home, f)
        check(ok, f"fingers {name}: valid")

    print("the fingers are in MoveIt's collision model: a 5 cm cube at gripper_tcp (0.075 m above the flange)")
    ctr = (0.0, 0.0, 0.82 + 0.075)
    check(t.box("cube_test", ctr, 0.05), "cube added to the planning scene")
    ok_open, c_open = t.state_valid(home, 0.03)
    ok_closed, c_closed = t.state_valid(home, 0.0)
    check(ok_open, f"open fingers straddle the cube: valid (contacts {c_open})")
    check(not ok_closed and bool(GRIPPER_LINKS & set(c_closed)), f"closed fingers hit the cube: invalid, contact with {c_closed}")
    t.remove("cube_test")
    ok, _ = t.state_valid(home, 0.0)
    check(ok, "cube removed: closed fingers valid again")

    print("planning (plan only, no execution)")
    for goal, name in ((0.03, "open"), (0.0, "closed")):
        r = t.plan("gripper", {"finger_left_joint": goal})
        ok = r is not None and r.result.error_code.val == 1 and r.result.planned_trajectory.joint_trajectory.points
        end = r.result.planned_trajectory.joint_trajectory.points[-1].positions if ok else None
        names = r.result.planned_trajectory.joint_trajectory.joint_names if ok else []
        if not ok:
            print(f"        error_code {None if r is None else r.result.error_code.val}")
        check(ok and "finger_left_joint" in names and abs(end[names.index("finger_left_joint")] - goal) < 2e-3,
              f"group gripper plans to {name} ({goal} m)" + (f", {len(r.result.planned_trajectory.joint_trajectory.points)} points" if ok else ""))
    r = t.plan("arm", {"joint_2": 0.4, "joint_3": 0.4, "joint_5": 0.4})
    check(r is not None and r.result.error_code.val == 1, "group arm still plans with the gripper attached")

    print("execution through MoveIt (the fingers MOVE, fake hardware)")
    for goal, name in ((0.03, "open"), (0.0, "closed")):
        r = t.plan("gripper", {"finger_left_joint": goal}, execute=True)
        code = None if r is None else r.result.error_code.val
        end = time.time() + 1.0
        while time.time() < end:
            rclpy.spin_once(t, timeout_sec=0.05)
        left, right = t.pos.get("finger_left_joint", 9.0), t.pos.get("finger_right_joint", 9.0)
        check(code == 1 and abs(left - goal) < 3e-3 and abs(right - goal) < 3e-3,
              f"MoveIt executes {name}: error_code {code}, fingers {left:.4f} / {right:.4f} m (goal {goal})")

    t.destroy_node()
    rclpy.shutdown()
    print("\nRESULT: PASS" if not fails else f"\nRESULT: FAIL ({len(fails)} problem(s))")
    sys.exit(0 if not fails else 1)


if __name__ == "__main__":
    main()
