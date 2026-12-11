#!/usr/bin/env python3
"""Lesson 5 check against a running move_group (fake hardware). Exit 0 = all checks passed.

Same /move_action the RViz MotionPlanning panel uses. Checks:
  /compute_fk for tool_tcp at `ready`; OMPL plan; Pilz PTP plan; execute to `ready` and back to `home`
  (error < 1e-3 rad); MoveIt FK == TF at `ready` (within 1 mm); a box on the goal makes planning fail,
  and planning works again after the box is removed.
Start it with:  ros2 launch simple_arm_moveit_config demo.launch.py rviz:=false
"""
import math
import os
import sys
import time

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Pose
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (CollisionObject, Constraints, JointConstraint, MotionPlanRequest, MoveItErrorCodes,
                             PlanningOptions, PlanningScene, RobotState)
from moveit_msgs.srv import ApplyPlanningScene, GetPositionFK
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from tf2_ros import Buffer, TransformListener

JOINTS = [f"joint_{i}" for i in range(1, 7)]
HOME = [0.0] * 6
READY = [0.0, 0.4, 0.4, 0.0, 0.7, 0.0]       # must equal the `ready` state in config/simple_arm.srdf


class T(Node):
    def __init__(self):
        super().__init__("check_moveit")
        self.js = None
        self.create_subscription(JointState, "/joint_states", lambda m: setattr(self, "js", m), 10)
        self.ac = ActionClient(self, MoveGroup, "/move_action")
        self.fk = self.create_client(GetPositionFK, "/compute_fk")
        self.scene = self.create_client(ApplyPlanningScene, "/apply_planning_scene")
        self.buf = Buffer()
        self.tfl = TransformListener(self.buf, self)

    def wait(self, fut, timeout=60.0):
        t0 = time.time()
        while not fut.done() and time.time() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.1)
        return fut.result() if fut.done() else None

    def current(self):
        self.js = None
        t0 = time.time()
        while (self.js is None or not set(JOINTS) <= set(self.js.name)) and time.time() - t0 < 5:
            if self.js is not None:
                self.js = None
            rclpy.spin_once(self, timeout_sec=0.1)
        d = dict(zip(self.js.name, self.js.position))
        return [d[j] for j in JOINTS]

    def settle_error(self, q, tol=1e-3, timeout=5.0):
        t0 = time.time()
        while True:
            err = max(abs(a - b) for a, b in zip(self.current(), q))
            if err < tol or time.time() - t0 > timeout:
                return err
            time.sleep(0.2)

    def goal(self, q, execute, pipeline="ompl", planner="", scale=0.3, want_traj=False):
        req = MotionPlanRequest()
        req.group_name = "arm"
        req.pipeline_id = pipeline
        req.planner_id = planner
        req.num_planning_attempts = 3
        req.allowed_planning_time = 5.0
        req.max_velocity_scaling_factor = scale
        req.max_acceleration_scaling_factor = scale
        c = Constraints()
        for n, v in zip(JOINTS, q):
            c.joint_constraints.append(JointConstraint(joint_name=n, position=float(v), tolerance_above=1e-4,
                                                       tolerance_below=1e-4, weight=1.0))
        req.goal_constraints.append(c)
        g = MoveGroup.Goal()
        g.request = req
        g.planning_options = PlanningOptions(plan_only=not execute)
        gh = self.wait(self.ac.send_goal_async(g), 10)
        if gh is None or not gh.accepted:
            return -999
        res = self.wait(gh.get_result_async(), 120)
        if want_traj:
            return (res.result.error_code.val, res.result.planned_trajectory.joint_trajectory) if res else (-998, None)
        return res.result.error_code.val if res else -998

    def box(self, xyz, add):
        co = CollisionObject()
        co.header.frame_id = "world"
        co.id = "check_box"
        if add:
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = xyz
            pose.orientation.w = 1.0
            co.primitives.append(SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[0.10, 0.10, 0.10]))
            co.primitive_poses.append(pose)
            co.operation = CollisionObject.ADD
        else:
            co.operation = CollisionObject.REMOVE
        ps = PlanningScene(is_diff=True)
        ps.world.collision_objects.append(co)
        r = self.wait(self.scene.call_async(ApplyPlanningScene.Request(scene=ps)), 10)
        return bool(r and r.success)

    def tcp_tf(self):
        for _ in range(40):
            try:
                t = self.buf.lookup_transform("base_link", "tool_tcp", Time()).transform.translation
                return (t.x, t.y, t.z)
            except Exception:
                rclpy.spin_once(self, timeout_sec=0.1)
        return None


def main():
    rclpy.init()
    t = T()
    ok = True

    def check(name, cond, extra=""):
        nonlocal ok
        print(f"{'PASS' if cond else 'FAIL'}  {name} {extra}")
        ok = ok and cond

    if not t.ac.wait_for_server(30.0):
        print("FAIL  /move_action not available (is demo.launch.py running?)")
        return 1
    SUCCESS = MoveItErrorCodes.SUCCESS

    req = GetPositionFK.Request()
    req.header.frame_id = "world"
    req.fk_link_names = ["tool_tcp"]
    req.robot_state = RobotState(joint_state=JointState(name=JOINTS, position=READY))
    t.fk.wait_for_service(10.0)
    r = t.wait(t.fk.call_async(req), 10)
    good_fk = bool(r and r.error_code.val == SUCCESS and r.pose_stamped)
    p = r.pose_stamped[0].pose.position if good_fk else None
    check("compute_fk tool_tcp @ ready", good_fk, f"xyz=({p.x:.4f}, {p.y:.4f}, {p.z:.4f})" if p else "")

    check("OMPL plan to ready (plan only)", t.goal(READY, False) == SUCCESS)
    check("Pilz PTP plan to ready (plan only)", t.goal(READY, False, "pilz_industrial_motion_planner", "PTP") == SUCCESS)

    # velocity limit must come from joint.yaml through the URDF: plan joint_1 -> 2.0 rad at full scaling
    share = get_package_share_directory("simple_arm_description")
    with open(os.path.join(share, "robots", "simple_arm", "joint.yaml")) as f:
        vmax = float(yaml.safe_load(f)["joint_1"]["limit"]["velocity"])
    code, traj = t.goal([2.0, 0, 0, 0, 0, 0], False, scale=1.0, want_traj=True)
    if code == SUCCESS and traj is not None and traj.points:
        i = traj.joint_names.index("joint_1")
        peak = max(abs(pt.velocities[i]) for pt in traj.points)
        check("planned joint_1 speed equals joint.yaml limit", abs(peak - vmax) < 0.02 * vmax,
              f"(peak {peak:.3f} rad/s, joint.yaml {vmax:g} rad/s)")
    else:
        check("planned joint_1 speed equals joint.yaml limit", False, f"(plan failed, code={code})")

    check("execute to ready", t.goal(READY, True) == SUCCESS)
    err = t.settle_error(READY)
    check("final error to ready < 1e-3 rad", err < 1e-3, f"(err={err:.1e})")
    # Let the plant settle and TF catch up: Gazebo joints converge exponentially after "goal reached" (Lesson 11); fake hardware
    # needs no wait. Spin while waiting: a plain sleep would leave the TF buffer stale.
    t_wait = time.time()
    while time.time() - t_wait < 1.0:
        rclpy.spin_once(t, timeout_sec=0.05)
    tf = t.tcp_tf()
    if p and tf:
        d = math.dist((p.x, p.y, p.z), tf) * 1000
        check("MoveIt FK == TF tool_tcp at ready (< 1 mm)", d < 1.0, f"(diff={d:.3f} mm)")
    else:
        check("MoveIt FK == TF tool_tcp at ready", False, "(no FK or no TF)")

    check("execute back to home", t.goal(HOME, True) == SUCCESS)
    err = t.settle_error(HOME)
    check("final error to home < 1e-3 rad", err < 1e-3, f"(err={err:.1e})")

    if p:
        check("add box on tool_tcp @ ready", t.box((p.x, p.y, p.z), True))
        time.sleep(1.0)
        code = t.goal(READY, False)
        check("goal inside box is NOT plannable", code != SUCCESS, f"(code={code})")
        check("remove box", t.box((0, 0, 0), False))
        time.sleep(1.0)
        check("plan to ready works again after removal", t.goal(READY, False) == SUCCESS)
    print("ALL PASSED" if ok else "SOME FAILED")
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
