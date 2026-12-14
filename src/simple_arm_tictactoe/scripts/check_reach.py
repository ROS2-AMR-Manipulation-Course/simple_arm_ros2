#!/usr/bin/env python3
"""Step 2: can the arm reach every cell and supply slot? PLANNING ONLY, nothing moves.

Needs: ros2 launch simple_arm_moveit_config demo.launch.py gripper:=true rviz:=false   (same ROS_DOMAIN_ID)
Worst case: every OTHER spot holds a piece. For each spot and each finger direction (along y = 0 deg, along x = 90 deg):
tool-down IK at the grasp with collision checking, a straight 6 cm line from above down to it, and an OMPL plan from home
to the point above. A spot passes if at least one direction does all three.
Usage: ros2 run simple_arm_tictactoe check_reach.py
"""
import os
import sys

import rclpy
from ament_index_python.packages import get_package_share_directory, get_package_prefix
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import CollisionObject, Constraints, JointConstraint, MotionPlanRequest, PlanningOptions, PlanningScene, RobotState
from moveit_msgs.srv import ApplyPlanningScene, GetCartesianPath, GetPositionIK
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive

sys.path.insert(0, os.path.join(get_package_prefix("simple_arm_moveit_config"), "lib", "simple_arm_moveit_config"))
sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from moveit_helper import Arm, JOINTS, SUCCESS                  # noqa: E402
from simple_arm_vision.geometry import tool_down_quat           # noqa: E402
import board                                                    # noqa: E402

HOME = [0.0] * 6
SEEDS = [[0, 0.5, 0.5, 0, 0.5, 0], [0, 0.3, 0.8, 0, 0.5, 0], [0, 0.6, 0.3, 0, 0.8, 0]]
FINGER = "finger_left_joint"
fails = []


def check(ok, text):
    print(("  PASS  " if ok else "  FAIL  ") + text, flush=True)
    if not ok:
        fails.append(text)


def state(q, finger):
    return RobotState(joint_state=JointState(name=JOINTS + [FINGER], position=[float(v) for v in q] + [float(finger)]))


class Reach(Arm):
    def __init__(self):
        super().__init__("check_reach")
        import yaml
        with open(os.path.join(get_package_share_directory("simple_arm_description"), "robots", "simple_arm", "joint.yaml")) as f:
            jy = yaml.safe_load(f)
        self.tcp = float(jy["gripper_tcp_joint"]["origin"]["xyz"].split()[2])      # gripper_tcp beyond tool_tcp

    def pose(self, xy, z, yaw):
        p = Pose()
        p.position.x, p.position.y, p.position.z = float(xy[0]), float(xy[1]), float(z)
        p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = [float(v) for v in tool_down_quat(yaw)]
        return p

    def solve(self, pose, finger):
        """Collision-free tool_tcp IK, or None."""
        for seed in SEEDS:
            req = GetPositionIK.Request()
            r_ = req.ik_request
            r_.group_name, r_.ik_link_name, r_.avoid_collisions = "arm", "tool_tcp", True
            r_.timeout.nanosec = 200_000_000
            r_.robot_state = state(seed, finger)
            r_.pose_stamped = PoseStamped(pose=pose)
            r_.pose_stamped.header.frame_id = "world"
            r = self.wait(self.ik_cli.call_async(req), 10)
            if r and r.error_code.val == SUCCESS:
                d = dict(zip(r.solution.joint_state.name, r.solution.joint_state.position))
                return [d[j] for j in JOINTS]
        return None

    def line(self, q, pose, finger):
        """Fraction of the straight tool line from joints q to `pose`, collision checked."""
        req = GetCartesianPath.Request(group_name="arm", link_name="tool_tcp", max_step=0.005, avoid_collisions=True)
        req.header.frame_id = "world"
        req.start_state = state(q, finger)
        req.waypoints = [pose]
        req.max_velocity_scaling_factor = req.max_acceleration_scaling_factor = 0.1
        r = self.wait(self.cart_cli.call_async(req), 30)
        return r.fraction if r else 0.0

    def path_from_home(self, goal, finger):
        req = MotionPlanRequest(group_name="arm", pipeline_id="ompl", planner_id="RRTConnectkConfigDefault",
                                num_planning_attempts=5, allowed_planning_time=5.0,
                                max_velocity_scaling_factor=0.2, max_acceleration_scaling_factor=0.2)
        req.start_state = state(HOME, finger)
        req.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name=n, position=float(v), tolerance_above=1e-4, tolerance_below=1e-4, weight=1.0)
            for n, v in zip(JOINTS, goal)])]
        gh = self.wait(self.ac.send_goal_async(MoveGroup.Goal(request=req, planning_options=PlanningOptions(plan_only=True))), 10)
        res = self.wait(gh.get_result_async(), 60) if gh and gh.accepted else None
        return bool(res and res.result.error_code.val == SUCCESS)

    def set_objects(self, add=(), remove=()):
        """add: [(id, centre, size)], remove: [id]"""
        sc = PlanningScene(is_diff=True)
        for oid, xyz, size in add:
            co = CollisionObject(id=oid, operation=CollisionObject.ADD)
            co.header.frame_id = "world"
            p = Pose()
            p.position.x, p.position.y, p.position.z = [float(v) for v in xyz]
            p.orientation.w = 1.0
            co.primitives.append(SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[float(v) for v in size]))
            co.primitive_poses.append(p)
            sc.world.collision_objects.append(co)
        for oid in remove:
            co = CollisionObject(id=oid, operation=CollisionObject.REMOVE)
            co.header.frame_id = "world"
            sc.world.collision_objects.append(co)
        r = self.wait(self.scene_cli.call_async(ApplyPlanningScene.Request(scene=sc)), 10)
        return bool(r and r.success)

    def try_grasp(self, xy, z_grasp, approach, yaw, finger, plan=True):
        """'' if the spot can be grasped with this finger direction, else what failed."""
        low, high = self.pose(xy, z_grasp, yaw), self.pose(xy, z_grasp + approach, yaw)
        if self.solve(low, finger) is None:
            return "no free IK at the grasp"
        q_high = self.solve(high, finger)
        if q_high is None:
            return "no free IK above"
        frac = self.line(q_high, low, finger)
        if frac < 0.999:
            return f"straight line only {100 * frac:.0f} %"
        if plan and not self.path_from_home(q_high, finger):
            return "no path from home"
        return ""


def main():
    cfg, cell, game = board.load()
    rclpy.init()
    arm = Reach()
    if not arm.ready():
        print("  FAIL  move_group not available: start demo.launch.py gripper:=true (same ROS_DOMAIN_ID)")
        sys.exit(1)
    s, top = cfg["piece"]["size"], cell["table"]["size"][2]
    z_piece = top + s / 2
    z_grasp = z_piece + arm.tcp
    spots = board.spots(cfg)
    finger, approach = game["open_position"], game["approach"]
    tb = cell["table"]
    cam = cell["camera"]["xyz"]
    arm.set_objects(add=[("table", (*tb["xy"], top / 2), tb["size"]), ("camera", (cam[0], cam[1], cam[2] + 0.02), (0.08,) * 3)]
                    + [(n, (*xy, z_piece), (s,) * 3) for n, xy in spots.items()])
    try:
        print(f"1. Every spot, all others occupied (fingers opened to {finger} m, approach {approach} m)")
        both = 0
        for name, xy in spots.items():
            arm.set_objects(remove=[name])
            res = {deg: arm.try_grasp(xy, z_grasp, approach, rad, finger) for deg, rad in ((0, 0.0), (90, 1.5707963))}
            arm.set_objects(add=[(name, (*xy, z_piece), (s,) * 3)])
            ok = [d for d, why in res.items() if not why]
            both += len(ok) == 2
            why = "; ".join(f"{d} deg: {w}" for d, w in res.items() if w)
            check(bool(ok), f"{name:6s} ({xy[0]:.2f}, {xy[1]:+.2f}) finger directions {ok}" + (f"   [{why}]" if why else ""))
        print(f"        {both} of {len(spots)} spots work in both directions")

        print("2. Controls that must FAIL (otherwise this check proves nothing)")
        arm.set_objects(remove=["cell5"])
        why = arm.try_grasp(spots["cell5"], z_grasp, approach, 0.0, 0.035, plan=False)
        check(bool(why), f"centre cell with fingers opened to 0.035 m hits the neighbours ({why or 'no collision found'})")
        x, y = spots["cell5"]                  # a piece lying 3 cm beside the grasp point, where a finger comes down
        arm.set_objects(add=[("cell5", (x, y + 0.03, z_piece), (s,) * 3)])
        why = arm.try_grasp(spots["cell5"], z_grasp, approach, 0.0, finger, plan=False)
        check(bool(why), f"a piece under one finger blocks the grasp ({why or 'no collision found'})")
        why = arm.try_grasp((0.62, 0.0), z_grasp, approach, 0.0, finger, plan=False)
        check(bool(why), f"a spot at x = 0.62 is out of reach ({why or 'reached'})")
    finally:
        arm.set_objects(remove=["table", "camera"] + list(spots))
    print("\nRESULT: PASS" if not fails else f"\nRESULT: FAIL ({len(fails)} problem(s))")
    sys.exit(0 if not fails else 1)


if __name__ == "__main__":
    main()
