"""Small helper around the MoveIt action/services for the lesson scripts (Lesson 6 onward).

Plan-only requests, FK, named states read from config/simple_arm.srdf, trajectory metrics, obstacle box.
Not a ROS node file: import it from a script that sits in the same folder.
"""
import math
import os
import time
import xml.etree.ElementTree as ET

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Pose
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (BoundingVolume, CollisionObject, Constraints, JointConstraint, MotionPlanRequest,
                             MoveItErrorCodes, OrientationConstraint, PlanningOptions, PlanningScene,
                             PositionConstraint, RobotState)
from moveit_msgs.srv import ApplyPlanningScene, GetPositionFK, GetStateValidity
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive

JOINTS = [f"joint_{i}" for i in range(1, 7)]
TIP = "tool_tcp"
SUCCESS = MoveItErrorCodes.SUCCESS
OMPL = ("ompl", "RRTConnectkConfigDefault")
PILZ_PTP = ("pilz_industrial_motion_planner", "PTP")


def named_states():
    """Named states of group arm from the SRDF (single source: config/simple_arm.srdf)."""
    path = os.path.join(get_package_share_directory("simple_arm_moveit_config"), "config", "simple_arm.srdf")
    out = {}
    for gs in ET.parse(path).getroot().findall("group_state"):
        if gs.get("group") == "arm":
            vals = {j.get("name"): float(j.get("value")) for j in gs.findall("joint")}
            out[gs.get("name")] = [vals[j] for j in JOINTS]
    return out


def path_length(points):
    """Sum of joint-space distances between consecutive waypoints (rad)."""
    return sum(math.dist(a.positions, b.positions) for a, b in zip(points, points[1:]))


def duration(points):
    t = points[-1].time_from_start
    return t.sec + t.nanosec * 1e-9


def max_deviation(points, start, goal):
    """Largest joint-space distance of any waypoint from the straight segment start -> goal (rad)."""
    d = [g - s for s, g in zip(start, goal)]
    n2 = sum(v * v for v in d)
    worst = 0.0
    for p in points:
        r = [a - s for a, s in zip(p.positions, start)]
        t = 0.0 if n2 == 0 else max(0.0, min(1.0, sum(a * b for a, b in zip(r, d)) / n2))
        worst = max(worst, math.dist(r, [t * v for v in d]))
    return worst


def quat_angle(q1, q2):
    """Angle in rad between two orientations given as geometry_msgs Quaternion."""
    dot = abs(q1.x * q2.x + q1.y * q2.y + q1.z * q2.z + q1.w * q2.w)
    return 2.0 * math.acos(min(1.0, dot))


class Arm(Node):
    def __init__(self, name="lesson_script"):
        super().__init__(name)
        self.ac = ActionClient(self, MoveGroup, "/move_action")
        self.fk_cli = self.create_client(GetPositionFK, "/compute_fk")
        self.scene_cli = self.create_client(ApplyPlanningScene, "/apply_planning_scene")
        self.valid_cli = self.create_client(GetStateValidity, "/check_state_validity")

    def wait(self, fut, timeout=60.0):
        t0 = time.time()
        while not fut.done() and time.time() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.05)
        return fut.result() if fut.done() else None

    def ready(self):
        return self.ac.wait_for_server(30.0) and self.fk_cli.wait_for_service(10.0) and self.scene_cli.wait_for_service(10.0) and self.valid_cli.wait_for_service(10.0)

    def fk(self, q):
        """Pose of tool_tcp in `world` for joint values q."""
        req = GetPositionFK.Request()
        req.header.frame_id = "world"
        req.fk_link_names = [TIP]
        req.robot_state = RobotState(joint_state=JointState(name=JOINTS, position=[float(v) for v in q]))
        r = self.wait(self.fk_cli.call_async(req), 10)
        if not (r and r.error_code.val == SUCCESS and r.pose_stamped):
            raise RuntimeError("compute_fk failed")
        return r.pose_stamped[0].pose

    def _plan(self, req, start):
        req.group_name = "arm"
        req.num_planning_attempts = 5
        req.allowed_planning_time = 5.0
        req.start_state = RobotState(joint_state=JointState(name=JOINTS, position=[float(v) for v in start]))
        g = MoveGroup.Goal()
        g.request = req
        g.planning_options = PlanningOptions(plan_only=True)
        gh = self.wait(self.ac.send_goal_async(g), 10)
        if gh is None or not gh.accepted:
            return -999, None, 0.0
        res = self.wait(gh.get_result_async(), 60)
        if res is None:
            return -998, None, 0.0
        pts = res.result.planned_trajectory.joint_trajectory.points
        return res.result.error_code.val, (list(pts) if pts else None), res.result.planning_time

    def plan_joint(self, start, goal, pipeline=OMPL, scale=0.2):
        """Plan only, joint-space goal. Returns (error_code, points or None, planning_time_s)."""
        req = MotionPlanRequest()
        req.pipeline_id, req.planner_id = pipeline
        req.max_velocity_scaling_factor = scale
        req.max_acceleration_scaling_factor = scale
        c = Constraints()
        for n, v in zip(JOINTS, goal):
            c.joint_constraints.append(JointConstraint(joint_name=n, position=float(v), tolerance_above=1e-4,
                                                       tolerance_below=1e-4, weight=1.0))
        req.goal_constraints.append(c)
        return self._plan(req, start)

    def plan_pose(self, start, pose, pipeline=OMPL, scale=0.2, pos_tol=0.001, ori_tol=0.01):
        """Plan only, goal = tool_tcp pose in `world` (the planner must solve IK)."""
        req = MotionPlanRequest()
        req.pipeline_id, req.planner_id = pipeline
        req.max_velocity_scaling_factor = scale
        req.max_acceleration_scaling_factor = scale
        pc = PositionConstraint()
        pc.header.frame_id = "world"
        pc.link_name = TIP
        bv = BoundingVolume()
        bv.primitives.append(SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[pos_tol]))
        p = Pose()
        p.position = pose.position
        p.orientation.w = 1.0
        bv.primitive_poses.append(p)
        pc.constraint_region = bv
        pc.weight = 1.0
        oc = OrientationConstraint()
        oc.header.frame_id = "world"
        oc.link_name = TIP
        oc.orientation = pose.orientation
        oc.absolute_x_axis_tolerance = oc.absolute_y_axis_tolerance = oc.absolute_z_axis_tolerance = ori_tol
        oc.weight = 1.0
        c = Constraints()
        c.position_constraints.append(pc)
        c.orientation_constraints.append(oc)
        req.goal_constraints.append(c)
        return self._plan(req, start)

    def count_invalid(self, points):
        """How many waypoints of a trajectory are in collision or out of limits in the CURRENT planning scene."""
        bad = 0
        for p in points:
            req = GetStateValidity.Request(group_name="arm")
            req.robot_state.joint_state.name = JOINTS
            req.robot_state.joint_state.position = list(p.positions)
            r = self.wait(self.valid_cli.call_async(req), 10)
            bad += 0 if (r and r.valid) else 1
        return bad

    def box(self, obj_id, xyz, size, add=True):
        co = CollisionObject()
        co.header.frame_id = "world"
        co.id = obj_id
        if add:
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = xyz
            pose.orientation.w = 1.0
            co.primitives.append(SolidPrimitive(type=SolidPrimitive.BOX, dimensions=list(size)))
            co.primitive_poses.append(pose)
            co.operation = CollisionObject.ADD
        else:
            co.operation = CollisionObject.REMOVE
        ps = PlanningScene(is_diff=True)
        ps.world.collision_objects.append(co)
        r = self.wait(self.scene_cli.call_async(ApplyPlanningScene.Request(scene=ps)), 10)
        time.sleep(0.5)   # let move_group apply the scene before the next request
        return bool(r and r.success)
