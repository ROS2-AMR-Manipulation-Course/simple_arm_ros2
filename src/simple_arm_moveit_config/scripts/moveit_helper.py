"""Small helper around the MoveIt action/services for the lesson scripts (Lesson 6 onward).

Plan-only requests, FK, named states read from config/simple_arm.srdf, trajectory metrics, obstacle box.
Not a ROS node file: import it from a script that sits in the same folder.
"""
import math
import os
import time
import xml.etree.ElementTree as ET

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Pose
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (BoundingVolume, CollisionObject, Constraints, JointConstraint, MotionPlanRequest,
                             MoveItErrorCodes, OrientationConstraint, PlanningOptions, PlanningScene,
                             PositionConstraint, RobotState)
from moveit_msgs.srv import (ApplyPlanningScene, GetCartesianPath, GetPositionFK, GetPositionIK,
                             GetStateValidity)
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive

JOINTS = [f"joint_{i}" for i in range(1, 7)]
TIP = "tool_tcp"
SUCCESS = MoveItErrorCodes.SUCCESS
OMPL = ("ompl", "RRTConnectkConfigDefault")
PILZ_PTP = ("pilz_industrial_motion_planner", "PTP")
PILZ_LIN = ("pilz_industrial_motion_planner", "LIN")


def named_states():
    """Named states of group arm from the SRDF (single source: config/simple_arm.srdf)."""
    path = os.path.join(get_package_share_directory("simple_arm_moveit_config"), "config", "simple_arm.srdf")
    out = {}
    for gs in ET.parse(path).getroot().findall("group_state"):
        if gs.get("group") == "arm":
            vals = {j.get("name"): float(j.get("value")) for j in gs.findall("joint")}
            out[gs.get("name")] = [vals[j] for j in JOINTS]
    return out


def design():
    """Numbers derived from joint.yaml (single source of truth), so checks keep working after Lesson 10 changes.
    shoulder_z: joint_2 height. l2/l3: upper arm / forearm incl. joint_4 -> joint_5 (the wrist centre is joint_5's origin).
    reach: largest distance joint_2 -> wrist centre. r_in: smallest one (elbow at its limit, joint_3 upper).
    wc_len: wrist centre -> tool point along the tool axis. home_z: tool height at the zero pose. lim: joint limits (rad)."""
    import yaml
    path = os.path.join(get_package_share_directory("simple_arm_description"), "robots", "simple_arm", "joint.yaml")
    with open(path) as f:
        jy = yaml.safe_load(f)

    def z(name):
        return float(jy[name]["origin"]["xyz"].split()[2])

    l2, l3 = z("joint_3"), z("joint_4") + z("joint_5")
    q3 = float(jy["joint_3"]["limit"]["upper"])
    return {"shoulder_z": z("joint_1") + z("joint_2"), "l2": l2, "l3": l3, "reach": l2 + l3,
            "r_in": math.sqrt(l2 ** 2 + l3 ** 2 - 2 * l2 * l3 * math.cos(math.pi - q3)),
            "wc_len": z("joint_6") + z("tool_tcp_joint"),
            "home_z": sum(z(n) for n in ("joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6", "tool_tcp_joint")),
            "lim": [float(jy[j]["limit"]["upper"]) for j in JOINTS]}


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


def line_deviation(positions, a, b):
    """Largest distance (m) of any point from the straight segment a -> b."""
    a, b = np.array(a), np.array(b)
    d = b - a
    n2 = float(d @ d)
    worst = 0.0
    for p in positions:
        r = np.array(p) - a
        t = 0.0 if n2 == 0 else max(0.0, min(1.0, float(r @ d) / n2))
        worst = max(worst, float(np.linalg.norm(r - t * d)))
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
        self.ik_cli = self.create_client(GetPositionIK, "/compute_ik")
        self.cart_cli = self.create_client(GetCartesianPath, "/compute_cartesian_path")

    def wait(self, fut, timeout=60.0):
        t0 = time.time()
        while not fut.done() and time.time() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.05)
        return fut.result() if fut.done() else None

    def ready(self):
        return self.ac.wait_for_server(30.0) and self.fk_cli.wait_for_service(10.0) and self.scene_cli.wait_for_service(10.0) and self.valid_cli.wait_for_service(10.0) and self.ik_cli.wait_for_service(10.0) and self.cart_cli.wait_for_service(10.0)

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

    def ik(self, pose, seed, timeout=0.1):
        """Inverse kinematics for tool_tcp (pose in `world`) starting from joint values `seed`, collisions ignored.
        Returns (error_code, joint list or None, seconds the call took)."""
        from geometry_msgs.msg import PoseStamped
        req = GetPositionIK.Request()
        req.ik_request.group_name = "arm"
        req.ik_request.ik_link_name = TIP
        req.ik_request.avoid_collisions = False
        req.ik_request.timeout.sec = int(timeout)
        req.ik_request.timeout.nanosec = int((timeout % 1) * 1e9)
        req.ik_request.robot_state = RobotState(joint_state=JointState(name=JOINTS, position=[float(v) for v in seed]))
        ps = PoseStamped()
        ps.header.frame_id = "world"
        ps.pose = pose
        req.ik_request.pose_stamped = ps
        t0 = time.time()
        r = self.wait(self.ik_cli.call_async(req), 10)
        dt = time.time() - t0
        if r is None:
            return -998, None, dt
        if r.error_code.val != SUCCESS:
            return r.error_code.val, None, dt
        d = dict(zip(r.solution.joint_state.name, r.solution.joint_state.position))
        return SUCCESS, [d[j] for j in JOINTS], dt

    def jacobian(self, q, h=1e-5):
        """Numeric 6x6 Jacobian of tool_tcp in `world` (rows: vx vy vz wx wy wz) from compute_fk by finite differences.
        Units mix m/rad and rad/rad: use the singular values to compare poses, not their absolute size."""
        def mat(o):
            x, y, z, w = o.x, o.y, o.z, o.w
            return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                             [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                             [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
        p0 = self.fk(q)
        r0 = mat(p0.orientation)
        a0 = np.array([p0.position.x, p0.position.y, p0.position.z])
        jac = np.zeros((6, 6))
        for i in range(6):
            qq = list(q)
            qq[i] += h
            p1 = self.fk(qq)
            jac[:3, i] = (np.array([p1.position.x, p1.position.y, p1.position.z]) - a0) / h
            dr = mat(p1.orientation) @ r0.T                     # small rotation in the world frame
            jac[3:, i] = np.array([dr[2, 1] - dr[1, 2], dr[0, 2] - dr[2, 0], dr[1, 0] - dr[0, 1]]) / (2 * h)
        return jac

    def cartesian(self, start, waypoints, max_step=0.005, avoid_collisions=True, rev_jump=0.0, scale=0.2, max_speed=0.0):
        """compute_cartesian_path for tool_tcp through `waypoints` (Pose list, frame world), starting at joints `start`.
        rev_jump > 0 cuts the path before any joint jump bigger than that (rad), e.g. an IK branch flip.
        Returns (fraction 0..1, trajectory points or None, error_code)."""
        req = GetCartesianPath.Request()
        req.header.frame_id = "world"
        req.start_state = RobotState(joint_state=JointState(name=JOINTS, position=[float(v) for v in start]))
        req.group_name = "arm"
        req.link_name = TIP
        req.waypoints = list(waypoints)
        req.max_step = max_step
        req.revolute_jump_threshold = rev_jump
        req.avoid_collisions = avoid_collisions
        req.max_velocity_scaling_factor = scale
        req.max_acceleration_scaling_factor = scale
        if max_speed > 0:
            req.cartesian_speed_limited_link = TIP
            req.max_cartesian_speed = max_speed
        r = self.wait(self.cart_cli.call_async(req), 30)
        if r is None:
            return 0.0, None, -998
        pts = r.solution.joint_trajectory.points
        return r.fraction, (list(pts) if pts else None), r.error_code.val

    def tool_path(self, points):
        """Tool position (x, y, z) in world for every waypoint of a trajectory, plus the orientation quaternions."""
        pos, ori = [], []
        for p in points:
            pose = self.fk(p.positions)
            pos.append((pose.position.x, pose.position.y, pose.position.z))
            ori.append(pose.orientation)
        return pos, ori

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
