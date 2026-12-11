#!/usr/bin/env python3
"""Lesson 13: pick the cube where the camera sees it and put it down at another place (simulation only).

  1. read /vision/cube_pose (the camera, NOT Gazebo): median of 10 fresh poses
  2. open the gripper, go above the cube with the tool pointing down and the fingers turned to the cube's yaw
  3. descend in 1 cm steps (IK waypoints on a vertical line), close: the fingers must STALL on the cube (object held)
  4. attach the cube to the arm in the MoveIt planning scene, lift, carry, lower, open, detach, retreat, go home
Arm motion = IK from MoveIt (/compute_ik) + joint trajectories to the controller; Gazebo is the plant.
Needs: sim.launch.py gripper:=true, move_group.launch.py use_sim_time:=true, vision.launch.py (see docs/PICK_AND_PLACE.md).
Usage: ros2 run simple_arm_vision pick_cube [--place X Y]
"""
import math
import os
import sys
import time

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory, ParallelGripperCommand
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.msg import AttachedCollisionObject, CollisionObject, MoveItErrorCodes, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.action import ActionClient
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from trajectory_msgs.msg import JointTrajectoryPoint

sys.path.insert(0, os.path.join(get_package_share_directory("simple_arm_moveit_config"), "..", "..", "lib", "simple_arm_moveit_config"))
from moveit_helper import Arm                                   # noqa: E402  (its IK service wrapper)
from simple_arm_vision.geometry import tool_down_quat            # noqa: E402

JOINTS = [f"joint_{i}" for i in range(1, 7)]
LEFT = "finger_left_joint"
OPEN = 0.03                       # finger opening for "open" (joint limit is 0.035, see docs/GRIPPER_PLACEHOLDER.md)
SEEDS = [[0, 0.5, 0.5, 0, 0.5, 0], [0, 0.3, 0.8, 0, 0.5, 0], [0, 0.6, 0.3, 0, 0.8, 0]]


def cube_yaw_for_fingers(yaw):
    """The cube looks the same every 90 degrees: use the equivalent yaw in [-45, 45] degrees (small joint_6 motion)."""
    return (yaw + math.pi / 4) % (math.pi / 2) - math.pi / 4


class Picker(Arm):
    def __init__(self, name="pick_cube"):
        super().__init__(name)
        self.q, self.cube_msgs = {}, []
        self.create_subscription(JointState, "/joint_states", lambda m: self.q.update(dict(zip(m.name, m.position))), 10)
        self.create_subscription(PoseStamped, "/vision/cube_pose", lambda m: self.cube_msgs.append(m), 10)
        self.jtc = ActionClient(self, FollowJointTrajectory, "/joint_trajectory_controller/follow_joint_trajectory")
        self.grip = ActionClient(self, ParallelGripperCommand, "/gripper_controller/gripper_cmd")
        self.det_param = self.create_client(SetParameters, "/aruco_detector/set_parameters")
        cfg = os.path.join(get_package_share_directory("simple_arm_description"), "robots", "simple_arm", "joint.yaml")
        import yaml
        jy = yaml.safe_load(open(cfg))
        self.tcp = float(jy["gripper_tcp_joint"]["origin"]["xyz"].split()[2])        # gripper_tcp beyond tool_tcp (flange face)
        self.flange_to_tcp = self.tcp + float(jy["gripper_mount_joint"]["origin"]["xyz"].split()[2])   # link_6 -> gripper_tcp

    def spin(self, secs):
        t0 = time.time()
        while time.time() - t0 < secs:
            rclpy.spin_once(self, timeout_sec=0.05)

    # ---- camera ----
    def see_cube(self, n=10, timeout=6.0):
        """Median of n fresh /vision/cube_pose messages: (x, y, yaw) in base_link, or None if the marker is not seen."""
        self.cube_msgs.clear()
        t0 = time.time()
        while len(self.cube_msgs) < n and time.time() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.05)
        if len(self.cube_msgs) < n:
            return None
        xs = np.array([[m.pose.position.x, m.pose.position.y, m.pose.position.z] for m in self.cube_msgs])
        yaws = np.array([2 * math.atan2(m.pose.orientation.z, m.pose.orientation.w) for m in self.cube_msgs])
        yaw = math.atan2(np.median(np.sin(yaws)), np.median(np.cos(yaws)))
        return float(np.median(xs[:, 0])), float(np.median(xs[:, 1])), float(np.median(xs[:, 2])), yaw

    # ---- motion ----
    def send(self, waypoints, seconds_each):
        g = FollowJointTrajectory.Goal()
        g.trajectory.joint_names = JOINTS
        for i, w in enumerate(waypoints):
            p = JointTrajectoryPoint()
            p.positions = [float(v) for v in w]
            t = seconds_each * (i + 1)
            p.time_from_start = Duration(sec=int(t), nanosec=int((t % 1) * 1e9))
            g.trajectory.points.append(p)
        h = self.wait(self.jtc.send_goal_async(g), 10)
        if h is None or not h.accepted:
            return -999
        r = self.wait(h.get_result_async(), 120)
        self.spin(0.8)                  # settle: 'goal reached' can still be 0.01 rad off
        return r.result.error_code if r else -998

    def gripper(self, opening):
        """(reached_goal, stalled, finger positions) after moving the gripper to `opening` m per finger."""
        g = ParallelGripperCommand.Goal()
        g.command.name = [LEFT]
        g.command.position = [float(opening)]
        h = self.wait(self.grip.send_goal_async(g), 10)
        if h is None or not h.accepted:
            return None
        r = self.wait(h.get_result_async(), 30)
        self.spin(0.8)
        return (r.result.reached_goal, r.result.stalled, (self.q.get(LEFT, float("nan")), self.q.get("finger_right_joint", float("nan")))) if r else None

    def solve(self, xy, tool_z, yaw, seeds):
        """IK for tool_tcp at (x, y, tool_z), pointing down, finger axis turned by yaw. Tries several start configurations."""
        p = Pose()
        p.position.x, p.position.y, p.position.z = xy[0], xy[1], tool_z
        p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = tool_down_quat(yaw)
        for s in seeds:
            code, q, _ = self.ik(p, s, timeout=0.3)
            if code == MoveItErrorCodes.SUCCESS:
                return q
        return None

    def column(self, xy, yaw, z_from, z_to, seed, step=0.01):
        n = max(1, int(round(abs(z_to - z_from) / step)))
        out, s = [], seed
        for i in range(1, n + 1):
            q = self.solve(xy, z_from + (z_to - z_from) * i / n, yaw, [s])
            if q is None:
                return None
            out.append(q)
            s = q
        return out

    # ---- planning scene ----
    def set_detector_scene(self, on):
        """Switch the detector's planning-scene updates on or off (parameter add_to_scene of /aruco_detector)."""
        if not self.det_param.wait_for_service(timeout_sec=3.0):
            return False
        req = SetParameters.Request()
        req.parameters = [Parameter(name="add_to_scene", value=ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=bool(on)))]
        r = self.wait(self.det_param.call_async(req), 5)
        return bool(r and r.results and r.results[0].successful)

    def scene_diff(self, scene):
        req = ApplyPlanningScene.Request()
        req.scene = scene
        r = self.wait(self.scene_cli.call_async(req), 10)
        return bool(r and r.success)

    def attach_cube(self, edge):
        """The cube leaves the world and becomes part of the arm (link_6), centred on the gripper_tcp."""
        pose = Pose()
        pose.position.z = self.flange_to_tcp
        pose.orientation.w = 1.0
        att = AttachedCollisionObject()
        att.link_name = "link_6"
        att.touch_links = ["link_6", "tool_tcp"]
        att.object = CollisionObject(id="cube", operation=CollisionObject.ADD)
        att.object.header.frame_id = "link_6"
        att.object.primitives.append(SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[edge] * 3))
        att.object.primitive_poses.append(pose)
        # No explicit "remove the world object": attaching an object whose id is in the world already takes it out of the world.
        # (My first version also sent a REMOVE; it ran second, found nothing, and move_group answered success=False.)
        sc = PlanningScene(is_diff=True)
        sc.robot_state.is_diff = True
        sc.robot_state.attached_collision_objects.append(att)
        return self.scene_diff(sc)

    def detach_cube(self):
        att = AttachedCollisionObject(link_name="link_6", object=CollisionObject(id="cube", operation=CollisionObject.REMOVE))
        sc = PlanningScene(is_diff=True)
        sc.robot_state.is_diff = True
        sc.robot_state.attached_collision_objects.append(att)
        return self.scene_diff(sc)


def pick_and_place(pk, place_xy, edge, table_top, pick=None, hooks=None, log=print, descent_s=0.5):
    """One pick and place. `pick` = (x, y, yaw) to grasp at; None = take it from the camera.
    Returns a dict: stage reached, grasped (fingers stalled on something of about the cube's width), details."""
    hooks = hooks or {}
    res = {"stage": "start", "grasped": False, "pick": None}
    if pick is None:
        seen = pk.see_cube()
        if seen is None:
            res["stage"] = "no_cube_seen"
            log("  the camera does not see the cube")
            return res
        pick = (seen[0], seen[1], seen[3])
    pxy, yaw = (pick[0], pick[1]), cube_yaw_for_fingers(pick[2])
    res["pick"] = (pxy[0], pxy[1], yaw)
    z_cube = table_top + edge / 2.0                        # cube centre height when it lies on the table
    tool_grasp = z_cube + pk.tcp                           # tool_tcp height with gripper_tcp at the cube centre
    tool_pre = tool_grasp + 0.10
    log(f"  cube seen at ({pxy[0]:.3f}, {pxy[1]:.3f}), yaw {math.degrees(pick[2]):.0f} deg -> fingers at {math.degrees(yaw):.0f} deg")

    g = pk.gripper(OPEN)
    if g is None or not g[0]:
        res["stage"] = "gripper_open_failed"
        return res
    q_pre = pk.solve(pxy, tool_pre, yaw, SEEDS)
    desc = pk.column(pxy, yaw, tool_pre, tool_grasp, q_pre) if q_pre else None
    if q_pre is None or desc is None:
        res["stage"] = "no_ik_pick"
        log("  no IK solution for the pick pose")
        return res
    q_place_pre = pk.solve(place_xy, tool_pre, 0.0, [q_pre] + SEEDS)
    place_down = pk.column(place_xy, 0.0, tool_pre, tool_grasp + 0.002, q_place_pre) if q_place_pre else None
    if q_place_pre is None or place_down is None:
        res["stage"] = "no_ik_place"
        log("  no IK solution for the place pose")
        return res

    if pk.send([q_pre], 5.0) != 0 or pk.send(desc, descent_s) != 0:
        res["stage"] = "approach_failed"
        return res
    res["stage"] = "closing"
    reached, stalled, fingers = pk.gripper(0.0)
    res["fingers"] = fingers
    width = fingers[0] + fingers[1]
    res["grasped"] = bool(stalled and not reached and abs(width - edge) < 0.01)
    log(f"  close: stalled={stalled}, reached={reached}, fingers {fingers[0]:.4f} + {fingers[1]:.4f} = {1000 * width:.1f} mm (cube {1000 * edge:.0f} mm) -> {'HELD' if res['grasped'] else 'NOTHING HELD'}")
    if not res["grasped"]:
        pk.gripper(OPEN)
        pk.send(list(reversed(desc[:-1])) + [q_pre], descent_s)
        pk.send([[0.0] * 6], 5.0)
        res["stage"] = "missed"
        return res

    pk.set_detector_scene(False)
    res["attached"] = pk.attach_cube(edge)
    if pk.send(list(reversed(desc[:-1])) + [q_pre], descent_s) != 0:
        res["stage"] = "lift_failed"
        return res
    res["stage"] = "carrying"
    if "carried" in hooks:
        hooks["carried"](res)
    if pk.send([q_place_pre], 4.0) != 0 or pk.send(place_down, descent_s) != 0:
        res["stage"] = "place_move_failed"
        return res
    g = pk.gripper(OPEN)
    res["released"] = bool(g and g[0])
    res["detached"] = pk.detach_cube()
    pk.send(list(reversed(place_down[:-1])) + [q_place_pre], descent_s)
    pk.send([[0.0] * 6], 5.0)
    pk.set_detector_scene(True)
    res["stage"] = "done"
    return res


def main():
    place = (0.42, 0.15)
    if "--place" in sys.argv:
        i = sys.argv.index("--place")
        place = (float(sys.argv[i + 1]), float(sys.argv[i + 2]))
    sim = get_package_share_directory("simple_arm_sim")
    import yaml
    cell = yaml.safe_load(open(os.path.join(sim, "config", "cell.yaml")))
    rclpy.init()
    pk = Picker()
    if not (pk.jtc.wait_for_server(10.0) and pk.grip.wait_for_server(10.0) and pk.ready()):
        print("need sim.launch.py gripper:=true, move_group.launch.py use_sim_time:=true and vision.launch.py in this ROS_DOMAIN_ID")
        sys.exit(1)
    pk.spin(1.0)
    r = pick_and_place(pk, place, cell["cube"]["size"], cell["table"]["size"][2])
    print(f"RESULT: {'PASS' if r['stage'] == 'done' else 'FAIL'} (stage {r['stage']})")
    pk.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if r["stage"] == "done" else 1)


if __name__ == "__main__":
    main()
