#!/usr/bin/env python3
"""Grasp check in Gazebo: two fingers close on the cube, lift it, put it down, open to release, and close on nothing.

Needs (same ROS_DOMAIN_ID, same Gazebo partition):
  ros2 launch simple_arm_sim sim.launch.py headless:=true gripper:=true
  ros2 launch simple_arm_moveit_config move_group.launch.py rviz:=false use_sim_time:=true      (only used for inverse kinematics)
The arm MOVES in the simulation. Everything is judged from Gazebo's own poses (cube, fingers, link_6), not from the controllers.
Usage: ros2 run simple_arm_sim check_grasp.py [--partition NAME] [--moveit]
--moveit: MoveIt opens and closes the gripper (group gripper, plan + execute) instead of the direct action; needs
move_group.launch.py ... gripper:=true. MoveIt does not report `stalled`, so it is derived: execution SUCCESS, target not reached.
"""
import math
import os
import re
import subprocess
import sys
import time

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory, GripperCommand
from geometry_msgs.msg import Pose
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MotionPlanRequest, MoveItErrorCodes
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

sys.path.insert(0, os.path.join(get_package_share_directory("simple_arm_moveit_config"), "..", "..", "lib", "simple_arm_moveit_config"))
from moveit_helper import Arm               # noqa: E402  (same helper as the MoveIt lessons: only its IK is used)

JOINTS = [f"joint_{i}" for i in range(1, 7)]
LEFT, RIGHT = "finger_left_joint", "finger_right_joint"
fails = []


def check(ok, text):
    print(("  PASS  " if ok else "  FAIL  ") + text)
    if not ok:
        fails.append(text)


def gz_poses(world, partition):
    """name -> (x, y, z) from Gazebo's pose broadcast (independent of ros2_control)."""
    try:
        out = subprocess.run(["gz", "topic", "-e", "-n", "1", "-t", f"/world/{world}/dynamic_pose/info"], capture_output=True,
                             text=True, env={**os.environ, "GZ_PARTITION": partition}, timeout=12).stdout
    except subprocess.TimeoutExpired:
        return {}
    poses = {}
    for blk in out.split("\npose {")[1:]:
        name = re.search(r'name: "([^"]+)"', blk).group(1)
        pos = re.search(r"position \{(.*?)\}", blk, re.S).group(1)
        poses[name] = tuple(float(m.group(1)) if (m := re.search(rf"{a}: (\S+)", pos)) else 0.0 for a in "xyz")
    return poses


class Grasp(Arm):
    def __init__(self, partition, cell):
        super().__init__("check_grasp")
        self.partition, self.cell = partition, cell
        self.q = {}
        self.create_subscription(JointState, "/joint_states", lambda m: self.q.update(dict(zip(m.name, m.position))), 10)
        self.jtc = ActionClient(self, FollowJointTrajectory, "/joint_trajectory_controller/follow_joint_trajectory")
        self.grip = ActionClient(self, GripperCommand, "/gripper_controller/gripper_cmd")
        self.mg = ActionClient(self, MoveGroup, "/move_action")
        self.use_moveit = "--moveit" in sys.argv

    def spin(self, secs):
        t0 = time.time()
        while time.time() - t0 < secs:
            rclpy.spin_once(self, timeout_sec=0.05)

    def poses(self):
        return gz_poses(self.cell["world_name"], self.partition)

    def arm_q(self):
        return [self.q.get(j, 0.0) for j in JOINTS]

    def send(self, waypoints, seconds_each):
        """Joint trajectory through the waypoints (equal time per segment). Returns the FollowJointTrajectory error code."""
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
        self.spin(1.0)                      # 'goal reached' can still be 0.01 rad off; let the arm settle
        return r.result.error_code if r else -998

    def moveit_gripper(self, opening):
        """Plan and EXECUTE group `gripper` to `opening`. (reached, stalled) like gripper(), or None."""
        c = Constraints(joint_constraints=[JointConstraint(joint_name=LEFT, position=float(opening), tolerance_above=1e-3,
                                                           tolerance_below=1e-3, weight=1.0)])
        goal = MoveGroup.Goal(request=MotionPlanRequest(group_name="gripper", goal_constraints=[c], num_planning_attempts=1,
                                                        allowed_planning_time=5.0, max_velocity_scaling_factor=0.5,
                                                        max_acceleration_scaling_factor=0.5))
        goal.planning_options.plan_only = False
        h = self.wait(self.mg.send_goal_async(goal), 10)
        if h is None or not h.accepted:
            return None
        r = self.wait(h.get_result_async(), 30)
        self.spin(1.0)
        if r is None:
            return None
        code, left = r.result.error_code.val, self.q.get(LEFT, float("nan"))
        print(f"        MoveIt execution of {opening} m: error_code {code}, finger_left {left:.4f} m")
        reached = abs(left - opening) < 0.002
        return (code == 1 and reached, code == 1 and not reached)

    def gripper(self, opening):
        if self.use_moveit:
            return self.moveit_gripper(opening)
        g = GripperCommand.Goal()
        g.command.position = float(opening)
        h = self.wait(self.grip.send_goal_async(g), 10)
        if h is None or not h.accepted:
            return None
        r = self.wait(h.get_result_async(), 30)
        self.spin(1.0)
        return (r.result.reached_goal, r.result.stalled) if r else None

    def solve(self, xy, tool_z, seed):
        """IK for tool_tcp at (x, y, tool_z) pointing straight down with the finger axis along world y."""
        p = Pose()
        p.position.x, p.position.y, p.position.z = xy[0], xy[1], tool_z
        p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = 0.0, 1.0, 0.0, 0.0   # 180 deg about y: tool z down, y unchanged
        # (w must be set: geometry_msgs/Quaternion defaults to w = 1, which would silently make this a 90 degree turn)
        code, q, _ = self.ik(p, seed, timeout=0.5)
        return q if code == MoveItErrorCodes.SUCCESS else None

    def column(self, xy, z_from, z_to, seed, step=0.01):
        """IK waypoints on a vertical line, each seeded from the previous one (no joint flips). None if any step fails."""
        n = max(1, int(round(abs(z_to - z_from) / step)))
        out, s = [], seed
        for i in range(1, n + 1):
            q = self.solve(xy, z_from + (z_to - z_from) * i / n, s)
            if q is None:
                return None
            out.append(q)
            s = q
        return out


def main():
    partition = sys.argv[sys.argv.index("--partition") + 1] if "--partition" in sys.argv else "simple_arm_sim"
    sim = get_package_share_directory("simple_arm_sim")
    cell = yaml.safe_load(open(os.path.join(sim, "config", "cell.yaml")))
    cube_size, table_top = cell["cube"]["size"], cell["table"]["size"][2]
    rclpy.init()
    n = Grasp(partition, cell)

    print("0. Setup")
    if not (n.jtc.wait_for_server(10.0) and n.grip.wait_for_server(10.0) and n.ready()):
        print("  FAIL  need sim.launch.py gripper:=true and move_group.launch.py use_sim_time:=true in this ROS_DOMAIN_ID")
        sys.exit(1)
    n.spin(1.0)
    gz = n.poses()
    check("aruco_cube" in gz and "finger_left" in gz, "Gazebo reports the cube and both fingers (gripper:=true sim)")
    if fails:
        sys.exit(1)
    cx, cy, cz0 = gz["aruco_cube"]
    check(abs(cz0 - (table_top + cube_size / 2)) < 0.003, f"cube rests on the table at ({cx:.3f}, {cy:.3f}, {cz0:.4f})")
    jy = yaml.safe_load(open(os.path.join(get_package_share_directory("simple_arm_description"), "robots", "simple_arm", "joint.yaml")))
    tcp_offset = float(jy["gripper_tcp_joint"]["origin"]["xyz"].split()[2])   # gripper_tcp is this far beyond tool_tcp (the flange face)
    tool_grasp = cz0 + tcp_offset            # tool_tcp height when gripper_tcp is at the cube centre
    tool_pre = tool_grasp + 0.10
    xy = (cx, cy)

    print("1. Open and approach from above")
    r = n.gripper(0.03)
    check(r is not None and r[0], f"gripper opens to 0.03 m (reached_goal={r[0] if r else None})")
    home = [0.0] * 6
    n.send([home], 1.0)
    q_pre = n.solve(xy, tool_pre, [0.0, 0.5, 0.5, 0.0, 0.5, 0.0])
    check(q_pre is not None, f"IK finds the pre-grasp pose (tool_tcp {tool_pre:.3f} m above the floor, pointing down)")
    if q_pre is None:
        sys.exit(1)
    o = n.fk(q_pre).orientation
    z_down = -(1 - 2 * (o.x ** 2 + o.y ** 2))      # world z component of the tool's z axis, sign flipped: 1.0 = pointing straight down
    ydir = 1 - 2 * (o.x ** 2 + o.z ** 2)           # world y component of the tool's y axis: +1 = the fingers open along world +y
    check(z_down > 0.9995 and ydir > 0.9995, f"forward kinematics of that solution: tool points straight down (z {z_down:.4f}), finger axis along world y ({ydir:.4f})")
    desc = n.column(xy, tool_pre, tool_grasp, q_pre)
    check(desc is not None, f"IK finds {0 if desc is None else len(desc)} waypoints for the 1 cm steps of a vertical descent")
    if desc is None:
        sys.exit(1)
    code = n.send([q_pre], 6.0)
    check(code == 0, f"arm at the pre-grasp pose (error_code {code})")
    code = n.send(desc, 0.8)
    check(code == 0, f"vertical descent around the cube (error_code {code})")
    gz = n.poses()
    cube = gz["aruco_cube"]
    check(math.hypot(cube[0] - cx, cube[1] - cy) < 0.002, f"the open fingers did not touch the cube (moved {1000 * math.hypot(cube[0] - cx, cube[1] - cy):.2f} mm)")
    yl, yr = gz["finger_left"][1], gz["finger_right"][1]
    margin = min(abs(yl - cube[1]), abs(yr - cube[1])) - cube_size / 2
    check(yl > cube[1] > yr and margin > 0.002, f"cube is between the fingers, smallest gap to a finger {1000 * margin:.1f} mm (expected about 5 mm)")

    print("2. Close: the fingers must stop on the cube")
    r = n.gripper(0.0)
    check(r is not None and r[1] and not r[0], f"close goal 0 is blocked: stalled={r[1] if r else None}, reached_goal={r[0] if r else None}")
    fl, fr = n.q.get(LEFT, 9), n.q.get(RIGHT, 9)
    check(abs(fl - cube_size / 2) < 0.003 and abs(fr - cube_size / 2) < 0.003, f"each finger stops at {fl:.4f} / {fr:.4f} m (cube half width {cube_size / 2:.3f})")

    print("3. Lift: the cube must come with the gripper")
    gz = n.poses()
    rel0 = tuple(a - b for a, b in zip(gz["aruco_cube"], gz["link_6"]))
    code = n.send(list(reversed(desc[:-1])) + [q_pre], 0.8)
    n.spin(2.0)
    gz = n.poses()
    cube = gz["aruco_cube"]
    rel1 = tuple(a - b for a, b in zip(cube, gz["link_6"]))
    check(code == 0, f"lift trajectory done (error_code {code})")
    check(cube[2] - cz0 > 0.08, f"cube is {100 * (cube[2] - cz0):.1f} cm above where it lay")
    slip = max(abs(a - b) for a, b in zip(rel0, rel1))
    check(slip < 0.004, f"cube did not slip in the grip: position relative to link_6 changed by {1000 * slip:.2f} mm")

    print("4. Put it down and open: the cube must stay behind")
    code = n.send(desc, 0.8)
    gz = n.poses()
    down = gz["aruco_cube"]
    check(code == 0 and abs(down[2] - cz0) < 0.003, f"cube set back on the table (z {down[2]:.4f}, error_code {code})")
    r = n.gripper(0.03)
    check(r is not None and r[0], "gripper opens")
    code = n.send(list(reversed(desc[:-1])) + [q_pre], 0.8)
    n.spin(1.0)
    cube = n.poses()["aruco_cube"]
    check(abs(cube[2] - cz0) < 0.003 and math.hypot(cube[0] - down[0], cube[1] - down[1]) < 0.003,
          f"cube stayed on the table when the gripper rose (z {cube[2]:.4f}, moved {1000 * math.hypot(cube[0] - down[0], cube[1] - down[1]):.1f} mm)")

    print("5. Close on nothing: it must close completely (no object detected)")
    r = n.gripper(0.0)
    check(r is not None and r[0] and not r[1], f"empty gripper reaches 0: reached_goal={r[0] if r else None}, stalled={r[1] if r else None}")
    check(max(n.q.get(LEFT, 9), n.q.get(RIGHT, 9)) < 0.003, f"fingers at {n.q.get(LEFT, 9):.4f} / {n.q.get(RIGHT, 9):.4f} m")
    n.gripper(0.03)
    n.send([home], 6.0)

    print("RESULT: PASS" if not fails else f"RESULT: FAIL ({len(fails)} problem(s))")
    n.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if not fails else 1)


if __name__ == "__main__":
    main()
