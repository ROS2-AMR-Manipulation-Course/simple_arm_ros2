#!/usr/bin/env python3
"""Lesson 9: a lesson script with moveit_py. Go to A, then B, then home, N times, and verify every stop.

Run (demo must be running):
    ros2 launch simple_arm_moveit_config demo.launch.py rviz:=false
    ros2 launch simple_arm_moveit_config script.launch.py script:=go_a_b_home.py cycles:=3
A and B are tool poses in frame `world`, tool pointing down. Edit them in POSES below. IK is solved once for each (fixed seed),
then every move is a Pilz PTP joint-space move to that solution, so repeated visits end in the same configuration.
Every move returns True/False and every stop is verified; the script exits 1 and prints RESULT: FAIL if anything failed.
The arm DOES move (fake hardware).
"""
import math
import os
import sys

import rclpy
from geometry_msgs.msg import PoseStamped
from moveit.core.robot_state import RobotState
from moveit.planning import MoveItPy, PlanRequestParameters
from rclpy.logging import get_logger

LOG = get_logger("go_a_b_home")
GROUP, TIP, FRAME = "arm", "tool_tcp", "world"
DOWN = (0.0, 1.0, 0.0, 0.0)                 # x, y, z, w: tool z axis along -z
POSES = {                                   # name -> (x, y, z) in metres
    "A": (0.30, -0.15, 0.30),
    "B": (0.30, 0.15, 0.30),
}
IK_SEED = [0.0, 0.5, 0.5, 0.0, 0.5, 0.0]    # fixed seed: IK for A and B always starts from here (picks the same solution)
POS_TOL = 0.002                             # m   (a stop counts as reached inside this)
JOINT_TOL = 0.01                            # rad (home)
SCALE = 0.3


def pose_msg(xyz):
    p = PoseStamped()
    p.header.frame_id = FRAME
    p.pose.position.x, p.pose.position.y, p.pose.position.z = xyz
    p.pose.orientation.x, p.pose.orientation.y, p.pose.orientation.z, p.pose.orientation.w = DOWN
    return p


class Mover:
    def __init__(self):
        self.robot = MoveItPy(node_name="moveit_py")
        self.arm = self.robot.get_planning_component(GROUP)
        self.params = PlanRequestParameters(self.robot, "")
        self.params.planning_pipeline = "pilz_industrial_motion_planner"
        self.params.planner_id = "PTP"
        self.params.planning_attempts = 1
        self.params.planning_time = 5.0
        self.params.max_velocity_scaling_factor = SCALE
        self.params.max_acceleration_scaling_factor = SCALE

    def tool_xyz(self):
        monitor = self.robot.get_planning_scene_monitor()
        with monitor.read_only() as scene:
            t = scene.current_state.get_pose(TIP).position
            return (t.x, t.y, t.z)

    def joints(self):
        monitor = self.robot.get_planning_scene_monitor()
        with monitor.read_only() as scene:
            return list(scene.current_state.get_joint_group_positions(GROUP))

    def go(self, goal_kwargs):
        """Plan from the current state, execute, return True only if planning AND execution succeeded."""
        self.arm.set_start_state_to_current_state()
        self.arm.set_goal_state(**goal_kwargs)
        result = self.arm.plan(self.params)
        if not result:
            LOG.error("planning failed")
            return False
        status = self.robot.execute(result.trajectory, controllers=[])
        if not status:
            LOG.error(f"execution failed: {status}")
        return bool(status)

    def solve_ik(self, xyz):
        """Joint goal (RobotState) for the tool at xyz, tool pointing down, or None. Done ONCE, before any motion.
        Why not give the pose to the planner? Pilz PTP then solves IK from the current state at every move, and from the
        singular home pose that failed with NO_IK_SOLUTION in about 1 move of 20 (observed). A fixed seed gives the same
        joint solution every time, so every visit ends in the same configuration."""
        state = RobotState(self.robot.get_robot_model())
        state.set_joint_group_positions(GROUP, IK_SEED)
        state.update()
        if not state.set_from_ik(GROUP, pose_msg(xyz).pose, TIP, 0.2):
            return None
        state.update()
        t = state.get_pose(TIP).position
        if math.dist((t.x, t.y, t.z), xyz) > 0.0005:       # trust but verify: FK of the answer
            return None
        return state

    def go_state(self, state):
        return self.go({"robot_state": state})

    def go_named(self, name):
        return self.go({"configuration_name": name})


def main():
    args = rclpy.utilities.remove_ros_args(sys.argv)
    cycles = int(args[1]) if len(args) > 1 else 3
    if len(args) > 2 and args[2] == "--unreachable-b":      # negative test used by check_scripting.py
        POSES["B"] = (0.9, 0.0, 0.5)
    rclpy.init(args=sys.argv)
    mover = Mover()
    home = mover.arm.get_named_target_state_values("home")
    home_q = [home[f"joint_{i}"] for i in range(1, 7)]
    problems, stops = [], []
    goals = {}
    for name, xyz in POSES.items():
        goals[name] = mover.solve_ik(xyz)
        if goals[name] is None:
            LOG.error(f"{name}: no IK solution for {xyz}: unreachable, skipping it")
            problems.append(f"{name}: no IK solution for {xyz}")
        else:
            LOG.info(f"{name}: IK joints {[round(v, 3) for v in goals[name].get_joint_group_positions(GROUP)]}")

    def stop(label, ok):
        xyz, q = mover.tool_xyz(), mover.joints()
        stops.append((label, xyz, q))
        LOG.info(f"{label}: tool ({xyz[0]:.4f}, {xyz[1]:.4f}, {xyz[2]:.4f})  motion {'ok' if ok else 'FAILED'}")
        if not ok:
            problems.append(f"{label}: motion failed")
        elif label in POSES and math.dist(xyz, POSES[label]) > POS_TOL:
            problems.append(f"{label}: tool {math.dist(xyz, POSES[label]) * 1000:.2f} mm from target")
        elif label == "home" and max(abs(a - b) for a, b in zip(q, home_q)) > JOINT_TOL:
            problems.append("home: joints not at home")

    for c in range(1, cycles + 1):
        LOG.info(f"--- cycle {c}/{cycles}")
        for name in POSES:
            if goals[name] is not None:
                stop(name, mover.go_state(goals[name]))
        stop("home", mover.go_named("home"))

    # repeatability: spread of the tool position over all visits of the same stop
    for label in ("A", "B", "home"):
        pts = [s[1] for s in stops if s[0] == label]
        if not pts:
            continue
        spread = max(math.dist(a, b) for a in pts for b in pts)
        LOG.info(f"repeatability {label}: {len(pts)} visits, largest distance between visits {spread * 1000:.3f} mm")
        if spread > 0.0005:
            problems.append(f"{label}: visits differ by {spread * 1000:.3f} mm")
    LOG.info("RESULT: PASS" if not problems else "RESULT: FAIL " + "; ".join(problems))
    # Observed on this PC (Jazzy moveit_py): when `mover` (the C++ MoveItPy objects) is destroyed at normal exit, the process
    # segfaults (exit code -11), with or without MoveItPy.shutdown(). The work is finished here, so leave without that teardown.
    sys.stdout.flush()
    sys.stderr.flush()
    os._exit(0 if not problems else 1)


if __name__ == "__main__":
    main()
