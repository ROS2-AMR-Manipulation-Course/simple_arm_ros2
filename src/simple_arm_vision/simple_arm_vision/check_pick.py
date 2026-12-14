#!/usr/bin/env python3
"""Lesson 13 check: pick the cube from the camera pose in 8 of 10 runs, and notice an empty grasp.

Needs (same ROS_DOMAIN_ID and Gazebo partition):
  ros2 launch simple_arm_sim sim.launch.py headless:=true gripper:=true
  ros2 launch simple_arm_moveit_config move_group.launch.py rviz:=false use_sim_time:=true
  ros2 launch simple_arm_vision vision.launch.py
The ARM MOVES and the CUBE IS MOVED in Gazebo (gz set_pose to a random place before every run; restored at the end).
A run counts as a success only if Gazebo's own pose says: the cube ended within 2 cm of the place target, lying flat on the table.
Usage: ros2 run simple_arm_vision check_pick [--runs 10] [--min N (default 80 % of runs)] [--seed 1] [--partition NAME]
"""
import math
import os
import random
import re
import subprocess
import sys
import time

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from moveit_msgs.msg import PlanningSceneComponents
from moveit_msgs.srv import GetPlanningScene

from simple_arm_vision.pick_cube import Picker, pick_and_place

PLACE = (0.42, 0.15)                    # where the cube is put down (base_link x, y)
REGION = {"x": (0.38, 0.45), "y": (-0.20, -0.02), "yaw": (-0.7, 0.7)}    # random cube poses: inside the tool-down reach (docs/PICK_AND_PLACE.md)
fails = []


def check(ok, text):
    print(("  PASS  " if ok else "  FAIL  ") + text, flush=True)
    if not ok:
        fails.append(text)


class Gz:
    def __init__(self, world, partition):
        self.world, self.env = world, {**os.environ, "GZ_PARTITION": partition}

    def cube(self):
        try:
            out = subprocess.run(["gz", "topic", "-e", "-n", "1", "-t", f"/world/{self.world}/dynamic_pose/info"],
                                 capture_output=True, text=True, env=self.env, timeout=12).stdout
        except subprocess.TimeoutExpired:
            return None
        for blk in out.split("\npose {")[1:]:
            if 'name: "aruco_cube"' in blk:
                pos = re.search(r"position \{(.*?)\}", blk, re.S).group(1)
                return tuple(float(m.group(1)) if (m := re.search(rf"{a}: (\S+)", pos)) else 0.0 for a in "xyz")
        return None

    def put_cube(self, x, y, z, yaw):
        req = (f'name: "aruco_cube" position {{x: {x} y: {y} z: {z}}} '
               f'orientation {{x: 0 y: 0 z: {math.sin(yaw / 2)} w: {math.cos(yaw / 2)}}}')
        r = subprocess.run(["gz", "service", "-s", f"/world/{self.world}/set_pose", "--reqtype", "gz.msgs.Pose", "--reptype",
                            "gz.msgs.Boolean", "--timeout", "3000", "--req", req], capture_output=True, text=True, env=self.env)
        return "true" in r.stdout


def scene_names(pk):
    """(world object names, attached object names) from move_group."""
    cli = pk.create_client(GetPlanningScene, "/get_planning_scene")
    if not cli.wait_for_service(timeout_sec=5.0):
        return None
    req = GetPlanningScene.Request()
    req.components.components = PlanningSceneComponents.WORLD_OBJECT_NAMES | PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS
    r = pk.wait(cli.call_async(req), 10)
    if r is None:
        return None
    return [o.id for o in r.scene.world.collision_objects], [a.object.id for a in r.scene.robot_state.attached_collision_objects]


def main():
    arg = lambda name, default: type(default)(sys.argv[sys.argv.index(name) + 1]) if name in sys.argv else default      # noqa: E731
    runs, seed, partition = arg("--runs", 10), arg("--seed", 1), arg("--partition", "simple_arm_sim")
    need = arg("--min", (int(runs) * 8 + 9) // 10)      # default: 80 % of the runs, rounded up (8 of 10, 3 of 3)
    cell = yaml.safe_load(open(os.path.join(get_package_share_directory("simple_arm_sim"), "config", "cell.yaml")))
    edge, top = cell["cube"]["size"], cell["table"]["size"][2]
    rest_z = top + edge / 2
    rclpy.init()
    pk = Picker("check_pick")
    gz = Gz(cell["world_name"], partition)

    print("0. Setup")
    ok = pk.jtc.wait_for_server(10.0) and pk.grip.wait_for_server(10.0) and pk.ready()
    check(bool(ok), "controllers and MoveIt services are up (sim gripper:=true, move_group use_sim_time:=true)")
    start = gz.cube()
    check(start is not None, "Gazebo ground truth readable (right GZ_PARTITION?)")
    if not ok or start is None:
        sys.exit(1)
    pk.spin(1.0)
    pk.set_detector_scene(True)

    print(f"1. {runs} pick and place runs from random cube poses (seed {seed}); success = cube within 2 cm of {PLACE}, flat on the table")
    rng = random.Random(seed)
    wins, rows = 0, []
    for i in range(1, runs + 1):
        x, y, yaw = rng.uniform(*REGION["x"]), rng.uniform(*REGION["y"]), rng.uniform(*REGION["yaw"])
        gz.put_cube(x, y, rest_z + 0.0005, yaw)
        pk.spin(2.5)
        print(f"run {i}: cube put at ({x:.3f}, {y:.3f}) yaw {math.degrees(yaw):.0f} deg", flush=True)
        seen = {}
        hooks = {"carried": lambda r: seen.update(z=(gz.cube() or (0, 0, 0))[2], scene=scene_names(pk))}
        t0 = time.time()
        r = pick_and_place(pk, PLACE, edge, top, hooks=hooks, log=lambda s: print(s, flush=True))
        end = gz.cube()
        err = None if end is None else math.hypot(end[0] - PLACE[0], end[1] - PLACE[1])
        good = r["stage"] == "done" and r["grasped"] and err is not None and err < 0.02 and abs(end[2] - rest_z) < 0.003
        wins += good
        rows.append((i, good, r["stage"], err, seen.get("z")))
        print(f"  -> {'SUCCESS' if good else 'FAILED'}: stage {r['stage']}, cube {'?' if err is None else f'{1000 * err:.1f} mm from the target'}, "
              f"carried at z {seen.get('z', float('nan')):.3f}, {time.time() - t0:.0f} s", flush=True)
        if i == 1 and r["stage"] == "done":
            sc = seen.get("scene")
            check(sc is not None and "cube" in sc[1] and "cube" not in sc[0], f"while carried: cube is an ATTACHED object, not a world object ({sc})")
            check(bool(r.get("attached")) and bool(r.get("detached")), "attach and detach were accepted by move_group")
            pk.spin(2.5)
            sc = scene_names(pk)
            check(sc is not None and "cube" in sc[0] and "cube" not in sc[1], f"after the place: cube is a world object again, nothing attached ({sc})")
    print("      " + "  ".join(f"{i}:{'ok' if g else 'X'}" for i, g, *_ in rows))
    check(wins >= need, f"{wins} of {runs} runs picked and placed the cube (need {need})")

    print("2. Grasp at empty space must be noticed")
    gz.put_cube(0.40, -0.10, rest_z + 0.0005, 0.0)
    pk.spin(2.5)
    before = gz.cube()
    r = pick_and_place(pk, PLACE, edge, top, pick=(0.40, 0.02, 0.0), log=lambda s: print(s, flush=True))       # 12 cm beside the cube
    after = gz.cube()
    check(r["stage"] == "missed" and not r["grasped"], f"closing on nothing is reported as a miss (stage {r['stage']}, fingers {r.get('fingers')})")
    check(after is not None and math.hypot(after[0] - before[0], after[1] - before[1]) < 0.002, "the cube was not touched")

    gz.put_cube(start[0], start[1], start[2], 0.0)
    print("RESULT: PASS" if not fails else f"RESULT: FAIL ({len(fails)} problem(s))")
    pk.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if not fails else 1)


if __name__ == "__main__":
    main()
