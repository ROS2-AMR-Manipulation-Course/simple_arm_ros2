#!/usr/bin/env python3
"""MTC pick-and-place check in Gazebo. Needs `ros2 launch simple_arm_mtc stack.launch.py` running (same ROS_DOMAIN_ID).

Each run: put the cube at a random reachable place (gz set_pose), run the task (cube pose from the CAMERA), then judge from
Gazebo's own pose: cube within 2 cm of the target and lying flat. Then one unreachable cube: the task must find no
solution and nothing may move. The arm MOVES and the cube is moved.
Usage: ros2 run simple_arm_mtc check_mtc.py [--runs 10] [--seed 1] [--partition simple_arm_sim]
"""
import math
import os
import random
import re
import subprocess
import sys
import time

import yaml
from ament_index_python.packages import get_package_share_directory

fails = []


def check(ok, text):
    print(("  PASS  " if ok else "  FAIL  ") + text, flush=True)
    if not ok:
        fails.append(text)


def arg(name, default):
    return type(default)(sys.argv[sys.argv.index(name) + 1]) if name in sys.argv else default


class Gazebo:
    def __init__(self, world, partition):
        self.world, self.env = world, {**os.environ, "GZ_PARTITION": partition}

    def set_cube(self, x, y, z, yaw):
        req = (f'name: "aruco_cube" position {{x: {x} y: {y} z: {z}}} '
               f'orientation {{x: 0 y: 0 z: {math.sin(yaw / 2)} w: {math.cos(yaw / 2)}}}')
        r = subprocess.run(["gz", "service", "-s", f"/world/{self.world}/set_pose", "--reqtype", "gz.msgs.Pose", "--reptype",
                            "gz.msgs.Boolean", "--timeout", "3000", "--req", req], capture_output=True, text=True, env=self.env)
        return "true" in r.stdout

    def cube(self):
        """(x, y, z, tilt) of aruco_cube from Gazebo, or None. tilt = angle between the cube's z axis and world z."""
        try:
            out = subprocess.run(["gz", "topic", "-e", "-n", "1", "-t", f"/world/{self.world}/dynamic_pose/info"],
                                 capture_output=True, text=True, env=self.env, timeout=12).stdout
        except subprocess.TimeoutExpired:
            return None
        for blk in out.split("\npose {")[1:]:
            if 'name: "aruco_cube"' not in blk:
                continue
            def fields(key, names):
                m = re.search(key + r" \{(.*?)\}", blk, re.S)
                body = m.group(1) if m else ""
                return [float(f.group(1)) if (f := re.search(rf"\b{n}: (\S+)", body)) else 0.0 for n in names]
            x, y, z = fields("position", "xyz")
            qx, qy, _, _ = fields("orientation", "xyzw")
            return x, y, z, math.acos(max(-1.0, min(1.0, 1 - 2 * (qx * qx + qy * qy))))
        return None


def run_task(*extra, timeout=240):
    cmd = ["ros2", "launch", "simple_arm_mtc", "pick_place.launch.py", "execute:=true", "use_sim_time:=true", *extra]
    try:
        out = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
    except subprocess.TimeoutExpired:
        return "RESULT: FAIL timeout"
    lines = [l for l in (out.stdout + out.stderr).splitlines() if "RESULT:" in l]
    return "RESULT:" + lines[-1].split("RESULT:", 1)[1] if lines else "no RESULT line"


def main():
    runs, seed, partition = arg("--runs", 10), arg("--seed", 1), arg("--partition", "simple_arm_sim")
    need = (runs * 8 + 9) // 10
    cell = yaml.safe_load(open(os.path.join(get_package_share_directory("simple_arm_sim"), "config", "cell.yaml")))
    task = yaml.safe_load(open(os.path.join(get_package_share_directory("simple_arm_mtc"), "config", "task.yaml")))
    target = (task["place_x"], task["place_y"])
    rest_z = cell["table"]["size"][2] + cell["cube"]["size"] / 2
    gz = Gazebo(cell["world_name"], partition)
    if gz.cube() is None:
        print("  FAIL  no cube in Gazebo: start simple_arm_mtc stack.launch.py first (same ROS_DOMAIN_ID and partition)")
        sys.exit(1)
    rng = random.Random(seed)
    wins = 0
    print(f"1. {runs} picks from random places (target ({target[0]}, {target[1]}), seed {seed})")
    for i in range(1, runs + 1):
        x, y, yaw = rng.uniform(0.38, 0.45), rng.uniform(-0.20, -0.02), rng.uniform(-0.7, 0.7)
        gz.set_cube(x, y, rest_z, yaw)
        time.sleep(3.0)                     # cube settles, detector sees the new place
        t0 = time.time()
        result = run_task("use_vision:=true")
        time.sleep(1.0)
        c = gz.cube()
        dist = math.hypot(c[0] - target[0], c[1] - target[1]) if c else 9.0
        ok = c is not None and dist < 0.02 and abs(c[2] - rest_z) < 0.005 and c[3] < 0.05
        wins += ok
        print(f"  run {i:2d}: cube ({x:.3f}, {y:.3f}, yaw {yaw:+.2f}) -> {1000 * dist:.1f} mm from target, "
              f"{'placed' if ok else 'NOT placed'} ({time.time() - t0:.0f} s; {result})", flush=True)
    check(wins >= need, f"{wins} of {runs} runs picked and placed the cube (need {need})")

    print("2. Unreachable cube: no solution, nothing moves")
    gz.set_cube(0.60, 0.0, rest_z, 0.0)     # on the table, beyond the tool-down reach
    time.sleep(3.0)
    before = gz.cube()
    result = run_task("use_vision:=false", "cube_x:=0.60", "cube_y:=0.0")
    after = gz.cube()
    check("no solution" in result, f"task reports: {result}")
    check(before is not None and after is not None and math.dist(before[:3], after[:3]) < 0.002, "the cube was not moved")

    gz.set_cube(cell["cube"]["xy"][0], cell["cube"]["xy"][1], rest_z, cell["cube"]["yaw"])
    print("\nRESULT: PASS" if not fails else f"\nRESULT: FAIL ({len(fails)} problem(s))")
    sys.exit(0 if not fails else 1)


if __name__ == "__main__":
    main()
