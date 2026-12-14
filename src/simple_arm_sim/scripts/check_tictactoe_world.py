#!/usr/bin/env python3
"""Step 1 check of the TicTacToe world. Needs: ros2 launch simple_arm_sim sim.launch.py world:=tictactoe gripper:=true
(same ROS_DOMAIN_ID). Checks the committed SDF matches the YAML, every piece rests in its supply slot and stays there,
and the camera sees red on each X piece, blue on each O piece and nothing coloured in the nine cells. Nothing moves.
Usage: ros2 run simple_arm_sim check_tictactoe_world.py [--partition NAME] [--image FILE.png]"""
import math
import os
import re
import subprocess
import sys
import time

import cv2
import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

fails = []


def check(ok, text):
    print(("  PASS  " if ok else "  FAIL  ") + text, flush=True)
    if not ok:
        fails.append(text)


def arg(name, default):
    return sys.argv[sys.argv.index(name) + 1] if name in sys.argv else default


def gz_positions(world, partition):
    env = {**os.environ, "GZ_PARTITION": partition}
    try:        # pose/info lists every model, also those at rest
        out = subprocess.run(["gz", "topic", "-e", "-n", "1", "-t", f"/world/{world}/pose/info"], capture_output=True,
                             text=True, env=env, timeout=12).stdout
    except subprocess.TimeoutExpired:
        return {}
    poses = {}
    for blk in out.split("\npose {"):
        name, pos = re.search(r'name: "(piece_[xo]_\d)"', blk), re.search(r"position \{(.*?)\}", blk, re.S)
        if name and pos:
            poses[name.group(1)] = tuple(float(m.group(1)) if (m := re.search(rf"\b{a}: (\S+)", pos.group(1))) else 0.0
                                         for a in "xyz")
    return poses


def camera_image():
    rclpy.init()
    n = Node("check_tictactoe_world")
    got = []
    n.create_subscription(Image, "/camera/image_raw", got.append, qos_profile_sensor_data)
    end = time.time() + 20
    while len(got) < 3 and time.time() < end:
        rclpy.spin_once(n, timeout_sec=0.1)
    n.destroy_node()
    rclpy.shutdown()
    if not got:
        return None
    m = got[-1]
    return np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)          # rgb8


def main():
    share = get_package_share_directory("simple_arm_sim")
    load = lambda f: yaml.safe_load(open(os.path.join(share, "config", f)))       # noqa: E731
    cfg, cell = load("tictactoe.yaml"), load("cell.yaml")
    partition = arg("--partition", "simple_arm_sim")
    top, s = cell["table"]["size"][2], cfg["piece"]["size"]
    slots = {f"piece_{k}_{i + 1}": xy for k in ("x", "o") for i, xy in enumerate(cfg["supply"][k])}

    print("1. World file")
    lib = os.path.dirname(os.path.realpath(__file__))
    made = subprocess.run([sys.executable, os.path.join(lib, "make_tictactoe_world.py"), "--stdout"], capture_output=True, text=True).stdout
    path = os.path.join(share, "worlds", "tictactoe_world.sdf")
    check(made == open(path).read(), "worlds/tictactoe_world.sdf matches tictactoe.yaml + cell.yaml")
    r = subprocess.run(["gz", "sdf", "-k", path], capture_output=True, text=True)
    check(r.returncode == 0 and "Valid" in r.stdout, "gz sdf -k says the file is valid")

    print("2. Pieces in Gazebo")
    first = gz_positions(cfg["world_name"], partition)
    check(sorted(first) == sorted(slots), f"10 pieces present (found {len(first)})")
    if sorted(first) != sorted(slots):
        print("\nRESULT: FAIL (start sim.launch.py world:=tictactoe in this ROS_DOMAIN_ID)")
        sys.exit(1)
    worst = max(math.dist(first[n][:2], slots[n]) for n in slots)
    height = max(abs(first[n][2] - (top + s / 2)) for n in slots)
    check(worst < 0.002 and height < 0.002, f"all in their supply slot, resting on the table (xy {1000 * worst:.2f} mm, z {1000 * height:.2f} mm)")
    time.sleep(5.0)
    second = gz_positions(cfg["world_name"], partition)
    drift = max(math.dist(first[n], second[n]) if n in second else 9.0 for n in slots)
    check(drift < 0.0005, f"nothing drifts in 5 s ({1000 * drift:.3f} mm)")

    print("3. Camera")
    img = camera_image()
    check(img is not None, "image received")
    if img is not None:
        if "--image" in sys.argv:
            cv2.imwrite(arg("--image", ""), cv2.cvtColor(img, cv2.COLOR_RGB2BGR))
        cam = cell["camera"]
        f = cam["width"] / 2 / math.tan(cam["hfov"] / 2)
        depth = cam["xyz"][2] - (top + s)
        rgb = img.astype(int)
        red = (rgb[..., 0] > 90) & (rgb[..., 0] > 2 * rgb[..., 1]) & (rgb[..., 0] > 2 * rgb[..., 2])
        blue = (rgb[..., 2] > 90) & (rgb[..., 2] > 1.6 * rgb[..., 0]) & (rgb[..., 2] > 1.4 * rgb[..., 1])

        def count(mask, xy, half):
            u = int(round(cam["width"] / 2 - f * (xy[1] - cam["xyz"][1]) / depth))       # image right = world -y
            v = int(round(cam["height"] / 2 - f * (xy[0] - cam["xyz"][0]) / depth))      # image up = world +x
            h = int(f * half / depth)
            return int(mask[max(v - h, 0):v + h + 1, max(u - h, 0):u + h + 1].sum())

        seen = {n: (count(red, xy, s / 2), count(blue, xy, s / 2)) for n, xy in slots.items()}
        good = [n for n, (r_, b_) in seen.items() if ((r_ > 30 and b_ == 0) if "_x_" in n else (b_ > 30 and r_ == 0))]
        check(len(good) == 10, f"{len(good)} of 10 pieces show their colour (red X, blue O); (red, blue) pixels: {seen}")
        b, (cx, cy) = cfg["board"], cfg["board"]["center"]
        cells = [(cx + i * b["cell"], cy + j * b["cell"]) for i in (1, 0, -1) for j in (1, 0, -1)]
        coloured = sum(count(red, c, b["cell"] / 2) + count(blue, c, b["cell"] / 2) for c in cells)
        check(coloured == 0, f"the nine cells are empty (coloured pixels: {coloured})")

    print("\nRESULT: PASS" if not fails else f"\nRESULT: FAIL ({len(fails)} problem(s))")
    sys.exit(0 if not fails else 1)


if __name__ == "__main__":
    main()
