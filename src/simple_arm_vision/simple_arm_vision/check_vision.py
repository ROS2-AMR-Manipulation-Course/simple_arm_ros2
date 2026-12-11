#!/usr/bin/env python3
"""Lesson 12 check: the detector finds the cube where Gazebo says it is, and publishes nothing when the marker is hidden.

Needs (same ROS_DOMAIN_ID and Gazebo partition):
  ros2 launch simple_arm_sim sim.launch.py headless:=true
  ros2 launch simple_arm_moveit_config move_group.launch.py rviz:=false use_sim_time:=true     (for the planning-scene part)
  ros2 launch simple_arm_vision vision.launch.py
The check MOVES THE CUBE in Gazebo (gz set_pose) and puts it back at the end. Ground truth = Gazebo's own pose of `aruco_cube`.
Usage: ros2 run simple_arm_vision check_vision [--partition NAME]
"""
import math
import os
import re
import subprocess
import sys
import time

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from moveit_msgs.msg import PlanningSceneComponents
from moveit_msgs.srv import GetPlanningScene
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from simple_arm_vision.geometry import quat_to_matrix

TOL = 0.010          # m, the lesson's requirement
fails = []


def check(ok, text):
    print(("  PASS  " if ok else "  FAIL  ") + text)
    if not ok:
        fails.append(text)


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Check(Node):
    def __init__(self, partition, world):
        super().__init__("check_vision", parameter_overrides=[rclpy.Parameter("use_sim_time", rclpy.Parameter.Type.BOOL, True)])
        self.partition, self.world = partition, world
        self.poses, self.pnp, self.stamps = [], [], set()
        self.create_subscription(PoseStamped, "/vision/cube_pose", lambda m: self.poses.append((time.time(), m)), 10)
        self.create_subscription(PoseStamped, "/vision/cube_pose_pnp", lambda m: self.pnp.append(m), 10)
        self.create_subscription(Image, "/camera/image_raw", self.on_img, qos_profile_sensor_data)
        self.scene = self.create_client(GetPlanningScene, "/get_planning_scene")

    def on_img(self, m):
        self.stamps.add((m.header.stamp.sec, m.header.stamp.nanosec))
        if len(self.stamps) > 600:
            self.stamps = set(sorted(self.stamps)[-300:])

    def spin(self, secs):
        t0 = time.time()
        while time.time() - t0 < secs:
            rclpy.spin_once(self, timeout_sec=0.05)

    def env(self):
        return {**os.environ, "GZ_PARTITION": self.partition}

    def truth(self):
        """(x, y, z, yaw) of the cube from Gazebo's pose broadcast, or None."""
        try:
            out = subprocess.run(["gz", "topic", "-e", "-n", "1", "-t", f"/world/{self.world}/dynamic_pose/info"],
                                 capture_output=True, text=True, env=self.env(), timeout=12).stdout
        except subprocess.TimeoutExpired:
            return None
        for blk in out.split("\npose {")[1:]:
            if 'name: "aruco_cube"' in blk:
                pos = re.search(r"position \{(.*?)\}", blk, re.S).group(1)
                ori = re.search(r"orientation \{(.*?)\}", blk, re.S).group(1)
                g = lambda s, a: float(m.group(1)) if (m := re.search(rf"{a}: (\S+)", s)) else 0.0      # noqa: E731
                return g(pos, "x"), g(pos, "y"), g(pos, "z"), 2 * math.atan2(g(ori, "z"), g(ori, "w") or 1.0)
        return None

    def set_cube(self, x, y, z, yaw):
        req = (f'name: "aruco_cube" position {{x: {x} y: {y} z: {z}}} '
               f'orientation {{x: 0 y: 0 z: {math.sin(yaw / 2)} w: {math.cos(yaw / 2)}}}')
        r = subprocess.run(["gz", "service", "-s", f"/world/{self.world}/set_pose", "--reqtype", "gz.msgs.Pose", "--reptype",
                            "gz.msgs.Boolean", "--timeout", "3000", "--req", req], capture_output=True, text=True, env=self.env())
        return "true" in r.stdout

    def collect(self, secs):
        """Poses (as x, y, z, yaw arrays) received during the next `secs` seconds."""
        n0, p0 = len(self.poses), len(self.pnp)
        self.spin(secs)
        f = lambda m: (m.pose.position.x, m.pose.position.y, m.pose.position.z, 2 * math.atan2(m.pose.orientation.z, m.pose.orientation.w))  # noqa: E731
        return [m for _, m in self.poses[n0:]], np.array([f(m) for _, m in self.poses[n0:]]), np.array([f(m) for m in self.pnp[p0:]])

    def scene_cube(self):
        """Position of the object `cube` in the planning scene, or None."""
        if not self.scene.wait_for_service(timeout_sec=5.0):
            return "no-service"
        req = GetPlanningScene.Request()
        req.components.components = PlanningSceneComponents.WORLD_OBJECT_GEOMETRY
        fut = self.scene.call_async(req)
        t0 = time.time()
        while not fut.done() and time.time() - t0 < 10:
            rclpy.spin_once(self, timeout_sec=0.05)
        if not fut.done():
            return "no-service"
        for o in fut.result().scene.world.collision_objects:
            if o.id == "cube":
                # MoveIt stores the shape pose inside the object's own pose and may leave a zero offset in primitive_poses:
                # the shape position is object pose composed with the shape offset.
                q, q0 = o.pose.orientation, o.primitive_poses[0].position
                R = quat_to_matrix(q.x, q.y, q.z, q.w)
                pos = np.array([o.pose.position.x, o.pose.position.y, o.pose.position.z]) + R @ np.array([q0.x, q0.y, q0.z])
                return tuple(pos)
        return None


def main():
    partition = sys.argv[sys.argv.index("--partition") + 1] if "--partition" in sys.argv else "simple_arm_sim"
    sim = get_package_share_directory("simple_arm_sim")
    cell = yaml.safe_load(open(os.path.join(sim, "config", "cell.yaml")))
    vis = yaml.safe_load(open(os.path.join(get_package_share_directory("simple_arm_vision"), "config", "vision.yaml")))["aruco_detector"]["ros__parameters"]
    rclpy.init()
    n = Check(partition, cell["world_name"])
    cu, tb = cell["cube"], cell["table"]

    print("1. Configuration agrees with the world (cell.yaml is the source of truth)")
    marker = cu["size"] * (cu["marker_modules"] - 2) / cu["marker_modules"]
    check(abs(vis["marker_length"] - marker) < 1e-6, f"marker_length {vis['marker_length']} = cube edge x (modules-2)/modules = {marker}")
    check(abs(vis["cube_edge"] - cu["size"]) < 1e-6, f"cube_edge {vis['cube_edge']} = world cube {cu['size']}")
    check(abs(vis["support_z"] - tb["size"][2]) < 1e-6, f"support_z {vis['support_z']} = table top {tb['size'][2]}")
    check(vis["marker_id"] == cu["marker_id"] and vis["marker_dictionary"] == cu["marker_dictionary"], "marker id and dictionary equal the world's")

    print("2. Detections arrive")
    n.spin(1.0)
    start = n.truth()
    check(start is not None, "Gazebo ground truth readable (right GZ_PARTITION?)")
    if start is None:
        sys.exit(1)
    msgs, gt_est, pnp = n.collect(3.0)
    rate = len(msgs) / 3.0
    check(rate > 8.0, f"/vision/cube_pose at {rate:.1f} Hz (camera 15 Hz)")
    if len(msgs) == 0:
        print("  FAIL  no detections: is vision.launch.py running (and use_sim_time)?")
        sys.exit(1)
    check(all(m.header.frame_id == vis["target_frame"] for m in msgs), f"poses are in frame '{vis['target_frame']}'")
    ok_stamp = sum((m.header.stamp.sec, m.header.stamp.nanosec) in n.stamps for m in msgs)
    check(ok_stamp >= 0.9 * len(msgs), f"pose stamp = camera image stamp ({ok_stamp}/{len(msgs)} equal one): the transform was done at the picture time")

    print("3. Accuracy against Gazebo ground truth (cube where it lies)")
    gt = n.truth()
    err = np.linalg.norm(gt_est[:, :3] - np.array(gt[:3]), axis=1)
    print(f"      cube truth ({gt[0]:.4f}, {gt[1]:.4f}, {gt[2]:.4f}); detected mean ({gt_est[:, 0].mean():.4f}, {gt_est[:, 1].mean():.4f}, {gt_est[:, 2].mean():.4f})")
    check(err.max() < TOL, f"position error max {1000 * err.max():.1f} mm, mean {1000 * err.mean():.1f} mm (limit {1000 * TOL:.0f} mm)")
    xy = np.linalg.norm(gt_est[:, :2] - np.array(gt[:2]), axis=1)
    print(f"      of which x,y only: max {1000 * xy.max():.2f} mm; the height z = {gt_est[:, 2].mean():.4f} is ASSUMED from the table height (use_height_prior)")
    ey = np.array([abs(wrap(a - gt[3])) for a in gt_est[:, 3]])
    check(math.degrees(ey.max()) < 3.0, f"yaw error max {math.degrees(ey.max()):.2f} deg (limit 3)")
    if len(pnp):
        e3 = np.linalg.norm(pnp[:, :3] - np.array(gt[:3]), axis=1)
        print(f"      for comparison, /vision/cube_pose_pnp (position from the marker size alone): mean error {1000 * e3.mean():.1f} mm, "
              f"z {1000 * (pnp[:, 2].mean() - gt[2]):+.1f} mm, x,y {1000 * np.linalg.norm(pnp[:, :2].mean(0) - np.array(gt[:2])):.1f} mm")

    print("4. The cube is moved and turned: the detection follows")
    for (x, y, yaw) in ((0.36, 0.08, 0.6), (0.52, -0.15, -0.9), (0.42, 0.02, 1.2)):
        ok = n.set_cube(x, y, cu["size"] / 2 + tb["size"][2] + 0.0005, yaw)
        n.spin(2.0)
        _, est, _ = n.collect(1.5)
        gt = n.truth()
        if not ok or gt is None or len(est) == 0:
            check(False, f"cube set to ({x}, {y}, yaw {yaw}): set_pose {ok}, detections {len(est)}")
            continue
        e = np.linalg.norm(est[-5:, :3].mean(0) - np.array(gt[:3]))
        ya = abs(wrap(est[-5:, 3].mean() - gt[3]))
        check(e < TOL and math.degrees(ya) < 3.0, f"cube at ({gt[0]:.3f}, {gt[1]:.3f}) yaw {math.degrees(gt[3]):.0f} deg: position error {1000 * e:.1f} mm, yaw error {math.degrees(ya):.2f} deg")

    print("5. Planning scene")
    n.spin(1.0)
    sc = n.scene_cube()
    if sc == "no-service":
        check(False, "no /get_planning_scene (start move_group.launch.py use_sim_time:=true)")
    else:
        gt = n.truth()
        check(sc is not None and np.linalg.norm(np.array(sc) - np.array(gt[:3])) < TOL,
              f"cube object in the MoveIt planning scene at {None if sc is None else tuple(round(v, 3) for v in sc)} (truth {tuple(round(v, 3) for v in gt[:3])})")

    print("6. Marker hidden: no pose, and the cube leaves the planning scene")
    n.set_cube(0.40, 0.90, 0.2255, 0.0)       # off the table, out of the camera's view; it falls to the floor
    n.spin(1.5)
    k0 = len(n.poses)
    n.spin(3.0)
    check(len(n.poses) == k0, f"no /vision/cube_pose while the marker is out of view ({len(n.poses) - k0} messages in 3 s)")
    n.spin(1.0)
    sc = n.scene_cube()
    if sc != "no-service":
        check(sc is None, f"cube removed from the planning scene after the lost timeout ({sc})")

    print("7. Marker visible again")
    n.set_cube(start[0], start[1], start[2], start[3])
    n.spin(2.5)
    _, est, _ = n.collect(2.0)
    gt = n.truth()
    check(len(est) > 5 and np.linalg.norm(est[-5:, :3].mean(0) - np.array(gt[:3])) < TOL,
          f"detections resume, error {1000 * np.linalg.norm(est[-5:, :3].mean(0) - np.array(gt[:3])) if len(est) > 5 else float('nan'):.1f} mm")
    sc = n.scene_cube()
    if sc != "no-service":
        check(sc is not None and np.linalg.norm(np.array(sc) - np.array(gt[:3])) < TOL, "cube is back in the planning scene")

    print("RESULT: PASS" if not fails else f"RESULT: FAIL ({len(fails)} problem(s))")
    n.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if not fails else 1)


if __name__ == "__main__":
    main()
