#!/usr/bin/env python3
"""Lesson 11 check: Gazebo + gz_ros2_control + camera. The arm MOVES (in the simulator). Needs the sim running:
    ROS_DOMAIN_ID=77 ros2 launch simple_arm_sim sim.launch.py headless:=true     # terminal 1 (any private domain)
    ROS_DOMAIN_ID=77 ros2 run simple_arm_sim check_sim.py [--partition simple_arm_sim]   # terminal 2, same domain
 1. controllers: same names / joints / constraints as the fake setup, both active
 2. simulated clock runs (real-time factor printed)
 3. trajectory: SUCCESS, lag of the simulated joint behind the reference is small, arm settles on the target
 4. ground truth: Gazebo's OWN link poses (gz topic) equal the poses computed from /joint_states (TF)
 5. hold: no drift under gravity;  speed: a move above the joint speed limit is not reported as success
 6. camera: image + camera_info publish with the right size, rate, frame, intrinsics, and a real picture
 7. the cube's ArUco marker is found where the pinhole model predicts (sanity of world + camera TF; the detector is Lesson 12)
"""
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
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTrajectoryControllerState
from controller_manager_msgs.srv import ListControllers
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, JointState
from tf2_ros import Buffer, TransformListener
from trajectory_msgs.msg import JointTrajectoryPoint

JOINTS = [f"joint_{i}" for i in range(1, 7)]
fails = []


def check(ok, text):
    print(("  PASS  " if ok else "  FAIL  ") + text)
    if not ok:
        fails.append(text)


def gz_link_poses(world, partition):
    """Link name -> (x, y, z) from Gazebo's own pose broadcast: independent of ros2_control, joint states and TF."""
    try:
        out = subprocess.run(["gz", "topic", "-e", "-n", "1", "-t", f"/world/{world}/dynamic_pose/info"], capture_output=True,
                             text=True, env={**os.environ, "GZ_PARTITION": partition}, timeout=12).stdout
    except subprocess.TimeoutExpired:          # wrong partition or Gazebo not running: no message ever arrives
        return {}
    poses = {}
    for blk in out.split("\npose {")[1:]:
        name = re.search(r'name: "([^"]+)"', blk).group(1)
        pos = re.search(r"position \{(.*?)\}", blk, re.S).group(1)
        poses[name] = tuple(float(m.group(1)) if (m := re.search(rf"{a}: (\S+)", pos)) else 0.0 for a in "xyz")
    return poses


class Check(Node):
    def __init__(self):
        super().__init__("check_sim", parameter_overrides=[rclpy.Parameter("use_sim_time", rclpy.Parameter.Type.BOOL, True)])
        self.js, self.state, self.clock, self.img, self.info = None, [], [], [], None
        self.create_subscription(JointState, "/joint_states", lambda m: setattr(self, "js", m), 10)
        self.create_subscription(JointTrajectoryControllerState, "/joint_trajectory_controller/controller_state",
                                 lambda m: self.state.append(m), 10)
        self.create_subscription(Clock, "/clock", lambda m: self.clock.append((time.time(), m.clock.sec + m.clock.nanosec * 1e-9)), 10)
        self.buf = Buffer()
        self.tfl = TransformListener(self.buf, self)
        self.ac = ActionClient(self, FollowJointTrajectory, "/joint_trajectory_controller/follow_joint_trajectory")

    def spin(self, secs):
        t0 = time.time()
        while time.time() - t0 < secs:
            rclpy.spin_once(self, timeout_sec=0.02)

    def q(self):
        return [dict(zip(self.js.name, self.js.position))[j] for j in JOINTS]

    def go(self, q, secs, timeout_extra=8.0):
        """Send one-point trajectory. Returns (result code, controller_state samples during the motion)."""
        g = FollowJointTrajectory.Goal()
        g.trajectory.joint_names = JOINTS
        g.trajectory.points = [JointTrajectoryPoint(positions=[float(v) for v in q],
                                                     time_from_start=Duration(sec=int(secs), nanosec=int((secs % 1) * 1e9)))]
        i0 = len(self.state)
        fut = self.ac.send_goal_async(g)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=10)
        handle = fut.result()
        if handle is None or not handle.accepted:
            return None, []
        res = handle.get_result_async()
        rclpy.spin_until_future_complete(self, res, timeout_sec=secs + timeout_extra)
        return (res.result().result.error_code if res.result() else None), self.state[i0:]

    def settle(self, q, secs=1.5):
        self.spin(secs)
        return max(abs(a - b) for a, b in zip(self.q(), q))


def main():
    partition = sys.argv[sys.argv.index("--partition") + 1] if "--partition" in sys.argv else "simple_arm_sim"
    sim = get_package_share_directory("simple_arm_sim")
    ctrl = get_package_share_directory("simple_arm_control")
    cell = yaml.safe_load(open(os.path.join(sim, "config", "cell.yaml")))
    cam, cube, tb = cell["camera"], cell["cube"], cell["table"]
    rclpy.init()
    n = Check()
    if not n.ac.wait_for_server(15.0):
        print("FAIL  no /joint_trajectory_controller action server (is sim.launch.py running in THIS ROS_DOMAIN_ID?)")
        return 1
    n.spin(1.0)

    print("1. Controllers (same names, joints, constraints as the fake setup)")
    cli = n.create_client(ListControllers, "/controller_manager/list_controllers")
    cli.wait_for_service(10.0)
    fut = cli.call_async(ListControllers.Request())
    rclpy.spin_until_future_complete(n, fut, timeout_sec=10)
    active = {c.name: c.state for c in fut.result().controller} if fut.result() else {}
    check(active.get("joint_state_broadcaster") == "active" and active.get("joint_trajectory_controller") == "active",
          f"joint_state_broadcaster and joint_trajectory_controller are active ({active})")
    fake = yaml.safe_load(open(os.path.join(ctrl, "config", "controllers_fake.yaml")))
    simy = yaml.safe_load(open(os.path.join(sim, "config", "sim_controllers.yaml")))
    keys = ("joints", "command_interfaces", "state_interfaces", "constraints", "allow_partial_joints_goal")
    same = all(fake["joint_trajectory_controller"]["ros__parameters"][k] == simy["joint_trajectory_controller"]["ros__parameters"][k] for k in keys)
    check(same, "sim_controllers.yaml and controllers_fake.yaml agree on joints, interfaces and tolerances (MoveIt never changes)")
    check(fake["controller_manager"]["ros__parameters"]["enforce_command_limits"] == simy["controller_manager"]["ros__parameters"]["enforce_command_limits"] is True,
          "command limits are enforced in both")

    print("\n2. Simulated clock")
    n.clock.clear()
    n.spin(3.0)
    if len(n.clock) > 5:
        rtf = (n.clock[-1][1] - n.clock[0][1]) / (n.clock[-1][0] - n.clock[0][0])
        print(f"  real-time factor {rtf:.2f} (sim seconds per wall second)")
        check(0.5 < rtf < 1.5, f"/clock runs at about real time (RTF {rtf:.2f})")
    else:
        check(False, "/clock does not publish")

    print("\n3. Trajectory in Gazebo (first back to home, then a 4 s move)")
    code, _ = n.go([0.0] * 6, 4.0)
    check(code == 0, f"back to home first: result code {code}")
    q = [0.5, 0.6, 0.6, 0.0, 0.5, 0.0]
    code, seg = n.go(q, 4.0)
    check(code == 0, f"goal reached: FollowJointTrajectory error_code {code} (0 = SUCCESSFUL)")
    errs = [max(abs(e) for e in m.error.positions) for m in seg if m.error.positions]
    speed = max(abs(a) / 4.0 for a in q)                  # linear interpolation: peak joint speed in rad/s
    lag = max(errs) / speed
    print(f"  tracking error during the move: max {max(errs):.4f} rad at {speed:.3f} rad/s -> the joint lags its reference by {lag:.3f} s")
    check(max(errs) < 0.05, f"lag error {max(errs):.4f} rad is far below the controller path tolerance 0.2 rad")
    final = n.settle(q)
    check(final < 1e-3, f"arm settles on the target (error {final:.1e} rad after 1.5 s; right at 'goal reached' it may still be 0.01 rad off)")

    print("\n4. Ground truth: Gazebo's own link poses vs poses from /joint_states (TF)")
    gz = gz_link_poses(cell["world_name"], partition)
    check(bool(gz), f"Gazebo's pose broadcast is readable in partition {partition!r}")
    worst = 0.0
    for link in ("link_1", "link_2", "link_3", "link_4", "link_5", "link_6"):
        if link not in gz:
            check(False, f"Gazebo has no link {link} (found {sorted(gz)})")
            continue
        p = n.buf.lookup_transform("world", link, Time()).transform.translation
        worst = max(worst, math.dist((p.x, p.y, p.z), gz[link]))
    print(f"  worst difference over 6 links: {worst * 1000:.3f} mm")
    check(worst < 0.002, f"Gazebo link poses equal the TF poses within 2 mm ({worst * 1000:.3f} mm): the plant is the arm we described")
    cz = gz.get("aruco_cube", (0, 0, 0))[2]
    check(abs(cz - (tb["size"][2] + cube["size"] / 2)) < 0.002, f"the cube rests on the table (z = {cz:.4f}, expected {tb['size'][2] + cube['size'] / 2:.4f})")

    print("\n5. Hold under gravity, and a move above the speed limit")
    q0 = n.q()
    n.spin(3.0)
    drift = max(abs(a - b) for a, b in zip(n.q(), q0))
    check(drift < 1e-3, f"no drift in 3 s at rest ({drift:.1e} rad)")
    code, seg = n.go([1.5, 0, 0, 0, 0, 0], 1.0)
    check(code == 0, f"joint_1 0 -> 1.5 rad in 1.0 s (1.5 rad/s, limit 2.0 rad/s): SUCCESSFUL (code {code})")
    n.settle([1.5, 0, 0, 0, 0, 0], 1.0)
    code, seg = n.go([0.0, 0, 0, 0, 0, 0], 0.5)           # 1.5 rad in 0.5 s = 3.0 rad/s, above the 2.0 rad/s limit
    check(code == FollowJointTrajectory.Result.PATH_TOLERANCE_VIOLATED,
          f"joint_1 1.5 -> 0 rad in 0.5 s (3 rad/s, above the limit) is NOT reported as success: error_code {code} (-4 = PATH_TOLERANCE_VIOLATED)")
    n.spin(1.0)
    code, _ = n.go([0.0] * 6, 4.0)
    final = n.settle([0.0] * 6)
    check(code == 0 and final < 1e-3, f"back to home (code {code}, error {final:.1e} rad)")

    print("\n6. Camera")
    topic = "/" + cam["topic"]
    info_topic = "/" + os.path.dirname(cam["topic"]) + "/camera_info"
    n.create_subscription(Image, topic, lambda m: n.img.append((time.time(), m)), qos_profile_sensor_data)
    n.create_subscription(CameraInfo, info_topic, lambda m: setattr(n, "info", m), qos_profile_sensor_data)
    n.img.clear()
    n.spin(5.0)
    if len(n.img) < 5:
        check(False, f"{topic} publishes ({len(n.img)} images in 5 s)")
        print("\nRESULT: FAIL (camera)")
        return 1
    rate = (len(n.img) - 1) / (n.img[-1][0] - n.img[0][0])
    m = n.img[-1][1]
    check(rate > 0.7 * cam["update_rate"], f"{topic}: {rate:.1f} Hz (sensor rate {cam['update_rate']} Hz)")
    check((m.width, m.height, m.encoding) == (cam["width"], cam["height"], "rgb8"), f"image {m.width}x{m.height} {m.encoding} (expected {cam['width']}x{cam['height']} rgb8)")
    check(m.header.frame_id == cam["frame"], f"image frame_id is {m.header.frame_id!r} (expected {cam['frame']!r})")
    sim_now = n.clock[-1][1]
    stamp = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
    check(abs(sim_now - stamp) < 2.0, f"image stamp {stamp:.2f} s is simulated time (clock {sim_now:.2f} s)")
    img = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.width, 3)
    check(img.std() > 10, f"the picture is not blank (std {img.std():.1f})")
    info = n.info
    fx_expected = (cam["width"] / 2) / math.tan(cam["hfov"] / 2)
    check(info is not None and (info.width, info.height) == (cam["width"], cam["height"]), f"{info_topic} publishes, size {info.width}x{info.height}" if info else f"{info_topic} publishes")
    if info:
        check(abs(info.k[0] - fx_expected) < 0.01 * fx_expected and abs(info.k[4] - fx_expected) < 0.01 * fx_expected
              and abs(info.k[2] - cam["width"] / 2) < 1 and abs(info.k[5] - cam["height"] / 2) < 1,
              f"camera_info K: fx {info.k[0]:.1f} fy {info.k[4]:.1f} cx {info.k[2]:.1f} cy {info.k[5]:.1f} (pinhole from hfov: fx {fx_expected:.1f})")
        check(info.header.frame_id == cam["frame"], "camera_info frame_id equals the image frame_id")

    print("\n7. The ArUco marker is where the pinhole model says (sanity of world + camera TF; the detector node is Lesson 12)")
    gray = cv2.cvtColor(img, cv2.COLOR_RGB2GRAY)
    corners, ids, _ = cv2.aruco.detectMarkers(gray, cv2.aruco.Dictionary_get(getattr(cv2.aruco, cube["marker_dictionary"])))
    found = ids is not None and cube["marker_id"] in ids.flatten().tolist()
    check(found, f"marker id {cube['marker_id']} is decoded in the image (ids {None if ids is None else ids.flatten().tolist()})")
    if found and info:
        c = corners[ids.flatten().tolist().index(cube["marker_id"])][0]
        centre = c.mean(axis=0)
        width_px = float(np.mean([np.linalg.norm(c[i] - c[(i + 1) % 4]) for i in range(4)]))
        t = n.buf.lookup_transform(cam["frame"], "world", Time()).transform          # world point -> camera optical frame
        r, tr = t.rotation, t.translation
        qx, qy, qz, qw = r.x, r.y, r.z, r.w
        R = np.array([[1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
                      [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
                      [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)]])
        top = np.array([cube["xy"][0], cube["xy"][1], tb["size"][2] + cube["size"]])
        X = R @ top + np.array([tr.x, tr.y, tr.z])
        u, v = info.k[0] * X[0] / X[2] + info.k[2], info.k[4] * X[1] / X[2] + info.k[5]
        marker_len = cube["size"] * (cube["marker_modules"] - 2) / cube["marker_modules"]
        w_pred = info.k[0] * marker_len / X[2]
        print(f"  detected centre ({centre[0]:.1f}, {centre[1]:.1f}) px, predicted ({u:.1f}, {v:.1f}); width {width_px:.1f} px, predicted {w_pred:.1f} px")
        check(math.hypot(centre[0] - u, centre[1] - v) < 3.0, f"marker centre within 3 px of the prediction ({math.hypot(centre[0] - u, centre[1] - v):.1f} px)")
        check(abs(width_px - w_pred) < 2.0, f"marker width within 2 px of the prediction (marker {marker_len * 1000:.1f} mm at {X[2]:.3f} m)")

    print("\nRESULT: PASS" if not fails else f"\nRESULT: FAIL ({len(fails)} problem(s))")
    return 0 if not fails else 1


if __name__ == "__main__":
    sys.exit(main())
