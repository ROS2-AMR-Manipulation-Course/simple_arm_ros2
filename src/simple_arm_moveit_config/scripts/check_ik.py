#!/usr/bin/env python3
"""Lesson 7: inverse kinematics and singularities against a running move_group (fake hardware).

Runs with whatever IK solver move_group was started with:
    ros2 launch simple_arm_moveit_config demo.launch.py rviz:=false [kinematics:=kdl|pick_ik]
    ros2 run simple_arm_moveit_config check_ik.py [--map]
  1. reach a target pose (IK from a seed, verified with FK)
  2. success rate and speed over 100 random reachable poses, from a home seed and a random seed
  3. one pose has several joint solutions (a 6-joint arm with a spherical wrist: up to 8)
  4. unreachable poses: beyond the reach, and inside the reach but with the wrong tool direction
  5. singular poses: rank of the Jacobian, and how fast the joints must move near a singularity
--map prints a reachability map (about 2 minutes, not part of the PASS/FAIL).
"""
import math
import os
import random
import subprocess
import sys

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Pose
from moveit_helper import JOINTS, SUCCESS, Arm, design, named_states, quat_angle

POS_TOL = 0.0015       # m   (pick_ik stops at its own 1 mm threshold)
ANG_TOL = 0.02         # rad
fails = []


def check(ok, text):
    print(("  PASS  " if ok else "  FAIL  ") + text)
    if not ok:
        fails.append(text)


def make_pose(x, y, z, quat):
    p = Pose()
    p.position.x, p.position.y, p.position.z = x, y, z
    p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = quat
    return p


def main():
    rclpy.init()
    arm = Arm("check_ik")
    if not arm.ready():
        print("FAIL  move_group not available (is demo.launch.py running?)")
        return 1
    share = get_package_share_directory("simple_arm_description")
    with open(os.path.join(share, "robots", "simple_arm", "joint.yaml")) as f:
        jy = yaml.safe_load(f)
    lim = [float(jy[j]["limit"]["upper"]) for j in JOINTS]          # all limits are symmetric
    wc_len = float(jy["joint_6"]["origin"]["xyz"].split()[2]) + float(jy["tool_tcp_joint"]["origin"]["xyz"].split()[2])
    reach = float(jy["joint_3"]["origin"]["xyz"].split()[2]) + float(jy["joint_4"]["origin"]["xyz"].split()[2]) \
        + float(jy["joint_5"]["origin"]["xyz"].split()[2])          # joint_2 -> wrist centre (joint_5) at full stretch
    shoulder_z = float(jy["joint_1"]["origin"]["xyz"].split()[2]) + float(jy["joint_2"]["origin"]["xyz"].split()[2])
    rng = random.Random(7)

    def rand_q():
        return [rng.uniform(-l, l) for l in lim]

    def pose_error(q, tgt):
        p = arm.fk(q)
        return (math.dist((p.position.x, p.position.y, p.position.z), (tgt.position.x, tgt.position.y, tgt.position.z)),
                quat_angle(p.orientation, tgt.orientation))

    def solve(tgt, seed, timeout=0.1):
        """IK + FK check. Returns (solved_within_tolerance, joints, call_seconds, pos_err)."""
        code, q, dt = arm.ik(tgt, seed, timeout)
        if code != SUCCESS:
            return False, None, dt, None
        dp, da = pose_error(q, tgt)
        return (dp <= POS_TOL and da <= ANG_TOL), q, dt, dp

    solver = subprocess.run(["ros2", "param", "get", "/move_group", "robot_description_kinematics.arm.kinematics_solver"],
                            capture_output=True, text=True).stdout.strip().split()[-1]
    print(f"IK solver in move_group: {solver}")
    states = named_states()

    print("\n1. Reach a target pose")
    target = arm.fk(states["left"])
    ok, q, dt, dp = solve(target, states["home"])
    check(ok, f"pose of `left` solved from the home seed in {dt * 1000:.1f} ms, position error {dp * 1000 if dp is not None else 9:.3f} mm"
              f", joints {[round(v, 2) for v in q] if q else None}")
    check(bool(q) and all(abs(v) <= l + 1e-6 for v, l in zip(q, lim)), "solution is inside the joint limits")

    print("\n2. 100 random reachable poses (made by FK of random joint values, so a solution exists)")
    targets = [arm.fk(rand_q()) for _ in range(100)]
    summary = {}
    for kind in ("home", "random"):
        n_ok, t_sum, worst = 0, 0.0, 0.0
        for tgt in targets:
            ok, q, dt, dp = solve(tgt, [0.0] * 6 if kind == "home" else rand_q())
            t_sum += dt
            n_ok += ok
            worst = max(worst, dp or 0.0)
        summary[kind] = (n_ok, t_sum * 10, worst * 1000)
        print(f"  seed {kind:6s}: solved {n_ok}/100, mean call {t_sum * 10:.1f} ms, worst position error {worst * 1000:.3f} mm")
        check(n_ok >= 95, f"at least 95/100 solved from the {kind} seed ({n_ok})")

    print("\n3. One pose, several joint solutions")
    q_ref = [0.3, 0.4, 0.6, 0.5, 0.7, -0.4]
    tgt = arm.fk(q_ref)
    sols = []
    for _ in range(80):
        ok, q, _, _ = solve(tgt, rand_q())
        if ok and all(math.dist(q, s) > 0.05 for s in sols):
            sols.append(q)
    labels = set()
    print("  shoulder  elbow  wrist | joints (rad)")
    for s in sorted(sols):
        front = abs((s[0] - q_ref[0] + math.pi) % (2 * math.pi) - math.pi) < math.pi / 2
        sh = "front" if front else "back"
        el = "+" if (s[2] > 0) == front else "-"
        wr = "A" if abs(s[3]) < math.pi / 2 else "B"
        labels.add((sh, el, wr))
        print(f"  {sh:8s}  {el:5s}  {wr:5s} | {[round(v, 2) for v in s]}")
    check(len(sols) >= 6, f"{len(sols)} distinct solutions found from 80 random seeds (theory: up to 8 = 2 shoulder x 2 elbow x 2 wrist)")
    check(all(abs(v) <= l + 1e-6 for s in sols for v, l in zip(s, lim)), "all solutions are inside the joint limits")
    print(f"  distinct (shoulder, elbow, wrist) combinations: {len(labels)}")

    print("\n4. Unreachable poses")
    forward = (0.0, 0.7071068, 0.0, 0.7071068)      # tool z axis along +x
    down = (0.0, 1.0, 0.0, 0.0)                     # tool z axis along -z

    def wrist_centre_dist(x, z, tool_axis):
        # wrist centre = tool point minus wc_len along the tool axis; distance to joint_2 (0, 0, shoulder_z)
        wx, wz = x - wc_len * tool_axis[0], z - wc_len * tool_axis[1]
        return math.hypot(wx, wz - shoulder_z)

    def any_ok(tgt, tries=20):
        for k in range(tries):
            ok, _, _, _ = solve(tgt, [0.0] * 6 if k == 0 else rand_q(), 0.05)
            if ok:
                return True
        return False

    far = make_pose(0.9, 0.0, 0.5, forward)
    r_in = design()["r_in"]
    print(f"  wrist centre must be within {reach:.2f} m of joint_2 (upper arm + forearm + joint_4 -> joint_5 offset)")
    d = wrist_centre_dist(0.9, 0.5, (1, 0))
    check(not any_ok(far), f"(0.90, 0, 0.50) is beyond the reach (wrist centre {d:.3f} m > {reach:.2f}): no IK solution in 20 tries")
    # Test point derived from the design (it moves when the link lengths change): same x, a height where the wrist centre is
    # at least 3 cm INSIDE the reach for a forward tool and at least 3 cm OUTSIDE it for a downward tool.
    zs = [0.20 + 0.005 * i for i in range(200)]
    good = [z for z in zs if wrist_centre_dist(0.30, z, (1, 0)) <= reach - 0.03 and wrist_centre_dist(0.30, z, (0, -1)) >= reach + 0.03]
    check(bool(good), "design has a height where forward is inside the reach and down is outside (needed for this test)")
    if good:
        zt = good[len(good) // 2]
        d_f, d_d = wrist_centre_dist(0.30, zt, (1, 0)), wrist_centre_dist(0.30, zt, (0, -1))
        check(any_ok(make_pose(0.30, 0.0, zt, forward)), f"(0.30, 0, {zt:.3f}) with the tool pointing forward is reachable (wrist centre {d_f:.3f} m <= {reach:.2f})")
        check(not any_ok(make_pose(0.30, 0.0, zt, down)),
              f"the SAME point with the tool pointing down is not (wrist centre {d_d:.3f} m > {reach:.2f}): position reachable, orientation not")
    # The distance rule is necessary, NOT sufficient: joint limits can also make a pose unreachable (informational, Lesson 10).
    d_old = wrist_centre_dist(0.30, 0.65, (0, -1))
    ok_old = any_ok(make_pose(0.30, 0.0, 0.65, down))
    print(f"  info: (0.30, 0, 0.65) pointing down: wrist centre {d_old:.3f} m, reach {reach:.2f} m -> IK {'solves it' if ok_old else 'fails'}"
          + (" (inside the reach but unsolvable: a joint limit, e.g. joint_5 +-120 deg, is the cause)" if (d_old < reach and not ok_old) else ""))
    # Too close is unreachable too: the elbow limit keeps the wrist centre at least r_in from joint_2.
    near = make_pose(0.6 * r_in + wc_len, 0.0, shoulder_z, forward)
    check(not any_ok(near), f"a wrist centre {0.6 * r_in:.2f} m from joint_2 is unreachable: closer than the elbow limit allows (r_in = {r_in:.3f} m)")
    code, _, _ = arm.ik(far, [0.0] * 6, 0.05)[:3]
    print(f"  error code returned for the unreachable pose: {code} (MoveItErrorCodes NO_IK_SOLUTION = -31)")

    print("\n5. Singular poses (Jacobian of tool_tcp, 6x6, numeric)")
    cases = [("home", states["home"], 3, "shoulder + elbow + wrist"),
             ("forward", states["forward"], 2, "elbow (joint_3 = 0) + wrist (joint_5 = 0)"),
             ("joint_5 = 0", [0.3, 0.5, 0.8, 0.2, 0.0, 0.3], 1, "wrist: joint_4 and joint_6 axes line up"),
             ("tool on joint_1 axis", [0.0, 0.5, -1.0, 0.0, 0.5, 0.0], 1, "shoulder: joint_1 cannot move the tool"),
             ("joint_5 = 0.05", [0.3, 0.5, 0.8, 0.2, 0.05, 0.3], 0, "near the wrist singularity"),
             ("left", states["left"], 0, "normal pose"),
             ("generic", q_ref, 0, "normal pose")]
    print(f"  {'pose':22s} {'lost DOF':8s} {'smallest sv':12s} {'cond':>10s}  joint speed for unit tool speed in the worst direction")
    sv_by = {}
    for name, q, lost_expected, why in cases:
        sv = np.linalg.svd(arm.jacobian(q), compute_uv=False)
        lost = int(np.sum(sv < 1e-4))
        sv_by[name] = sv
        cond = sv[0] / max(sv[-1], 1e-12)
        worst = "unbounded" if lost else f"{1 / sv[-1]:6.1f} rad/s"
        print(f"  {name:22s} {lost:8d} {sv[-1]:12.5f} {cond:10.1f}  {worst}   ({why})")
        check(lost == lost_expected, f"{name}: {lost} lost degree(s) of freedom (expected {lost_expected})")
    check(sv_by["joint_5 = 0.05"][-1] < 0.25 * sv_by["generic"][-1],
          "3 degrees off the wrist singularity already makes the arm 5x worse conditioned than a normal pose")

    if "--map" in sys.argv:
        print("\nReachability map (tool pointing down, y = 0; # reachable, . not). x from -0.1 to 0.8 m, z from 1.0 to 0.0 m")
        for zi in range(20, -1, -1):
            row = ""
            for xi in range(19):
                row += "#" if any_ok(make_pose(-0.1 + xi * 0.05, 0.0, zi * 0.05, down), 4) else "."
            print(f"  z={zi * 0.05:4.2f} {row}")

    h, r = summary["home"], summary["random"]
    print(f"\nSUMMARY solver={solver} home-seed {h[0]}/100 {h[1]:.1f} ms worst {h[2]:.3f} mm | random-seed {r[0]}/100 {r[1]:.1f} ms worst {r[2]:.3f} mm | {len(sols)} solutions")
    print("RESULT: PASS" if not fails else f"RESULT: FAIL ({len(fails)} problem(s))")
    rclpy.shutdown()
    return 0 if not fails else 1


if __name__ == "__main__":
    sys.exit(main())
