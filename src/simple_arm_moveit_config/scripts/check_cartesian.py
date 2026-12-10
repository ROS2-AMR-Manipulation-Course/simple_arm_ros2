#!/usr/bin/env python3
"""Lesson 8: straight-line (Cartesian) motion against a running move_group (fake hardware). Plan only, the arm never moves.

    ros2 launch simple_arm_moveit_config demo.launch.py rviz:=false
    ros2 run simple_arm_moveit_config check_cartesian.py
  1. 20 cm straight lines with compute_cartesian_path: fraction, straightness, end point, tool orientation
  2. the same lines with Pilz LIN (speed limit from config/pilz_cartesian_limits.yaml)
  3. a line that cannot be completed: the service reports fraction < 1 but error_code SUCCESS; LIN fails completely
  4. an obstacle on the line: avoid_collisions true/false, and LIN
  5. a line close to the joint_1 axis: same length, much slower (singularity), LIN fails unless scaling is lowered
"""
import math
import os
import sys

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Pose
from moveit_helper import PILZ_LIN, SUCCESS, Arm, duration, line_deviation, quat_angle

DOWN = (0.0, 1.0, 0.0, 0.0)      # tool z axis along -z
UP = (0.0, 0.0, 0.0, 1.0)        # tool z axis along +z
LINE = 0.20                      # m
SCALE = 0.2
fails = []


def check(ok, text):
    print(("  PASS  " if ok else "  FAIL  ") + text)
    if not ok:
        fails.append(text)


def mk(x, y, z, quat):
    p = Pose()
    p.position.x, p.position.y, p.position.z = float(x), float(y), float(z)
    p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = quat
    return p


def xyz(p):
    return (p.position.x, p.position.y, p.position.z)


def tool_speed(arm, pts, pos):
    """Largest tool speed (m/s) from the time stamps and tool positions of a trajectory."""
    v = 0.0
    for i in range(len(pts) - 1):
        dt = duration([pts[i + 1]]) - duration([pts[i]])
        if dt > 1e-6:
            v = max(v, math.dist(pos[i], pos[i + 1]) / dt)
    return v


def start_state(arm, pose, seeds):
    for s in seeds:
        code, q, _ = arm.ik(pose, s, 0.2)
        if code == SUCCESS:
            return q
    return None


def main():
    rclpy.init()
    arm = Arm("check_cartesian")
    if not arm.ready():
        print("FAIL  move_group not available (is demo.launch.py running?)")
        return 1
    share = get_package_share_directory("simple_arm_moveit_config")
    with open(os.path.join(share, "config", "pilz_cartesian_limits.yaml")) as f:
        vmax = float(yaml.safe_load(f)["cartesian_limits"]["max_trans_vel"])

    print("0. Start pose: tool pointing down at (0.30, 0, 0.35)")
    s_pose = mk(0.30, 0.0, 0.35, DOWN)
    qs = start_state(arm, s_pose, [[0, 0.5, 0.5, 0, 0.5, 0]])
    check(qs is not None, f"IK finds a start configuration {[round(v, 2) for v in qs] if qs else None}")
    if qs is None:
        return 1
    a = xyz(s_pose)

    lines = {"+x": (LINE, 0, 0), "+y": (0, LINE, 0), "-z": (0, 0, -LINE)}

    print(f"\n1. {LINE * 100:.0f} cm straight lines, compute_cartesian_path (max_step 5 mm, scaling {SCALE})")
    for name, d in lines.items():
        end = mk(a[0] + d[0], a[1] + d[1], a[2] + d[2], DOWN)
        frac, pts, code = arm.cartesian(qs, [end], 0.005, True, 0.0, SCALE)
        if not pts:
            check(False, f"line {name}: no path (fraction {frac}, code {code})")
            continue
        pos, ori = arm.tool_path(pts)
        dev, e_err = line_deviation(pos, a, xyz(end)), math.dist(pos[-1], xyz(end))
        drift = max(quat_angle(o, s_pose.orientation) for o in ori)
        length = sum(math.dist(p, q) for p, q in zip(pos, pos[1:]))
        print(f"  {name}: fraction {frac:.3f}, {len(pts)} waypoints, {duration(pts):.2f} s, length {length * 100:.2f} cm, "
              f"off the line {dev * 1000:.3f} mm, end error {e_err * 1000:.3f} mm, tool turned {drift:.4f} rad")
        check(frac >= 0.999 and code == SUCCESS, f"line {name} complete: fraction {frac:.3f}")
        check(dev < 0.0005 and e_err < 0.001 and abs(length - LINE) < 0.001, f"line {name} is straight (< 0.5 mm), ends on target (< 1 mm), 20.0 cm long")
        check(drift < 0.01, f"line {name} keeps the tool orientation ({drift:.4f} rad)")

    print(f"\n2. The same lines with Pilz LIN (Cartesian speed limit {vmax} m/s x scaling {SCALE} = {vmax * SCALE:.3f} m/s)")
    for name, d in lines.items():
        end = mk(a[0] + d[0], a[1] + d[1], a[2] + d[2], DOWN)
        code, pts, t = arm.plan_pose(qs, end, PILZ_LIN, SCALE)
        if code != SUCCESS or not pts:
            check(False, f"LIN {name}: failed (code {code})")
            continue
        pos, _ = arm.tool_path(pts)
        dev, e_err, v = line_deviation(pos, a, xyz(end)), math.dist(pos[-1], xyz(end)), tool_speed(arm, pts, pos)
        print(f"  {name}: {len(pts)} waypoints, {duration(pts):.2f} s, plan {t * 1000:.0f} ms, off the line {dev * 1000:.3f} mm, max tool speed {v:.3f} m/s")
        check(dev < 0.0005 and e_err < 0.002, f"LIN {name} is straight (< 0.5 mm) and ends on target (< 2 mm)")
        check(v <= vmax * SCALE * 1.03, f"LIN {name} tool speed {v:.3f} m/s is within the limit {vmax * SCALE:.3f} m/s")

    print("\n3. A line that cannot be completed")
    for name, d in (("-x", (-LINE, 0, 0)), ("+z", (0, 0, LINE))):
        end = mk(a[0] + d[0], a[1] + d[1], a[2] + d[2], DOWN)
        frac, pts, code = arm.cartesian(qs, [end], 0.005, True, 0.0, SCALE)
        pos, _ = arm.tool_path(pts) if pts else ([a], None)
        travelled = math.dist(pos[-1], a)
        print(f"  {name}: fraction {frac:.3f}, error_code {code} ({'SUCCESS' if code == SUCCESS else 'error'}), tool travelled {travelled * 100:.1f} of {LINE * 100:.0f} cm")
        check(0.0 < frac < 0.999 and code == SUCCESS, f"{name}: error_code is SUCCESS but fraction is only {frac:.3f}: always check the fraction")
        check(abs(travelled - frac * LINE) < 0.005, f"{name}: the fraction matches the distance travelled ({frac * LINE * 100:.1f} cm expected)")
        c2, p2, _ = arm.plan_pose(qs, end, PILZ_LIN, SCALE)
        check(c2 != SUCCESS, f"{name}: Pilz LIN gives no partial path, it fails (code {c2})")

    print("\n4. An obstacle on the +x line (box 6 cm at x = 0.40)")
    end = mk(a[0] + LINE, a[1], a[2], DOWN)
    box_ok = arm.box("blk", (0.40, 0.0, 0.35), (0.06, 0.06, 0.06), True)
    try:
        check(box_ok, "box added")
        fa, pa, _ = arm.cartesian(qs, [end], 0.005, True, 0.0, SCALE)
        fn, pn, _ = arm.cartesian(qs, [end], 0.005, False, 0.0, SCALE)
        bad_a, bad_n = arm.count_invalid(pa) if pa else 0, arm.count_invalid(pn) if pn else 0
        print(f"  avoid_collisions=True : fraction {fa:.3f}, {bad_a} waypoints in collision")
        print(f"  avoid_collisions=False: fraction {fn:.3f}, {bad_n} of {len(pn) if pn else 0} waypoints in collision")
        check(fa < 0.5 and bad_a == 0, "with avoid_collisions the path stops before the box and is collision-free")
        check(fn >= 0.999 and bad_n > 0, "without it the service reports fraction 1.0 for a path through the box")
        c2, _, _ = arm.plan_pose(qs, end, PILZ_LIN, SCALE)
        check(c2 != SUCCESS, f"Pilz LIN through the box is rejected (code {c2})")
    finally:
        arm.box("blk", (0.0, 0.0, 0.0), (0.06, 0.06, 0.06), False)

    print("\n5. A line near the joint_1 axis (tool pointing up, 20 cm along y at height 0.57 m, x = distance from the axis)")
    seeds = [[-0.3, 0.5, 1.8, 0, 0.5, 0], [-1.0, 0.5, 1.8, 0, 0.5, 0], [-0.3, 0.3, 1.0, 0, 0.0, 0]]
    times, lin = {}, {}
    for off in (0.30, 0.08, 0.02):
        sp, ep = mk(off, -0.10, 0.57, UP), mk(off, 0.10, 0.57, UP)
        q0 = start_state(arm, sp, seeds)
        if q0 is None:
            check(False, f"x = {off}: no start configuration")
            continue
        frac, pts, _ = arm.cartesian(q0, [ep], 0.005, False, 0.0, SCALE)
        times[off] = duration(pts) if pts and frac >= 0.999 else None
        code, p2, _ = arm.plan_pose(q0, ep, PILZ_LIN, SCALE)
        lin[off] = (code == SUCCESS and bool(p2))
        code_lo, p_lo, _ = arm.plan_pose(q0, ep, PILZ_LIN, 0.1)
        print(f"  x = {off:4.2f} m: Cartesian path {times[off]:.2f} s | LIN at 0.2: {'ok' if lin[off] else 'FAILED'} | LIN at 0.1: "
              f"{'ok ' + format(duration(p_lo), '.2f') + ' s' if code_lo == SUCCESS and p_lo else 'FAILED'}")
    if all(times.get(k) for k in (0.30, 0.08, 0.02)):
        check(times[0.02] > 2.5 * times[0.30] and times[0.30] < times[0.08] < times[0.02],
              f"same 20 cm line takes {times[0.02] / times[0.30]:.1f}x longer at 2 cm from the axis than at 30 cm (joint_1 sweeps fast)")
    check(lin.get(0.30) and not lin.get(0.02), "Pilz LIN works at 30 cm but fails at 2 cm at scaling 0.2 (joint_1 acceleration limit), it does not slow down")

    print("\nRESULT: PASS" if not fails else f"\nRESULT: FAIL ({len(fails)} problem(s))")
    rclpy.shutdown()
    return 0 if not fails else 1


if __name__ == "__main__":
    sys.exit(main())
