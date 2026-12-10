#!/usr/bin/env python3
"""Lesson 6: planning basics against a running move_group (fake hardware). Plan only, the arm never moves.

  1. 5 named poses (from config/simple_arm.srdf) are planned as goals: a tour home -> ready -> left -> right -> forward -> home
  2. joint goal vs pose goal for the same target (pose goal makes the planner solve IK)
  3. OMPL (sampling, random) vs Pilz PTP (joint-space straight line, repeatable)
  4. velocity/acceleration scaling 0.1 / 0.5 / 1.0 changes the duration
  5. an obstacle in the swept volume changes the plan: OMPL goes around; Pilz PTP cannot and is rejected
Start it with:  ros2 launch simple_arm_moveit_config demo.launch.py rviz:=false
"""
import math
import sys

import rclpy
from moveit_helper import (OMPL, PILZ_PTP, SUCCESS, Arm, duration, max_deviation, named_states, path_length,
                           quat_angle)

fails = []


def check(ok, text):
    print(("  PASS  " if ok else "  FAIL  ") + text)
    if not ok:
        fails.append(text)


def row(label, code, pts, ptime):
    if code != SUCCESS or not pts:
        return f"  {label:22s} FAILED (code {code})"
    return (f"  {label:22s} plan {ptime * 1000:6.0f} ms | {len(pts):3d} waypoints | "
            f"duration {duration(pts):5.2f} s | joint path {path_length(pts):5.2f} rad")


def main():
    rclpy.init()
    arm = Arm("check_planning")
    if not arm.ready():
        print("FAIL  move_group not available (is demo.launch.py running?)")
        return 1
    poses = named_states()
    print(f"named states: {', '.join(poses)}")
    home, left = poses["home"], poses["left"]

    print("\n1. Five named poses as goals (OMPL, plan only)")
    names = ["home", "ready", "left", "right", "forward", "home"]
    for a, b in zip(names, names[1:]):
        code, pts, t = arm.plan_joint(poses[a], poses[b])
        print(row(f"{a} -> {b}", code, pts, t))
        end_err = max(abs(x - y) for x, y in zip(pts[-1].positions, poses[b])) if pts else 9.9
        check(code == SUCCESS and end_err < 1e-3, f"{a} -> {b} planned and ends on the named pose (error {end_err:.1e} rad)")

    print("\n2. Joint goal vs pose goal (home -> left)")
    target = arm.fk(left)
    print(f"  target tool_tcp: x={target.position.x:.4f} y={target.position.y:.4f} z={target.position.z:.4f}")
    code_j, pts_j, t_j = arm.plan_joint(home, left)
    code_p, pts_p, t_p = arm.plan_pose(home, target)
    print(row("joint goal", code_j, pts_j, t_j))
    print(row("pose goal (IK)", code_p, pts_p, t_p))
    if code_p == SUCCESS and pts_p:
        end = arm.fk(pts_p[-1].positions)
        dpos = math.dist((end.position.x, end.position.y, end.position.z),
                         (target.position.x, target.position.y, target.position.z)) * 1000
        dang = math.degrees(quat_angle(end.orientation, target.orientation))
        dq = max(abs(x - y) for x, y in zip(pts_p[-1].positions, left))
        check(dpos < 2.0 and dang < 1.0, f"pose goal reached: {dpos:.2f} mm, {dang:.2f} deg from the target")
        print(f"  IK may find another joint solution: biggest joint difference to `left` = {dq:.3f} rad")
    else:
        check(False, f"pose goal planned (code {code_p})")

    print("\n3. OMPL vs Pilz PTP (home -> left, repeat OMPL 3x)")
    for k in range(3):
        c, p, t = arm.plan_joint(home, left, OMPL)
        print(row(f"OMPL run {k + 1}", c, p, t) + (f" | off straight line {max_deviation(p, home, left):.3f} rad" if p else ""))
    c, pz, t = arm.plan_joint(home, left, PILZ_PTP)
    dev = max_deviation(pz, home, left) if pz else 9.9
    print(row("Pilz PTP", c, pz, t) + f" | off straight line {dev:.3f} rad")
    check(c == SUCCESS and dev < 1e-3, f"Pilz PTP is a straight line in joint space (deviation {dev:.1e} rad)")

    print("\n4. Velocity/acceleration scaling (Pilz PTP, home -> left)")
    durs = {}
    for sc in (0.1, 0.5, 1.0):
        c, p, t = arm.plan_joint(home, left, PILZ_PTP, scale=sc)
        durs[sc] = duration(p) if p else None
        print(row(f"scaling {sc}", c, p, t))
    ok = all(durs.values()) and durs[0.1] > durs[0.5] > durs[1.0]
    check(ok, "higher scaling gives a shorter duration")
    if ok:
        print(f"  duration ratio 0.1 vs 1.0 = {durs[0.1] / durs[1.0]:.1f}x")
        check(durs[0.1] / durs[1.0] > 3.0, "0.1 is at least 3x slower than 1.0")

    print("\n5. An obstacle changes the plan (home -> left)")
    mid = [0.5 * v for v in left]                      # halfway along the joint-space straight line
    p_mid = arm.fk(mid).position
    centre = (p_mid.x, p_mid.y, p_mid.z)
    print(f"  box 0.12 m at the tool position halfway along the straight path: ({centre[0]:.3f}, {centre[1]:.3f}, {centre[2]:.3f})")
    c0, free, _ = arm.plan_joint(home, left, OMPL)
    dev_free = max_deviation(free, home, left) if free else 0.0
    ok_add = arm.box("block", centre, (0.12, 0.12, 0.12), True)
    try:
        check(ok_add, "box added to the planning scene")
        cz, pz_box, _ = arm.plan_joint(home, left, PILZ_PTP)
        bad_pz = arm.count_invalid(pz_box) if pz_box else 0
        print(f"  Pilz PTP with box: code {cz} ({'SUCCESS' if cz == SUCCESS else 'rejected'}); "
              f"its straight path had {bad_pz} colliding waypoints")
        # Pilz cannot route around an obstacle. config/pilz_...yaml adds ValidateSolution so it refuses instead of
        # reporting SUCCESS (the default Panda-style config reported SUCCESS with 11 of 33 waypoints in collision).
        check(cz != SUCCESS, "Pilz PTP is rejected with the box in the way (it cannot go around, ValidateSolution refuses it)")
        # OMPL is random: run it several times and report the rate (measured once: 16 of 20 succeeded)
        runs, good, lens, bad_om, same = 10, 0, [], 0, 0
        for _ in range(runs):
            co, around, to = arm.plan_joint(home, left, OMPL)
            if co == SUCCESS and around:
                good += 1
                lens.append(path_length(around))
                bad_om += arm.count_invalid(around)
                same += 1 if max_deviation(around, home, left) <= max(0.05, dev_free + 0.03) else 0
        print(f"  OMPL with box: {good}/{runs} plans succeeded; joint path {min(lens, default=0):.2f}..{max(lens, default=0):.2f} rad "
              f"(free space: {path_length(free):.2f} rad)")
        check(good >= runs // 2, f"OMPL usually finds a way around the box ({good}/{runs})")
        check(bad_om == 0, f"every waypoint of every successful OMPL plan is collision-free ({bad_om} in collision)")
        check(good > 0 and same == 0, "every successful OMPL path differs from the straight line (the obstacle changed the plan)")
    finally:
        arm.box("block", centre, (0.12, 0.12, 0.12), False)
    cr, _, _ = arm.plan_joint(home, left, PILZ_PTP)
    check(cr == SUCCESS, "Pilz PTP works again after the box is removed")

    print("\nRESULT: PASS" if not fails else f"\nRESULT: FAIL ({len(fails)} problem(s))")
    rclpy.shutdown()
    return 0 if not fails else 1


if __name__ == "__main__":
    sys.exit(main())
