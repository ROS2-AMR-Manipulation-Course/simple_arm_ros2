#!/usr/bin/env python3
"""Lesson 9 check: run go_a_b_home.py (moveit_py) and verify it from OUTSIDE, using /joint_states and FK, not the script's own words.
The arm DOES move (fake hardware). Needs the demo running:
    ros2 launch simple_arm_moveit_config demo.launch.py rviz:=false
    ros2 run simple_arm_moveit_config check_scripting.py
  1. script exits 0 and prints RESULT: PASS (3 cycles A, B, home)
  2. the recorded tool path visits A and B 3 times each, within 1 mm, in the order A, B, home, A, B, home ...
  3. every visit to the same stop lands within 0.5 mm of the others; the arm ends at home
  4. negative test: B unreachable -> the script must exit non-zero and say FAIL
"""
import math
import re
import subprocess
import sys
import time

import rclpy
from moveit_helper import JOINTS, Arm, design, named_states
from sensor_msgs.msg import JointState

A, B = (0.30, -0.15, 0.30), (0.30, 0.15, 0.30)     # must equal POSES in go_a_b_home.py
HOME = (0.0, 0.0, design()['home_z'])      # zero-pose tool height from joint.yaml (0.82 m for the starting design)
CYCLES = 3
fails = []


def check(ok, text):
    print(("  PASS  " if ok else "  FAIL  ") + text)
    if not ok:
        fails.append(text)


def run_script(arm, samples, extra=""):
    cmd = ["ros2", "launch", "simple_arm_moveit_config", "script.launch.py", "script:=go_a_b_home.py", f"cycles:={CYCLES}"]
    if extra:
        cmd.append(f"extra:={extra}")
    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    out = []
    import threading
    t = threading.Thread(target=lambda: out.extend(proc.stdout), daemon=True)
    t.start()
    t0 = time.time()
    while proc.poll() is None and time.time() - t0 < 240:
        rclpy.spin_once(arm, timeout_sec=0.05)
    if proc.poll() is None:
        proc.terminate()
    t.join(5)
    text = "".join(out)
    # ros2 launch does not pass on the script's exit code: read it from the launch message
    m = re.search(r"process has died .*?exit code (-?\d+)", text)
    script_rc = int(m.group(1)) if m else (0 if "process has finished cleanly" in text else None)
    return script_rc, text


def main():
    rclpy.init()
    arm = Arm("check_scripting")
    if not arm.ready():
        print("FAIL  move_group not available (is demo.launch.py running?)")
        return 1
    samples = []
    arm.create_subscription(JointState, "/joint_states", lambda m: samples.append((time.time(), dict(zip(m.name, m.position)))), 50)
    start = [named_states()["home"]]

    print("1. Run the script: 3 cycles A -> B -> home")
    rc, out = run_script(arm, samples)
    print("\n".join("     " + l for l in out.splitlines() if "[go_a_b_home]" in l and ("motion" in l or "repeat" in l or "RESULT" in l)))
    for l in out.splitlines():
        if "ERROR" in l and "octomap" not in l and "3D sensor" not in l:
            print("     " + l[:300])
    check(rc == 0, f"script exit code {rc} (0 = finished cleanly)")
    check("RESULT: PASS" in out, "script reports RESULT: PASS")

    print("\n2. Tool path from /joint_states (FK of every 5th sample)")
    qs = [[s[1][j] for j in JOINTS] for s in samples if all(j in s[1] for j in JOINTS)][::5]
    print(f"   {len(qs)} samples used")
    tool = []
    for q in qs:
        p = arm.fk(q)
        tool.append((p.position.x, p.position.y, p.position.z))
    # a visit = a run of consecutive samples within 1 mm of a stop
    visits = []
    for t, xyz in enumerate(tool):
        for name, target in (("A", A), ("B", B), ("home", HOME)):
            if math.dist(xyz, target) < 0.001 and (not visits or visits[-1][0] != name):
                visits.append((name, t))
    order = [v[0] for v in visits]
    print("   visits in order:", " ".join(order))
    check(order[-3 * CYCLES:] == ["A", "B", "home"] * CYCLES and order.count("A") == CYCLES and order.count("B") == CYCLES,
          f"order is (A B home) x {CYCLES}: A {order.count('A')}x, B {order.count('B')}x")

    print("\n3. Repeatability and end state")
    for name, target in (("A", A), ("B", B)):
        pts = [tool[t] for n, t in visits if n == name]
        # best sample of each visit window: nearest approach to target
        best = []
        for n, t in visits:
            if n == name:
                best.append(min(tool[t:t + 20], key=lambda x: math.dist(x, target)))
        spread = max((math.dist(a, b) for a in best for b in best), default=0)
        err = max((math.dist(a, target) for a in best), default=1)
        print(f"   {name}: worst distance to target {err * 1000:.3f} mm, spread between visits {spread * 1000:.3f} mm")
        check(err < 0.001 and spread < 0.0005, f"{name}: within 1 mm of target, visits within 0.5 mm of each other")
    check(math.dist(tool[-1], HOME) < 0.001, f"arm ends at home (tool {tuple(round(v, 4) for v in tool[-1])})")

    print("\n4. Negative test: B unreachable (0.9, 0, 0.5)")
    rc, out = run_script(arm, samples, "--unreachable-b")
    print("\n".join("     " + l for l in out.splitlines() if "[go_a_b_home]" in l and ("FAIL" in l or "failed" in l))[:600])
    check(rc not in (0, None) and "RESULT: FAIL" in out, f"script exits non-zero ({rc}) and reports RESULT: FAIL: a failed plan is not hidden")

    print("\nRESULT: PASS" if not fails else f"\nRESULT: FAIL ({len(fails)} problem(s))")
    rclpy.shutdown()
    return 0 if not fails else 1


if __name__ == "__main__":
    sys.exit(main())
