#!/usr/bin/env python3
"""Lesson 3: does the model load cleanly and are its physical properties possible?

Checks (every FAIL makes the exit code 1):
  1. xacro expands, check_urdf parses, Gazebo's URDF -> SDF converter (gz sdf -k) has no warnings.
  2. Every link with mass: mass > 0, inertia matrix positive definite, triangle inequality holds.
  3. Every revolute joint: lower < upper, zero pose inside limits, effort > 0, velocity > 0.
  4. Static gravity torque with the arm stretched out horizontally (worst case) is below the effort
     limit with a safety factor of 2 (teaching rule of thumb, not a standard). Effort values are PLACEHOLDERS.
Usage: ros2 run simple_arm_description check_model.py [--gripper]   (--gripper checks the model with the optional gripper)
"""
import os
import subprocess
import sys
import xml.etree.ElementTree as ET

import numpy as np
from ament_index_python.packages import get_package_share_directory

G = 9.81
SAFETY = 2.0
fails = []


def report(ok, text):
    print(("  OK    " if ok else "  FAIL  ") + text)
    if not ok:
        fails.append(text)


def run(cmd):
    p = subprocess.run(cmd, capture_output=True, text=True)
    return p.returncode, (p.stdout + p.stderr).strip()


def floats(s):
    return [float(v) for v in s.split()]


def main():
    share = get_package_share_directory("simple_arm_description")
    xacro_file = os.path.join(share, "robots", "simple_arm.urdf.xacro")
    tmp = os.path.join(os.environ.get("TMPDIR", "/tmp"), "simple_arm_check_model.urdf")

    print("1. Load")
    gripper = "--gripper" in sys.argv
    rc, out = run(["xacro", xacro_file] + (["gripper:=true"] if gripper else []))
    report(rc == 0 and "warning" not in out.lower(), "xacro expands without warnings" + ("" if rc == 0 else f": {out[:200]}"))
    if rc != 0:
        sys.exit(1)
    with open(tmp, "w") as f:
        f.write(out)
    rc, out = run(["check_urdf", tmp])
    report(rc == 0 and "Successfully Parsed" in out, "check_urdf parses the model")
    rc, out = run(["gz", "sdf", "-k", tmp])
    report(rc == 0 and "Error" not in out and "Warning" not in out and "Valid" in out,
           "gz sdf -k (URDF -> SDF for Gazebo) is valid" + ("" if rc == 0 and "Valid" in out else f": {out[:300]}"))

    root = ET.parse(tmp).getroot()

    print("2. Inertia")
    total = 0.0
    moving = {}
    for link in root.findall("link"):
        inert = link.find("inertial")
        if inert is None:
            continue
        name = link.get("name")
        m = float(inert.find("mass").get("value"))
        i = inert.find("inertia")
        ixx, iyy, izz = (float(i.get(k)) for k in ("ixx", "iyy", "izz"))
        ixy, ixz, iyz = (float(i.get(k)) for k in ("ixy", "ixz", "iyz"))
        mat = np.array([[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]])
        pd = bool(np.all(np.linalg.eigvalsh(mat) > 0))
        tri = ixx + iyy >= izz and ixx + izz >= iyy and iyy + izz >= ixx
        com_z = floats(inert.find("origin").get("xyz"))[2]
        report(m > 0 and pd and tri, f"{name:8s} mass {m:.2f} kg, I = ({ixx:.5f}, {iyy:.5f}, {izz:.5f}) kg m^2, positive definite, triangle ok")
        total += m
        moving[name] = (m, com_z)
    print(f"      total mass {total:.2f} kg (PLACEHOLDER masses)")

    print("3. Limits")
    joints = {j.get("name"): j for j in root.findall("joint")}
    child_of = {j.find("parent").get("link"): j for j in joints.values()
                if j.get("type") == "revolute"}
    for name, j in joints.items():
        if j.get("type") != "revolute":
            continue
        lim = j.find("limit")
        lo, hi = float(lim.get("lower")), float(lim.get("upper"))
        eff, vel = float(lim.get("effort")), float(lim.get("velocity"))
        report(lo < 0 < hi and eff > 0 and vel > 0,
               f"{name}: [{lo:.3f}, {hi:.3f}] rad, effort {eff:g} Nm, velocity {vel:g} rad/s")

    print("4. Gravity torque, arm stretched out horizontally (joint_2 = +90 deg, others 0)")
    # all joint origins are pure z offsets: walk the chain from base_link and collect heights along the arm
    chain = []   # (joint name, link name, z of joint along the arm axis)
    z = 0.0
    link = "base_link"
    while link in child_of or any(j.find("parent").get("link") == link for j in joints.values()):
        nxt = [j for j in joints.values()
               if j.find("parent").get("link") == link and j.get("type") == "revolute"]
        if not nxt:
            break
        j = nxt[0]
        z += floats(j.find("origin").get("xyz"))[2]
        link = j.find("child").get("link")
        chain.append((j.get("name"), link, z))
    pitch = {"joint_2", "joint_3", "joint_5"}   # roll joints (4, 6) carry no gravity torque in this pose
    for idx, (jn, _lk, zj) in enumerate(chain):
        if jn not in pitch:
            continue
        tau = 0.0
        for _jn2, lk2, zl in chain[idx:]:
            m, com = moving.get(lk2, (0.0, 0.0))
            tau += G * m * (zl + com - zj)
        eff = float(joints[jn].find("limit").get("effort"))
        report(eff >= SAFETY * tau, f"{jn}: holds {tau:.2f} Nm, effort limit {eff:g} Nm (needs >= {SAFETY * tau:.2f})")

    print("RESULT: PASS" if not fails else f"RESULT: FAIL ({len(fails)} problem(s))")
    sys.exit(0 if not fails else 1)


if __name__ == "__main__":
    main()
