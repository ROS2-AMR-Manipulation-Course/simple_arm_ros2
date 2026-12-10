# Lesson 2 — Forward kinematics worksheet

**Goal:** predict where `tool_tcp` is for given joint angles, by hand, then check against ROS (`tf2_echo`).
**Why:** FK is the base for everything later. IK (Lesson 7) is the inverse of this formula, and MoveIt uses the same kinematic chain.
**Lengths** (from `joint.yaml`, metres): d1 = 0.10 + 0.05 = 0.15 (floor to joint_2), L2 = 0.30 (upper arm), L3 = 0.25 + 0.05 = 0.30 (forearm + joint_4 to joint_5), L4 = 0.05 + 0.02 = 0.07 (joint_5 to tool_tcp).

## Step 1 — Read the structure
- joint_1 turns about z (yaw). joint_2, joint_3, joint_5 turn about y (pitch). joint_4 and joint_6 turn about their own link axis (roll).
- Zero pose: everything points up, so `tool_tcp = (0, 0, d1 + L2 + L3 + L4) = (0, 0, 0.82)`.
- joint_6 rolls about the line through `tool_tcp`, so it does **not** move the tool point. Ignore q6 for position.
- Rotation about +y by angle `a` turns the up-vector into `(sin a, 0, cos a)`. A positive pitch tips the arm toward +x.

## Step 2 — Planar case (q4 = 0 and q6 = anything)
Everything stays in one vertical plane, then yaw by q1. Let `a = q2 + q3` and `b = q2 + q3 + q5`.

```text
r = L2 sin(q2) + L3 sin(a) + L4 sin(b)        distance from the base axis
z = d1 + L2 cos(q2) + L3 cos(a) + L4 cos(b)   height
x = r cos(q1)      y = r sin(q1)
```
Each term is "link length times (sin, cos) of the angle that link has from vertical". Angles add up along the chain because every pitch joint turns about the same y direction.

## Step 3 — General case (q4 ≠ 0)
joint_4 rolls the last two links about the forearm axis, so the last link points in direction
`(sin q5 cos q4, sin q5 sin q4, cos q5)` in the forearm frame. Tool vector `v = L4 * that`. Then
```text
px = L2 sin(q2) + L3 sin(a) + vx cos(a) + vz sin(a)
py = vy
pz = d1 + L2 cos(q2) + L3 cos(a) - vx sin(a) + vz cos(a)
x = px cos(q1) - py sin(q1)       y = px sin(q1) + py cos(q1)       z = pz
```
With q4 = 0 this reduces to Step 2. This is exactly `fk_hand()` in `scripts/fk_check.py`.

## Step 4 — Fill in the table (hand work), then check
Angles in degrees. Fill the last three columns yourself before reading the answer key.

| # | q1 | q2 | q3 | q4 | q5 | q6 | x (m) | y (m) | z (m) |
|---|---|---|---|---|---|---|---|---|---|
| P0 | 0 | 0 | 0 | 0 | 0 | 0 | | | |
| P1 | 0 | 90 | 0 | 0 | 0 | 0 | | | |
| P2 | 0 | 90 | -90 | 0 | 0 | 0 | | | |
| P3 | 90 | 45 | 45 | 0 | 0 | 0 | | | |
| P4 | 30 | 30 | 60 | 45 | -45 | 90 | | | |

Hints: P1 is the arm lying horizontal (all three terms point along +x). P2 has the forearm vertical again (a = 0). P3 is Step 2 with a = 90 degrees, then yaw 90 degrees puts everything on +y.

### Answer key (TESTED against tf2 in `fk_check.py`, error 0.000 mm)
| # | x (m) | y (m) | z (m) |
|---|---|---|---|
| P0 | 0.0000 | 0.0000 | 0.8200 |
| P1 | 0.6700 | 0.0000 | 0.1500 |
| P2 | 0.3000 | 0.0000 | 0.5200 |
| P3 | 0.0000 | 0.5821 | 0.3621 |
| P4 | 0.4501 | 0.2194 | 0.4448 |

P0-P3 are checked by hand from the Step 2 formula (for example P3: r = 0.30 sin45 + 0.30 sin90 + 0.07 sin90 = 0.5821, z = 0.15 + 0.30 cos45 = 0.3621).

## Step 5 — Check with ROS
Automatic, all 5 poses (needs no GUI; add `rviz:=true` to watch):
```bash
source /opt/ros/jazzy/setup.bash && source ~/work_ros2/simple_arm_ws/install/setup.bash
ros2 launch simple_arm_description fk_check.launch.py
```
Expected: five lines ending in `OK` and `RESULT: PASS (all poses within 1 mm)`.

Manual, one pose (use the sliders for P1: joint_2 = 1.5708 rad):
```bash
ros2 launch simple_arm_description display.launch.py           # terminal 1, set the sliders
ros2 run tf2_ros tf2_echo base_link tool_tcp                   # terminal 2, expect Translation [0.670, 0.000, 0.150]
```

## Questions
1. Why does q6 not change the position, but would change the tool orientation?
2. Which poses make q4 matter for the position? (Hint: what if q5 = 0?)
3. Set q2 = 90 and q3 = 0 and increase q5. Which way does the tool point move, and does the formula agree?
4. Change `tool_tcp_joint` in `joint.yaml` to 0.10 (the old gripper offset), rebuild, re-run. Why does the check still pass, and what number changes?
