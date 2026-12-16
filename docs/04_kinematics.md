# Lesson 4: Robot kinematics

**Goal:** go between joint angles and tool poses, and know where that fails.

## 1. Poses
A pose = position (x, y, z) + orientation (quaternion x, y, z, w) in a named frame. **A ROS quaternion message defaults to w = 1:** set all four, or "tool down" silently becomes a 90° turn.

## 2. Forward kinematics (joints -> pose, one answer)
Lengths: d1 = 0.15 (floor to joint_2), L2 = 0.30, L3 = 0.30 (forearm + 0.05), L4 = 0.07 (joint_5 to tool).
With q4 = 0 the arm stays in one vertical plane. Let `a = q2+q3`, `b = q2+q3+q5`:
```text
r = L2 sin q2 + L3 sin a + L4 sin b
z = d1 + L2 cos q2 + L3 cos a + L4 cos b
x = r cos q1        y = r sin q1
```
With q4 ≠ 0 the tool vector in the forearm frame is `v = L4 (sin q5 cos q4, sin q5 sin q4, cos q5)`; see `fk_hand()` in `scripts/fk_check.py`. q6 rolls about the tool axis, so it never moves the point.

**Worksheet** (degrees; fill in x, y, z yourself first):
| Pose | q1 | q2 | q3 | q4 | q5 | q6 | answer x, y, z (m) |
|---|---|---|---|---|---|---|---|
| P0 | 0 | 0 | 0 | 0 | 0 | 0 | 0, 0, 0.82 |
| P1 | 0 | 90 | 0 | 0 | 0 | 0 | 0.67, 0, 0.15 |
| P2 | 0 | 90 | -90 | 0 | 0 | 0 | 0.30, 0, 0.52 |
| P3 | 90 | 45 | 45 | 0 | 0 | 0 | 0, 0.5821, 0.3621 |
| P4 | 30 | 30 | 60 | 45 | -45 | 90 | 0.4501, 0.2194, 0.4448 |

```bash
ros2 launch simple_arm_bringup lesson02_fk.launch.py     # hand formula = TF at 5 poses, RESULT: PASS (TESTED)
```

## 3. Inverse kinematics (pose -> joints)
Several answers, or none. Numeric solvers start from a **seed** and refine it.

```bash
ros2 launch simple_arm_moveit_config demo.launch.py rviz:=false                       # KDL (default)
ros2 launch simple_arm_moveit_config demo.launch.py rviz:=false kinematics:=pick_ik
ros2 run simple_arm_moveit_config check_ik.py [--map]                                 # RESULT: PASS (TESTED)
```
| 100 random reachable poses | KDL | pick_ik |
|---|---|---|
| solved | 99-100 | 97-98 |
| mean time | 4-5 ms | 7-8 ms |
| worst position error | 0.008 mm | 1.0 mm (its own threshold) |

## 4. Multiple solutions
One pose had **8** solutions: shoulder front/back x elbow up/down x wrist flip. This arm has a spherical wrist (axes of joints 4, 5, 6 meet). Joint limits remove some. The seed decides which one you get.

In RViz, one tool position reached with different arm shapes (preview 3x) ([video](videos/ik_solution.mp4)):

[![One tool pose reached with different arm shapes](images/gifs/ik_solution.gif)](videos/ik_solution.mp4)

## 5. Redundancy
6 joints for a 6-value pose: this arm is **not redundant** for a full pose (a finite set of solutions, not a continuum). It is redundant for a smaller task: position only, or pointing where the tool roll does not matter; then joint_6 (or more) is free. A 7-joint arm is redundant even for full poses.

## 6. Workspace
The wrist centre (joint_5, 0.07 m behind the tool along its axis) must lie between **0.30 m** (elbow limit) and **0.60 m** (arm stretched) from joint_2, and the joint limits must still allow the wrist to point. Position AND orientation matter:
| Target | Result |
|---|---|
| (0.90, 0, 0.50), tool forward | no solution: beyond reach |
| (0.30, 0, 0.65), tool forward | solved |
| (0.30, 0, 0.65), tool **down** | no solution: wrist centre 0.644 m away |

The distance rule is necessary, not sufficient (a wrist joint limit can still forbid a pose). Tool-down picking works for x = 0.34-0.46, |y| <= 0.24.

## 7. Singularities
The arm loses the ability to move the tool in some direction (a zero singular value of the 6x6 Jacobian).
| Pose | Lost DOF | Why |
|---|---|---|
| `home` | 3 | arm straight, wrist straight, tool on the joint_1 axis |
| `forward` | 2 | elbow straight + joint_5 = 0 |
| joint_5 = 0 | 1 | joints 4 and 6 become the same line |
| tool on the joint_1 axis | 1 | joint_1 does not move the tool |

Near a singularity, straight-line motion needs huge joint speeds (Lesson 5). `home` and `forward` are fine joint goals but bad starts for a line.

## Exercises
1. Tighten pick_ik `position_threshold` to 0.0001. What happens to error and time?
2. Find another point reachable forward but not down; predict it first.
3. At joint_5 = 0, why does only `joint_4 + joint_6` matter?
