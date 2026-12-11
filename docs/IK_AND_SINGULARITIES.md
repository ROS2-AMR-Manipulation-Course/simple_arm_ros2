# Lesson 7 — Inverse kinematics and singularities

**Goal:** go from a tool pose to joint angles (IK), know why one pose has several answers, why some poses have none, and where the arm loses control (singularities).
**Check (done when):** reach a target pose; find an unreachable pose and a singular pose.
**Run it:**
```bash
source /opt/ros/jazzy/setup.bash && source ~/work_ros2/simple_arm_ws/install/setup.bash
ros2 launch simple_arm_moveit_config demo.launch.py rviz:=false                       # KDL (default)
ros2 launch simple_arm_moveit_config demo.launch.py rviz:=false kinematics:=pick_ik   # or pick_ik
ros2 run simple_arm_moveit_config check_ik.py [--map]                                 # expect RESULT: PASS
```
TESTED on the local PC (fake hardware, Jazzy) with both solvers: RESULT: PASS. IK here ignores collisions (it asks only "what joints give this pose").

## 1. FK and IK
FK (Lesson 2): joints -> tool pose, one answer. IK: tool pose -> joints, often several answers, sometimes none. MoveIt solves IK with a plugin per planning group, set in `config/kinematics.yaml`. Both are numeric (iterative): they start from a **seed** (a joint guess) and refine it, so the seed and a time limit matter.

## 2. Two solvers compared (100 random reachable poses)
The poses are made by FK of random joint values inside the limits, so a solution always exists. Solved = IK result checked with FK within 1.5 mm and 0.02 rad.

| | KDL (`kdl_kinematics_plugin`, default) | pick_ik (`pick_ik/PickIkPlugin`) |
|---|---|---|
| Solved, home seed | 100/100 | 97/100 |
| Solved, random seed | 99-100/100 | 98/100 |
| Mean time per call | 4-5 ms | 7-8 ms |
| Worst position error | 0.008 mm | 0.996 mm |
| Distinct solutions found (80 random seeds) | 8 | 8 |

Reading it: both work well on this arm. KDL is faster and more precise here. pick_ik stops as soon as it is inside its own `position_threshold` (1 mm in `config/kinematics_pick_ik.yaml`), so its error sits at the threshold: tighten the threshold if you need more. Numbers vary a little between runs and seeds (one measurement set each, so do not read the 97 vs 99 difference as significant). The LMA solver is not installed on this PC.

## 3. Several solutions for one pose
The test pose is FK of [0.3, 0.4, 0.6, 0.5, 0.7, -0.4]. Starting IK from 80 random seeds found **8 distinct joint solutions**, all inside the limits, all giving the same tool pose:

| Choice | Meaning | How it shows in the joints |
|---|---|---|
| shoulder front / back | turn the base 180° and lean the arm the other way | joint_1 = 0.3 or 0.3 - π = -2.84 |
| elbow + / - | elbow bent one way or the other | joint_2, joint_3 = (0.4, 0.6) or (1.0, -0.6) |
| wrist A / B | flip the wrist: joint_4 + π, joint_5 sign flips | joint_4 = 0.5 or -2.64, joint_5 = ±0.7 |

2 x 2 x 2 = 8, which is the maximum for a 6-joint arm whose three wrist axes meet at one point. That is true here: the axes of joint_4, joint_5 and joint_6 all pass through the joint_5 origin (a "spherical wrist"). Joint limits remove solutions for other poses (joint_2 is only ±90°). Which solution IK returns depends on the seed: the closest one is usually found first. Choosing between solutions (nearest to the current pose, or avoiding limits) is a planner/application job.

## 4. Unreachable poses
Rule of thumb for this arm: the **wrist centre** (the joint_5 origin) sits 0.07 m behind the tool point along the tool axis (joint_5 -> joint_6 0.05 + joint_6 -> tool_tcp 0.02). It must be within 0.60 m of joint_2 (upper arm 0.30 + forearm 0.25 + joint_4 -> joint_5 0.05), and joint_2 is at height 0.15 m. Position AND orientation decide the wrist centre, so a point can be reachable with one tool direction and not with another. TESTED (IK from 20 seeds each):

| Target | Wrist centre distance | IK |
|---|---|---|
| (0.90, 0, 0.50), tool pointing forward | 0.901 m > 0.60 | no solution (error -31, NO_IK_SOLUTION) |
| (0.30, 0, 0.65), tool pointing forward | 0.550 m | solved |
| (0.30, 0, 0.65), tool pointing **down** | 0.644 m > 0.60 | no solution: same point, wrong orientation |

**Correction found in Lesson 10:** this rule is *necessary, not sufficient*. The wrist centre must lie between an inner and an outer radius from joint_2 (outer = upper arm + forearm + joint_4 -> joint_5; inner = the closest the elbow allows at its joint_3 limit, 0.30 m for this design), AND the joint limits must still allow the wrist to point the tool. For the starting design, (0.30, 0, 0.65) pointing down failed because the wrist centre was 0.644 m away, beyond the 0.60 m reach. After lengthening the arm (reach 0.70 m), the same pose was inside the reach and IK still failed: solving the arm geometry by hand shows joint_5 would need 129 deg (or 175 deg for the other elbow), but its limit is 120 deg. The check now derives its test points from `joint.yaml`; see [CUSTOMIZE.md](CUSTOMIZE.md).

`check_ik.py --map` prints a reachability map for a tool pointing down (about 2 minutes). Observed: nothing above z = 0.50 m, a main region x = 0.15-0.65 m, and some pockets behind the base at z = 0.40-0.50 m (reached by leaning joint_2 backwards; I did not analyse these further). IK ignores collisions, so low points near or below the floor appear reachable.

## 5. Singularities
At a singularity the arm loses the ability to move the tool in some direction, however fast the joints move. Test: the 6x6 Jacobian of `tool_tcp` (computed numerically from FK) and its singular values; a zero singular value means a lost degree of freedom. Units mix metres and radians, so compare poses, not absolute values.

| Pose | Lost DOF | Smallest singular value | Why |
|---|---|---|---|
| `home` (all zero) | 3 | 0 | shoulder (tool on the joint_1 axis) + elbow (joint_3 = 0, arm straight) + wrist (joint_5 = 0) |
| `forward` | 2 | 0 | elbow (joint_3 = 0) + wrist (joint_5 = 0) |
| joint_5 = 0 (otherwise generic) | 1 | 0 | wrist: joint_4 and joint_6 rotate about the same line |
| tool on the joint_1 axis, joint_5 = 0.5 | 1 | 0 | shoulder: turning joint_1 does not move the tool |
| joint_5 = 0.05 (3° off) | 0 | 0.013 | near the wrist singularity: the worst direction needs 75 rad/s of joint speed per unit tool speed |
| `left`, generic | 0 | 0.07 | normal: worst direction about 14 rad/s |

Consequences: IK has infinitely many answers at a singularity (joints 4 and 6 can trade angle), Cartesian moves (Lesson 8) near one demand huge joint speeds and stall or fail, and `home` and `forward`, two of our named poses, are singular. That is fine for joint-space planning (Lesson 6) but a bad place to start a straight-line move.

## 6. In RViz (UNVERIFIED: not clicked by me)
Drag the interactive marker at the tool: MoveIt solves IK live and the goal robot follows. If the marker's arm turns red or snaps back, there was no IK solution. Try (0.9, 0, 0.5) and then the same point lower. Use the Joints tab to set joint_5 near 0 and watch joint_4 and joint_6 become interchangeable.

## Exercises
1. Run the comparison with both solvers. Change `position_threshold` in `kinematics_pick_ik.yaml` to 0.0001. What happens to the worst error and the time?
2. Find another point that is reachable with the tool pointing forward but not down. Predict it with the wrist-centre rule first.
3. Set `kinematics_solver_timeout` to 0.005 in `config/kinematics.yaml` and rerun the check. Does the number of solved poses change? (`check_ik.py` also sends its own 0.1 s timeout with every request: find out which of the two limits the solver, e.g. by also changing the script's value.)
4. Why is the sum of `joint_4 + joint_6` all that matters at joint_5 = 0? (Hint: both axes are the same line.)
