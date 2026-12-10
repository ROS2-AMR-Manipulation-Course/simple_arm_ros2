# Lesson 8 — Cartesian (straight-line) motion

**Goal:** move the tool along a straight line. Joint-space planning (Lesson 6) makes the tool follow a curved path; here the tool path itself is the constraint.
**Check (done when):** a straight line of 20 cm succeeds and the path fraction is reported.
```bash
source /opt/ros/jazzy/setup.bash && source ~/work_ros2/simple_arm_ws/install/setup.bash
ros2 launch simple_arm_moveit_config demo.launch.py rviz:=false
ros2 run simple_arm_moveit_config check_cartesian.py      # expect RESULT: PASS (plans only, the arm does not move)
```
TESTED on the local PC (fake hardware, Jazzy): RESULT: PASS in 2 runs; Lessons 5, 6, 7 checks re-run PASS.

## 1. Two ways
| | `compute_cartesian_path` (service) | Pilz `LIN` (planner in `/move_action`) |
|---|---|---|
| Input | list of waypoints, `max_step`, `avoid_collisions`, optional jump threshold | one goal pose, planner id `LIN` |
| Speed profile | joint-limited, time-parameterised by MoveIt | trapezoid on the tool, limit from `pilz_cartesian_limits.yaml` (0.3 m/s x scaling) |
| If the line cannot be completed | returns the part it reached, `fraction < 1`, error_code still SUCCESS | fails completely (code 99999) |
| Collisions | checked only if `avoid_collisions` is true | checked by the `ValidateSolution` adapter we added in Lesson 6 |
| Runs through the arm | you execute the returned trajectory yourself | `move_group` plans and executes in one call |

## 2. Results (start: tool pointing down at (0.30, 0, 0.35), scaling 0.2)
| 20 cm line | fraction | off the line | end error | tool turned |
|---|---|---|---|---|
| +x, +y, -z (service) | 1.000 | <= 0.02 mm | 0.000 mm | 0.0000 rad |
| +x, +y, -z (Pilz LIN) | succeeds | <= 0.008 mm | < 2 mm | n/a |

The service path has a waypoint every 5 mm (`max_step`). LIN took 3.83 s at tool speed 0.060 m/s = 0.3 m/s x 0.2.

## 3. The fraction: ALWAYS check it
Lines that leave the workspace: `-x` gives **fraction 0.825** (tool travelled 16.5 cm) and `+z` gives **0.475** (9.5 cm). The `error_code` is `SUCCESS` in both cases. A script that checks only the code would execute a half line. Pilz LIN refuses both lines instead.

## 4. Collisions
Box 6 cm on the +x line: with `avoid_collisions=True` the path stops at fraction 0.146, collision-free. With `False` it reports **fraction 1.0 with 27 of 33 waypoints in collision**. LIN is rejected.

## 5. Near a singularity (Lesson 7 pays off here)
Same 20 cm line along y at height 0.57 m, tool up, at different distances x from the joint_1 axis (scaling 0.2):

| x | Cartesian path time | Pilz LIN |
|---|---|---|
| 0.30 m | 2.28 s | ok |
| 0.08 m | 5.15 s | ok |
| 0.02 m | 7.68 s | FAILED at 0.2, ok at 0.1 |

Near the axis joint_1 must swing about 2.7 rad for the same 20 cm. The service path just gets slower. LIN does not slow down: the move_group log says `Joint acceleration limit of joint_1 violated. Set the acceleration scaling factor lower!` and it fails; lowering the scaling to 0.1 works (the 0.15 setting also failed). The `revolute_jump_threshold` of the service did not trigger in my tests (the line passed 2 cm beside the axis, no IK branch flip, biggest joint step 0.05 rad), so I have NOT shown what it catches. Note that the acceleration limits are PLACEHOLDERS.

## 6. Lessons
- Check `fraction` (service) or the error code (LIN) before executing.
- Keep `avoid_collisions=True`.
- Keep the tool orientation fixed in the waypoints, otherwise orientation changes during the line too.
- Lines near the base axis or through singular poses (`home`, `forward`) are slow or fail.
- Helper functions are in `scripts/moveit_helper.py`: `Arm.cartesian(...)`, `Arm.tool_path(...)`, `line_deviation(...)`.

## 7. RViz (UNVERIFIED: not clicked)
Motion Planning panel > Planning > Planning Library: choose `pilz_industrial_motion_planner`, planner id `LIN`, drag the marker to a point 20 cm away, Plan. The service has no panel switch; use a script.

## Exercises
1. Change `max_step` to 0.05 and 0.001: what changes in the number of waypoints and the plan time?
2. Draw a 10 cm square with 4 waypoints in one service call. Is the fraction 1.0? Does the tool stop at the corners?
3. Find the start x where LIN at scaling 0.2 begins to fail (between 0.02 and 0.08 m).
4. Try `jump_threshold` / `revolute_jump_threshold` on a line that really flips the shoulder and report what it does.
