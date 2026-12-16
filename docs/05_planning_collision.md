# Lesson 5: Planning scene, collision and motion planning

**Goal:** give MoveIt a target, keep it away from obstacles, and check what it did.

```bash
ros2 launch simple_arm_moveit_config demo.launch.py rviz:=false      # or: simple_arm_bringup lesson05_moveit (with RViz)
ros2 run simple_arm_moveit_config check_moveit.py                    # plan and execute: ALL PASSED
ros2 run simple_arm_moveit_config check_planning.py                  # joint and pose goals: RESULT: PASS
ros2 run simple_arm_moveit_config check_cartesian.py                 # straight lines: RESULT: PASS
ros2 launch simple_arm_moveit_config script.launch.py script:=go_a_b_home.py cycles:=3    # moveit_py script: RESULT: PASS
```
All TESTED on fake hardware. Clicking in RViz is UNVERIFIED.

## 1. Planning scene
`move_group` keeps the robot state plus **world objects** (boxes, the detected cube) and **attached objects** (something in the gripper, which moves with the arm). Collision checking = self-collision matrix (Lesson 2) + these objects. Add them in RViz (Scene Objects) or with `/apply_planning_scene`. What is not in the scene is invisible to the planner.

RViz colours the links in collision red:

| ![Self-collision in RViz](images/self-collision.png) | ![Collision with an object in RViz](images/object_collision.png) |
|:---:|:---:|
| **Self-collision** | **Collision with an object** |

## 2. Goals
| Goal | You give | MoveIt must |
|---|---|---|
| named state | `ready` | look up joints |
| joint goal | 6 values | plan |
| pose goal | pose of `tool_tcp` | solve IK, then plan |

## 3. Planners
| | OMPL `RRTConnect` | Pilz `PTP` | Pilz `LIN` |
|---|---|---|---|
| path | random search | straight in joint space | straight tool line |
| repeatable | no | yes | yes |
| goes around obstacles | yes | no | no |

With a box on the straight path (TESTED): PTP fails (error 99999), OMPL goes around in 8-10 of 10 tries, on paths 1.8-9.3 rad long against 1.36 rad without the box.

Pilz PTP and LIN seen from above (preview 5x) ([video](videos/ptp_vs_lin.mp4)):

[![Pilz PTP and LIN tool paths seen from above](images/gifs/ptp_vs_lin.gif)](videos/ptp_vs_lin.mp4)

Start and goal on either side of a post, Gazebo and RViz (preview 3x) ([video](videos/start_and_goal_around_obstacle.mp4)):

[![Planning around a post in Gazebo and RViz](images/gifs/start_and_goal_around_obstacle.gif)](videos/start_and_goal_around_obstacle.mp4)

**Never trust SUCCESS without validation:** the default Pilz setup reported success for a path with 11 of 33 waypoints inside the box. Adding the `ValidateSolution` response adapter fixed it.

## 4. Cartesian motion
`compute_cartesian_path` takes waypoints, a step size and `avoid_collisions`, and returns a **fraction**.
- A line leaving the workspace returns fraction 0.825 with error code **SUCCESS**. Check the fraction before executing.
- With `avoid_collisions=false` it reported 1.0 with 27 of 33 waypoints colliding.
- Pilz LIN fails as a whole instead. Near the joint_1 axis it failed at scaling 0.2 (joint acceleration) and worked at 0.1, while the service path just took 3.4x longer.

Result on 20 cm lines: fraction 1.0, straight within 0.02 mm (service) and 0.008 mm (LIN).

## 5. Planning constraints
A request can carry joint, position, orientation and visibility constraints (`ros2 interface show moveit_msgs/msg/Constraints`). This project uses them as **goal** constraints. **Path** constraints (for example "keep the tool level all the way") are UNVERIFIED here; a Cartesian path is the tested way to control the tool during a move. Joint limits always apply.

## 6. Trajectory timing
A planner gives a path; **time parameterisation** adds times and velocities within the limits. Velocity limits come from the URDF, acceleration from `joint_limits.yaml` (PLACEHOLDER; without one, planning fails with a bare FAILURE).
Scaling 0.1 / 0.5 / 1.0 took 5.67 / 1.67 / 1.15 s: not 10x, because short moves are dominated by acceleration.

## 7. Execution checks
| Check | Why |
|---|---|
| planning error code (1 = success) | no plan, no move |
| Cartesian fraction | partial paths still say SUCCESS |
| execution result | the controller may abort (Lesson 6) |
| actual `/joint_states` or TF after settling | success means "within tolerance" |

## 8. Scripting
```bash
ros2 launch simple_arm_moveit_config script.launch.py script:=go_a_b_home.py cycles:=3   # arm MOVES
```
`moveit_py` runs its own planning inside the script and needs the same parameters as `move_group`. Lessons learned: solve IK once and reuse the joint goal (pose goals from singular `home` failed in 3 of 18 runs); on this PC `moveit_py` segfaults at exit, worked around with `os._exit` (cause not found). C++ `MoveGroupInterface` is UNVERIFIED.

## Exercises
1. Plan `home` -> `left` ten times with OMPL, then with PTP. Compare.
2. Put a box on the goal pose. What does each planner report?
3. Draw a 10 cm square with four Cartesian waypoints. Is the fraction 1.0?
