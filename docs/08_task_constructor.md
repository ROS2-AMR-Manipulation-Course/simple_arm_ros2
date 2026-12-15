# Lesson 8: MoveIt Task Constructor (MTC)

**Goal:** describe a manipulation task as a tree of stages, so the whole task is planned and collision-checked before the arm moves.
Code: package `simple_arm_mtc` (`src/pick_place_task.cpp`), simulation only.

```bash
ros2 launch simple_arm_mtc stack.launch.py                         # Gazebo + gripper + MoveIt + detector, wait ~50 s
ros2 launch simple_arm_mtc pick_place.launch.py use_sim_time:=true use_vision:=true                  # plan only
ros2 launch simple_arm_mtc pick_place.launch.py use_sim_time:=true use_vision:=true execute:=true    # the arm MOVES
```
All in one: `ros2 launch simple_arm_bringup lesson15_mtc.launch.py run_task:=true` (stack, one task, then stops).
Without Gazebo: `stack.launch.py sim:=false`, then `pick_place.launch.py execute:=true` (no camera, no physics).

## 1. Why
A script decides one step at a time: it can reach step 5 and discover there is no IK for it. MTC plans all stages together, tries several candidates (grasps, IK solutions), and executes only a complete solution.

## 2. Stages
| Kind | Does | Examples |
|---|---|---|
| generator | produces states from nothing or from the scene | `CurrentState`, `GenerateGraspPose`, `GeneratePlacePose` |
| propagator | moves on from a neighbouring state | `MoveTo`, `MoveRelative`, `ModifyPlanningScene` |
| connector | plans between two states | `Connect` |
| wrapper | transforms another stage's results | `ComputeIK` |

## 3. Containers
`SerialContainer` (all children in order), `Alternatives` (keep the solutions of every child), `Fallbacks` (next child only if the previous fails), `Merger` (run independent motions together, for example arm and gripper).

## 4. Solvers
`PipelinePlanner` (OMPL, Pilz), `CartesianPath` (straight lines), `JointInterpolationPlanner` (simple joint motion, gripper).

## 5. Our task, stage by stage
| Stage | MTC type | Solver |
|---|---|---|
| current state | `CurrentState` (generator) | - |
| open gripper first | `MoveTo` | JointInterpolation |
| move above the cube | `Connect` | OMPL |
| pick: approach (straight down) | `MoveRelative` | CartesianPath |
| pick: grasp yaw candidates, grasp IK | `GenerateGraspPose` in `ComputeIK` | - |
| pick: allow contacts, close, attach, lift, forbid | `ModifyPlanningScene`, `MoveTo`, `MoveRelative` | mixed |
| carry to the target | `Connect` | OMPL |
| place: lower, release IK, open, detach, retreat | `MoveRelative`, `GeneratePlacePose` in `ComputeIK` | mixed |
| go home | `MoveTo` | OMPL |

The planning scene gets the table, the camera and the cube, so the arm path is collision-checked. Numbers: `config/task.yaml`; the world comes from `cell.yaml`.

## 6. Search, execution, failure analysis
- **Search:** four grasp yaws times several IK solutions; every complete chain is a solution with a cost; the cheapest is executed.
- **Execution:** `move_group` needs the capability `move_group/ExecuteTaskSolutionCapability` (`stack.launch.py` sets it).
- **Failure analysis:** the node prints a table of solutions per stage and why candidates were rejected. Nothing moves unless the whole task solves. To browse in RViz: `stack.launch.py rviz:=true` opens RViz with the layout `rviz/mtc.rviz`, which already has the "Motion Planning Tasks" panel on the right (task tree: stages, solution counts, times). Start the task with `keep_alive:=true` so it stays after planning (TESTED on fake hardware: the tree shows every stage; Gazebo variant UNVERIFIED).
- **`PASS execution` does not prove a grasp:** MoveIt reports success when fingers stall or miss. Look at the cube in Gazebo, or read its pose there.

### Failures we really had (try to explain each)
| Symptom | Cause | Fix |
|---|---|---|
| `grasp IK: eef in collision: cube - finger_left` | planned with closed fingers | an `open gripper` stage first |
| `attach cube: table colliding with cube` | contact allowed only after attaching | allow it before |
| execution aborted, `Velocity of last trajectory point ... is not zero` (3e-5) | time parameterisation noise; the approach is planned backwards and reversed | `StopAtEnd`: zero both trajectory ends |
| `approach: min_fraction not met. Achieved: 0.75` for one cube place | the straight line reaches only 7.5 cm there | `approach_min` 0.08 -> 0.06 |

## 7. Results (TESTED: Gazebo Sim 8.15 headless, cube pose from the camera)
A random-place test (script since removed) passed with seed 1 and seed 2: **10 of 10 and 10 of 10** placed within 0.6 mm, about 25 s each; a cube out of reach gives "no solution" and nothing moves. Seed 1 first scored 9 of 10 and led to the last fix above, so seed 2 is the untouched test.

**Against the script of Lesson 7:** MTC checks the arm path for collisions, tries several grasp yaws, and refuses before moving. The script notices a missed grasp through `stalled`; this task does not.

**Unverified:** RViz task panel, another cube size or mass, obstacles other than table and camera, retry after a failed grasp, real robot.

## 8. Upstream demo (a Panda arm, not ours; UNVERIFIED here)
```bash
ros2 launch moveit_task_constructor_demo demo.launch.py
ros2 launch moveit_task_constructor_demo run.launch.py
```

## Exercises
1. Set `approach_min` back to 0.08 and put the cube at (0.443, -0.194). Read the stage table.
2. Change `setAngleDelta` to one yaw only. Which cube places fail now?
3. Add a box between pick and place. What changes in the carry path?
4. After closing, how could the task check that the cube is held?
