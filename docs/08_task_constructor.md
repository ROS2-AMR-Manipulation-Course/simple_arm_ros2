# Lesson 8: MoveIt Task Constructor (MTC)

> **Status: concepts only. This project contains no MTC code and none of this has been run here.** Our pick and place (Lesson 7) is a plain script. MTC is installed on this PC. Class names below were read from the installed headers.

**Goal:** describe a manipulation task as a tree of stages, so the whole task is planned before the arm moves.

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

## 5. Our pick as an MTC task (design, UNVERIFIED)
| Our script step | MTC stage | Solver |
|---|---|---|
| start | `CurrentState` | - |
| open gripper | `MoveTo` (group `gripper`, `open`) | JointInterpolation |
| go above the cube | `Connect` | PipelinePlanner |
| choose yaw, solve IK | `GenerateGraspPose` in `ComputeIK` | - |
| descend | `MoveRelative` | CartesianPath |
| allow finger-cube contact, close, attach | `ModifyPlanningScene`, `MoveTo`, `ModifyPlanningScene` | JointInterpolation |
| lift | `MoveRelative` | CartesianPath |
| carry, choose place IK | `Connect`, `GeneratePlacePose` in `ComputeIK` | PipelinePlanner |
| open, detach, retreat, home | `MoveTo`, `ModifyPlanningScene`, `MoveRelative`, `MoveTo` | mixed |

Gain over our script: the path is collision-checked, and several yaw and IK choices are tried.

## 6. Planning search, execution, failure analysis
- **Search:** generators create many candidates; each complete chain is a solution with a cost; the cheapest is picked.
- **Execution:** only a complete solution is executed. Trajectory execution in `move_group` needs MTC's execution capability (package `moveit_task_constructor_capabilities`).
- **Failure analysis:** look at which stage has no solutions (RViz panel "Motion Planning Tasks"). Typical causes: unreachable grasp pose (Lesson 4), unexpected collision (object, fingers), planner timeout.
- **A limit to know:** execution success of a gripper stage does not prove a grasp (Lesson 7); check the fingers separately.

## 7. Try the upstream demo
```bash
ros2 launch moveit_task_constructor_demo demo.launch.py     # a Panda arm, not ours (UNVERIFIED here)
ros2 launch moveit_task_constructor_demo run.launch.py
```
Check the package's README for its arguments.

## Exercises
1. Draw the stage tree for our pick. Which stages are generators?
2. Where would an `Alternatives` container help with a cube lying at any yaw?
3. Which stage fails if the cube is at x = 0.55?
