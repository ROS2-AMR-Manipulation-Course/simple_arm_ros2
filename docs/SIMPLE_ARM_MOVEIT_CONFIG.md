# simple_arm_moveit_config  (Lessons 5-10) — PLANNED, not created yet

**Role:** MoveIt 2 configuration and the lesson scripts.
**Type:** ament_cmake. **Look at:** `irb1200_moveit_config` (`scripts/moveit_smoke_test.py`, `generate_collision_matrix.py`), `docs/MOVEIT_CONFIG.md`. **Depends on:** description, control.

## Plan by lesson
| Lesson | Content |
|---|---|
| 5 MoveIt setup | Setup Assistant: planning group `arm`, named pose `home`, collision matrix. Plan and execute in RViz. |
| 6 Planning basics | Joint and pose goals, OMPL vs Pilz, velocity/acceleration scaling, an obstacle that changes the plan. |
| 7 IK and singularities | KDL vs other solvers, multiple solutions, an unreachable pose, a singular pose. |
| 8 Cartesian motion | `compute_cartesian_path`, Pilz LIN; a 20 cm straight line, path fraction reported. |
| 9 Scripting | `moveit_py` or C++ MoveGroupInterface; scripts in `scripts/`: go to A, B, home, repeatably. |
| 10 Customize | Change lengths in `joint.yaml` / `link.yaml`, re-run collision matrix and all checks. |

Notes: the cosmetic child links (`link_2_black`, ...) have no collision geometry and need no special handling, but check the collision matrix output. Acceleration limits are PLACEHOLDERS. MoveIt YAML must be generated from, or checked against, `joint.yaml`. Installed: `moveit_py`, `moveit_setup_assistant`, `pilz_industrial_motion_planner`, OMPL, KDL via `moveit_kinematics`.
Nothing here is verified.
