# simple_arm_bringup  (all lessons) — PLANNED, not created yet

**Role:** one launch file per lesson; grows as lessons are finished.
**Type:** ament_cmake. **Look at:** `irb1200_bringup`, `docs/BRINGUP.md`, `docs/STEP_BY_STEP_PLAN.md`. **Depends on:** all other packages.

## Plan
| Launch (planned) | Starts |
|---|---|
| view (Lesson 1) | description display (today: `ros2 launch simple_arm_description display.launch.py`) |
| fake control (Lesson 4) | description + ros2_control with mock_components |
| moveit (Lessons 5-10) | fake control + move_group + RViz |
| sim (Lesson 11) | Gazebo world + controllers + MoveIt |
| vision (Lesson 12) | sim + detector + planning-scene objects |

Launch names are not decided yet. Nothing here is verified.
