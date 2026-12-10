# simple_arm_moveit_config

MoveIt 2 config, launch and lesson scripts (Lessons 5-10). Details: `docs/SIMPLE_ARM_MOVEIT_CONFIG.md`.

```bash
source /opt/ros/jazzy/setup.bash && source ~/work_ros2/simple_arm_ws/install/setup.bash
ros2 launch simple_arm_moveit_config demo.launch.py                 # fake hardware + move_group + RViz
ros2 launch simple_arm_moveit_config demo.launch.py rviz:=false     # headless, then:
ros2 run simple_arm_moveit_config check_moveit.py                   # expect ALL PASSED
```
Group `arm` (`base_link` -> `tool_tcp`), 5 named states (`home`, `ready`, `left`, `right`, `forward`).

Lesson 6: `ros2 run simple_arm_moveit_config check_planning.py` (same launch as above). Explained in `docs/PLANNING_BASICS.md`. Regenerate the collision matrix after any model change (see the doc).

## Status
- TESTED (local PC, fake hardware): build; `check_moveit.py` 13/13 (FK, OMPL, Pilz PTP, execute home<->ready, FK == TF, obstacle, joint_1 speed = joint.yaml); RViz MotionPlanning panel opens with group `arm`; collision matrix sampled (3000 states).
- TESTED (Lesson 6): `check_planning.py` PASS 2/2 runs of the final version (4/4 before the Pilz adapter change): 5 named poses planned, pose goal within 0.8 mm, Pilz PTP straight line, scaling 0.1 is 4.9x slower than 1.0, obstacle: Pilz rejected, OMPL goes around (8-10 of 10 plans).
- UNVERIFIED: clicking Plan & Execute in the RViz panel; Gazebo (Lesson 11). Acceleration and Cartesian limits are PLACEHOLDERS.
