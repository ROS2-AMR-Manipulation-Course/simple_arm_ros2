# simple_arm_moveit_config

MoveIt 2 config, launch and lesson scripts (Lessons 5-10). Details: `docs/SIMPLE_ARM_MOVEIT_CONFIG.md`.

```bash
source /opt/ros/jazzy/setup.bash && source ~/work_ros2/simple_arm_ws/install/setup.bash
ros2 launch simple_arm_moveit_config demo.launch.py                 # fake hardware + move_group + RViz
ros2 launch simple_arm_moveit_config demo.launch.py rviz:=false     # headless, then:
ros2 run simple_arm_moveit_config check_moveit.py                   # expect ALL PASSED
```
Group `arm` (`base_link` -> `tool_tcp`), states `home` and `ready`. Regenerate the collision matrix after any model change (see the doc).

## Status
- TESTED (local PC, fake hardware): build; `check_moveit.py` 13/13 (FK, OMPL, Pilz PTP, execute home<->ready, FK == TF, obstacle, joint_1 speed = joint.yaml); RViz MotionPlanning panel opens with group `arm`; collision matrix sampled (3000 states).
- UNVERIFIED: clicking Plan & Execute in the RViz panel; Gazebo (Lesson 11). Acceleration and Cartesian limits are PLACEHOLDERS.
