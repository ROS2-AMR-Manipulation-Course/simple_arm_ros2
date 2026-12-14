# simple_arm_moveit_config

MoveIt 2 config, launch and lesson scripts (Lessons 5-10). Details: `docs/05_planning_collision.md`.

```bash
source /opt/ros/jazzy/setup.bash && source ~/work_ros2/simple_arm_ws/install/setup.bash
ros2 launch simple_arm_moveit_config demo.launch.py                 # fake hardware + move_group + RViz
ros2 launch simple_arm_moveit_config demo.launch.py rviz:=false     # headless, then:
ros2 run simple_arm_moveit_config check_moveit.py                   # expect ALL PASSED
```
Group `arm` (`base_link` -> `tool_tcp`), 5 named states (`home`, `ready`, `left`, `right`, `forward`).

Lesson 6: `ros2 run simple_arm_moveit_config check_planning.py` (same launch as above). Explained in `docs/05_planning_collision.md`.
Lesson 7: `ros2 run simple_arm_moveit_config check_ik.py` with `demo.launch.py rviz:=false [kinematics:=kdl|pick_ik]`. Explained in `docs/04_kinematics.md`.
Lesson 8: `ros2 run simple_arm_moveit_config check_cartesian.py` (same launch, plans only). Explained in `docs/05_planning_collision.md`.
Lesson 9: `ros2 launch simple_arm_moveit_config script.launch.py script:=go_a_b_home.py cycles:=3` (arm MOVES) and `ros2 run simple_arm_moveit_config check_scripting.py`, with the demo running. Explained in `docs/05_planning_collision.md`.
Lesson 10: `bash scripts/regenerate_matrix.sh` after any design change, then `bash scripts/run_all_checks.sh --build` (all checks, the arm moves; use a private `ROS_DOMAIN_ID` if another ROS system runs). Explained in `docs/02_robot_description.md`. Regenerate the collision matrix after any model change (see the doc).

## Status
- TESTED (local PC, fake hardware): build; `check_moveit.py` 13/13 (FK, OMPL, Pilz PTP, execute home<->ready, FK == TF, obstacle, joint_1 speed = joint.yaml); RViz MotionPlanning panel opens with group `arm`; collision matrix sampled (3000 states).
- TESTED (Lesson 6): `check_planning.py` PASS 2/2 runs of the final version (4/4 before the Pilz adapter change): 5 named poses planned, pose goal within 0.8 mm, Pilz PTP straight line, scaling 0.1 is 4.9x slower than 1.0, obstacle: Pilz rejected, OMPL goes around (8-10 of 10 plans).
- TESTED (Lesson 7): `check_ik.py` PASS with KDL and with pick_ik: `left` pose reached, 97-100/100 random reachable poses solved, 8 solutions for one pose, beyond-reach and wrong-orientation poses unsolvable, singular poses found by Jacobian rank (home 3, forward 2, joint_5 = 0: 1). Lessons 5-6 re-run PASS.
- TESTED (Lesson 8): `check_cartesian.py` PASS (2 runs): 20 cm lines straight within 0.02 mm with service and Pilz LIN; fraction 0.825 / 0.475 reported with error_code SUCCESS for lines leaving the workspace; obstacle handled with avoid_collisions; Pilz LIN fails near the joint_1 axis at scaling 0.2 (placeholder acceleration limit). Lessons 5-7 re-run PASS.
- TESTED (Lesson 9): `check_scripting.py` PASS (3 runs): moveit_py script goes A, B, home x3, tool within 0.000 mm of target and between visits (checked from /joint_states + FK), unreachable B makes the script exit 1. 15/15 script runs PASS after fixing a NO_IK_SOLUTION failure (3/18 before). Lessons 5-8 re-run PASS.
- TESTED (Lesson 10): longer arm (joint_3 0.35, joint_4 0.30): collision matrix regenerated (identical), `run_all_checks.sh` 8/8 PASS on the longer arm and on the original arm; checks now take reach, inner limit and home height from `joint.yaml`. Found: Lesson 7 distance rule is necessary, not sufficient (joint_5 limit); the longer arm has a bigger inner dead zone.
- UNVERIFIED: clicking Plan & Execute in the RViz panel; Gazebo (Lesson 11). Acceleration and Cartesian limits are PLACEHOLDERS.

Gripper (optional): `ros2 launch simple_arm_moveit_config demo.launch.py gripper:=true` loads `config/simple_arm_gripper.srdf` (group `gripper`, states open/closed, collision matrix with fingers); check `ros2 run simple_arm_moveit_config check_gripper_moveit.py`. MoveIt plans, collision-checks and executes the gripper (`config/moveit_controllers_gripper.yaml`); see `docs/07_gripper.md`.

