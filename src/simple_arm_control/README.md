# simple_arm_control

Controllers and fake-hardware bring-up for the simple arm (Lesson 4). Details: `docs/SIMPLE_ARM_CONTROL.md`.

```bash
source /opt/ros/jazzy/setup.bash && source ~/work_ros2/simple_arm_ws/install/setup.bash
ros2 launch simple_arm_control fake.launch.py            # add rviz:=false for headless
ros2 control list_controllers                            # both active
ros2 run simple_arm_control check_control.py             # Lesson 4 check, expect RESULT: PASS
```

- `config/controllers_fake.yaml`: `joint_state_broadcaster`, `joint_trajectory_controller`, tolerances, `enforce_command_limits`.
- `launch/fake.launch.py`: robot_state_publisher + ros2_control_node (`mock_components`) + spawners (+ RViz).
- `scripts/check_control.py`: controllers active, valid goal reached, out-of-limit goal not SUCCESSFUL.
- OPTIONAL gripper: `ros2 launch simple_arm_control fake.launch.py gripper:=true` also spawns `gripper_controller` (`position_controllers/GripperActionController`, `control_msgs/action/GripperCommand`, action `/gripper_controller/gripper_cmd`); `scripts/check_gripper.py` checks it (expect RESULT: PASS). The Gazebo grasp test is `simple_arm_sim/check_grasp.py`. See `docs/GRIPPER_PLACEHOLDER.md`.
- The `ros2_control` block lives in `simple_arm_description/robots/simple_arm.ros2_control.xacro` (joint names must match).

## Status
- TESTED (local PC, Ubuntu 24.04 / Jazzy, fake hardware): colcon build; both controllers active; valid goal SUCCESSFUL and reached (0.0000 rad error); over-limit goal not SUCCESSFUL, joint_1 stops at its 2.967 rad limit; negative test with `enforce_command_limits: false` makes the check FAIL (so the check works).
- UNVERIFIED: hardware (none, by design); Gazebo (Lesson 11); acceleration limits (not set); malformed/NaN/preempt goals.
- Gripper (placeholder, optional): TESTED on local PC, fake hardware: `check_gripper.py` PASS (open/half/closed, mimic finger equal, over-limit goal stalls at the limit, arm still moves). UNVERIFIED: Gazebo, MoveIt gripper group.
