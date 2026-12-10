# simple_arm_control  (Lesson 4) — PLANNED, not created yet

**Role:** ros2_control setup for the arm: controller YAML and a fake-hardware launch.
**Type:** ament_cmake. **Look at:** `irb1200_control` (`config/controllers_fake.yaml`), `docs/ROS2_CONTROL.md` in irb1200_ws. **Depends on:** `simple_arm_description`.

## Plan
- `mock_components` as the plant (fake hardware): the arm "moves" with no simulator.
- Controllers: `joint_state_broadcaster` and `joint_trajectory_controller` (both packages are installed: `ros2_controllers`).
- The `ros2_control` block for joints `joint_1`..`joint_6` is added to the description (macro) so fake and Gazebo use the same joint names.
- Tolerances set so a goal that cannot be reached is not reported as success.
- Rule: controller names and the `FollowJointTrajectory` action stay the same in fake and Gazebo, so MoveIt never changes.

## Done when (Lesson 4)
Controllers active; goal reached; out-of-limit goal not reported as success. Find out with:
```bash
ros2 control list_controllers
ros2 action list | grep -i follow
```
Exact file names, parameters and topics are decided when the package is written. Nothing here is verified.
