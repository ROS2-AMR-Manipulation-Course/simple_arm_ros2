# simple_arm_sim  (Lesson 11) — PLANNED, not created yet

**Role:** Gazebo Harmonic world with a table, an ArUco cube and a camera; the arm runs through `gz_ros2_control`.
**Type:** ament_cmake. **Look at:** `irb1200_sim`, `docs/GAZEBO_SIM.md`, `docs/WORKCELL.md`. **Depends on:** description, control.

## Plan
- Same controller names and `FollowJointTrajectory` action as the fake setup.
- World: table, ArUco cube, camera. The yellow floor square from the design image belongs here (workcell marking).
- Camera publishes an image and `camera_info` (bridged to ROS 2).
- Gazebo Sim 8.15 (Harmonic) and `gz_ros2_control` are installed on this PC.

## Done when
Arm tracks a trajectory in Gazebo; camera image and `camera_info` topics publish (`ros2 topic list | grep camera`). Nothing here is verified.
