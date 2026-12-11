# simple_arm_sim  (Lesson 11) — TESTED (local PC, Gazebo Harmonic)

**Role:** Gazebo Harmonic world with a table, an ArUco cube and a fixed camera; the arm runs through `gz_ros2_control`.
**Type:** ament_cmake. **Reference:** `irb1200_sim` (structure only). **Depends on:** `simple_arm_description` (`mode:=sim`), `simple_arm_control` (YAML must agree). Lesson text: [GAZEBO_AND_CAMERA.md](GAZEBO_AND_CAMERA.md).

## Contents
```text
config/cell.yaml            world numbers: table, cube, marker, camera, window view (single source)
config/sim_controllers.yaml same names/joints/tolerances as simple_arm_control/config/controllers_fake.yaml
worlds/table_cube.sdf.xacro world, expanded from cell.yaml at launch
textures/marker_0.png       ArUco 4x4 id 0 with white margin (made by scripts/make_marker.py)
launch/sim.launch.py        Gazebo + robot_state_publisher + spawn + bridges + camera TF + controllers
scripts/check_sim.py        Lesson 11 check
scripts/check_grasp.py      optional gripper grasp check in Gazebo (sim.launch.py gripper:=true + move_group for IK)
```
## Run
`ros2 launch simple_arm_sim sim.launch.py [headless:=true] [gz_partition:=simple_arm_sim]`, then `ros2 run simple_arm_sim check_sim.py`.
## Topics (bridged)
`/clock`, `/camera/image_raw` (`sensor_msgs/Image`, rgb8, 640x480, 15 Hz), `/camera/camera_info`; the controllers publish `/joint_states` and serve `/joint_trajectory_controller/follow_joint_trajectory` as in the fake setup. TF: `world -> camera_link -> camera_optical_frame` (static) plus the arm from `robot_state_publisher`.
## Not done
Yellow floor square (design image). Vision node: Lesson 12 (`simple_arm_vision`).
