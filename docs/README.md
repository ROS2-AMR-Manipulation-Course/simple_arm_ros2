# simple_arm docs

One page per package, in build order. Rule: build and verify one package before starting the next.

| Step | Package | Page | Lessons | Status |
|---|---|---|---|---|
| 1 | `simple_arm_description` | [SIMPLE_ARM_DESCRIPTION.md](SIMPLE_ARM_DESCRIPTION.md) | 1-3 | exists, Lessons 1-3 TESTED |
| 2 | `simple_arm_control` | [SIMPLE_ARM_CONTROL.md](SIMPLE_ARM_CONTROL.md) | 4 | exists, Lesson 4 TESTED (fake hardware) |
| 3 | `simple_arm_moveit_config` | [SIMPLE_ARM_MOVEIT_CONFIG.md](SIMPLE_ARM_MOVEIT_CONFIG.md) | 5-10 | exists, Lessons 5-10 TESTED (fake hardware) |
| 4 | `simple_arm_sim` | [SIMPLE_ARM_SIM.md](SIMPLE_ARM_SIM.md) | 11 | exists, Lesson 11 TESTED (Gazebo) |
| 5 | `simple_arm_vision` | [SIMPLE_ARM_VISION.md](SIMPLE_ARM_VISION.md) | 12 | exists, Lesson 12 TESTED (Gazebo) |
| 6 | `simple_arm_bringup` | [SIMPLE_ARM_BRINGUP.md](SIMPLE_ARM_BRINGUP.md) | all | exists, TESTED (check_bringup) |

## How the packages fit together
```text
Perception: camera -> ArUco -> cube pose in base_link          simple_arm_vision
Lesson scripts (Python, MoveIt API)                            simple_arm_moveit_config/scripts
MoveIt 2 move_group: OMPL + Pilz, KDL                          simple_arm_moveit_config
ros2_control: joint_state_broadcaster + joint_trajectory_controller   simple_arm_control
Plant: mock_components (fake)  ->  Gazebo Harmonic (optional)  simple_arm_control / simple_arm_sim
TF: base_link -> link_1 ... link_6 -> tool_tcp                 simple_arm_description
```
Rule: controller names and the `FollowJointTrajectory` action stay identical in fake and sim, so MoveIt never changes.

Worksheets: [FK_WORKSHEET.md](FK_WORKSHEET.md) (Lesson 2), [PHYSICAL_PROPERTIES.md](PHYSICAL_PROPERTIES.md) (Lesson 3), [PLANNING_BASICS.md](PLANNING_BASICS.md) (Lesson 6), [IK_AND_SINGULARITIES.md](IK_AND_SINGULARITIES.md) (Lesson 7), [CARTESIAN_MOTION.md](CARTESIAN_MOTION.md) (Lesson 8), [SCRIPTING.md](SCRIPTING.md) (Lesson 9), [CUSTOMIZE.md](CUSTOMIZE.md) (Lesson 10), [GAZEBO_AND_CAMERA.md](GAZEBO_AND_CAMERA.md) (Lesson 11), [VISION_ARUCO.md](VISION_ARUCO.md) (Lesson 12), [PICK_AND_PLACE.md](PICK_AND_PLACE.md) (Lesson 13, optional), [GRIPPER_PLACEHOLDER.md](GRIPPER_PLACEHOLDER.md) (optional two-finger gripper: fake + Gazebo grasp, Lesson 13 preview).

## Conventions
- ROS 2 Jazzy, Gazebo Harmonic, Ubuntu 24.04. Simulation only.
- Dimensions, limits and masses live only in `joint.yaml` and `link.yaml`. Masses, efforts, velocities, accelerations are PLACEHOLDERS.
- TESTED = run on the local PC (state where). UNVERIFIED = written but not run. PLANNED = package does not exist yet.
- Every new terminal: `source /opt/ros/jazzy/setup.bash && source ~/work_ros2/simple_arm_ws/install/setup.bash`.
