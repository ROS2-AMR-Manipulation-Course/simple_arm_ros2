# Lesson 1: Project overview and system architecture

**Goal:** know what each part does and how data moves between them.

## 1. The project
A small 6-DOF arm (yellow, black, white; red tool point) built from scratch, then planned and moved with MoveIt 2. Zero pose: every link points straight up; tool height 0.82 m. Simulation only.

## 2. Architecture
```text
Perception    camera -> ArUco detector -> cube pose in base_link          simple_arm_vision
Scripts       Python: moveit_py, MoveIt services and actions             simple_arm_moveit_config/scripts
Planning      MoveIt 2 move_group: OMPL + Pilz, KDL, planning scene      simple_arm_moveit_config
Control       ros2_control: joint_state_broadcaster,                     simple_arm_control
              joint_trajectory_controller, gripper_controller (optional)
Plant         mock_components (fake)  or  Gazebo Harmonic                simple_arm_control / simple_arm_sim
Model         TF: world -> base_link -> link_1 ... link_6 -> tool_tcp    simple_arm_description
```
**The key rule:** controller names and actions are identical on fake hardware and in Gazebo, so MoveIt does not change.

## 3. Packages (build in this order)
| Package | Type | Role | Lesson |
|---|---|---|---|
| `simple_arm_description` | ament_cmake | Xacro + `joint.yaml` / `link.yaml`: the robot model | 2, 4 |
| `simple_arm_control` | ament_cmake | controller YAML, fake-hardware launch | 6 |
| `simple_arm_moveit_config` | ament_cmake | SRDF, kinematics, limits, planners, scripts, checks | 2, 4, 5 |
| `simple_arm_sim` | ament_cmake | Gazebo world with table, cube, camera | 3 |
| `simple_arm_vision` | ament_python | ArUco detection, pick and place | 3, 7 |
| `simple_arm_bringup` | ament_cmake | one launch file per exercise | all |
| `simple_arm_mtc` | ament_cmake (C++) | pick and place with MoveIt Task Constructor | 8 |
| `simple_arm_tictactoe` | ament_cmake (Python scripts) | TicTacToe game: board vision, game logic, moves | 9 |

## 4. Data flow of one motion
```text
script or RViz --/move_action--> move_group: IK -> path -> collision check -> time parameterisation
   --FollowJointTrajectory--> joint_trajectory_controller --position command--> plant
   plant --state--> joint_state_broadcaster --/joint_states--> robot_state_publisher --/tf--> everyone
```

## 5. Single sources of truth
| What | File |
|---|---|
| dimensions, limits, masses | `simple_arm_description/robots/simple_arm/joint.yaml`, `link.yaml` |
| world (table, cube, camera) | `simple_arm_sim/config/cell.yaml` |
| detector settings | `simple_arm_vision/config/vision.yaml` |

## 6. Build and run
```bash
cd ~/work_ros2/simple_arm_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install && source install/setup.bash
ros2 launch simple_arm_bringup lesson05_moveit.launch.py     # fake hardware + MoveIt + RViz
```
A bringup launch refuses to start if its nodes already run in the same ROS domain (add `force:=true` to skip). The simulation launches start MoveIt and the detector after fixed delays (30 s, 44 s) measured on one PC. `ros2 run simple_arm_bringup check_bringup.py` tests every launch file (TESTED). `--symlink-install` does not link files added after the last build: rebuild after adding one.

**Done when:** you can draw the data flow from a goal pose to a moving joint and name the package at each step.
