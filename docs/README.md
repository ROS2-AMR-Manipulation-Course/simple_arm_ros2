# simple_arm: teaching a 6-DOF arm with ROS 2 Jazzy, Gazebo Harmonic and MoveIt 2

| # | Lesson | You learn | Start with |
|---|---|---|---|
| 1 | [Project overview and system architecture](01_overview_architecture.md) | packages, data flow, how to run | - |
| 2 | [Robot description and configuration](02_robot_description.md) | URDF, Xacro, TF, TCP, SRDF, planning groups, collision matrix | `lesson01_view` |
| 3 | [Robot simulation](03_robot_simulation.md) | Gazebo, camera, ArUco | `lesson11_sim` |
| 4 | [Robot kinematics](04_kinematics.md) | poses, FK, IK, solvers, workspace, redundancy, singularities | `lesson02_fk`, `lesson05_moveit` |
| 5 | [Planning scene, collision and motion planning](05_planning_collision.md) | joint and Cartesian planning, OMPL, Pilz, timing, execution checks | `lesson05_moveit` |
| 6 | [Controllers and trajectories](06_controllers_trajectories.md) | ros2_control, JointTrajectoryController, tolerances, cancel | `lesson04_control` |
| 7 | [Gripper manipulation](07_gripper.md) | end effector, grasp geometry, control, verification, pick and place | `lesson13_pick` |
| 8 | [MoveIt Task Constructor](08_task_constructor.md) | stages, containers, solvers, pick and place, failure analysis | `simple_arm_mtc` `stack.launch.py` |
| 9 | [Play TicTacToe against the arm](09_tictactoe.md) | vision, decisions, manipulation and checking in one program | `lesson14_tictactoe` |
| 10 | [Vision with one overhead camera](10_vision.md) | camera model, ArUco pose, reading a board by colour | `lesson12_vision` |
| 11 | [Build your own world, task and settings](11_develop.md) | developing on the project, tuning | - |

Launch names are files in `simple_arm_bringup` (`ros2 launch simple_arm_bringup <name>.launch.py`). They keep their older lesson numbers.

## Conventions
- Simulation only. Every new terminal: `source /opt/ros/jazzy/setup.bash && source ~/work_ros2/simple_arm_ws/install/setup.bash`
- If another ROS system runs on the PC, use a private domain in every terminal: `export ROS_DOMAIN_ID=77`
- Masses, efforts, velocities, accelerations and friction are **TEACHING PLACEHOLDERS**, not hardware data.
- **TESTED** = run on the author's PC (Ubuntu 24.04, simulation). **UNVERIFIED** = written but not run.

## Check your work
Each lesson page names its check: `check_model.py`, `fk_check.launch.py`, `check_control.py`, `check_moveit.py`,
`check_planning.py`, `check_ik.py`, `check_cartesian.py`, `check_sim.py`, `check_vision` and `colcon test` for TicTacToe.
