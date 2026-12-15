# simple_arm_bringup

One launch file per lesson (simulation only). No robot logic lives here: every file starts packages that already exist. Details: `docs/01_overview_architecture.md`.

```bash
source /opt/ros/jazzy/setup.bash && source ~/work_ros2/simple_arm_ws/install/setup.bash
export ROS_DOMAIN_ID=77          # the same in every terminal; use a private number if another ROS system runs on the PC
ros2 launch simple_arm_bringup lesson05_moveit.launch.py          # example: fake hardware + MoveIt + RViz
```
| Lesson | Launch file | Arguments (default) | Then run |
|---|---|---|---|
| 1 | `lesson01_view` | gui (true), rviz (true), gripper (false) | sliders in the GUI |
| 2 | `lesson02_fk` | rviz (false) | prints RESULT and ends |
| 3, 4 | `lesson04_control` | rviz (true), gripper (false) | `ros2 run simple_arm_control check_control.py` |
| 5-8, 10 | `lesson05_moveit` | rviz (true), kinematics (kdl or pick_ik), gripper (false) | `check_moveit.py`, `check_planning.py`, `check_ik.py`, `check_cartesian.py` |
| 9 | `lesson09_script` | cycles (3), rviz (false) | the script runs by itself; Ctrl+C after RESULT |
| 11 | `lesson11_sim` | headless (false), gripper (false), world (table_cube or tictactoe), moveit (false), rviz (false) | `ros2 run simple_arm_sim check_sim.py` |
| 12 | `lesson12_vision` | headless (false), rviz (false) | `ros2 run simple_arm_vision check_vision` |
| 13 | `lesson13_pick` | headless (false), rviz (false), run_pick (false) | `run_pick:=true` runs one pick and place, then stops everything |
| MTC (docs 8) | `lesson15_mtc` | sim (true), headless (false), rviz (false), run_task (false) | `run_task:=true` plans and runs the task once, then stops everything |
| TicTacToe | `lesson14_tictactoe` | headless (false), play (true), level (hard), first (you) | type your cell in the game window |
Every file also has `force` (false): see the guard in `docs/01_overview_architecture.md`.

## Play TicTacToe
```bash
ros2 launch simple_arm_bringup lesson14_tictactoe.launch.py level:=easy
```
After about 50 s a second terminal window opens with the game (needs `gnome-terminal`; otherwise the launch prints the command
to run). You are blue O, the robot is red X. Ctrl+C in the **launch** terminal stops the simulation. If a slow PC is not ready
when the window opens, the game says so: run the `play.py` command again after a moment.

## Develop: your own launch
Copy the launch closest to what you need, for example `launch/lesson05_moveit.launch.py`, to `launch/my_app.launch.py`.
- `include(package, file, {args})` starts another launch with its own arguments.
- `guard([node names])` refuses to start twice in the same ROS domain.
- `sim_stack(headless, gripper, rviz, vision)` starts Gazebo, then MoveIt after `T_MOVE_GROUP`, then vision after `T_VISION`.

The delays are in `launch/bringup_common.py`: raise them on a slow PC. Rebuild after adding a file.

## Status
See `CLAUDE.md` (Status, bringup entry) for what was tested and what was not.
