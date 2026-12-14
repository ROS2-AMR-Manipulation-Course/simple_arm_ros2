# simple_arm_bringup

One launch file per lesson (simulation only). No robot logic lives here: every file starts packages that already exist. Details: `docs/01_overview_architecture.md`.

```bash
source /opt/ros/jazzy/setup.bash && source ~/work_ros2/simple_arm_ws/install/setup.bash
export ROS_DOMAIN_ID=77          # the same in every terminal; use a private number if another ROS system runs on the PC
ros2 launch simple_arm_bringup lesson05_moveit.launch.py          # example: fake hardware + MoveIt + RViz
ros2 run simple_arm_bringup check_bringup.py                      # starts every launch file and checks it (about 8 minutes)
```
| Lesson | Launch file | Arguments (default) | Then run |
|---|---|---|---|
| 1 | `lesson01_view` | gui (true), rviz (true), gripper (false) | sliders in the GUI |
| 2 | `lesson02_fk` | rviz (false) | prints RESULT and ends |
| 3, 4 | `lesson04_control` | rviz (true), gripper (false) | `ros2 run simple_arm_control check_control.py` |
| 5-8, 10 | `lesson05_moveit` | rviz (true), kinematics (kdl) | `check_moveit.py`, `check_planning.py`, `check_ik.py`, `check_cartesian.py` |
| 9 | `lesson09_script` | cycles (3), rviz (false) | the script runs by itself; Ctrl+C after RESULT |
| 11 | `lesson11_sim` | headless (false), gripper (false), moveit (false), rviz (false) | `ros2 run simple_arm_sim check_sim.py` |
| 12 | `lesson12_vision` | headless (false), rviz (false) | `ros2 run simple_arm_vision check_vision` |
| 13 | `lesson13_pick` | headless (false), rviz (false), run_pick (false) | `run_pick:=true` runs one pick and place, then stops everything |
Every file also has `force` (false): see the guard in `docs/01_overview_architecture.md`.

## Status
See `CLAUDE.md` (Status, bringup entry) for what was tested and what was not.
