# simple_arm_sim

Gazebo Harmonic world (table, ArUco cube, fixed camera) and `gz_ros2_control` launch for the simple arm (Lesson 11). Details: `docs/03_robot_simulation.md`, lesson text `docs/03_robot_simulation.md`.

```bash
source /opt/ros/jazzy/setup.bash && source ~/work_ros2/simple_arm_ws/install/setup.bash
export ROS_DOMAIN_ID=77                                   # private domain if another ROS system runs on the PC
ros2 launch simple_arm_sim sim.launch.py [headless:=true]  # terminal 1
ros2 run simple_arm_sim check_sim.py                       # terminal 2, expect RESULT: PASS (the simulated arm moves)
```
Optional gripper: `sim.launch.py gripper:=true` adds the placeholder gripper and spawns `gripper_controller`; `ros2 run simple_arm_sim check_grasp.py` (needs `move_group.launch.py use_sim_time:=true` for IK) closes the fingers on the cube, lifts it, puts it down and opens to release (`docs/07_gripper.md`).

World numbers live in `config/cell.yaml` only. Controllers: same names as the fake setup (`sim_controllers.yaml` is compared with `simple_arm_control/config/controllers_fake.yaml` by the check).

## Status
- TESTED (local PC, Gazebo Sim 8.15): `check_sim.py` PASS headless and with the window; camera 15 Hz, marker found within 1 px of the pinhole prediction; Gazebo link poses = TF within 0.001 mm; MoveIt `check_moveit.py` 13/13 against Gazebo (3 runs).
- Gripper (placeholder): TESTED in Gazebo, see `docs/07_gripper.md`: `check_grasp.py` PASS (grip, lift 10 cm without slip, release, close on nothing).
- UNVERIFIED: planning/IK/Cartesian/scripting checks against Gazebo, RViz with the sim; yellow floor square not made.

## TicTacToe world (step 1 of the game)

`worlds/tictactoe_world.sdf`: a 3x3 board (6 cm cells), five red-X and five blue-O pieces (3 cm cubes) in their supply
slots, the same table and camera as Lesson 11. It is **generated**: edit `config/tictactoe.yaml`, then
`ros2 run simple_arm_sim make_tictactoe_world.py`.

```bash
ros2 launch simple_arm_sim sim.launch.py world:=tictactoe gripper:=true
ros2 run simple_arm_sim check_tictactoe_world.py        # second terminal; expected: RESULT: PASS
```
No arm motion yet: reach of the supply slots and cells is not tested (step 2).
