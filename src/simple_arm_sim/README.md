# simple_arm_sim

Gazebo Harmonic world (table, ArUco cube, fixed camera) and `gz_ros2_control` launch for the simple arm (Lesson 11). Details: `docs/03_robot_simulation.md`, lesson text `docs/03_robot_simulation.md`.

```bash
source /opt/ros/jazzy/setup.bash && source ~/work_ros2/simple_arm_ws/install/setup.bash
export ROS_DOMAIN_ID=77                                   # private domain if another ROS system runs on the PC
ros2 launch simple_arm_sim sim.launch.py [headless:=true]  # terminal 1
ros2 run simple_arm_sim check_sim.py                       # terminal 2, expect RESULT: PASS (the simulated arm moves)
```
Optional gripper: `sim.launch.py gripper:=true` adds the placeholder gripper and spawns `gripper_controller`; see `docs/07_gripper.md`.

World numbers live in `config/cell.yaml` only. Controllers: same names as the fake setup (`sim_controllers.yaml` is compared with `simple_arm_control/config/controllers_fake.yaml` by the check).

## Develop: your own world
A world is one SDF file: ground, light, table, objects and camera. The arm is **not** in it; the launch spawns the arm at the origin.

**1. Copy a world** that already has the plugins, table and camera:
```bash
cd ~/work_ros2/simple_arm_ws/src/simple_arm_sim
cp worlds/tictactoe_world.sdf worlds/my_world.sdf
```
**2. Edit `worlds/my_world.sdf`.** Keep `<world name=...>` unique, keep the `<plugin>` lines, table and `overhead_camera`. Delete the `board` and
`piece_*` models you do not want, and add your own before `</world>`:
```xml
<model name="ball">
  <pose>0.40 0.10 0.22 0 0 0</pose>            <!-- table top is z = 0.20, radius 0.02 -->
  <link name="link">
    <inertial><mass>0.02</mass><inertia><ixx>3.2e-6</ixx><iyy>3.2e-6</iyy><izz>3.2e-6</izz></inertia></inertial>
    <collision name="c"><geometry><sphere><radius>0.02</radius></sphere></geometry></collision>
    <visual name="v"><geometry><sphere><radius>0.02</radius></sphere></geometry>
      <material><ambient>0 0.7 0 1</ambient><diffuse>0 0.7 0 1</diffuse></material></visual>
  </link>
</model>
```
**3. Let the launch accept it** (`launch/sim.launch.py`, two edits):
```python
# a) in DeclareLaunchArgument("world", ...):
choices=["table_cube", "tictactoe", "my_world"],
# b) in _setup, directly after the "if game:" block:
    elif LaunchConfiguration("world").perform(context) == "my_world":
        world_path = os.path.join(sim, "worlds", "my_world.sdf")
```
**4. Build (needed for a new file) and start:**
```bash
cd ~/work_ros2/simple_arm_ws && colcon build --symlink-install --packages-select simple_arm_sim && source install/setup.bash
ros2 launch simple_arm_sim sim.launch.py world:=my_world gripper:=true
```
Things to remember:
- **Reach.** With the gripper pointing down, a cube on the table was reachable for x 0.34 to 0.46 with |y| up to 0.24, x 0.50 only near y = 0, not from x 0.54.
- **Camera.** Its TF comes from `config/cell.yaml`, not from your SDF. Move the camera in both or in neither.
- **Planner.** MoveIt does not see Gazebo objects. A task must add them to the planning scene itself (see `simple_arm_mtc`).
- Do not edit `tictactoe_world.sdf` itself: it is generated.

## Tune
| File | Value | Effect |
|---|---|---|
| `config/cell.yaml` | `table`, `cube` (size, xy, yaw, mass), `camera` (xyz, hfov, size, rate) | the Lesson 11 world; applied at the next launch. If you change the cube or table, change `simple_arm_vision/config/vision.yaml` too |
| `config/tictactoe.yaml` | board centre and cell, piece size/mass/friction, supply slots | run `ros2 run simple_arm_sim make_tictactoe_world.py` afterwards |
| `config/sim_controllers.yaml` | controller tolerances | keep equal to `simple_arm_control/config/controllers_fake.yaml` (`check_sim.py` compares them) |

## Status
Some scripts named in the status below were removed later (2026-12-15) and are only in the git history.
- TESTED (local PC, Gazebo Sim 8.15): `check_sim.py` PASS headless and with the window; camera 15 Hz, marker found within 1 px of the pinhole prediction; Gazebo link poses = TF within 0.001 mm; MoveIt `check_moveit.py` 13/13 against Gazebo (3 runs).
- Gripper (placeholder): TESTED in Gazebo, see `docs/07_gripper.md`: `check_grasp.py` PASS (grip, lift 10 cm without slip, release, close on nothing).
- UNVERIFIED: planning/IK/Cartesian/scripting checks against Gazebo, RViz with the sim; yellow floor square not made.

## TicTacToe world (step 1 of the game)

`worlds/tictactoe_world.sdf`: a 3x3 board (6 cm cells), five red-X and five blue-O pieces (3 cm cubes) in their supply
slots, the same table and camera as Lesson 11. It is **generated**: edit `config/tictactoe.yaml`, then
`ros2 run simple_arm_sim make_tictactoe_world.py`.

```bash
ros2 launch simple_arm_sim sim.launch.py world:=tictactoe gripper:=true
```
No arm motion yet: reach of the supply slots and cells is not tested (step 2).
