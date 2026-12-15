# simple_arm_ros2

*A simple 6-DOF robot arm you can read in one afternoon: describe it, move it, make it see, and play TicTacToe against it. ROS 2 Jazzy, Gazebo Harmonic, ros2_control, MoveIt 2, MoveIt Task Constructor and ArUco vision. Simulation only.*

**[Demos](#demo-videos) | [Requirements](#requirements) | [Packages](#packages) | [Build](#build) | [Quick start](#quick-start) | [Workflow](#workflow) | [Troubleshooting](#troubleshooting)**

![ROS 2](https://img.shields.io/badge/ROS%202-Jazzy-blue)
![Gazebo](https://img.shields.io/badge/Gazebo-Harmonic-orange)
![MoveIt](https://img.shields.io/badge/MoveIt%202-MTC-green)
![License](https://img.shields.io/badge/License-Apache%202.0-blue)

<p align="center">
  <img src="docs/images/tictactoe_world.png" alt="The simple arm and the TicTacToe board in Gazebo" width="80%">
</p>

---

**A small yellow, black and white arm that you can read in one afternoon.** Every size, limit and mass lives in two YAML files. The same MoveIt setup drives fake hardware and Gazebo. On top of it sit a camera, a cube pick-and-place and a TicTacToe game against the arm. Masses, efforts, accelerations and friction are **teaching placeholders**, not hardware data.

> [!WARNING]
> Simulation only. Nothing here has run on a real robot and the project has no hardware driver.

## It does things

| ![Pick-and-place world with the camera view](docs/images/pick_place_world.png) | ![TicTacToe world](docs/images/tictactoe_world.png) |
|:---:|:---:|
| **Table, ArUco cube and the camera's view of it** | **TicTacToe board with 5 X and 5 O pieces** |
| ![Camera image of the table](docs/images/lesson11_camera_image.png) | ![What the board reader sees](docs/images/tictactoe_camera.png) |
| **Fixed overhead camera (640x480)** | **Board reading by colour** |

### Demo videos

Click a preview to open the full recording (1920x1080, Gazebo and RViz on one PC). The previews are sped up.

**1. Robot model in RViz**: move the joints with the sliders (preview 2x, [video, 29 s](docs/videos/robot_display_rviz.mp4))

[![Robot model in RViz](docs/images/gifs/robot_display_rviz.gif)](docs/videos/robot_display_rviz.mp4)

**2. MoveIt 2 motion planning**: goal set in RViz, Plan & Execute (preview 3x, [video, 49 s](docs/videos/motion_planning.mp4))

[![MoveIt 2 motion planning](docs/images/gifs/motion_planning.gif)](docs/videos/motion_planning.mp4)

**3. Cube pick and place from the camera**: ArUco pose in `base_link`, scripted pick (preview 3x, [video, 43 s](docs/videos/pick_place_cube.mp4))

[![Cube pick and place](docs/images/gifs/pick_place_cube.gif)](docs/videos/pick_place_cube.mp4)

**4. Pick and place as a MoveIt Task Constructor task**: the "Motion Planning Tasks" panel shows every stage (preview 2x, [video, 19 s](docs/videos/pick_place_mtc.mp4))

[![MTC pick and place](docs/images/gifs/pick_place_mtc.gif)](docs/videos/pick_place_mtc.mp4)

**5. Play TicTacToe against the arm**: you are blue O, the robot is red X, the camera checks every move (preview 6x, [video, 116 s](docs/videos/robot_play_TicTacToe.mp4))

[![TicTacToe against the arm](docs/images/gifs/robot_play_TicTacToe.gif)](docs/videos/robot_play_TicTacToe.mp4)

## Contents

- [It does things](#it-does-things)
- [Requirements](#requirements)
- [Packages](#packages)
- [Build](#build)
- [Quick start](#quick-start)
- [Workflow](#workflow)
- [Robot summary](#robot-summary)
- [Repository layout](#repository-layout)
- [Status](#status)
- [Troubleshooting](#troubleshooting)
- [Documentation](#documentation)
- [License](#license)

## Requirements

- Ubuntu 24.04
- ROS 2 Jazzy
- Gazebo Harmonic
- MoveIt 2 and MoveIt Task Constructor, ros2_control, `gz_ros2_control`, `xacro` (see [Build](#build))
- For the TicTacToe window: `gnome-terminal` (otherwise the launch prints the command to run)

This workspace has been built and tested on one computer only.

## Packages

| Package | Purpose |
|---|---|
| `simple_arm_description` | Xacro model from `joint.yaml` and `link.yaml`, optional placeholder gripper, RViz display |
| `simple_arm_control` | Controller YAML and the fake-hardware launch (`mock_components`) |
| `simple_arm_moveit_config` | MoveIt 2: SRDF, OMPL and Pilz, KDL or pick_ik, RViz layouts, lesson scripts and checks |
| `simple_arm_sim` | Gazebo worlds (table and cube, TicTacToe), camera, `gz_ros2_control` launch |
| `simple_arm_vision` | ArUco detector: camera image to cube pose in `base_link` and in the planning scene |
| `simple_arm_mtc` | Pick and place as one MoveIt Task Constructor task |
| `simple_arm_tictactoe` | Board reading, game logic and the game loop |
| `simple_arm_bringup` | One launch file per lesson; no robot logic |

Details and how to extend each one: the `README.md` in every package and [docs/11_develop.md](docs/11_develop.md).

## Build

**1. Get the code.** The repository is the workspace itself (`src/`, `docs/`, `README.md`), and the commands and docs assume the path `~/work_ros2/simple_arm_ws`:
```bash
mkdir -p ~/work_ros2
cd ~/work_ros2
git clone https://github.com/ROS2-AMR-Manipulation-Course/simple_arm_ros2.git simple_arm_ws
```
UNVERIFIED: the clone has not been tried, the repository is not published yet.

**2. Install dependencies.** These commands have **not** been tried on a fresh computer (UNVERIFIED); check the list `rosdep` proposes:
```bash
cd ~/work_ros2/simple_arm_ws
source /opt/ros/jazzy/setup.bash
rosdep update
rosdep install --from-paths src --ignore-src -r
```
**3. Build** (a shell with only ROS Jazzy sourced):
```bash
colcon build
source install/setup.bash
```

## Quick start

In **each** new terminal:
```bash
source /opt/ros/jazzy/setup.bash && source ~/work_ros2/simple_arm_ws/install/setup.bash
export ROS_DOMAIN_ID=77      # optional: a private domain if another ROS system runs on the PC
```
Then play against the arm (Gazebo + MoveIt + camera + game window):
```bash
ros2 launch simple_arm_bringup lesson14_tictactoe.launch.py level:=easy
```
After about 50 s a second window opens. Type a cell number 1 to 9 and press Enter. Ctrl+C in the launch terminal stops everything.

## Workflow

One launch file per lesson: `ros2 launch simple_arm_bringup <name>.launch.py`. List the arguments with `--show-args`.

| Step | Launch file | Then run | Expected |
|---|---|---|---|
| View the model | `lesson01_view` | move the sliders | arm follows |
| Forward kinematics | `lesson02_fk` | (runs by itself) | `RESULT: PASS (all poses within 1 mm)` |
| Controllers | `lesson04_control` | `ros2 run simple_arm_control check_control.py` | `RESULT: PASS` |
| MoveIt | `lesson05_moveit` | Plan & Execute in RViz, or `check_moveit.py` | arm moves, checks PASS |
| Script | `lesson09_script` | (runs by itself) | `RESULT: PASS` |
| Gazebo and camera | `lesson11_sim moveit:=true` | `ros2 run simple_arm_sim check_sim.py` | `RESULT: PASS` |
| ArUco vision | `lesson12_vision` | `ros2 run simple_arm_vision check_vision` | `RESULT: PASS` |
| Pick the cube | `lesson13_pick run_pick:=true` | (runs by itself, then stops) | `RESULT: PASS (stage done)` |
| MTC task | `lesson15_mtc run_task:=true` | (runs by itself, then stops) | `RESULT: PASS` |
| TicTacToe | `lesson14_tictactoe` | type your cell | the robot answers |

### Browse the MTC task in RViz
```bash
# terminal 1
ros2 launch simple_arm_mtc stack.launch.py rviz:=true
# terminal 2, after the stack is up (about 50 s with Gazebo; add sim:=false to terminal 1 for fake hardware)
ros2 launch simple_arm_mtc pick_place.launch.py execute:=true use_sim_time:=true use_vision:=true keep_alive:=true
```
The "Motion Planning Tasks" panel on the right lists the stages. More: [docs/08_task_constructor.md](docs/08_task_constructor.md).

### Check your work
Each lesson page names its check: `check_model.py`, `fk_check.launch.py`, `check_control.py`, `check_moveit.py`, `check_planning.py`, `check_ik.py`, `check_cartesian.py`, `check_sim.py`, `check_vision` and `colcon test` for the game.

## Robot summary

| Parameter | Value |
|---|---|
| Joints | 6 revolute: `joint_1` base yaw (z, ±170°), `joint_2` shoulder (y, ±90°), `joint_3` elbow (y, ±120°), `joint_4` wrist roll (z, ±170°), `joint_5` wrist pitch (y, ±120°), `joint_6` flange roll (z, ±180°) |
| Zero pose | every link points up; `tool_tcp` height 0.82 m |
| Planning group | `arm` (`base_link` to `tool_tcp`); `gripper` with `gripper:=true` |
| TF chain | `world` → `base_link` → `link_1` … `link_6` → `tool_tcp` |
| Design values | only in `simple_arm_description/robots/simple_arm/joint.yaml` and `link.yaml` |

Masses, efforts and accelerations are **PLACEHOLDERS**.

## Repository layout
```text
simple_arm_ws/
├── src/
│   └── simple_arm_*/         # the eight packages (see Packages)
├── docs/
│   ├── images/               # screenshots and GIF previews (images/gifs)
│   ├── videos/               # demo recordings
│   └── 01_... 11_*.md        # lesson pages
├── CLAUDE.md                 # project rules and status log
└── README.md
```

## Status

Working in simulation (TESTED on one PC, Gazebo and fake hardware): robot description, ros2_control, MoveIt 2 (OMPL, Pilz, KDL and pick_ik), Gazebo and camera, ArUco cube pose, scripted and MTC pick and place, TicTacToe game. Test results and limits for each part are in the Status list of [CLAUDE.md](CLAUDE.md) and in the package READMEs.

Not done:
- [ ] Waiting for each part to be ready instead of fixed start delays in the launch files
- [ ] Renaming the launch files to the lesson numbers of `docs/`
- [ ] A real gripper, a real camera and calibration
- [ ] Any real-robot work

## Troubleshooting

| Problem | Fix |
|---|---|
| A launch refuses to start ("already running") | Another one runs in the same ROS domain: stop it, or use another `ROS_DOMAIN_ID` |
| Another ROS or Gazebo project on the PC interferes | Use a private `ROS_DOMAIN_ID` in every terminal |
| Gazebo is ready late and MoveIt or vision fail | Start delays are fixed (30, 44, 52 s): raise them in `simple_arm_bringup/launch/bringup_common.py` on a slow PC |
| TicTacToe window does not open | It needs `gnome-terminal`; otherwise run the command the launch prints |
| `ros2 launch` shows `process has died ... -15` at the end | Normal: the launch stops its own programs |
| MoveIt prints `ValidateSolution` errors while MTC plans | Rejected candidates; only a final `RESULT` line matters |

## Documentation

- [Lesson index](docs/README.md)
- [1. Overview and architecture](docs/01_overview_architecture.md)
- [2. Robot description](docs/02_robot_description.md)
- [3. Robot simulation](docs/03_robot_simulation.md)
- [4. Kinematics](docs/04_kinematics.md)
- [5. Planning and collision](docs/05_planning_collision.md)
- [6. Controllers and trajectories](docs/06_controllers_trajectories.md)
- [7. Gripper](docs/07_gripper.md)
- [8. MoveIt Task Constructor](docs/08_task_constructor.md)
- [9. TicTacToe](docs/09_tictactoe.md)
- [10. Vision](docs/10_vision.md)
- [11. Build your own world, task and settings](docs/11_develop.md)

## License

This project is licensed under the [Apache License 2.0](LICENSE). All eight packages declare `Apache-2.0` in their `package.xml`.
