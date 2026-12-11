# Lesson 11 — Gazebo with a camera: the same arm, now with physics

**Goal:** run the arm in Gazebo Harmonic through `gz_ros2_control`, in a world with a table, an ArUco cube and a camera, **without changing controller names or MoveIt**.
**Check (done when):** the arm tracks a trajectory in Gazebo; the camera image and `camera_info` topics publish.
```bash
source /opt/ros/jazzy/setup.bash && source ~/work_ros2/simple_arm_ws/install/setup.bash
export ROS_DOMAIN_ID=77          # private domain: needed if another ROS system runs on the PC (same for every terminal)
ros2 launch simple_arm_sim sim.launch.py                 # terminal 1: Gazebo window (add headless:=true for no window)
ros2 run simple_arm_sim check_sim.py                      # terminal 2: the check (the simulated arm MOVES), expect RESULT: PASS
```
TESTED on the local PC (Gazebo Sim 8.15, ROS 2 Jazzy, GPU rendering): `check_sim.py` RESULT: PASS headless and with the window.

![Gazebo window](images/lesson11_gazebo_window.png)

## 1. What changes from fake to sim (and what must not)
| | fake (Lessons 4-10) | sim (this lesson) |
|---|---|---|
| plant | `mock_components/GenericSystem`: the joint copies the command instantly | `gz_ros2_control/GazeboSimSystem`: Gazebo physics |
| who starts the `controller_manager` | `ros2_control_node` (`simple_arm_control/fake.launch.py`) | the `gz_ros2_control` plugin inside Gazebo, reading `sim_controllers.yaml` |
| clock | wall clock | simulated clock `/clock` (bridged), `use_sim_time: true` |
| URDF | `xacro ... mode:=fake` | `xacro ... mode:=sim controllers_file:=<absolute path>`; `mode:=hardware` or a missing file fails loudly |
| controller names, joints, interfaces, tolerances, action | `joint_state_broadcaster`, `joint_trajectory_controller`, `/joint_trajectory_controller/follow_joint_trajectory` | **identical** (`check_sim.py` compares the two YAML files) |

## 2. The package `simple_arm_sim`
`config/cell.yaml` is the single source for the world (table, cube, marker, camera, window view). `worlds/table_cube.sdf.xacro` is expanded from it at launch; the camera TF and the check read the same file. `launch/sim.launch.py` starts, in one process tree: Gazebo, `robot_state_publisher` (sim URDF), the spawn (`ros_gz_sim create`), the `/clock` and camera bridges, static TF `world -> camera_link -> camera_optical_frame`, then the two controllers one after the other.

| Thing | Value (cell.yaml) |
|---|---|
| table | 0.40 x 0.60 x 0.20 m, centre (0.45, 0); top at z = 0.20 |
| cube | 5 cm, at (0.46, -0.10), lying on the table; marker ArUco `DICT_4X4_50` id 0, black square 37.5 mm (6 of 8 modules) |
| camera | fixed above the table at (0.40, 0, 0.80), looking straight down, 640x480, 60 deg, 15 Hz; not mounted on the arm |
| arm | bolted to `world` at the origin by the massless `world` root link of Lesson 3 |
Masses and friction are PLACEHOLDERS.

**Camera axes (checked):** looking down, image up is world **+x**, image right is world **-y**. The cube was put off-centre on purpose: a flipped axis would miss the predicted pixel by about 200 px.

![camera image](images/lesson11_camera_image.png)

## 3. The check, section by section
1. controllers active; sim and fake YAML agree on joints, interfaces, tolerances.
2. `/clock` runs at real-time factor 1.00.
3. a 4 s move succeeds; the joint lags its reference by about **0.09 s** (see section 4); it settles on the target.
4. **ground truth:** Gazebo's own link poses (`gz topic -e -t /world/table_world/dynamic_pose/info`) equal the poses from `/joint_states` + TF within 0.001 mm for all 6 links, so the plant is really the arm we described. The cube rests on the table (z = 0.2250 m).
5. no drift in 3 s at rest; a move at 1.5 rad/s succeeds and one at 3 rad/s (limit 2.0) is **not** reported as success (`PATH_TOLERANCE_VIOLATED`, -4).
6. camera: 15.1 Hz, 640x480 `rgb8`, frame `camera_optical_frame`, simulated-time stamps, a real picture, `camera_info` K = pinhole from the field of view (fx 554.4).
7. the ArUco marker is decoded and found within 1 px of where the pinhole model puts it (width 36.5 px against 37.8 px predicted). This is only a sanity check of world and camera TF; the detector node is Lesson 12.
Negative test: with the wrong Gazebo partition section 4 FAILS (8 problems, exit 1) instead of passing silently.

## 4. What the simulation does that fake hardware did not
The simulated joint follows its command like a first-order lag. Measured: the lag is the same time for every joint, **0.09 s**, so the tracking error is *joint speed x 0.09 s*: 0.0136 rad at 0.15 rad/s. Consequences, all measured:
- at the 2.0 rad/s limit the error is 0.18 rad, just under the controller's 0.2 rad path tolerance (success); at 2.5 rad/s it reaches 0.209 rad and the goal is **aborted**. Fast trajectories can fail in sim although they work on fake hardware. (Speed limits and tolerances are PLACEHOLDERS.)
- "goal reached" means within the goal tolerance 0.01 rad, not exactly there: right after success the tool was up to 7.7 mm from the target; 0.04 mm after 0.5 s, 0 after 1 s. Anything that compares positions after a move must wait for the arm to settle.
- That broke the Lesson 5 check, written for fake hardware ("MoveIt FK == TF", 2.4-3.3 mm). My first fix, `time.sleep(0.5)`, did nothing because a sleep does not spin the node, so the TF buffer stayed stale. The check now spins while it waits.

## 5. MoveIt on the simulated arm
```bash
ros2 launch simple_arm_moveit_config move_group.launch.py rviz:=false use_sim_time:=true   # with sim.launch.py running
ros2 run simple_arm_moveit_config check_moveit.py
```
TESTED: `check_moveit.py` ALL PASSED (13/13) three times against Gazebo, including execute to `ready` and back, FK = TF within 0.04-0.06 mm (fake: 0.058 mm). MoveIt needed no change. UNVERIFIED: the planning, IK, Cartesian and scripting checks against Gazebo, RViz with the sim, and `moveit_py` (`script.launch.py` does not set `use_sim_time`).

## 6. Running next to another Gazebo / ROS system (it happened here)
Another project was running on the same PC. Two shared channels exist: the ROS domain and the Gazebo transport partition. `ROS_DOMAIN_ID=77` isolates ROS; `sim.launch.py` sets `GZ_PARTITION=simple_arm_sim` (argument `gz_partition`) for Gazebo, and `check_sim.py --partition` must match. Stop only your own processes (by process group); find your Gazebo window by the process ancestry, not by its title.

## 7. Troubleshooting
| Symptom | Seen / cause | Fix |
|---|---|---|
| `ros2 topic hz /camera/image_raw` prints nothing | seen; cause not investigated. A subscriber with sensor-data QoS receives 15 Hz | use `qos_profile_sensor_data` in scripts |
| SDF warning `gz_frame_id ... not defined in SDF` | seen; harmless, the frame id is honoured | ignore |
| `libEGL warning: egl: failed to create dri2 screen` | seen in headless mode; the camera still renders | ignore |
| `ros2 run ... No executable found` | seen: script not executable | `chmod +x`, rebuild |
| goal aborted `path tolerance violation` | speed x 0.09 s > 0.2 rad | slow down (MoveIt scaling) or raise the tolerance |
| default Gazebo view does not show the arm | seen | launch moves the window camera (`gui_view` in cell.yaml) |

## 8. UNVERIFIED / not done
The yellow floor square from the design image is NOT in the world. Effort limits and joint damping/friction were not varied (the position interface held the arm with no drift; I did not test what the effort PLACEHOLDERS do). pick_ik in sim. Gazebo with a table placed elsewhere or a moved camera. Real-time factor was 1.00 on this GPU machine only.

## Exercises
1. Move the cube with `cell.yaml` (`xy`, `yaw`) and relaunch. Predict the marker pixel with the pinhole formula first; run `check_sim.py`.
2. Find the speed where a move in Gazebo starts to abort (theory: 0.2 rad / 0.09 s = 2.2 rad/s). Then raise `trajectory:` to 0.3 in `sim_controllers.yaml`: which file must also change so the fake setup keeps the same tolerances?
3. Add a second camera on the arm's `link_6` (a sensor in the URDF `<gazebo>` block).
4. Why does the check read link poses with `gz topic` instead of trusting TF?
