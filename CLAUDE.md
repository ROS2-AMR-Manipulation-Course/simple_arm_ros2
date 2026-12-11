# Project: Simple 6-DOF Robot Arm with MoveIt 2 (teaching project)

## Overview
Design, build and customize a simple 6-DOF robot arm from scratch, then make it plan and move with MoveIt 2.
The goal is to teach the fundamentals in order: frames and joints, forward kinematics (FK), controllers,
motion planning, inverse kinematics (IK), Cartesian motion, scripting, and customizing the design.
The arm uses the company colors: yellow, black, white (tool point marker in red).

- Environment: Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, MoveIt 2, ros2_control.
- Mode: simulation only (fake hardware first, Gazebo later). No real robot.
- Workspace: `~/work_ros2/simple_arm_ws` (packages in `src/`, prefix `simple_arm_`).
- Audience: students learning ROS 2 manipulation fundamentals.

## Arm design (starting values, editable in `robots/simple_arm/joint.yaml` and `link.yaml`)
Zero pose: every link points straight up (+z). Right-hand rule for positive rotation.

| Joint | Axis | Motion | Limit |
|---|---|---|---|
| joint_1 | z | base yaw | ±170° |
| joint_2 | y | shoulder pitch | ±90° |
| joint_3 | y | elbow pitch | ±120° |
| joint_4 | z (along link) | wrist roll | ±170° |
| joint_5 | y | wrist pitch | ±120° |
| joint_6 | z (along link) | flange roll | ±180° |

Lengths (m): floor to joint_1 0.10, turret 0.05, upper arm 0.30, forearm 0.25, joint_4 to joint_5 0.05,
joint_5 to joint_6 0.05, joint_6 to tool_tcp 0.02 (flange ring, no gripper). Zero-pose tool_tcp height = 0.82 m.
Masses, efforts, velocities and acceleration limits are TEACHING PLACEHOLDERS, not hardware data.

## Architecture
```text
Perception: camera -> ArUco -> cube pose in base_link          simple_arm_vision
Lesson scripts (Python, MoveIt API)     simple_arm_moveit_config/scripts
MoveIt 2 move_group: OMPL + Pilz, KDL   simple_arm_moveit_config
ros2_control: joint_state_broadcaster + joint_trajectory_controller
Plant: mock_components (fake)  ->  Gazebo Harmonic (optional)
TF: base_link -> link_1 ... link_6 -> tool_tcp
```
Rule: controller names and the `FollowJointTrajectory` action stay identical in fake and sim, so MoveIt never changes.

## Reference projects (read only, never edit, never build inside them)
Both are on this PC next to `simple_arm_ws`. Read them to copy structure and ideas, then write our own simpler version.

| Reference | Path | Use it for |
|---|---|---|
| rb3_manipulation_ros2 | `~/work_ros2/rb3_manipulation_ws/src/` | `rb3_description/robots/` template: `joint.yaml` + `link.yaml` + generic macros (Lessons 1-3); also its MoveIt and hardware layout |
| irb1200-assembly-sim | `~/work_ros2/irb1200_ws/src/` and `docs/` | Full chain on Jazzy + Harmonic: description, control, sim, moveit_config, gripper, vision, MTC, bringup |

| Our package | Look at in irb1200_ws | Also read |
|---|---|---|
| simple_arm_description | `irb1200_description` | `docs/ROBOT_DESCRIPTION.md`, rb3 `robots/` |
| simple_arm_control | `irb1200_control` (`config/controllers_fake.yaml`) | `docs/ROS2_CONTROL.md` |
| simple_arm_moveit_config | `irb1200_moveit_config` (`scripts/moveit_smoke_test.py`, `generate_collision_matrix.py`) | `docs/MOVEIT_CONFIG.md` |
| simple_arm_sim | `irb1200_sim` | `docs/GAZEBO_SIM.md`, `docs/WORKCELL.md` |
| simple_arm_vision | `irb1200_vision` (detector node, `config/vision.yaml`) | `docs/VISION.md` |
| simple_arm_bringup | `irb1200_bringup` | `docs/BRINGUP.md`, `docs/STEP_BY_STEP_PLAN.md` |
| optional gripper / pick-and-place (Lesson 13) | `irb1200_gripper`, `irb1200_mtc` | `docs/GRIPPER.md`, `docs/MTC.md` |

The IRB 1200 is far bigger than our teaching arm. Take the structure, not the size: no assembly cell, no MTC production cycle, no markerless vision.

## Packages (in build order: build and verify one before starting the next)
| Step | Package | Type | Role | Lessons |
|---|---|---|---|---|
| 1 | simple_arm_description | ament_cmake | Xacro macros + `joint.yaml` / `link.yaml` (rb3_description template) | 1-3 |
| 2 | simple_arm_control | ament_cmake | Controller YAML, fake-hardware launch | 4 |
| 3 | simple_arm_moveit_config | ament_cmake | SRDF, kinematics, limits, launch; lesson scripts in `scripts/` | 5-10 |
| 4 | simple_arm_sim | ament_cmake | Gazebo world with table, ArUco cube and camera | 11 |
| 5 | simple_arm_vision | ament_python | Next after sim: ArUco detection, pose in `base_link`, planning-scene objects. Needs the sim camera topics running | 12 |
| 6 | simple_arm_bringup | ament_cmake | One launch per lesson, grows as the lessons are finished | all |

## Work plan (one lesson at a time; do not start the next until the check passes)
| # | Lesson | Build | Check (done when) |
|---|---|---|---|
| 0 | Environment | ROS 2 Jazzy, MoveIt, ros2_control, workspace, git | `printenv ROS_DISTRO` = jazzy; talker/listener works |
| 1 | Describe the robot | Xacro model, view launch, RViz | `check_urdf` passes; zero-pose `tool_tcp` z = 0.8200 via `tf2_echo` |
| 2 | Forward kinematics | FK worksheet, `fk_check.py` | Hand prediction = `tf2_echo` at 5 poses (within 1 mm) |
| 3 | Physical properties | Inertia, collision, limits | Inertia macros explained; model loads cleanly |
| 4 | ros2_control | `mock_components`, joint_trajectory_controller, tolerances | Controllers active; goal reached; out-of-limit goal not reported as success |
| 5 | MoveIt setup | Setup Assistant: group `arm`, `home`, collision matrix | Plan and execute in RViz |
| 6 | Planning basics | Joint/pose goals, OMPL vs Pilz, scaling, obstacle | 5 named poses planned; obstacle changes the plan |
| 7 | IK and singularities | KDL vs other solvers, multiple solutions | Reach target pose; find an unreachable and a singular pose |
| 8 | Cartesian motion | `compute_cartesian_path`, Pilz LIN | Straight line of 20 cm succeeds; path fraction reported |
| 9 | Scripting | `moveit_py` or C++ MoveGroupInterface; scripts live in `simple_arm_moveit_config/scripts/` | Script runs go to A, B, home repeatably |
| 10 | Customize | Change link lengths in `joint.yaml` / `link.yaml` | Re-run collision matrix and all checks |
| 11 | Gazebo + camera | `simple_arm_sim`: `gz_ros2_control`, world with table, ArUco cube and a camera | Arm tracks a trajectory in Gazebo; camera image and `camera_info` topics publish |
| 12 | Vision (ArUco) | `simple_arm_vision`: camera calibration data, ArUco detector, pose transformed to `base_link` with the image timestamp, cube added to the MoveIt planning scene | Detected cube pose within 1 cm of Gazebo ground truth; no pose published when the marker is hidden |
| 13 | Optional: gripper + pick-and-place | Simple gripper, MoveIt Task Constructor or scripted pick using the vision pose | Pick the cube in 8 of 10 runs |

## Working rules for Claude (follow in every session)
1. Work on ONE lesson at a time. Start by reading this file and the current package files. Say which lesson we are on.
2. Never invent package names, topics, parameters or hardware numbers. If unsure, give the command that finds out
   (`ros2 pkg list | grep`, `ros2 interface show`, `ros2 control list_controllers`).
3. Match ROS 2 Jazzy and Gazebo Harmonic. No ROS 1 or Gazebo Classic instructions.
4. Every lesson ends with a check I can run and an expected output. Mark anything not run as UNVERIFIED and anything run as TESTED with where it ran.
5. One source of truth: dimensions, limits and masses live only in `joint.yaml` and `link.yaml` (later also in MoveIt YAML, generated or checked against it).
6. Placeholders (masses, efforts, accelerations) must be labelled PLACEHOLDER in the file.
7. Teach as you go: explain why, then give commands. Keep answers short and step by step.
8. Before finishing a lesson: build with `--packages-select`, run the check, update the package README status, commit with a clear message.
9. Simulation only. Never write or run commands that move real hardware.
10. Each new terminal needs `source /opt/ros/jazzy/setup.bash && source ~/work_ros2/simple_arm_ws/install/setup.bash`.

## Status
- Lesson 0: done (Ubuntu 24.04.5, ROS_DISTRO=jazzy, Gazebo Sim 8.15 Harmonic, MoveIt/ros2_control/xacro installed; talker/listener not run: UNVERIFIED)
- Package change: `simple_arm_demos` removed. `simple_arm_vision` is a separate package placed right after `simple_arm_sim` in the build order (Lesson 12). Lesson scripts go in `simple_arm_moveit_config/scripts/`.
- Lesson 1: package `simple_arm_description` created; look redesigned to match `robot_arm_labeled_final.png` (black joint drums, yellow arm, white flange ring only (gripper removed), red tool_tcp; extra colors are cosmetic child links `<link>_<color>`). TESTED on local PC: colcon build, xacro, check_urdf, display.launch.py without warnings, `tf2_echo base_link tool_tcp` z = 0.820 (tool_tcp offset changed 0.10 -> 0.02, height 0.90 -> 0.82), RViz render of a bent pose. UNVERIFIED: joint sliders, Gazebo look.
- Lesson 2: FK worksheet `docs/FK_WORKSHEET.md` + `simple_arm_description/scripts/fk_check.py` (launch `fk_check.launch.py`). TESTED on local PC: 5 poses, hand formula = TF within 0.000 mm (limit 1 mm). UNVERIFIED: manual `tf2_echo` with the sliders, student's own hand answers.
- Lesson 3: `inertia.xacro` macros, joint dynamics, massless `world` root link + `world_joint`, `check_model.py`, `docs/PHYSICAL_PROPERTIES.md`. TESTED on local PC: check_model PASS (xacro, check_urdf, `gz sdf -k`, inertia, limits, gravity torque with factor 2); Lessons 1-2 re-run PASS. UNVERIFIED: dynamics in a real Gazebo run. TF root is now `world` (base_link unchanged below it).
- Lesson 4: package `simple_arm_control` (controllers_fake.yaml, fake.launch.py, check_control.py) + `<ros2_control>` block in `simple_arm_description` (xacro arg `mode`, default fake). TESTED on local PC (fake hardware): both controllers active; valid goal SUCCESSFUL; over-limit goal not SUCCESSFUL (joint_1 stops at 2.967 rad); negative test with `enforce_command_limits: false` fails the check as intended. UNVERIFIED: Gazebo/hardware, acceleration limits, malformed/NaN goals.
- Lesson 5: package `simple_arm_moveit_config` (SRDF generated by `generate_collision_matrix.py`, group `arm` base_link->tool_tcp, states home/ready, OMPL+Pilz, KDL, `demo.launch.py`, `check_moveit.py`). TESTED on local PC (fake hardware): check_moveit 13/13 (FK, OMPL, Pilz PTP, execute home<->ready, MoveIt FK == TF 0.058 mm, obstacle blocks plan, joint_1 speed = joint.yaml limit); RViz MotionPlanning panel opens. Sampling found `link_2` collision radius too fat (34% false base collisions): fixed to 0.048 in link.yaml; Lessons 2-4 re-run PASS. UNVERIFIED: clicking Plan & Execute in the RViz panel; accel/Cartesian limits are PLACEHOLDERS.
- Lesson 6: 5 named poses (home, ready, left, right, forward) in the SRDF, `moveit_helper.py` + `check_planning.py`, `docs/PLANNING_BASICS.md`. TESTED on local PC (fake hardware): check_planning PASS in 2/2 runs of the final version, 4/4 before the Pilz adapter change (5 named poses planned; pose goal 0.8 mm; Pilz PTP straight line; scaling 0.1 = 4.9x slower than 1.0; obstacle: Pilz rejected, OMPL goes around in 8-10 of 10 plans, all collision-free); Lesson 5 check still PASS. Found: default Pilz config reported SUCCESS for a path through an obstacle (11/33 waypoints colliding): fixed by adding the ValidateSolution response adapter to the Pilz YAML. OMPL is random (path 1.8-9.3 rad vs 1.36 direct). UNVERIFIED: the same steps clicked in RViz.
- Lesson 7: `kinematics:=kdl|pick_ik` launch argument + `kinematics_pick_ik.yaml`, `check_ik.py`, `docs/IK_AND_SINGULARITIES.md`. TESTED on local PC (fake hardware) with both solvers: RESULT PASS. KDL 100/100 and 99/100 random reachable poses (4-5 ms, 0.008 mm), pick_ik 97-98/100 (7-8 ms, error at its 1 mm threshold); 8 distinct solutions for one pose (2 shoulder x 2 elbow x 2 wrist); unreachable: (0.9,0,0.5) beyond reach, and (0.30,0,0.65) reachable pointing forward but not pointing down (wrist-centre rule: 0.07 m behind the tool, within 0.60 m of joint_2); singular poses by Jacobian rank: home 3 lost DOF, forward 2, joint_5=0 1, tool on joint_1 axis 1. Note: named poses `home` and `forward` are singular. Lessons 5-6 re-run PASS. UNVERIFIED: the same in the RViz GUI; LMA solver not installed.
- Lesson 8: `check_cartesian.py`, helper `Arm.cartesian`/`tool_path`/`line_deviation`, `docs/CARTESIAN_MOTION.md`. TESTED on local PC (fake hardware), 2 runs RESULT PASS: 20 cm lines (+x, +y, -z) fraction 1.0, straight within 0.02 mm (service) / 0.008 mm (Pilz LIN, tool speed 0.060 m/s = 0.3 x 0.2); lines leaving the workspace return fraction 0.825 and 0.475 with error_code SUCCESS (LIN fails instead); obstacle: avoid_collisions=true stops at 0.146, false reports 1.0 with 27/33 waypoints colliding; near the joint_1 axis the same line takes 3.4x longer and Pilz LIN fails at scaling 0.2 (works at 0.1; acceleration limits are PLACEHOLDERS). Lessons 5-7 re-run PASS. UNVERIFIED: RViz GUI; revolute_jump_threshold never triggered in my tests; executing the Cartesian trajectory on the controller.
- Lesson 9: `moveit_py` script `go_a_b_home.py`, `script.launch.py`, `check_scripting.py`, `docs/SCRIPTING.md`. TESTED on local PC (fake hardware): check RESULT PASS in 3 runs (3 cycles each; tool within 0.000 mm of A/B and between visits, measured from /joint_states + FK outside the script; unreachable B makes the script exit 1 with RESULT: FAIL); 15/15 standalone runs PASS. Found and fixed: pose goals to Pilz PTP failed with NO_IK_SOLUTION from singular `home` in 3 of 18 runs; now IK is solved once with a fixed seed and joint goals are used. moveit_py segfaults at normal exit on this PC (exit -11), worked around with os._exit. UNVERIFIED: C++ MoveGroupInterface, Gazebo, RViz view; cause of the exit segfault not found. Lessons 5-8 re-run PASS.
- Lesson 10: `regenerate_matrix.sh`, `run_all_checks.sh` (one summary table, Lessons 1-9), `moveit_helper.design()`, `docs/CUSTOMIZE.md`. TESTED on local PC (fake hardware): upper arm 0.30->0.35 and forearm 0.25->0.30 in `joint.yaml` only; zero-pose height 0.92 (fk_check 0.000 mm); regenerated collision matrix is byte-identical (colliding pairs are inside forearm/wrist); `run_all_checks.sh` 8/8 PASS on the longer arm and 8/8 PASS on the restored original arm (repo stays at the original design). Found: (1) Lesson 7 distance rule is necessary, not sufficient: with the longer arm (0.30,0,0.65) pointing down is inside the reach but needs joint_5 = 129 deg (limit 120), docs corrected; (2) the longer arm has a bigger inner dead zone (0.30 -> 0.35 m, elbow limit), so the 20 cm -z line stopped at fraction 0.425 (hand estimate 0.45); (3) checks that hard-coded the old geometry were made design-aware; (4) my runner hung 2 h (background jobs ignore SIGINT) and left orphan move_group/ros2_control_node after SIGTERM: fixed with process groups, tested 3 -> 0 processes; runner marker matched an inner RESULT line: fixed. Checks run in a private ROS_DOMAIN_ID=77 because another ROS project ran on the PC. UNVERIFIED: RViz look and inertia of the longer arm, pick_ik on the longer arm, shorter arm, changed widths.
- Lesson 11: package `simple_arm_sim` (`config/cell.yaml` single source, world xacro, marker texture, `sim.launch.py`, `sim_controllers.yaml`, `check_sim.py`), `ros2_control.xacro` got `mode:=sim controllers_file:=`, `docs/GAZEBO_AND_CAMERA.md`. TESTED on local PC (Gazebo Sim 8.15, GPU): `check_sim.py` PASS headless and with the window; controllers active and YAML equals the fake one; RTF 1.00; 4 s move SUCCESS; Gazebo's own link poses = TF within 0.001 mm; no drift at rest; camera 15.1 Hz 640x480 rgb8, camera_info fx 554.4, frame camera_optical_frame; ArUco marker (off-centre cube) found within 1 px of the pinhole prediction (image up = world +x, right = -y); negative test (wrong Gazebo partition) fails; MoveIt `check_moveit.py` 13/13 against Gazebo in 3 runs (MoveIt unchanged); `run_all_checks.sh` 9/9 PASS incl. Gazebo. Found: the sim joint lags its command by 0.09 s (error = speed x 0.09): 2.0 rad/s OK (0.18 rad), 2.5 rad/s aborts at the 0.2 rad path tolerance; right after 'goal reached' the tool was up to 7.7 mm off, so the Lesson 5 check now spins while settling (my first sleep-based fix was wrong). Isolation from another running Gazebo/ROS project: ROS_DOMAIN_ID=77 + GZ_PARTITION=simple_arm_sim. UNVERIFIED: planning/IK/Cartesian/scripting checks and RViz against Gazebo, moveit_py in sim (script.launch.py has no use_sim_time), effort/damping effects, yellow floor square NOT made, cause of `ros2 topic hz` printing nothing for the camera (QoS suspected, not checked).
- Optional gripper placeholder (Lesson 13 preview, built early on request; redesigned once): `gripper.xacro` + `gripper_*`/`finger_*` entries in joint.yaml/link.yaml (PLACEHOLDER masses/efforts/friction), xacro arg `gripper:=false` default (default fake and sim URDF byte-identical to before). Black palm 40x90x30 mm, two white prismatic fingers 24x12x55 mm with `<mimic>`, stroke limit 0.035 m, OPEN command 0.03 m (6 cm gap, 5 cm cube), `gripper_tcp` 0.075 m beyond tool_tcp, finger contact mu 1.0. `gripper_controller` (`parallel_gripper_action_controller`, action `/gripper_controller/gripper_cmd`; stalled=True with reached_goal=False means an object is held) in controllers_fake.yaml and sim_controllers.yaml, spawned only with `fake.launch.py gripper:=true` or `sim.launch.py gripper:=true`. `check_gripper.py` (fake), `check_grasp.py` (Gazebo), `check_model.py --gripper`, `display.launch.py gripper:=true`, `docs/GRIPPER_PLACEHOLDER.md`. TESTED on local PC: fake check_gripper PASS; check_model --gripper PASS (gz sdf valid); Gazebo check_grasp PASS in 3 of 3 runs of the final version on one sim (fingers straddle the cube with 5.0 mm each side, close stops at 0.0246/0.0254 m, cube lifted 10.0 cm with 0.00 mm slip, put down and released 0.3 mm, empty close reaches 0); `run_all_checks.sh` (GRASP_RUNS=3) 14/14 PASS. Found: (1) mimic joint must have no command interface; (2) geometry_msgs/Quaternion defaults to w=1, so my first grasp pose (y=1 only) was a 90 deg turn, gripper pointed sideways, IK still 'succeeded': check now sets w=0 and verifies tool-down by FK; (3) with open command = joint limit (0.03) every later close was ignored after the arm moved, until Gazebo restart: stroke limit raised to 0.035, exact mechanism in controller_manager NOT found; (4) Gazebo logs a throttled ERROR 'Command out of limits' = velocity limiter working, and 'physics engine does not support mimic constraint' (the plugin follows in software). UNVERIFIED: MoveIt gripper group/SRDF/collision matrix (check_grasp uses MoveIt only for IK and sends joint trajectories), heavier/rotated/moved objects, friction or force limits at which it slips, gripper mass in the gravity check, a close-up look, camera-based cube pose (Lesson 12/13).
- Lesson 12: package `simple_arm_vision` (ament_python): `aruco_detector` node (camera_info K/D, OpenCV 4.6 aruco with sub-pixel corners, pose to `base_link` with the IMAGE timestamp, cube centre, `/vision/cube_pose`, `/vision/cube_pose_pnp`, `/vision/debug_image`, cube box in the MoveIt planning scene via `/apply_planning_scene`, removed after 2 s without marker), `config/vision.yaml` (world numbers compared with `simple_arm_sim/config/cell.yaml` by the check), `vision.launch.py`, `check_vision`, `docs/VISION_ARUCO.md`. TESTED on local PC (Gazebo Sim 8.15 headless, ROS_DOMAIN_ID=77): check_vision PASS in 3 of 3 runs: 15.3 Hz, pose stamp = image stamp (46/46), position error 0.7 mm (limit 10 mm), yaw 0.08 deg, cube moved/turned to 3 other places 0.6-0.9 mm and yaw within 0.5 deg, planning-scene box within 1 mm, hidden marker (cube moved out of view by gz set_pose): 0 poses in 3 s and box removed, visible again: back; negative test with `use_height_prior:=false` FAILS (14.9 mm at the start position, 4-6 mm elsewhere); `run_all_checks.sh` 13/13 PASS incl. Gazebo grasp and vision. Found: a single-marker pose has a 14.5 mm DEPTH bias at 0.55 m (marker 37 px wide, 1 px = 2.6 %), x,y fine (2-3 mm): fixed by intersecting the marker-centre ray with the known cube-top plane (table 0.20 + 0.05): the HEIGHT IS ASSUMED, not measured; cause of the ~1 px smaller detected marker NOT found (texture is exact); marker x axis is turned -90 deg against the cube frame (marker_yaw_offset -pi/2); a node method called `handle` clashes with rclpy Node.handle; MoveIt returns a zero offset in primitive_poses (pose is in the object pose). UNVERIFIED: real camera and calibration (D = 0), partly hidden/tilted marker, arm in the way of the camera, several markers, attaching the cube when grasped (Lesson 13).
- Lesson 13 (optional): scripted pick and place from the camera pose (no MoveIt Task Constructor): `simple_arm_vision/pick_cube.py` (`Picker`, `pick_and_place`, CLI `pick_cube`), `check_pick.py`, `geometry.tool_down_quat`, detector parameter `add_to_scene` switchable at run time, `docs/PICK_AND_PLACE.md`. Sequence: median of 10 `/vision/cube_pose` -> open -> tool-down IK above the cube with fingers turned to the cube yaw (mod 90 deg) -> 1 cm IK-waypoint descent -> close, held only if fingers STALL with widths adding to the cube edge -> attach cube to link_6 in the planning scene -> lift, carry to (0.42, 0.15), lower, open, detach -> home. TESTED on local PC (Gazebo Sim 8.15 headless, ROS_DOMAIN_ID=77): check_pick PASS with seeds 1 and 2 (10 of 10 picked and placed each, cube 0.7-0.9 mm from the target, flat, fingers 49.8-50.0 mm, 45 s per run, random cube x 0.38-0.45, y -0.20..-0.02, yaw +-0.7 rad, judged from Gazebo's pose); empty grasp 12 cm beside the cube reported as a miss, cube untouched; scene: attached while carried, world object again after the place; `run_all_checks.sh` 14/14 PASS (third 10 of 10). IK scan: tool-down reachable x 0.34-0.46 for |y| <= 0.24, x 0.50 only for |y| <= 0.06, x >= 0.54 not. Found: attaching with an extra explicit world REMOVE made move_group answer success=False (the attach already removes the world object; first full run failed that assertion although the state was right); the detector would re-add the cube to the world while carried, so its scene updates are paused during the carry. UNVERIFIED: real robot, other cube masses/sizes, MoveIt path collision checking (IK + joint trajectories only: camera body, table edge not checked), retry after a miss, arm hiding the marker during approach, stacking/tilted cube, MoveIt Task Constructor; 20 runs in one simulator are not a statistic.

