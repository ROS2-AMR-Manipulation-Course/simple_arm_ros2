# Lesson 3: Robot simulation (Gazebo, camera, ArUco)

**Goal:** run the same arm with physics, without changing controller names or MoveIt.

```bash
ros2 launch simple_arm_sim sim.launch.py                 # add headless:=true for no window
ros2 run simple_arm_sim check_sim.py                     # arm MOVES; RESULT: PASS (TESTED)
```
![Gazebo window](images/lesson11_gazebo_window.png)

## 1. Fake hardware against simulation
| | fake | Gazebo |
|---|---|---|
| plant | `mock_components`: joint copies the command | `gz_ros2_control`: physics |
| controller manager | `ros2_control_node` | plugin inside Gazebo |
| clock | wall | `/clock`, `use_sim_time: true` |
| URDF | `mode:=fake` | `mode:=sim controllers_file:=...` |
| controller names, actions, tolerances | same | **same** |

## 2. The world (`config/cell.yaml`)
Table top at 0.20 m; 5 cm cube with ArUco marker (`DICT_4X4_50`, id 0, 37.5 mm) at (0.46, -0.10); fixed camera at (0.40, 0, 0.80) looking down, 640x480, 60°, 15 Hz. Topics: `/camera/image_raw`, `/camera/camera_info`. Image up is world +x, image right is world -y.

![camera image](images/lesson11_camera_image.png)

## 3. What physics adds (measured)
- A joint lags its command by **0.09 s**, so error = speed x 0.09. At 2.0 rad/s it is 0.18 rad (passes the 0.2 rad tolerance); at 2.5 rad/s the goal is aborted.
- "Goal reached" means within 0.01 rad. Right after it the tool was up to 7.7 mm off, 0 after 1 s. Wait before comparing positions, and keep spinning the node while you wait.

## 4. MoveIt on the simulated arm
```bash
ros2 launch simple_arm_moveit_config move_group.launch.py rviz:=false use_sim_time:=true
ros2 run simple_arm_moveit_config check_moveit.py        # 13/13 against Gazebo (TESTED)
```
Plan & Execute in RViz moves the arm in Gazebo (preview 3x, [video](videos/gazebo_rviz.mp4)):

[![Plan and execute in RViz with the arm moving in Gazebo](images/gifs/gazebo_rviz.gif)](videos/gazebo_rviz.mp4)

## 5. Camera perception: find the cube
```bash
ros2 launch simple_arm_vision vision.launch.py           # with sim + move_group running
ros2 run simple_arm_vision check_vision                  # moves the cube and puts it back; RESULT: PASS
ros2 run rqt_image_view rqt_image_view /vision/debug_image
```
![debug image](images/lesson12_debug_image.png)

Chain: image + camera matrix -> marker corners (OpenCV) -> marker pose in the camera frame (PnP) -> `base_link` with TF **at the image time** -> cube centre (25 mm below the marker) -> `/vision/cube_pose` and a box `cube` in the planning scene. Marker hidden: nothing is published and the box is removed after 2 s.

**An accuracy lesson:** from the marker size alone the height was 14.5 mm wrong (the marker is 37 px wide, so 1 px is 2.6 % of the depth). Fix: intersect the camera ray with the known table height. Error then 0.7 mm, but **the height is assumed, not measured** (`use_height_prior:=false` shows the difference).

## 6. Another ROS or Gazebo system on the same PC
Use `ROS_DOMAIN_ID` for ROS and `GZ_PARTITION` for Gazebo (`sim.launch.py` sets `simple_arm_sim`). Stop only your own processes.

| Symptom | Cause / fix |
|---|---|
| `ros2 topic hz` prints nothing for the camera | cause not investigated; a sensor-data QoS subscriber receives 15 Hz |
| `libEGL ... failed to create dri2 screen` (headless) | harmless |
| goal aborted, path tolerance | too fast: lower velocity scaling |

**Unverified:** real camera and calibration, partly hidden or tilted marker, arm blocking the view, pick_ik and the planning/IK/Cartesian checks against Gazebo.

## Exercises
1. Move the cube in `cell.yaml`; predict its pixel position, then check.
2. Find the speed where a Gazebo move starts to abort (theory 2.2 rad/s).
3. Why must the TF lookup use the image time?
