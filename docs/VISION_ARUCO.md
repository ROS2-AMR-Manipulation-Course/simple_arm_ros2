# Lesson 12 — Vision: find the cube with an ArUco marker

**Goal:** from the camera picture of Lesson 11, get the cube pose in `base_link`, stamped with the picture time, and put the cube into the MoveIt planning scene.
**Check (done when):** the detected cube pose is within 1 cm of Gazebo's ground truth; no pose is published when the marker is hidden.
```bash
source /opt/ros/jazzy/setup.bash && source ~/work_ros2/simple_arm_ws/install/setup.bash
export ROS_DOMAIN_ID=77
ros2 launch simple_arm_sim sim.launch.py headless:=true                                      # terminal 1: Gazebo, camera
ros2 launch simple_arm_moveit_config move_group.launch.py rviz:=false use_sim_time:=true     # terminal 2: planning scene
ros2 launch simple_arm_vision vision.launch.py                                               # terminal 3: the detector
ros2 run simple_arm_vision check_vision                                                      # terminal 4: expect RESULT: PASS (it MOVES the cube in Gazebo, then puts it back)
ros2 run rqt_image_view rqt_image_view /vision/debug_image                                   # optional: see what the detector sees
```
![debug image](images/lesson12_debug_image.png)

## 1. The chain, one step per line
| Step | What | Where |
|---|---|---|
| 1 | picture + `camera_info` (K = camera calibration: focal length and centre in pixels, D = distortion, 0 in simulation) | `/camera/image_raw`, `/camera/camera_info` |
| 2 | find the marker: corners in pixels (OpenCV `aruco`, dictionary 4x4_50, id 0, sub-pixel corners) | `aruco_detector.py` |
| 3 | marker pose in the camera frame from the 4 corners, the known marker size 37.5 mm and K (`estimatePoseSingleMarkers`, a PnP solution) | |
| 4 | camera frame to `base_link` with the TF at the **image time** (`lookup_transform(..., image stamp)`), not "latest" | tf2 |
| 5 | marker pose to cube **centre**: the marker is on the top face, the centre is half an edge (25 mm) lower | |
| 6 | publish `/vision/cube_pose` (stamp = image stamp) and add a 5 cm box `cube` to the planning scene | `/apply_planning_scene` |
| 7 | no marker in the picture: publish nothing; after 2 s remove the box from the scene | |

Topics: `/vision/cube_pose` (PoseStamped, cube centre, yaw only: the cube lies flat), `/vision/cube_pose_pnp` (same without the height assumption, see 2), `/vision/debug_image` (picture with the marker drawn).
Settings: `simple_arm_vision/config/vision.yaml`. The world numbers there (marker 0.0375, cube 0.05, table top 0.20, id, dictionary) are **checked against `simple_arm_sim/config/cell.yaml`**, which stays the source of truth.

## 2. The accuracy problem we met (read this)
The first version took the position straight from the marker size. Measured against Gazebo: **x, y good (2-3 mm), height 14.5 mm too low**, so the 3D error was 14.9 mm: more than the 1 cm goal.
- Why: the marker is only 37 pixels wide. The size in pixels is uncertain by about one pixel, and that is 2.6 % of the width; depth is proportional to 1/width, so 2.6 % of 0.55 m is 14.5 mm. The marker centre in the picture (which gives x, y) does not suffer from this.
- Fix used: the cube lies on a table of **known height**. The marker centre ray from the camera is intersected with the plane z = table top + cube edge. Result: 0.7 mm. The price: **the height is assumed, not measured.** That is correct for a cube on the table and wrong for a cube in the air or on a stack. Switch with `use_height_prior:=false` to see the pure PnP result.
- Other ways (not tried): a larger marker, a camera closer to the table (0.80 m now; the arm needs room above the cube), a calibrated marker scale.
- I did not find out why the detected marker looks about 1 px smaller than predicted (the texture is exact: the black square is 300 of 400 px). Pixel-edge bias of the detector is my guess, not a measurement.

## 3. Results (TESTED on the local PC, Gazebo Sim 8.15 headless, ROS_DOMAIN_ID=77)
`check_vision` RESULT: PASS in 3 of 3 runs:
- poses at 15.3 Hz in `base_link`; each pose stamp equals a camera image stamp (46 of 46);
- position error max **0.7 mm** (limit 10 mm); yaw error max 0.08 deg;
- cube moved and turned to 3 other places (yaw 34, -52, 69 deg): error 0.6-0.9 mm, yaw within 0.5 deg;
- planning scene: box at the cube position within 1 mm; **marker hidden** (cube moved out of view): 0 poses in 3 s and the box is removed; cube back: detections resume (0.7 mm) and the box returns;
- negative test: with `use_height_prior:=false` the check FAILS (14.9 mm at the starting position; 4-6 mm at other positions).
- `marker_yaw_offset = -pi/2`: the texture's x axis is turned by 90 deg against the cube frame; measured, then confirmed with the three turned cubes.

## 4. Traps
- A node method named `handle` clashes with `rclpy.Node.handle`: the node died with `'method' object does not support the context manager protocol`.
- MoveIt keeps the object pose in the object's own `pose` and returns a zero offset in `primitive_poses`: reading only `primitive_poses[0]` gave (0, 0, 0).
- The camera QoS is sensor-data (best effort); the subscriber must use the same.
- The simulated clock: the node runs with `use_sim_time: true`, otherwise the image stamps and the TF lookups disagree.

## 5. UNVERIFIED / not done
- A real camera, calibration (D is zero here), lighting, motion blur, a marker partly hidden or seen at an angle, several markers.
- The ray-plane height is exact in simulation because the table height is a config number; on a real table it has an error of its own.
- The cube is not removed from the planning scene when the gripper grasps it (that is Lesson 13: attach the object).
- Detection while the arm is in the way (the arm hides the table): not tested; the check keeps the arm at home.
- The detector does not look at the whole table: one marker id, one cube.

## Exercises
1. Run with `use_height_prior:=false` and plot the error against the cube position. Why does it change?
2. Move the camera to 0.65 m in `cell.yaml`. Predict the marker width in pixels first. What happens to the PnP error?
3. Change the cube size to 0.06 in `cell.yaml` only. Which check complains first, and why is that good?
4. Why must the TF lookup use the image time? What goes wrong with the camera mounted on a moving link?
