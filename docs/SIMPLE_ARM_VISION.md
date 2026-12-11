# simple_arm_vision  (Lesson 12) — TESTED (local PC, Gazebo Harmonic)

**Role:** find the ArUco cube in the camera picture and give its pose to MoveIt. Lesson text: [VISION_ARUCO.md](VISION_ARUCO.md).
**Type:** ament_python. **Reference:** `irb1200_vision` (structure only: the reference is markerless RGB-D, ours uses one marker). **Depends on:** `simple_arm_sim` (camera topics, world numbers in `cell.yaml`), MoveIt `move_group` for the planning scene.

## Contents
```text
config/vision.yaml                 detector settings (world numbers are checked against simple_arm_sim/config/cell.yaml)
launch/vision.launch.py            starts the detector (args: add_to_scene, use_height_prior)
simple_arm_vision/aruco_detector.py   the node
simple_arm_vision/geometry.py         quaternion, ray-plane helpers (numpy only)
simple_arm_vision/check_vision.py     Lesson 12 check (moves the cube in Gazebo, restores it)
simple_arm_vision/pick_cube.py        Lesson 13 (optional): pick and place from the camera pose (see PICK_AND_PLACE.md)
simple_arm_vision/check_pick.py       Lesson 13 check: 10 random runs + empty-grasp test
```
## Interfaces
In: `/camera/image_raw` + `/camera/camera_info` (sensor-data QoS), TF `camera_optical_frame` to `base_link`. Out: `/vision/cube_pose`, `/vision/cube_pose_pnp`, `/vision/debug_image`; planning scene object `cube` via `/apply_planning_scene`.
## Done when
Detected cube pose within 1 cm of Gazebo ground truth (measured 0.7 mm); nothing published with the marker hidden (0 messages). The height is assumed from the table (see VISION_ARUCO.md section 2).
