# simple_arm_vision  (Lesson 12) — PLANNED, not created yet

**Role:** find the ArUco cube and give its pose to MoveIt.
**Type:** ament_python. **Look at:** `irb1200_vision` (detector node, `config/vision.yaml`), `docs/VISION.md`. **Depends on:** `simple_arm_sim` (needs the sim camera topics running).

## Plan
- Read camera calibration (`camera_info`), detect the ArUco marker, estimate the pose.
- Transform the pose into `base_link` using the image timestamp.
- Add the cube to the MoveIt planning scene.
- No pose is published when the marker is hidden.

## Done when
Detected cube pose is within 1 cm of the Gazebo ground truth; no pose published with the marker hidden. Nothing here is verified.
