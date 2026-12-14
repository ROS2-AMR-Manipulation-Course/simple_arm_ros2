# simple_arm_vision

ArUco cube detection for the simple arm (Lesson 12): camera image to cube pose in `base_link` (image timestamp), cube in the MoveIt planning scene. Details: `docs/03_robot_simulation.md`, `docs/03_robot_simulation.md`.

```bash
source /opt/ros/jazzy/setup.bash && source ~/work_ros2/simple_arm_ws/install/setup.bash
export ROS_DOMAIN_ID=77
ros2 launch simple_arm_sim sim.launch.py headless:=true                                      # terminal 1
ros2 launch simple_arm_moveit_config move_group.launch.py rviz:=false use_sim_time:=true     # terminal 2 (planning scene)
ros2 launch simple_arm_vision vision.launch.py [use_height_prior:=false] [add_to_scene:=false]   # terminal 3
ros2 run simple_arm_vision check_vision                                                      # terminal 4: expect RESULT: PASS (moves the cube in Gazebo, puts it back)
```
Topics: `/vision/cube_pose`, `/vision/cube_pose_pnp`, `/vision/debug_image`. Settings in `config/vision.yaml`; its world numbers are compared with `simple_arm_sim/config/cell.yaml` by the check.

## Status
- TESTED (local PC, Gazebo Sim 8.15 headless): check_vision PASS in 3 of 3 runs: position error 0.7 mm (limit 10 mm), yaw 0.08 deg, 3 moved and turned cubes 0.6-0.9 mm, planning scene box added, removed when the marker is hidden, returns when visible; negative test (no height prior) FAILS at 14.9 mm.
- Height is ASSUMED from the table height (use_height_prior); the pure marker-size pose is 14.5 mm too low in z.
- UNVERIFIED: real camera and calibration, partly hidden or tilted marker, arm in the way, attaching the cube on grasp.

## Lesson 13 (optional): pick and place
```bash
ros2 launch simple_arm_sim sim.launch.py headless:=true gripper:=true     # + move_group + vision.launch.py as above
ros2 run simple_arm_vision pick_cube            # one pick and place from the camera pose (the arm moves), RESULT: PASS
ros2 run simple_arm_vision check_pick           # 10 runs from random cube places + empty-grasp test (moves the cube)
```
Details: `docs/07_gripper.md`. The detector's `add_to_scene` parameter can be switched at run time (the pick script does it).
