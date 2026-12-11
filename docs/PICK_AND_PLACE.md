# Lesson 13 (optional) — Pick and place the cube with the camera and the gripper

**Goal:** pick the cube where the camera sees it and put it down somewhere else.
**Check (done when):** the cube is picked in 8 of 10 runs (measured: see section 3).
```bash
source /opt/ros/jazzy/setup.bash && source ~/work_ros2/simple_arm_ws/install/setup.bash
export ROS_DOMAIN_ID=77
ros2 launch simple_arm_sim sim.launch.py headless:=true gripper:=true                        # terminal 1: Gazebo + gripper
ros2 launch simple_arm_moveit_config move_group.launch.py rviz:=false use_sim_time:=true     # terminal 2: IK + planning scene
ros2 launch simple_arm_vision vision.launch.py                                               # terminal 3: camera -> cube pose
ros2 run simple_arm_vision pick_cube                  # terminal 4: one pick and place (the arm MOVES), expect RESULT: PASS
ros2 run simple_arm_vision check_pick                 # the check: 10 runs from random cube places (moves the cube too), about 8 minutes
```
Scripted pick, no MoveIt Task Constructor (not installed or tried here). Code: `simple_arm_vision/pick_cube.py`, check: `check_pick.py`.

## 1. The sequence
| # | Step | How it is decided |
|---|---|---|
| 1 | read the cube pose | `/vision/cube_pose`: median of 10 fresh messages (the camera, **not** Gazebo) |
| 2 | open the gripper (0.03 m per finger) | |
| 3 | go above the cube, tool pointing down, fingers turned to the cube's yaw | IK from MoveIt `/compute_ik`; yaw taken modulo 90 deg (a cube looks the same every quarter turn) so joint_6 turns little |
| 4 | descend 10 cm in 1 cm IK steps (a vertical line) | each IK step seeded from the previous one, no joint flips |
| 5 | close; **the fingers must stall on the cube** | `stalled=True`, `reached_goal=False`, finger widths add up to the cube edge (50 mm +- 10) |
| 6 | attach the cube to `link_6` in the planning scene, pause the detector's scene updates | |
| 7 | lift, move above the place spot, lower, open | place spot (0.42, 0.15) in `base_link` |
| 8 | detach the cube, retreat, go home, switch the detector's scene updates on | the detector adds the cube at its new place |
No grasp (fingers close fully, nothing stalls): the script opens, goes home and reports `missed`. It does not retry.

## 2. Where the cube may be (reach, measured)
Tool pointing straight down, yaw 0 and +-0.6 rad, IK scan over a grid (`move_group`, KDL): every point from x = 0.34 to 0.46 works for y = -0.24 .. +0.24; x = 0.50 only for |y| <= 0.06; x >= 0.54 fails. The check puts the cube at x 0.38-0.45, y -0.20 .. -0.02, yaw +-0.7 rad. Beyond this region IK finds no solution: that is the arm, not the gripper.

## 3. Results (TESTED on the local PC: Gazebo Sim 8.15 headless, ROS_DOMAIN_ID=77)
`check_pick` RESULT: PASS with seeds 1 and 2 (after the attach fix below): **10 of 10 picked and placed in each**, every cube within 0.9 mm of the target and lying flat; fingers stalled at 49.8-50.0 mm; carried at z = 0.325 m; 45 s per run. (The very first full run was also 10 of 10 but failed one assertion, the attach return value, see section 4.) The cube positions are random but only 20 runs in one simulator; the success rate is not a statistic. Empty grasp at 12 cm beside the cube: fingers close to 0.0 mm, reported as a miss, cube untouched (< 2 mm).
Planning scene: while carried the cube is an attached object and not a world object; after the place it is a world object again and nothing is attached.

## 4. What went wrong on the way
- **Attach returned `success=False` although it worked.** I sent "attach cube to link_6" and also "remove world object cube". MoveIt already takes an object with the same id out of the world when it is attached, so my remove ran second, found nothing and the whole call was reported as failed. The state was right, the return value was not: I found it only because the check asserts the return value. Fix: send the attach alone.
- **The detector would put the cube back into the world while it is carried** (it still sees the marker, and its height assumption is wrong for a lifted cube). Fix: the detector's `add_to_scene` parameter can be set at run time (`ros2 param set /aruco_detector add_to_scene false`); the pick script switches it off for the carry and on again after the place.
- Orientation of the tool for a given yaw: `geometry.tool_down_quat(yaw)`: tool z down, finger axis (tool y) = world y turned by yaw. Checked against the expected axes for 5 yaw values.

## 5. UNVERIFIED / not done
- Real robot, real friction: simulation only. The cube is 50 g (PLACEHOLDER); other masses and sizes were not tried.
- The place spot is fixed; the cube is released from 2 mm above the table at yaw 0 about the fingers (not controlled).
- Collisions: the arm path is not checked by MoveIt (IK + joint-space trajectories); the camera body, the table edge and the cube are not in any path check. The pick region was chosen so nothing is hit in these runs.
- The arm hides the marker during the approach; the pose is read once at the start (home).
- One cube, one marker; no stack, no tilted cube, no retry after a miss.

## Exercises
1. Move the place spot to (0.42, 0.25). Does IK find it? Then to (0.55, 0.0)?
2. Put the cube at x = 0.55. What does the script report, and at which line?
3. Make the cube 0.06 m wide in `cell.yaml` (and the marker picture follows). Which numbers must change in vision.yaml, and what does the grasp check say about finger width?
4. Why switch the detector's scene updates off during the carry instead of letting it update the object?
