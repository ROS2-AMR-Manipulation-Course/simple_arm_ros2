# simple_arm_bringup  (all lessons)

**Role:** one launch file per lesson, so a lesson starts with one command. **Type:** ament_cmake. **Reference:** `irb1200_bringup` (the "refuse to start twice" guard comes from there; no production cycle here). **Depends on:** all other packages. No robot logic lives here.

## Files
```text
launch/lesson01_view.launch.py     display (RViz + sliders)            launch/lesson09_script.launch.py   demo + go_a_b_home.py
launch/lesson02_fk.launch.py       FK check, ends by itself            launch/lesson11_sim.launch.py      Gazebo (+ MoveIt with moveit:=true)
launch/lesson04_control.launch.py  fake hardware + controllers         launch/lesson12_vision.launch.py   Gazebo + MoveIt + ArUco detector
launch/lesson05_moveit.launch.py   fake hardware + MoveIt (+ RViz)     launch/lesson13_pick.launch.py     + gripper; run_pick:=true runs one pick
launch/bringup_common.py           include(), guard(), sim_stack() (shared helpers, not a launch file)
scripts/check_bringup.py           starts every launch file and checks it
```
Lessons 3, 6, 7, 8 and 10 have no launch file of their own: they use `lesson04_control` or `lesson05_moveit` and run their check script (table in the README).

## Three design decisions (and why)
1. **Scoped includes.** Launch arguments are global: `rviz:=false` meant for the controllers leaked into `move_group` (a comment in `demo.launch.py` records this). `include()` puts each include in its own `GroupAction(scoped=True)`.
2. **A guard that refuses to start twice.** Before anything starts, the launch looks for the nodes it would start (`/controller_manager`, `/move_group`, `/aruco_detector`, `/robot_state_publisher`) in the ROS graph (2.5 s discovery). If one exists it stops with `already running in ROS_DOMAIN_ID=...` and tells you to stop the old launch, use another domain, or add `force:=true`. Reason: two nodes answering the same service gave random failures in the reference project, and another ROS system shares this PC's default domain. The guard sees only the ROS graph in the SAME domain; it does not see a second Gazebo in another domain.
3. **Fixed delays for the simulation stack** (`sim_stack`): Gazebo and the controllers need about 30 s on this PC, then `move_group` (+30 s), the detector (+44 s), `pick_cube` (+52 s). These are measured on this PC, not guaranteed on a slower one; `check_bringup.py` would show it (probes time out).

## The check
`ros2 run simple_arm_bringup check_bringup.py [--domain 77] [--only NAME]`: for every launch file: start it in its own process group, wait for the probes (controllers active, `/compute_ik`, camera image, `/vision/cube_pose`, node names) or for the result line of the launches that finish by themselves, stop the group (SIGINT, TERM, KILL) and verify that no process is left. Then the guard test. The lessons 2, 9 and 13 move the simulated arm.

## Unverified / not done
See the CLAUDE.md status entry. Not covered by the check: RViz and the Gazebo window (all cases run with rviz false / headless), `lesson01_view` sliders, `kinematics:=pick_ik`, the `force:=true` path.
