# simple_arm_control  (Lesson 4)

**Role:** ros2_control for the arm: controller YAML, fake-hardware launch, and the check script.
**Type:** ament_cmake. **Template:** `irb1200_control` (`config/controllers_fake.yaml`) and `docs/ROS2_CONTROL.md` in irb1200_ws. **Depends on:** `simple_arm_description`.
**Status:** TESTED on the local PC with fake hardware (Jazzy). No Gazebo, no hardware.

## Idea
`ros2_control` sits between MoveIt and the "plant". MoveIt sends a trajectory to an action; the `joint_trajectory_controller` turns it into joint position commands every 10 ms; the plant (here `mock_components`, a software copy of the command) returns the joint states. Later Gazebo replaces the plant. **Controller names and the action path stay the same**, so MoveIt never changes.

```text
MoveIt / check script --FollowJointTrajectory--> joint_trajectory_controller --position cmd--> mock_components
                                                 joint_state_broadcaster <--position, velocity-- mock_components
                                                 /joint_states --> robot_state_publisher --> TF
```

## Files
```text
simple_arm_control/
  config/controllers_fake.yaml   controller_manager + controller parameters
  launch/fake.launch.py          robot_state_publisher, ros2_control_node, 2 spawners, RViz (optional)
  scripts/check_control.py       Lesson 4 check
  scripts/check_gripper.py       optional gripper check (fake.launch.py gripper:=true), see GRIPPER_PLACEHOLDER.md
simple_arm_description/robots/simple_arm.ros2_control.xacro   <ros2_control> block, joint_1..6
```

## The `ros2_control` block (in the description)
Declares system `simple_arm_system`, plugin `mock_components/GenericSystem` and, for each of the six joints, a `position` command interface and `position` + `velocity` state interfaces. Selected by the xacro argument `mode` (default `fake`). Any other value stops with an error that says only `fake` exists until Lesson 11, so nothing silently simulates. Limits are not duplicated there: ros2_control reads the `<limit>` tags generated from `joint.yaml`.

## Controllers
| Name | Type | Notes |
|---|---|---|
| `joint_state_broadcaster` | JointStateBroadcaster | publishes `/joint_states` |
| `joint_trajectory_controller` | JointTrajectoryController | joints `joint_1..6`, command `position`, state `position` + `velocity` |

Action: `/joint_trajectory_controller/follow_joint_trajectory` (`control_msgs/action/FollowJointTrajectory`).

## Important parameters and why
| Parameter | Value | Reason |
|---|---|---|
| `controller_manager.update_rate` | 100 Hz | control loop rate |
| `controller_manager.enforce_command_limits` | true | URDF limits are ignored otherwise. TESTED: with `false`, a goal of 4.967 rad on joint_1 (limit 2.967) reported SUCCESSFUL and the joint reached 4.95 rad. With `true` it is clamped and the goal fails. It is a `controller_manager` parameter, not a trajectory-controller one |
| `constraints.<joint>.trajectory` | 0.2 rad | path tolerance: the joint may not stray further than this from the planned path |
| `constraints.<joint>.goal` | 0.01 rad | goal tolerance at the end |
| `constraints.goal_time` | 1.0 s | extra time after the last point to settle |
| `constraints.stopped_velocity_tolerance` | 0.05 rad/s | counts as "stopped" |

Without `constraints`, a goal can report SUCCEEDED when it was not reached. Tolerance values are teaching defaults, not hardware data. Acceleration limits are not set yet (needed for Pilz and time parameterization in Lessons 5-6).

## How to use
```bash
source /opt/ros/jazzy/setup.bash && source ~/work_ros2/simple_arm_ws/install/setup.bash
ros2 launch simple_arm_control fake.launch.py                # terminal 1 (rviz:=false for headless)
ros2 control list_controllers                                # terminal 2: both active
ros2 action send_goal /joint_trajectory_controller/follow_joint_trajectory \
  control_msgs/action/FollowJointTrajectory \
  "{trajectory: {joint_names: [joint_1,joint_2,joint_3,joint_4,joint_5,joint_6], points: [{positions: [0.5,0.3,-0.4,0.2,0.3,0.1], time_from_start: {sec: 3}}]}}"
ros2 topic echo /joint_states --once --field position        # expect [0.5, 0.3, -0.4, 0.2, 0.3, 0.1]
```

## Check (done when: controllers active, goal reached, out-of-limit goal not reported as success)
```bash
ros2 run simple_arm_control check_control.py     # with fake.launch.py running
```
Expected result (TESTED):
```text
1. Controllers      joint_state_broadcaster active, joint_trajectory_controller active, action server up
2. Valid goal       SUCCESSFUL (error_code=0), /joint_states match, error 0.0000 rad
3. Out-of-limit     joint_1 = 4.967 rad -> error_code=-4 (path tolerance), max seen 2.967 rad
4. Back to zero     SUCCESSFUL
RESULT: PASS
```
Error codes (`FollowJointTrajectory.Result`): 0 SUCCESSFUL, -1 INVALID_GOAL, -2 INVALID_JOINTS, -3 OLD_HEADER_TIMESTAMP, -4 GOAL_TOLERANCE_VIOLATED, -5 PATH_TOLERANCE_VIOLATED. Find the exact table with `ros2 interface show control_msgs/action/FollowJointTrajectory`; in our run the over-limit goal printed the log line "Aborted due to state tolerance violation".

## Log lines you will see (not bugs)
- `Could not enable FIFO RT scheduling policy`: harmless without real-time permissions.
- During the over-limit test: `Command of at least one joint is out of limits` and `State tolerances failed for joint 0`: this is the protection working.

## Pitfalls
- Another ROS system on the same domain can answer your commands. This PC uses `ROS_DOMAIN_ID=22`; keep it set per project.
- Joint names in the `ros2_control` block, the controller YAML and `joint.yaml` must match exactly.
- `mock_components` does not simulate physics, mass or collisions. Masses and dynamics only matter in Gazebo (Lesson 11).

## Exercises
1. Set `enforce_command_limits: false`, restart, re-run the check. Which lines fail and why?
2. Send a goal that is inside the limits but takes only 0.1 s from zero to joint_1 = 2.0. What does the controller report?
3. Change `goal` tolerance of joint_3 to 0.0001. Does the valid goal still succeed? Why might a tight tolerance be a problem on a real robot?
