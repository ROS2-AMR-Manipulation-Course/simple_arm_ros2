# Lesson 6: Controllers and trajectories

**Goal:** understand what turns a plan into motion, and how to stop it.

```bash
ros2 launch simple_arm_control fake.launch.py            # or: simple_arm_bringup lesson04_control
ros2 run simple_arm_control check_control.py             # RESULT: PASS (TESTED)
```

## 1. ros2_control
```text
FollowJointTrajectory -> joint_trajectory_controller --position--> hardware interface (mock or Gazebo)
                         joint_state_broadcaster <--position, velocity--   -> /joint_states -> TF
```
The `<ros2_control>` block in the URDF declares the **hardware interface** (`mock_components/GenericSystem` or `gz_ros2_control/GazeboSimSystem`): per joint one `position` command interface and `position` + `velocity` state interfaces. A real robot would replace only this plugin.
```bash
ros2 control list_hardware_components        # simple_arm_system ... state: active
ros2 control list_hardware_interfaces        # joint_1/position [available] [claimed] ...
```
"Claimed" means a controller owns it; two controllers cannot command one joint.

![Both controllers active and the hardware interfaces listed in a terminal](images/m06-controller.png)

## 2. Controller lifecycle
loaded -> configured (`inactive`) -> `active`. The launch "spawner" does all steps.
```bash
ros2 control list_controllers
ros2 control set_controller_state joint_trajectory_controller inactive    # goals are now rejected (TESTED)
ros2 control set_controller_state joint_trajectory_controller active
```

## 3. JointTrajectoryController
A trajectory is a list of points (positions, `time_from_start`); the controller interpolates at 100 Hz.
```bash
ros2 action send_goal /joint_trajectory_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory \
  "{trajectory: {joint_names: [joint_1,joint_2,joint_3,joint_4,joint_5,joint_6], points: [{positions: [0.5,0.3,-0.4,0.2,0.3,0.1], time_from_start: {sec: 3}}]}}"
```

## 4. Tolerances and limits
| Parameter | Value | Meaning |
|---|---|---|
| `constraints.<joint>.trajectory` | 0.2 rad | max distance from the path while moving |
| `constraints.<joint>.goal` | 0.01 rad | max error at the end |
| `constraints.goal_time` | 1.0 s | time allowed to settle |
| `stopped_velocity_tolerance` | 0.05 rad/s | counts as stopped |
| `controller_manager.enforce_command_limits` | true | clamp to URDF limits |

Without constraints a goal can "succeed" without arriving. With `enforce_command_limits: false`, a goal of 4.97 rad on joint_1 (limit 2.97) was reported successful (TESTED).

Result codes: 0 success, -4 path tolerance, -5 goal tolerance, -1/-2 invalid goal or joints (`ros2 interface show control_msgs/action/FollowJointTrajectory` for the list).

## 5. Stop and cancel
| Action | What happens |
|---|---|
| cancel the action goal | status `CANCELED`, the arm **holds where it is** (TESTED: cancelled at 0.995 rad, still there 1.5 s later) |
| send a new goal | replaces the running one |
| deactivate the controller | no more goals accepted |

After a cancel, check the goal **status**: `error_code` was 0 although the goal did not finish. From MoveIt, stop with the RViz Stop button (UNVERIFIED). **A software cancel is not an emergency stop**; a real robot needs a hardware E-stop.

## Exercises
1. Set `enforce_command_limits: false` and re-run the check. Which line fails?
2. Write a node that cancels a move halfway and prints the status and position.
3. Set joint_3 `goal` to 0.0001. Why is a very tight tolerance a problem on a real robot?
