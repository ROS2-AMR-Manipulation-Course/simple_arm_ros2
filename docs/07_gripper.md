# Lesson 7: Gripper manipulation

**Goal:** add an end effector, grasp a cube, and prove that it is held. Off by default (`gripper:=false`), so earlier lessons are unaffected.

```bash
ros2 launch simple_arm_control fake.launch.py gripper:=true      # no physics
ros2 run simple_arm_control check_gripper.py                     # RESULT: PASS
ros2 launch simple_arm_sim sim.launch.py gripper:=true headless:=true                                      # physics
ros2 launch simple_arm_moveit_config move_group.launch.py rviz:=false use_sim_time:=true gripper:=true
ros2 run simple_arm_sim check_grasp.py [--moveit]                # grasp, lift, release: RESULT: PASS
```

## 1. End effector and grasp geometry
```text
link_6 -> gripper_base (palm 40x90x30 mm)
            |- finger_left_joint  (prismatic, 0..0.035 m, commanded)
            |- finger_right_joint (mimics the left one)
            '- gripper_tcp (0.075 m beyond tool_tcp, between the fingertips)
```
- The command is the opening of **each** finger: 0 closed, **0.03 open** (6 cm gap for a 5 cm cube, 5 mm each side).
- To grasp, put `gripper_tcp` on the object: pointing down, `tool_tcp` z = object centre + 0.075.
- Keep the open command below the 0.035 limit: opening to exactly the limit made later close commands be ignored (mechanism not found).

## 2. Control
`gripper_controller` (`position_controllers/GripperActionController`), action `/gripper_controller/gripper_cmd`:
```bash
ros2 action send_goal /gripper_controller/gripper_cmd control_msgs/action/GripperCommand "{command: {position: 0.03}}"   # open
ros2 action send_goal /gripper_controller/gripper_cmd control_msgs/action/GripperCommand "{command: {position: 0.0}}"    # close
```
A mimic joint must have **no** command interface.

## 3. Grasp verification
| Result | Meaning |
|---|---|
| `reached_goal=True` | fingers got there; when closing to 0 the grasp **missed** |
| `stalled=True`, `reached_goal=False` | something stopped the fingers: **object held** |
| finger positions add up to the object width | it is the object you expected |

On the cube the fingers stop at 0.0246 / 0.0254 m; after lifting 10 cm the cube had moved 0.00 mm in the grip (TESTED).

## 4. The gripper in MoveIt
`gripper:=true` loads `simple_arm_gripper.srdf`: group `gripper` (`finger_left_joint`), states `open` / `closed`, end effector on `link_6`, collision matrix with fingers. It also needs a `gripper:` entry in `ompl_planning.yaml`, a finger acceleration limit, and `moveit_controllers_gripper.yaml`.
```bash
ros2 launch simple_arm_moveit_config demo.launch.py gripper:=true     # plan and execute group `gripper` in RViz (clicking UNVERIFIED)
ros2 run simple_arm_moveit_config check_gripper_moveit.py             # RESULT: PASS
```
**MoveIt SUCCESS does not mean "holding":** closing on the cube stalls and MoveIt still reports success. Read the finger positions, or use the action and check `stalled`.

## 5. Pick and place from the camera
```bash
ros2 launch simple_arm_bringup lesson13_pick.launch.py run_pick:=true     # one pick, everything included
ros2 run simple_arm_vision check_pick                                     # 10 random cube places, needs 80 %
```
| # | Step | Checked by |
|---|---|---|
| 1 | read the cube pose (median of 10 camera messages) | camera, not Gazebo |
| 2 | open | result |
| 3 | above the cube, tool down, fingers turned to its yaw | IK |
| 4 | descend 10 cm in 1 cm IK steps | IK each step |
| 5 | close | stall + finger widths |
| 6 | **attach** the cube to `link_6`; pause the detector's scene updates | planning scene |
| 7 | lift, carry, lower, open, **detach**, go home | cube pose |

TESTED: 10 of 10 in several runs, placed within 0.9 mm (simulation, one cube size and mass). The arm path is IK plus joint trajectories: **MoveIt does not collision-check it**. No retry after a miss. Attaching an object already removes it from the world; also sending "remove" made the call report failure.

## Exercises
1. Make the cube 0.06 m wide. Where do the fingers stop? Which settings must change?
2. Lower the finger friction until the cube slips. Which check fails first?
3. Why switch off the detector's scene updates while carrying?
