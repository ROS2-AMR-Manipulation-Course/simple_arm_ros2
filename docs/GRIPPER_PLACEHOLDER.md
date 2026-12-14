# Optional placeholder gripper: two fingers that close on an object and open to release

A two-finger parallel gripper in `simple_arm_description`, driven by `gripper_controller`. It is **off by default** (`gripper:=false`): with it off, the URDF is byte-identical to before (checked for fake and sim), so Lessons 1-12 are not affected. The arm's `tool_tcp`, the MoveIt group `arm` and its collision matrix are NOT changed.

```bash
source /opt/ros/jazzy/setup.bash && source ~/work_ros2/simple_arm_ws/install/setup.bash
export ROS_DOMAIN_ID=77
# A. fake hardware (no physics): controller, mimic finger, limits
ros2 launch simple_arm_control fake.launch.py rviz:=false gripper:=true      # terminal 1
ros2 run simple_arm_control check_gripper.py                                  # terminal 2, expect RESULT: PASS
# B. Gazebo: the fingers really grip the cube
ros2 launch simple_arm_sim sim.launch.py headless:=true gripper:=true         # terminal 1 (drop headless:=true for the window)
ros2 launch simple_arm_moveit_config move_group.launch.py rviz:=false use_sim_time:=true   # terminal 2 (only used for IK)
ros2 run simple_arm_sim check_grasp.py                                        # terminal 3, expect RESULT: PASS (the arm MOVES)
# model only
ros2 run simple_arm_description check_model.py --gripper
ros2 launch simple_arm_description display.launch.py gripper:=true           # RViz
```
Open / close by hand (any terminal, gripper running):
```bash
ros2 action send_goal /gripper_controller/gripper_cmd control_msgs/action/GripperCommand "{command: {position: 0.03}}"   # open
ros2 action send_goal /gripper_controller/gripper_cmd control_msgs/action/GripperCommand "{command: {position: 0.0}}"   # close
```

## Design (numbers in `joint.yaml` / `link.yaml`, names `gripper_*`, `finger_*`; all masses, efforts, velocities, damping, friction are PLACEHOLDERS)
```text
link_6 --(fixed, z 0.02)--> gripper_base  (black palm 40 x 90 x 30 mm)
                              |-- finger_left_joint  (prismatic +y, 0..0.035 m, commanded) --> finger_left  (white 24 x 12 x 55 mm)
                              |-- finger_right_joint (prismatic -y, mimics left, x1)       --> finger_right
                              `-- gripper_tcp_joint (fixed, z 0.075) --> gripper_tcp  (red marker between the fingertips)
```
- **Position = opening of EACH finger** from closed. 0 = fingers touch. **Open = 0.03** (6 cm gap between the finger faces; the 5 cm cube leaves 5 mm each side). The joint limit is **0.035**: see "limit margin" below.
- **Grasp stops where the object is:** the cube is 5 cm wide, so the fingers stop at 0.025 each (measured 0.0246 / 0.0254).
- The gripper sits on the flange face, where `tool_tcp` already is (zero-pose z 0.82 m). `gripper_tcp` is 0.075 m further along the flange axis. For picking, the tool must be placed so that `gripper_tcp` is at the object: tool_tcp z = object centre + 0.075 when pointing down. The MoveIt planning group still ends at `tool_tcp`; it does not know the gripper (NOT done).
- Fingers have contact friction mu = 1.0 in Gazebo (`gripper_friction` in link.yaml, PLACEHOLDER, not measured).

## Controller
`gripper_controller`, type `position_controllers/GripperActionController` (package `gripper_controllers`). It drives ONE joint, `finger_left_joint`; `finger_right_joint` follows through the URDF `<mimic>` tag (state interfaces only, no command interface).
- Action `/gripper_controller/gripper_cmd`, type `control_msgs/action/GripperCommand`. Goal: `command.position` = opening of one finger in m. Result: `position`, `reached_goal`, `stalled`. (It was `ParallelGripperCommand` before; changed because MoveIt can only drive `GripperCommand`.)
- **How to read the result:** `reached_goal=True` = the fingers got where you asked. `stalled=True` with `reached_goal=False` = **something stopped the fingers: an object is gripped** (`allow_stalling: true`). Closing on nothing gives `reached_goal=True` and fingers at 0: that is how a script knows the grasp missed.
- In `controllers_fake.yaml` and `sim_controllers.yaml`; **spawned only with `gripper:=true`**. `goal_tolerance` and `stall_*` are PLACEHOLDERS.

## Measured (TESTED on the local PC)
**Fake hardware** (`check_gripper.py` RESULT: PASS): three controllers active; open / half / closed reached with both fingers equal to the command; a goal beyond the limit stalls at the limit (`reached_goal=False, stalled=True`); the arm still moves with the gripper fitted.

**Gazebo** (`check_grasp.py`, Gazebo Sim 8.15, headless; judged from Gazebo's own poses, not from the controllers) RESULT: PASS:
- IK finds a pose with the tool straight down (FK check: z axis 1.0000) and a 10-waypoint vertical descent of 1 cm steps; the open fingers straddle the cube with 5.0 mm gap on each side and do not touch it (0.00 mm).
- Close: the fingers stop on the cube (`stalled=True`), at 0.0246 / 0.0254 m.
- Lift: the cube rises 10.0 cm with the gripper; its position relative to `link_6` changes by 0.00 mm (no slip).
- Put down and open: the cube stays on the table when the gripper rises (0.3 mm).
- Close on nothing: closes completely (`reached_goal=True`, `stalled=False`).
- Before the fix below, the same check FAILED 5 assertions (fingers did not close, cube not lifted): the check does detect a failed grasp.

## What went wrong on the way (read these before changing anything)
1. **A mimic joint must not have a command interface.** `controller_manager` refused to start ("Activated mimic joints cannot have command interfaces").
2. **A quaternion message defaults to `w = 1`.** My first grasp pose set only `y = 1.0`, which became (0, 1, 0, 1): a 90 degree turn, so the gripper pointed sideways. IK "succeeded" because it was a valid pose, and the fingers closed on air next to the cube. The check now sets all four components and verifies with FK that the tool points down.
3. **Limit margin (the real jam).** With the open command equal to the joint limit (0.03 = upper), the fingers rested ON the limit; after the arm moved, every later close command was ignored (`stalled=True`, fingers stayed at 0.03, even in the air, until Gazebo restarted). Reproduced every time on a fresh sim; not reproduced when the gripper was opened after the arm had moved. Making the limit 0.035 while commanding open = 0.03 fixed it in my runs. I did NOT find the exact mechanism inside controller_manager; the evidence is the log of the limiter (see 4) and that the fix works. If you change the stroke, keep the open command a few mm below the limit.
4. **Gazebo logs `[ERROR] Command of at least one joint is out of limits`** (throttled) for `finger_left_joint` while a goal is moving. This is the velocity limiter (0.1 m/s x 10 ms = 1 mm per step) working, not a failure. Gazebo also prints `the chosen physics engine does not support mimic constraint`: the second finger is then followed by `gz_ros2_control` in software, which is what the tests show.
5. A top-level XML comment in an included xacro leaked into the default URDF; found by comparing it byte for byte with the old one.

## UNVERIFIED / not done
- **MoveIt:** no SRDF end-effector / gripper group, no collision matrix entries for the gripper, no `moveit_simple_controller_manager` entry. The grasp test uses MoveIt only as an IK service and sends joint trajectories directly to the controller; arm path collisions with the fingers are not checked by MoveIt.
- **Grasp strength:** the cube is light (0.05 kg, PLACEHOLDER). Heavier objects, different friction, a cube at another place or rotated were not tested. Finger effort 20 N and friction 1.0 are placeholders; I did not find at which mass the cube starts to slip.
- **Repeat count:** see the run counts in CLAUDE.md status.
- **Gravity check:** `check_model.py` section 4 only walks the arm chain, so the gripper's 0.38 kg is not in it. Hand estimate at joint_5 in the horizontal pose: about 0.3 Nm on top of 0.19 Nm, far below the 10 Nm placeholder limit.
- **Look:** seen in RViz from the top at small size only; no close-up picture. Not looked at in the Gazebo window.
- Integration with the vision lesson (cube pose from the camera instead of reading Gazebo's pose) is Lesson 12/13 work.

## Exercises
1. Set the cube width in `cell.yaml` to 0.06 and relaunch. At which finger position do the fingers stop? Does the open command 0.03 still fit?
2. Lower `gripper_friction` mu in link.yaml until the cube slips out in `check_grasp.py`. Which assertion fails first?
3. Why does the check use `stalled` and `reached_goal` together instead of only the finger position?
4. Why must the open command stay below the joint limit?

## Gripper in MoveIt (optional second configuration)
Start: `ros2 launch simple_arm_moveit_config demo.launch.py rviz:=false gripper:=true` (fake hardware; `move_group.launch.py gripper:=true` after `sim.launch.py gripper:=true` is the same idea, UNVERIFIED in Gazebo).
- `config/simple_arm_gripper.srdf` (GENERATED: `generate_collision_matrix.py --gripper --samples 3000 --out ...`, same procedure as Lesson 10, run against `demo.launch.py gripper:=true` started on the bootstrap file). The arm-only `simple_arm.srdf` is unchanged, so Lessons 5-10 do not see the gripper.
- Group `gripper` = joint `finger_left_joint` (`finger_right_joint` is passive and follows by mimic), states `open` 0.03 and `closed` 0.0, end effector `gripper` on `link_6`. Group `arm` (base_link to tool_tcp) is unchanged; its tip stays `tool_tcp`, the fingertip centre `gripper_tcp` is 0.075 m beyond.
- Collision matrix with fingers sampled over arm joints and finger opening: `gripper_base` vs `link_3` collides in 6 % of random poses and is kept. The two fingers touch at 0.0 (0 mm gap), so that pair is allowed on purpose (reason `User`).
- `config/ompl_planning.yaml` needs an entry per planning group (`gripper:`), and `config/joint_limits.yaml` needs an acceleration for `finger_left_joint` (PLACEHOLDER): without it the time parameterisation failed with a bare `FAILURE` (error code 99999) although OMPL had found a path.
- **MoveIt executes the gripper** through `config/moveit_controllers_gripper.yaml` (loaded only with `gripper:=true`; arm entry identical to `moveit_controllers.yaml`, plus `gripper_controller` as `GripperCommand`). The lesson scripts still send the action directly, because they need the `stalled` flag to know whether a cube is held.
- Check: `ros2 run simple_arm_moveit_config check_gripper_moveit.py` (needs the demo above). Expected `RESULT: PASS`: SRDF group/states/end effector, open and closed valid, a 5 cm cube at `gripper_tcp` is free with open fingers and in collision with closed fingers (contact with the finger links), plans for group `gripper` and group `arm`, and MoveIt executes open and closed (fingers checked on `/joint_states`).
- Found: three demos left running from my earlier attempts (the launch was started with `setsid ... &`, whose `$!` is the already-exited parent) answered the same services and made validity look random (7 of 40 identical requests) and `/move_action` show "more than one action server". After stopping them the result was deterministic. Lesson: one `move_group` per ROS domain.

### MoveIt executing the gripper in Gazebo (TESTED)
```bash
ros2 launch simple_arm_sim sim.launch.py headless:=true gripper:=true
ros2 launch simple_arm_moveit_config move_group.launch.py rviz:=false use_sim_time:=true gripper:=true     # second terminal
ros2 run simple_arm_moveit_config check_gripper_moveit.py                                                    # third terminal
ros2 run simple_arm_sim check_grasp.py --moveit      # grasp, lift, release with MoveIt opening and closing
```
Expected `RESULT: PASS` for both. Closing on the 5 cm cube stalls at 0.0246/0.0254 m and MoveIt still reports SUCCESS (`allow_stalling: true`), so **a MoveIt success does not mean the gripper reached the target, nor that it holds something**: MoveIt does not report `stalled`. Check the finger position (`/joint_states`) or use the action directly, as `pick_cube.py` does.

