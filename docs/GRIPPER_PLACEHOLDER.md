# Optional placeholder gripper (preview of Lesson 13)

A simple two-finger parallel gripper in `simple_arm_description`, wired to a gripper controller. It is **off by default** (`gripper:=false`): with it off, the URDF is byte-identical to before (checked for fake and sim), so Lessons 1-12 are not affected. The arm's `tool_tcp`, the MoveIt group `arm` and its collision matrix are NOT changed.

```bash
source /opt/ros/jazzy/setup.bash && source ~/work_ros2/simple_arm_ws/install/setup.bash
export ROS_DOMAIN_ID=77
ros2 launch simple_arm_description display.launch.py gripper:=true          # look at it (RViz)
ros2 launch simple_arm_control fake.launch.py rviz:=false gripper:=true     # terminal 1: fake hardware + gripper_controller
ros2 run simple_arm_control check_gripper.py                                 # terminal 2: expect RESULT: PASS (fingers and arm move)
ros2 run simple_arm_description check_model.py --gripper                     # model, inertia, Gazebo SDF with the gripper
```

## Design (numbers live in `joint.yaml` / `link.yaml`, names `gripper_*`, `finger_*`; all masses, efforts, velocities, damping are PLACEHOLDERS)
```text
link_6 --(fixed, z 0.02)--> gripper_base  (black box 60 x 50 x 30 mm)
                              |-- finger_left_joint  (prismatic +y, 0..0.03 m, commanded) --> finger_left  (white box 20 x 10 x 40 mm)
                              |-- finger_right_joint (prismatic -y, mimics left, multiplier 1) --> finger_right
                              `-- gripper_tcp_joint (fixed, z 0.065) --> gripper_tcp  (red marker between the fingertips)
```
- **Position = opening of EACH finger** from closed. 0 = fingers touch, 0.03 = 6 cm gap (the 5 cm cube of Lesson 11 fits; 5 mm margin per side).
- The gripper sits on the flange face, which is where `tool_tcp` already is (zero-pose z 0.82 m). `gripper_tcp` is 0.065 m further along the flange axis. Pick-and-place later needs the MoveIt planning group to use `gripper_tcp` (or a new group); that is NOT done here.
- Fingers move along y of the gripper frame; at zero pose, that is world y.

## Controller
`gripper_controller`, type `parallel_gripper_action_controller/GripperActionController` (package `parallel_gripper_controller`, installed with `ros2_controllers` on this PC). It drives ONE joint, `finger_left_joint`; the second finger follows through the URDF `<mimic>` tag.
- Action: `/gripper_controller/gripper_cmd`, type `control_msgs/action/ParallelGripperCommand` (goal: `command.name=[finger_left_joint]`, `command.position=[opening in m]`; result: `reached_goal`, `stalled`).
- Defined in `controllers_fake.yaml` and `sim_controllers.yaml` (same text, sim adds `use_sim_time`); **spawned only with `gripper:=true`**, so the two arm controllers and every earlier check stay as they were.
- `allow_stalling: true`: a finger stopped by an object counts as finished (that is what grasping looks like); the result then says `stalled=True`. Tolerances `goal_tolerance`, `stall_*` are PLACEHOLDERS.

## What went wrong on the way (so you do not repeat it)
1. A mimic joint must not have a command interface. First try (command interface on `finger_right_joint` plus `mimic` params) made `controller_manager` abort with *"Activated mimic joints cannot have command interfaces"*; the controller never started. The follower now has state interfaces only, the `<mimic>` tag in the URDF does the rest.
2. A top-level XML comment in an included xacro file leaked into the default URDF; found because the default URDF was compared byte-for-byte with the old one. The comment now sits inside the macro.

## Measured (TESTED on the local PC, fake hardware, ROS_DOMAIN_ID=77)
- `check_gripper.py` RESULT: PASS: three controllers active; fully open / half open / closed goals reached, both fingers equal the command (0.0300, 0.0150, 0.0000 m); a goal of 0.06 m (limit 0.03) is NOT reported as reached: fingers stop at 0.0300, result `reached_goal=False, stalled=True`; the arm goal still succeeds with the gripper fitted.
- `check_model.py --gripper` RESULT: PASS (xacro, `check_urdf`, `gz sdf -k` valid, inertia of the three new links positive definite). Total mass 5.96 kg with gripper (placeholders).

## UNVERIFIED / not done
- **Gazebo:** the gripper was not run in Gazebo. `sim_controllers.yaml` has the controller, but `sim.launch.py` has no `gripper` argument yet and does not spawn it; `gz_ros2_control` mimic-joint handling is untested.
- **MoveIt:** no SRDF end-effector / gripper group, no collision matrix with the gripper, so MoveIt does not know about it. `moveit_simple_controller_manager` would need a `GripperCommand`-type controller entry.
- **Gravity check:** `check_model.py` section 4 only walks the arm chain, so the gripper's 0.36 kg is not in it. Hand estimate, joint_5 at the horizontal pose: 0.36 kg x 9.81 x about 0.07 m = 0.25 Nm on top of 0.19 Nm, still below the 10 Nm placeholder limit by a wide margin.
- **Grasping:** no contact test, friction, or effort limit behaviour; the fake gripper has no physics.
- **Look:** seen in RViz only top-down at small size; no close-up image.

## Exercises
1. Change `upper` of both fingers to 0.04 in `joint.yaml` only. Which other file needs the same number? (Hint: controller goals above the limit.)
2. Open the gripper from a terminal with `ros2 action send_goal /gripper_controller/gripper_cmd control_msgs/action/ParallelGripperCommand "{command: {name: [finger_left_joint], position: [0.02]}}"` and watch `/joint_states`.
3. Why does `finger_right_joint` appear in `/joint_states` but have no command interface?
