# Lesson 2: Robot description and configuration

**Goal:** describe the robot once (URDF) and tell MoveIt what it means (SRDF).

## 1. URDF and Xacro
URDF is XML that lists links and joints. Xacro adds variables and macros so it is not written by hand.
```text
simple_arm_description/robots/
  simple_arm.urdf.xacro       top level; arguments mode:=fake|sim, gripper:=true|false, controllers_file:=
  simple_arm.xacro            macros: link, joint, visual parts
  inertia.xacro               cylinder, box, sphere inertia
  simple_arm.ros2_control.xacro   (Lesson 6)
  gripper.xacro                   (Lesson 7)
  simple_arm/joint.yaml       frames, axes, limits, lengths   <- SOURCE OF TRUTH
  simple_arm/link.yaml        mass, collision radius, colours <- SOURCE OF TRUTH
```
A link length is the z offset of its child joint, so each length is written once.

## 2. Joints and TF
Zero pose: everything points up (+z). Right-hand rule for positive rotation.
| Joint | Parent -> child | Axis | Offset to child (m) | Limit |
|---|---|---|---|---|
| joint_1 (base yaw) | base_link -> link_1 | z | 0.10 | ±170° |
| joint_2 (shoulder) | link_1 -> link_2 | y | 0.05 | ±90° |
| joint_3 (elbow) | link_2 -> link_3 | y | 0.30 | ±120° |
| joint_4 (wrist roll) | link_3 -> link_4 | z | 0.25 | ±170° |
| joint_5 (wrist pitch) | link_4 -> link_5 | y | 0.05 | ±120° |
| joint_6 (flange roll) | link_5 -> link_6 | z | 0.05 | ±180° |
| fixed | link_6 -> tool_tcp | - | 0.02 | - |

`robot_state_publisher` turns the URDF plus `/joint_states` into TF. Each joint is one transform; multiplying them gives the pose of any frame.

**TCP (tool centre point):** `tool_tcp`, on the flange face, is the point we command. Zero-pose height = 0.10+0.05+0.30+0.25+0.05+0.05+0.02 = **0.82 m**. With the gripper, `gripper_tcp` is 0.075 m further.

Frames ending in a colour (`link_1_black` ...) are cosmetic only.

## 3. Physical properties
| Shape per link | Used by | Here |
|---|---|---|
| visual | RViz, Gazebo rendering | several small parts |
| collision | MoveIt, Gazebo contacts | ONE cylinder |
| inertial | Gazebo physics | mass + inertia of that cylinder |

Cylinder inertia: `Ixx = Iyy = m(3r² + l²)/12`, `Izz = m r²/2`, centre of mass at `z = l/2`. A valid inertia has `m > 0`, positive moments and `Ixx + Iyy >= Izz`.

A massless `world` link holds `base_link` by a fixed joint: KDL warns about a root with inertia, and Gazebo drops a model whose root has none.

Gravity check with the arm stretched out: joint_2 9.6 Nm, joint_3 3.5 Nm, joint_5 0.2 Nm. Effort limits are at least twice that (the gripper's mass is not in this check).

```bash
ros2 run simple_arm_description check_model.py            # xacro, check_urdf, gz sdf, inertia, limits: RESULT: PASS
ros2 launch simple_arm_bringup lesson01_view.launch.py    # RViz + sliders (sliders UNVERIFIED)
ros2 run tf2_ros tf2_echo base_link tool_tcp              # zero pose: [0.000, 0.000, 0.820]
```

## 4. SRDF: what MoveIt needs on top of the URDF
`simple_arm_moveit_config/config/simple_arm.srdf`:
| Item | Content |
|---|---|
| planning group `arm` | chain `base_link` -> `tool_tcp` |
| named states | `home`, `ready`, `left`, `right`, `forward` |
| collision matrix | link pairs that need no checking |
| virtual joint | none: the URDF root `world` is the planning frame |

| State | joint_1..6 (rad) |
|---|---|
| home | 0, 0, 0, 0, 0, 0 |
| ready | 0, 0.4, 0.4, 0, 0.7, 0 |
| left | 1.0, 0.5, 0.6, 0, 0.5, 0 |
| right | -1.0, 0.5, 0.6, 0, 0.5, 0 |
| forward | 0, 1.1, 0, 0, 0, 0 |

With `gripper:=true` a second file, `simple_arm_gripper.srdf`, adds group `gripper` and an end effector (Lesson 7).

## 5. Self-collision matrix
The planner checks every pair that is not disabled. `generate_collision_matrix.py` samples 3000 random states: always touching (>= 95 %) or never touching pairs are disabled, neighbours are `Adjacent`, the rest is kept.

TESTED: 6 adjacent + 12 never; kept `link_3-link_5` (14.7 %), `link_3-link_6` (13.5 %), `link_4-link_6` (8.7 %). The first run showed `base_link-link_2` colliding in 34 %: the collision cylinder was fitted to the joint drum and was too fat (0.058 -> 0.048). A too-fat shape is a bug too.

## 6. MoveIt Setup Assistant
`ros2 launch moveit_setup_assistant setup_assistant.launch.py` is the GUI that writes the same things: SRDF (groups, poses, matrix), kinematics, limits, controllers. It is installed, but **this project did not use it** (UNVERIFIED): the files are written by the script above so they can be regenerated and checked. It is a good exercise to build a throw-away config with it and compare.

## 7. Customise the arm
```bash
# 1. edit joint.yaml (lengths)   2. rebuild the matrix   3. build, run the lesson checks
bash src/simple_arm_moveit_config/scripts/regenerate_matrix.sh
colcon build --symlink-install     # then check_model.py, fk_check.launch.py and the checks of Lessons 4-5
```
TESTED experiment: upper arm 0.30 -> 0.35, forearm 0.25 -> 0.30. Height became 0.92 m, reach 0.60 -> 0.70 m, the inner dead zone 0.30 -> 0.35 m, the matrix did not change. A 20 cm line that used to work then stopped at 42 %: a longer arm cannot fold as close to its shoulder. Checks that hard-code geometry fail or, worse, pass for the wrong reason.

## Exercises
1. Change `link_2` radius to 0.07 and regenerate. Which pairs change? Is `home` still valid?
2. Set `link_3` mass to 8 kg. Which check in `check_model.py` fails?
3. Move `tool_tcp` to 0.10 m. Why does the FK check still pass?
