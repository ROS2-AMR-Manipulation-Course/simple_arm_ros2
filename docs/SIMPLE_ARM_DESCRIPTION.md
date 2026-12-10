# simple_arm_description  (Lessons 1-3)

**Role:** the robot model. Xacro macros that read `joint.yaml` and `link.yaml`, a display launch and an RViz config. Everything else (control, MoveIt, Gazebo) builds on the link and joint names defined here.
**Type:** ament_cmake. **Template:** `rb3_description` (joint.yaml + link.yaml + generic macros). **Status:** Lesson 1 TESTED on the local PC (build, xacro, check_urdf, launch, tf2_echo, RViz render). Lesson 2 TESTED (FK check). Lesson 3 TESTED (physical properties).

## Files
```text
simple_arm_description/
  robots/
    simple_arm.urdf.xacro     top-level model: includes the macros, instantiates simple_arm
    simple_arm.xacro          generic macros: link, joint, fixed_joint, visual parts, color links
    simple_arm/joint.yaml     SOURCE OF TRUTH: frames, axes, limits, link lengths
    simple_arm/link.yaml      SOURCE OF TRUTH: mass, collision radius, colors, cosmetic parts
  launch/display.launch.py    robot_state_publisher + joint_state_publisher(_gui) + RViz
  rviz/display.rviz           fixed frame base_link, RobotModel, TF, grid
```

## Kinematics (zero pose: every link points up +z, right-hand rule)
| Joint | Parent -> child | Axis | Offset to child (m) | Limit |
|---|---|---|---|---|
| joint_1 | base_link -> link_1 | z | 0.10 | ±170° |
| joint_2 | link_1 -> link_2 | y | 0.05 | ±90° |
| joint_3 | link_2 -> link_3 | y | 0.30 | ±120° |
| joint_4 | link_3 -> link_4 | z | 0.25 | ±170° |
| joint_5 | link_4 -> link_5 | y | 0.05 | ±120° |
| joint_6 | link_5 -> link_6 | z | 0.05 | ±180° |
| tool_tcp_joint (fixed) | link_6 -> tool_tcp | - | 0.02 | - |
| world_joint (fixed) | world -> base_link | - | 0 | - |

Zero-pose `tool_tcp` height = 0.10+0.05+0.30+0.25+0.05+0.05+0.02 = **0.82 m** (it was 0.90 m while the design had a 0.10 m gripper offset). Limits are stored in radians. Effort and velocity values are PLACEHOLDERS.

## How the xacro works
1. `simple_arm.urdf.xacro` calls `<xacro:simple_arm model_id="simple_arm"/>`.
2. The `link` macro loads `robots/<model_id>/link.yaml` and `joint.yaml`. The link length L is the z offset of its child joint, so a length is written once (in `joint.yaml`).
3. Each link gets: cosmetic visuals from its `parts` list, one simple cylinder for collision (`radius`, length L) and an inertial computed from `mass` with the solid-cylinder formula. The root is a massless `world` link (fixed `world_joint` to `base_link`): KDL rejects a root link with inertia and Gazebo drops a model whose root has none.
4. The `joint` macro turns a `joint.yaml` entry into a `revolute` joint.

## Look and cosmetic frames
The look follows `robot_arm_labeled_final.png`: black base disc and joint drums, yellow arm, white flange, red `tool_tcp`. RViz paints a whole link with one material, so each link has a main `color` and every extra color becomes a cosmetic child link joined by a fixed joint, with no mass and no collision:

`base_link_yellow`, `link_1_black`, `link_2_black`, `link_3_black`, `link_5_black`.

Ignore these frames in FK work. Real frames for FK: `base_link`, `link_1` ... `link_6`, `tool_tcp`.

## Edit the model
- Change a length: edit the child joint's `origin.xyz` in `joint.yaml`. Link visuals follow because parts use fractions of L. The flange ring thickness follows the `tool_tcp` offset.
- Change a limit: edit `limit` in `joint.yaml` (radians).
- Change a look: edit `parts` in `link.yaml` (field list in the file header). After any change: rebuild, then re-run the checks below.
- Later (Lesson 10) the MoveIt YAML must be regenerated or checked against these files.

## Check (Lesson 1)
```bash
source /opt/ros/jazzy/setup.bash && source ~/work_ros2/simple_arm_ws/install/setup.bash
colcon build --symlink-install --packages-select simple_arm_description
xacro $(ros2 pkg prefix simple_arm_description)/share/simple_arm_description/robots/simple_arm.urdf.xacro > /tmp/simple_arm.urdf
check_urdf /tmp/simple_arm.urdf                      # Successfully Parsed XML
ros2 launch simple_arm_description display.launch.py # RViz + sliders
ros2 run tf2_ros tf2_echo base_link tool_tcp         # zero pose: Translation [0.000, 0.000, 0.820]
```

## Lesson 2: FK
`scripts/fk_check.py` + `launch/fk_check.launch.py`: publishes 5 joint poses, reads `base_link -> tool_tcp` from TF and compares with a closed-form formula (lengths read from `joint.yaml`). PASS = every pose within 1 mm. TESTED on the local PC: 5/5 poses, 0.000 mm. Worksheet: [FK_WORKSHEET.md](FK_WORKSHEET.md).
```bash
ros2 launch simple_arm_description fk_check.launch.py
```

## Lesson 3: physical properties
`robots/inertia.xacro` (cylinder, box, sphere inertia macros), `dynamics` in `joint.yaml`, massless root `world` + `world_joint`, `scripts/check_model.py`. Explained in [PHYSICAL_PROPERTIES.md](PHYSICAL_PROPERTIES.md). TESTED on the local PC: `ros2 run simple_arm_description check_model.py` -> PASS.

## Lesson 4: ros2_control block
`robots/simple_arm.ros2_control.xacro` adds the `<ros2_control>` block (`mock_components/GenericSystem`, joints `joint_1..6`, position command, position + velocity state). Selected with xacro argument `mode` (default `fake`; other values stop with an error until Lesson 11). Used by [SIMPLE_ARM_CONTROL.md](SIMPLE_ARM_CONTROL.md). `display.launch.py` and RViz ignore the block. TESTED: `check_model.py` and `check_urdf` still pass with it.

## Lesson 5 note
`link_2` collision radius is 0.048 (not the drum radius): found by the MoveIt collision-matrix sampling, see [SIMPLE_ARM_MOVEIT_CONFIG.md](SIMPLE_ARM_MOVEIT_CONFIG.md). Re-sample the matrix after any change of lengths or radii.

## Known limits
- Joint sliders and joint limits not yet exercised (UNVERIFIED). Gazebo look UNVERIFIED.
- Inertia and collision are one cylinder per link (a deliberate simplification, see PHYSICAL_PROPERTIES.md).
