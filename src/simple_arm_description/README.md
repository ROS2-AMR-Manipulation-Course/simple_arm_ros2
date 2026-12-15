# simple_arm_description

Xacro model of the simple 6-DOF teaching arm (Lessons 1-3). Template: `rb3_description` (joint.yaml + link.yaml + generic macros).

- `robots/simple_arm/joint.yaml`: joint frames, axes, limits. Link lengths live here only.
- `robots/simple_arm/link.yaml`: per link: collision radius, mass, main `color`, `extra_colors` and a list of cosmetic visual `parts` (drums, caps, bands, flange). Link length is read from the child joint; part sizes use fractions of it.
- Look follows `robot_arm_labeled_final.png`. RViz paints a whole link with one material, so each extra color is a cosmetic child link `<link>_<color>` (fixed joint, no mass, no collision). Ignore these frames in FK work.
- `robots/simple_arm.xacro`: generic `link` / `joint` macros. `robots/simple_arm.urdf.xacro`: top-level model.
- Masses, efforts and velocities are PLACEHOLDERS, not hardware data.

## Lesson 4: ros2_control block
Optional placeholder gripper: `robots/gripper.xacro` + `gripper_*`/`finger_*` entries in joint.yaml/link.yaml, built only with `gripper:=true` (see `docs/07_gripper.md`; `check_model.py --gripper`; fingers 0..0.035 m, open command 0.03).

`robots/simple_arm.ros2_control.xacro` (`mode:=fake` mock_components, default; `mode:=sim controllers_file:=<abs path>` gz_ros2_control, Lesson 11; any other mode fails loudly; joints joint_1..6). Used by `simple_arm_control`; see `docs/06_controllers_trajectories.md`.

## Lesson 3: physical properties
```bash
ros2 run simple_arm_description check_model.py   # load (xacro, check_urdf, gz sdf -k), inertia, limits, gravity torque
```
Explained in `docs/02_robot_description.md`. `robots/inertia.xacro` holds the inertia macros. Root link is a massless `world` (fixed `world_joint` to `base_link`).

## Lesson 2: FK check
```bash
ros2 launch simple_arm_description fk_check.launch.py   # 5 poses, hand formula vs TF, PASS within 1 mm
```
Worksheet: `docs/04_kinematics.md`. Script: `scripts/fk_check.py`.

## Check (Lesson 1)
```bash
source /opt/ros/jazzy/setup.bash && source ~/work_ros2/simple_arm_ws/install/setup.bash
xacro $(ros2 pkg prefix simple_arm_description)/share/simple_arm_description/robots/simple_arm.urdf.xacro > /tmp/simple_arm.urdf
check_urdf /tmp/simple_arm.urdf            # Successfully Parsed XML
ros2 launch simple_arm_description display.launch.py          # RViz + joint sliders
ros2 run tf2_ros tf2_echo base_link tool_tcp                  # zero pose: Translation [0, 0, 0.820]
```

## Develop and tune: change the arm
| File | Holds |
|---|---|
| `robots/simple_arm/joint.yaml` | **lengths** (`origin.xyz`), axes, limits, effort, velocity, damping, friction; also the gripper joints |
| `robots/simple_arm/link.yaml` | look, collision radius, mass |
| `robots/*.xacro` | the generic macros: normally not edited |

After a change:
```bash
cd ~/work_ros2/simple_arm_ws && colcon build --symlink-install --packages-select simple_arm_description && source install/setup.bash
ros2 run simple_arm_description check_model.py                                       # model still valid
bash src/simple_arm_moveit_config/scripts/regenerate_matrix.sh                       # after length or radius changes
```
- A collision radius that is too large gives false self-collisions; too small lets parts pass through each other.
- Longer links also move the inner limit of the reach: a longer arm cannot fold as close to its shoulder.
- Effort, velocity, mass and friction are TEACHING PLACEHOLDERS.

## Status
- TESTED (local PC, Ubuntu 24.04 / Jazzy): colcon build, xacro, check_urdf, launch without warnings, tf2_echo z = 0.820 (tool_tcp offset 0.02 m).
- TESTED (Lesson 3, local PC): `check_model.py` PASS (xacro, check_urdf, gz sdf -k, 7 inertias, 6 limits, 3 gravity torques); Lessons 1-2 re-run after the change: still PASS.
- TESTED (Lesson 2, local PC): `fk_check.launch.py` -> 5 poses, error 0.000 mm, PASS.
- TESTED: redesign rendered in RViz (screenshot of a bent pose): colors and shapes match the picture.
- UNVERIFIED: dynamics (damping, friction) in a real Gazebo run; joint sliders; joint limits not exercised; Gazebo look; no gripper (Lesson 13 optional).
