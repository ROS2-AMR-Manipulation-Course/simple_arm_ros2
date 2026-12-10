# Lesson 3 — Physical properties: inertia, collision, limits

**Goal:** the model must load cleanly in RViz, MoveIt and Gazebo, and its numbers must be physically possible.
**Why:** RViz does not care about mass, but Gazebo and `ros2_control` do. A negative or impossible inertia makes a simulated arm jitter or explode, and a root link without mass makes Gazebo drop the whole model. MoveIt uses the collision shapes, not the visuals.
All masses, efforts, velocities, damping and friction are **TEACHING PLACEHOLDERS**, not hardware data.

## 1. Three shapes per link (and why they differ)
| Shape | Used by | In this model |
|---|---|---|
| visual | RViz, Gazebo rendering | many small cosmetic parts (`parts` in `link.yaml`) |
| collision | MoveIt collision checking, Gazebo contacts | ONE cylinder per link: radius from `link.yaml`, length L = child joint offset |
| inertial | Gazebo dynamics, controllers | mass + inertia of the same cylinder (`inertia.xacro`) |

Fewer, simpler collision shapes make planning faster. The radius covers the main body of the link. Too fat is also a bug: in Lesson 5 a `link_2` cylinder fitted to the joint drum (r = 0.058) clipped the base when the arm lay horizontal and made 34% of random poses invalid, so it was reduced to 0.048 (arm bar).

## 2. Inertia macros (`robots/inertia.xacro`)
Inertia says how hard it is to spin a body about an axis (unit kg m²). For a solid body of mass `m` about its centre of mass:

| Shape | Formula |
|---|---|
| cylinder (axis z, radius r, length l) | Ixx = Iyy = m (3r² + l²) / 12 ; Izz = m r² / 2 |
| box (x, y, z) | Ixx = m (y² + z²)/12 ; Iyy = m (x² + z²)/12 ; Izz = m (x² + y²)/12 |
| sphere (radius r) | I = 2 m r² / 5 on all axes |

- Each macro emits a full `<inertial>` block. The link frame is at the bottom of the link, so the centre of mass is at `z = l/2`.
- `link` in `simple_arm.xacro` calls `cylinder_inertia`. `box_inertia` and `sphere_inertia` are there for your own changes (not used yet).
- Rules for a possible inertia: `m > 0`; `Ixx, Iyy, Izz > 0`; triangle inequality `Ixx + Iyy >= Izz` (and the other two); the 3x3 matrix is positive definite.
- Worked example, `link_2` (m = 1.0 kg, r = 0.048 m, l = 0.30 m): Ixx = 1.0 (3·0.048² + 0.30²)/12 = 0.00808 kg m², Izz = 1.0 · 0.048²/2 = 0.00115 kg m². This matches the checker output.

## 3. Why there is a `world` link
- MoveIt's KDL parser warns about a root link that has inertia.
- Gazebo's URDF to SDF converter drops the whole model if the root link has none (we saw: "link[base_link] has no inertial block", "A model must have at least one link").
- Fix: a massless root `world` plus a fixed `world_joint` to `base_link`. `base_link` can then carry its 2 kg placeholder mass, and in Gazebo the fixed joint to `world` bolts the arm to the ground.
- `base_link` is still the base of the arm (FK and `tf2_echo base_link tool_tcp` are unchanged).

## 4. Limits and dynamics (`joint.yaml`)
- `lower`/`upper` in radians, `effort` in Nm, `velocity` in rad/s. These become `<limit>` in the URDF and are the same limits MoveIt uses (it is checked against them, Lesson 5).
- `dynamics: {damping, friction}` become `<dynamics>`. They calm the joints in Gazebo. Placeholder values.
- Effort check: with the arm stretched out horizontally (joint_2 = +90°, the worst case) the checker adds up `m g d` for all links beyond each pitch joint. Result: joint_2 holds 9.63 Nm, joint_3 3.45 Nm, joint_5 0.19 Nm. The effort limits must be at least 2 times that (safety factor 2 is a teaching rule of thumb). Roll joints (4, 6) carry no gravity torque in this pose, so they are not checked here.

## 5. Check (done when "model loads cleanly")
```bash
source /opt/ros/jazzy/setup.bash && source ~/work_ros2/simple_arm_ws/install/setup.bash
colcon build --symlink-install --packages-select simple_arm_description
ros2 run simple_arm_description check_model.py
```
Expected: every line `OK`, last line `RESULT: PASS`. It runs `xacro`, `check_urdf` and `gz sdf -k`, then the inertia, limit and gravity-torque checks. TESTED on the local PC.

## Exercises
1. In `link.yaml` set `link_3` mass to 8.0. Which check fails first, and why? (Look at section 4.)
2. Change `link_2` radius from 0.048 to 0.02. What happens to the inertia? Does the model still load? Why is a thin collision cylinder a problem for MoveIt?
3. Put `ixx` = 0 by hand in the URDF for one link and run the checker. Which rule catches it?
4. Remove `world_joint` from `simple_arm_description/robots/simple_arm.xacro` and run `gz sdf -k` on the expanded URDF. Read the error.
