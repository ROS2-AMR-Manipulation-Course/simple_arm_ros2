# Lesson 10 — Customize the arm: change link lengths and re-check everything

**Goal:** change the design in ONE place (`joint.yaml`, plus `link.yaml` for shapes), then show that nothing silently broke.
**Check (done when):** the collision matrix is regenerated and all checks (Lessons 1-9, and 11 once it exists) pass for the new design.
```bash
source /opt/ros/jazzy/setup.bash && source ~/work_ros2/simple_arm_ws/install/setup.bash
# 1. edit src/simple_arm_description/robots/simple_arm/joint.yaml  (lengths = z of the child joint origin)
bash src/simple_arm_moveit_config/scripts/regenerate_matrix.sh      # 2. new collision matrix (about 2 min), old one kept as .srdf.bak
bash src/simple_arm_moveit_config/scripts/run_all_checks.sh --build  # 3. every check, one summary table (about 12 min, the arm moves; since Lesson 11 it also starts Gazebo)
```
Tip: run these in their own ROS domain if another ROS system runs on the PC (`ROS_DOMAIN_ID=77 bash ...`); otherwise their TF and joint states mix with ours.

## 1. What the change touches
| Thing | Where it lives | After a length change |
|---|---|---|
| link lengths, joint offsets | `joint.yaml` (only) | edit here |
| visual parts | `link.yaml` (fractions of the length) | follow the length automatically; widths are fixed numbers |
| collision radius, mass | `link.yaml` | radius is fixed; mass is a PLACEHOLDER (did not scale it) |
| collision matrix | `config/simple_arm.srdf` (generated) | **regenerate** |
| named poses | SRDF | the generator re-checks they are collision-free |
| test points and expected numbers in checks | check scripts | must come from `joint.yaml`, see section 4 |
| zero-pose height 0.82 m | CLAUDE.md, README, docs | documentation of the STARTING design |

## 2. The experiment (TESTED on the local PC, fake hardware)
Change: upper arm (joint_3 offset) 0.30 -> 0.35 m and forearm (joint_4 offset) 0.25 -> 0.30 m. Nothing else.

| Number | Starting design | Longer arm |
|---|---|---|
| zero-pose tool height | 0.82 m | 0.92 m (`fk_check`: hand formula = TF, 0.000 mm; `tf2_echo` not run) |
| outer reach of the wrist centre from joint_2 | 0.60 m | 0.70 m |
| inner limit (elbow at its 120 deg limit) | 0.30 m | 0.35 m |
| collision matrix | 3 kept pairs, 14.7% invalid samples | **byte-identical file**, same 3 pairs, same 14.7% |
| 5 named poses | valid | valid |
| all checks, final versions | 8/8 PASS | 8/8 PASS |

Why the matrix did not change: the pairs that collide (link_3-link_5, link_3-link_6, link_4-link_6) are all inside the forearm and wrist, and their relative positions do not depend on the two lengths I changed. Self-collision of the arm with the base never happened in either design. A change of a *width* (collision radius) or of the wrist lengths WOULD change it. I confirmed the new lengths reached the model by reading the xacro output (joint_3 0.35, joint_4 0.30).

## 3. What broke the first time, and what it taught
First run on the longer arm, with the Lesson 5-9 checks as they were:

| Step | Result | Real cause |
|---|---|---|
| L8 Cartesian | FAIL: the 20 cm `-z` line stopped at fraction 0.425 | **Physics.** The line ends at height 0.15 m, where the wrist centre is 0.308 m from joint_2: inside the new inner limit of 0.35 m. The elbow cannot bend enough. Hand estimate: the line must stop at about z = 0.26 m (fraction 0.45); MoveIt: 0.425. A longer arm has a bigger "dead zone" around its shoulder. |
| L9 scripting | check FAIL (home at z 0.92, expected 0.82) | Hard-coded number in the check. |
| L7 IK | PASS, but the printed reason was wrong | The test said "wrist centre 0.644 m > 0.70": false. Pointing down at (0.30, 0, 0.65) is inside the new reach and IK still failed because **joint_5 would need 129 deg** (limit 120 deg). Verified by solving the planar geometry for both elbow choices (129 and 175 deg). The distance rule from Lesson 7 is necessary, not sufficient; corrected in `IK_AND_SINGULARITIES.md`. |
| runner | L9 reported PASS in the summary although its log had FAIL lines | My runner matched the *inner* script's `RESULT: PASS` line. Fixed: the marker must start the line (optionally after the launch prefix) and no `FAIL` line may exist. |

Take-away: a passing check is only as good as the numbers inside it. A check that hard-codes the old geometry either fails for the wrong reason or, worse, passes for the wrong reason (the L7 case).

## 4. What I changed in the checks
- `moveit_helper.design()` reads `joint.yaml` and returns shoulder height, the two arm lengths, outer reach, inner limit (from the joint_3 limit), wrist-to-tool length, zero-pose height and joint limits.
- `check_scripting.py`: home height from `design()`.
- `check_ik.py`: the "forward reachable, down not" point is searched from the design (3 cm margin inside / outside the reach), a new case checks a wrist centre closer than the inner limit, and the old point is printed as information with the joint-limit explanation.
- `check_cartesian.py`: the start pose is searched so that the three 20 cm lines stay inside the workspace; the "cannot complete" lines are 60 cm long (longer than any reach); the box sits on the derived line; the lines near the joint_1 axis now try several start configurations (the first version crashed once when one IK start could not follow the line).
- `run_all_checks.sh`, `regenerate_matrix.sh`: new.

## 5. Process lessons from the runner (it matters for any script that starts ROS nodes)
1. A background job of a non-interactive bash script ignores `SIGINT`. My first `stop` function waited forever (2 hours). Use `set -m` (own process group per job).
2. Killing only the launch process with `SIGTERM` leaves `move_group` and `ros2_control_node` running as orphans. That also happened in my first baseline run, so a stale fake-hardware stack could have been alive during the MoveIt steps. The final `stop`: `SIGINT` to the launch, then `SIGTERM` and `SIGKILL` to the whole group. Tested: 3 processes before, 0 after.
3. If the PC runs another ROS 2 system in the same domain, TF and `/joint_states` mix. Use a private `ROS_DOMAIN_ID` for checks.

## 6. UNVERIFIED
RViz look of the longer arm (the cosmetic parts follow the lengths, I did not look); mass and inertia of the new links (masses are PLACEHOLDERS and I left them); Gazebo; changing widths or wrist lengths; shortening the arm; whether KDL and pick_ik both pass on the longer arm (only KDL was run).

## Exercises
1. Shorten the forearm to 0.20 m. Predict the new reach and inner limit with `design()` before running anything, then run the checks. Which one breaks first?
2. Increase `radius` of `link_2` to 0.07 and regenerate the matrix. Which pairs change? Does `home` stay valid?
3. Find a design where `(0.30, 0, 0.65)` pointing down becomes reachable again. Which joint limit would you have to change, and what does that cost?
4. Make the runner also run `check_ik.py` with `kinematics:=pick_ik`.
