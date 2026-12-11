# simple_arm_moveit_config  (Lessons 5-10)

**Role:** MoveIt 2 configuration, launch files and the lesson scripts. It owns no robot model (that is `simple_arm_description`) and no controllers (`simple_arm_control`).
**Type:** ament_cmake. **Template:** `irb1200_moveit_config` and `docs/MOVEIT_CONFIG.md` in irb1200_ws. **Depends on:** description, control.
**Status:** Lessons 5-10 TESTED on the local PC (fake hardware, Jazzy) (table at the end).

## Idea
`move_group` plans a path for the planning group `arm`, checks it for collisions, and hands it to the `joint_trajectory_controller` through the `FollowJointTrajectory` action (Lesson 4). The RViz MotionPlanning panel and our scripts both talk to `move_group` through the same action, `/move_action`.

```text
RViz panel / script --/move_action--> move_group (OMPL | Pilz, KDL, collision matrix)
                                          |  FollowJointTrajectory
                                          v
                              joint_trajectory_controller --> mock_components
```

## Files
```text
simple_arm_moveit_config/
  config/simple_arm.srdf                      GENERATED: group arm, 5 named states (home, ready, left, right, forward), collision matrix
  config/kinematics.yaml                      KDL for group arm (default)
  config/kinematics_pick_ik.yaml              pick_ik for group arm (launch with kinematics:=pick_ik)
  config/joint_limits.yaml                    ONLY acceleration (PLACEHOLDER) + default scaling 0.2
  config/pilz_cartesian_limits.yaml           PLACEHOLDER, used from Lesson 8
  config/moveit_controllers.yaml              maps to joint_trajectory_controller / follow_joint_trajectory
  config/ompl_planning.yaml, pilz_industrial_motion_planner_planning.yaml   copied from the irb1200 reference
  launch/move_group.launch.py                 move_group (+ RViz); URDF expanded with mode:=fake; argument kinematics:=kdl|pick_ik
  launch/demo.launch.py                       simple_arm_control/fake.launch.py + move_group (+ RViz)
  rviz/moveit.rviz                            standard MoveIt layout (Panda template): Displays, Trajectory, PlanningScene, MotionPlanning; group arm, fixed frame world, scaling 0.2
  scripts/generate_collision_matrix.py        bootstrap + sampling of the collision matrix
  scripts/check_moveit.py                     Lesson 5 check
  scripts/moveit_helper.py                    shared helper: SRDF poses, FK, plan-only requests, metrics, obstacle box (Lessons 6+)
  scripts/check_planning.py                   Lesson 6 check (see PLANNING_BASICS.md)
  scripts/check_ik.py                         Lesson 7 check (see IK_AND_SINGULARITIES.md)
  scripts/check_cartesian.py                  Lesson 8 check (see CARTESIAN_MOTION.md)
  scripts/go_a_b_home.py                      Lesson 9 moveit_py script: A, B, home (see SCRIPTING.md)
  scripts/check_scripting.py                  Lesson 9 check
  scripts/regenerate_matrix.sh                Lesson 10: rebuild the SRDF collision matrix after a design change
  scripts/run_all_checks.sh                   Lesson 10: every check (Lessons 1-9), one summary table
  launch/script.launch.py                     runs a moveit_py script with the move_group parameters
```

## Lesson 5: what was set up
- **Group `arm`:** a chain from `base_link` to `tool_tcp` (6 joints). Named states `home` (all zero) and `ready` = [0, 0.4, 0.4, 0, 0.7, 0] (arbitrary, inside the limits); Lesson 6 added `left`, `right`, `forward` (table in [PLANNING_BASICS.md](PLANNING_BASICS.md)). FK of `tool_tcp` at `ready` = (0.4019, 0, 0.6403) m, equal to the Lesson 2 formula.
- **No virtual joint:** the URDF root is already the massless `world` link (Lesson 3), so MoveIt's planning frame is `world` and `base_link` sits at its origin.
- **Planners:** OMPL (default) and Pilz (`PTP`, `LIN`, `CIRC`). Default velocity and acceleration scaling 0.2. The Pilz pipeline has the `ValidateSolution` response adapter (added in Lesson 6): without it Pilz reported SUCCESS for a path through an obstacle.
- **Limits:** position and velocity limits are read from the URDF `<limit>` tags, so `joint.yaml` stays the only source. `joint_limits.yaml` adds only acceleration, which the URDF cannot hold: all values are PLACEHOLDERS (3 rad/s² for joints 1-3, 5 rad/s² for 4-6). TESTED: planning `joint_1` to 2.0 rad at full scaling peaks at 2.000 rad/s = the `joint.yaml` limit.
- **Controller mapping:** must equal ros2_control: `joint_trajectory_controller`, action `follow_joint_trajectory`.

## Collision matrix (SRDF)
The planner checks every link pair that is not disabled. Pairs that can never touch, and neighbours that always overlap at their joint, are disabled to save time and avoid false collisions.
- **Method:** `generate_collision_matrix.py` samples 3000 random joint states (seed 1) and asks `/check_state_validity` which pairs touch. Policy: touching in >= 95% of samples -> `Always`, never -> `Never`, sometimes -> KEPT (still checked). Neighbours connected by a joint are `Adjacent` (found from the URDF graph; the colour-only child links have no collision shape and are skipped).
- **Result (TESTED):** 6 Adjacent + 12 Never; kept: `link_3`-`link_5` (14.7% of samples), `link_3`-`link_6` (13.5%), `link_4`-`link_6` (8.7%). 14.7% of random states are invalid: those are the real fold-back poses (elbow and wrist folded onto each other).
- **A lesson from the first run:** `base_link`-`link_2` collided in 34% of samples (44% invalid states). Cause: the Lesson 3 collision cylinder of `link_2` was fitted to the joint drum (r = 0.058) and dipped 8 mm into the base when the arm lay horizontal, which would make the FK worksheet pose P1 invalid. Fix at the source: `link_2` radius 0.048 in `link.yaml` (fits the arm bar), then re-sample.
- **Regenerate after ANY change to link lengths or collision shapes (Lesson 10):**
```bash
cd ~/work_ros2/simple_arm_ws && source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 run simple_arm_moveit_config generate_collision_matrix.py --bootstrap --out src/simple_arm_moveit_config/config/simple_arm.srdf
ros2 launch simple_arm_moveit_config demo.launch.py rviz:=false        # terminal 1, wait ~10 s
ros2 run simple_arm_moveit_config generate_collision_matrix.py --samples 3000 --out src/simple_arm_moveit_config/config/simple_arm.srdf   # terminal 2
# stop terminal 1 and start it again so move_group reloads the new SRDF; rebuild if the SRDF was a new file
```

## How to use
```bash
source /opt/ros/jazzy/setup.bash && source ~/work_ros2/simple_arm_ws/install/setup.bash
ros2 launch simple_arm_moveit_config demo.launch.py          # fake hardware + move_group + RViz
```
In RViz (MotionPlanning panel): Planning tab -> Goal State `ready` -> Plan & Execute. Then Goal State `home` -> Plan & Execute.

## Check (done when: plan and execute work)
```bash
ros2 launch simple_arm_moveit_config demo.launch.py rviz:=false     # terminal 1
ros2 run simple_arm_moveit_config check_moveit.py                   # terminal 2, expect ALL PASSED
```
TESTED output: `compute_fk` tool_tcp @ ready = (0.4019, 0.0000, 0.6403); OMPL plan; Pilz PTP plan; planned joint_1 peak speed 2.000 rad/s = joint.yaml; execute to `ready` (error 9e-5 rad); MoveIt FK == TF tool_tcp (0.058 mm); back to `home`; a 10 cm box on the `ready` tool pose makes planning fail (code 99999), and planning works again after removal. 13/13 PASS.

## Log lines you will see (not bugs)
- `Link ... has visual geometry but no collision geometry` for the colour-only child links and `tool_tcp`: they are cosmetic; the real links have collision shapes.
- `No 3D sensor plugin(s) defined for octomap updates`: no depth camera yet (Lesson 11-12).
- `Cannot infer URDF/SRDF from ...` (Python launch helper) and `Action server: /recognize_objects not available` (RViz panel): harmless.
- RViz warns about a plugin namespace collision (`InteractiveMarkerDisplay`): known MoveIt/RViz noise.

## Pitfalls
- `--symlink-install` does not link files added after the last build: rebuild after adding an SRDF or YAML.
- Only `robot_state_publisher` (in `simple_arm_control`) publishes `/robot_description`; `move_group` is started with `publish_robot_description: false`.
- Launch arguments are global: the control include is wrapped in `GroupAction(scoped=True)` so its `rviz:=false` does not switch RViz off.
- `ready` is only valid while it stays collision-free: re-run `check_moveit.py` after changing the model.
- Stop launches by PID (Ctrl+C), not `pkill -f`.

## Known gaps / UNVERIFIED
- Clicking Plan & Execute in the RViz panel was not done by me (no GUI automation). TESTED: the panel opens with group `arm`, scaling 0.20 and the standard layout (screenshot of the RViz window); the same action is tested by `check_moveit.py`.
- `rviz_visual_tools` is not installed, so its panel and marker display are left out of the standard layout.
- Acceleration limits and Pilz Cartesian limits are PLACEHOLDERS.
- The collision matrix is sampled (3000 states): rare poses could be missed. Collision shapes are one cylinder per link.

## Lesson 6: planning basics (TESTED)
See [PLANNING_BASICS.md](PLANNING_BASICS.md): 5 named poses planned, joint vs pose goal, OMPL vs Pilz PTP, scaling, obstacle. Check: `ros2 run simple_arm_moveit_config check_planning.py` with `demo.launch.py rviz:=false` running.

## Lesson 7: IK and singularities (TESTED)
See [IK_AND_SINGULARITIES.md](IK_AND_SINGULARITIES.md): KDL vs pick_ik (`kinematics:=` launch argument), 8 solutions for one pose, an unreachable pose (beyond reach, and reachable point with the wrong tool direction), singular poses from the Jacobian. Check: `ros2 run simple_arm_moveit_config check_ik.py`.

## Lesson 8: Cartesian motion (TESTED)
See [CARTESIAN_MOTION.md](CARTESIAN_MOTION.md): `compute_cartesian_path` vs Pilz LIN, 20 cm lines, fraction, obstacle, singularity. Check: `ros2 run simple_arm_moveit_config check_cartesian.py`.

## Lesson 9: scripting (TESTED)
See [SCRIPTING.md](SCRIPTING.md): `moveit_py` script `go_a_b_home.py` run with `script.launch.py`. Check: `ros2 run simple_arm_moveit_config check_scripting.py` (the arm moves).

## Lesson 10: customize (TESTED)
See [CUSTOMIZE.md](CUSTOMIZE.md): change lengths in `joint.yaml`, `regenerate_matrix.sh`, `run_all_checks.sh`. `moveit_helper.design()` gives reach, inner limit and home height from `joint.yaml` for the checks.
| Lesson | Content |
|---|---|
| 8 Cartesian motion | `compute_cartesian_path`, Pilz LIN, 20 cm line, path fraction |
| 9 Scripting | `moveit_py` or MoveGroupInterface in `scripts/`: A, B, home |
| 10 Customize | change lengths in `joint.yaml` / `link.yaml`, re-run the matrix and all checks |
