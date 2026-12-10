# Lesson 9 — Scripting the arm with `moveit_py`

**Goal:** stop clicking in RViz and make the arm do the same thing every time from a script.
**Check (done when):** the script goes to A, B, home repeatably.
```bash
source /opt/ros/jazzy/setup.bash && source ~/work_ros2/simple_arm_ws/install/setup.bash
ros2 launch simple_arm_moveit_config demo.launch.py rviz:=false                       # terminal 1: controllers + move_group
ros2 launch simple_arm_moveit_config script.launch.py script:=go_a_b_home.py cycles:=3  # terminal 2: the lesson script (the arm MOVES)
ros2 run simple_arm_moveit_config check_scripting.py                                    # the check (runs the script twice, see below)
```

## 1. Which API
| | `moveit_py` (used here) | C++ `MoveGroupInterface` |
|---|---|---|
| Installed on this PC | yes (`ros2 pkg list \| grep moveit_py`) | yes (`moveit_ros_planning_interface`) |
| Language | Python | C++ |
| Talks to | its **own copy** of the planning scene and planners inside the script process | the running `move_group` |
| Execution | uses the same `joint_trajectory_controller` action | same |
Our earlier check scripts (Lessons 5-8) talk to `move_group` through its action and services; that is the low-level view of the same thing. I only used `moveit_py`; the C++ API is UNVERIFIED here.

## 2. What it takes to start
`moveit_py` needs the **same parameters as move_group** (URDF, SRDF, kinematics, pipelines, controllers) given to the script node. `launch/script.launch.py` builds them with `MoveItConfigsBuilder` and runs the script with node name `moveit_py`. Two details that cost me time:
- `planning_pipelines` must be a dict `{pipeline_names: [...]}` for `moveit_py`, but `MoveItConfigsBuilder` gives a plain list (what `move_group` wants). Without the fix: `Failed to load planning pipelines from parameter server`.
- a `plan_request_params` block is needed for defaults (the script overrides pipeline and planner).

Lines in the log that look bad but are harmless here: `Link ... has visual geometry but no collision geometry` (our cosmetic colour links, by design) and `No 3D sensor plugin(s) defined for octomap updates` (we have no octomap).

## 3. The script, step by step (`scripts/go_a_b_home.py`)
1. `MoveItPy(node_name="moveit_py")` and `get_planning_component("arm")`.
2. Plan parameters: Pilz `PTP`, scaling 0.3.
3. A and B are **tool poses** (tool pointing down) in `POSES`. IK is solved **once** for each from a fixed seed and checked with FK (`Mover.solve_ik`). If a pose has no IK solution, the script says so and fails.
4. Loop: for A, B, home: `set_start_state_to_current_state()` → `set_goal_state(...)` → `plan()` → `execute()`. Every call result is tested: a failed plan or execution returns `False`.
5. After every stop the tool position is read back and compared with the target (2 mm); repeatability = largest distance between visits of the same stop.
6. Exit code 0 only if everything passed.

## 4. A bug found by running it again and again
First version: give the pose goal straight to Pilz PTP. Over 18 runs of 3 cycles, 3 runs ended in `RESULT: FAIL`: the log said `Unable to find IK solution` / `NO_IK_SOLUTION` for the **first move, from `home`**. `home` is a singular pose (Lesson 7), where numeric IK is least reliable, and Pilz solves IK again at every move. The script reported it correctly (it did not pretend success), but it was not repeatable. Fix: solve IK once with a fixed seed, then move to joint goals. After the fix: 15 of 15 runs of 3 cycles PASS (before: 3 failures in 18 runs), and the check passes. That also guarantees the same joint solution at every visit. A retry loop would hide the problem and could pick another one of the 8 solutions (Lesson 7).

## 5. The check (`check_scripting.py`) does not trust the script
It runs the script itself and records `/joint_states`, then computes FK on the samples:
1. exit code 0 and `RESULT: PASS` (3 cycles);
2. the tool visits A and B 3 times each within 1 mm in the order A, B, home, A, B, home, ...;
3. visits agree within 0.5 mm and the arm ends at home;
4. negative test: B unreachable (0.9, 0, 0.5): the script must exit non-zero and print `RESULT: FAIL`.

`ros2 launch` does not pass on the script's exit code, so the check reads it from the launch message (`process has died ... exit code N` / `finished cleanly`).

## 6. moveit_py quirk on this PC
At normal interpreter exit the script crashed with a segmentation fault (exit code -11), with or without `MoveItPy.shutdown()`, after all work and prints were done. I did not find the cause. The script leaves with `os._exit(code)` from inside `main()` (the C++ objects must not be destroyed first). It is a workaround, not a fix.

## TESTED (local PC, fake hardware, Jazzy)
`check_scripting.py` RESULT: PASS (3 runs of the final version, each: 3 cycles, A and B within 0.000 mm of target and of each other, ends at home, negative test fails as required); Lessons 5-8 checks re-run PASS. UNVERIFIED: C++ `MoveGroupInterface`, Gazebo, RViz view of the run.

## Exercises
1. Add a third point C and a Cartesian move (`Arm.cartesian` in `moveit_helper.py`, Lesson 8) between A and B. What changes in the path?
2. Switch the planner to OMPL (`planning_pipeline = "ompl"`, `planner_id = "RRTConnectkConfigDefault"`). Is the tool position at the stop still repeatable? Is the path between stops?
3. Put a box between A and B (Lesson 6 helper). Which planner still works?
4. Make the script read A and B from a YAML file given on the command line.
