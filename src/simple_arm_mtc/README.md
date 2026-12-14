# simple_arm_mtc

Pick the cube and place it as one MoveIt Task Constructor task (simulation only). Lesson text: `docs/08_task_constructor.md`.

| File | Content |
|---|---|
| `src/pick_place_task.cpp` | the task (stages, containers, solvers); structure from `irb1200_mtc` |
| `config/task.yaml` | place spot, approach distances, finger positions, speeds |
| `launch/stack.launch.py` | Gazebo (or `sim:=false` fake) + MoveIt with the execution capability + detector |
| `launch/pick_place.launch.py` | the task node; `execute`, `use_vision`, `cube_x/y/yaw`, `place_x/y`, `use_sim_time`, `keep_alive` |
| `scripts/check_mtc.py` | random picks judged from Gazebo's cube pose, plus an unreachable cube |

Status: TESTED in Gazebo (headless): `check_mtc.py` 10 of 10 (seeds 1 and 2). See `CLAUDE.md`.
