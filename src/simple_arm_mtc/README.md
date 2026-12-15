# simple_arm_mtc

Pick the cube and place it as one MoveIt Task Constructor task (simulation only). Lesson text: `docs/08_task_constructor.md`.

| File | Content |
|---|---|
| `src/pick_place_task.cpp` | the task (stages, containers, solvers); structure from `irb1200_mtc` |
| `config/task.yaml` | place spot, approach distances, finger positions, speeds |
| `launch/stack.launch.py` | Gazebo (or `sim:=false` fake) + MoveIt with the execution capability + detector |
| `launch/pick_place.launch.py` | the task node; `execute`, `use_vision`, `cube_x/y/yaw`, `place_x/y`, `use_sim_time`, `keep_alive` |

Status: TESTED in Gazebo (headless): 10 of 10 random picks (seeds 1 and 2; test script since removed). See `CLAUDE.md`.
