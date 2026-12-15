# simple_arm_mtc

Pick the cube and place it as one MoveIt Task Constructor task (simulation only). Lesson text: `docs/08_task_constructor.md`.

| File | Content |
|---|---|
| `src/pick_place_task.cpp` | the task (stages, containers, solvers); structure from `irb1200_mtc` |
| `config/task.yaml` | place spot, approach distances, finger positions, speeds |
| `launch/stack.launch.py` | Gazebo (or `sim:=false` fake) + MoveIt with the execution capability + detector |
| `launch/pick_place.launch.py` | the task node; `execute`, `use_vision`, `cube_x/y/yaw`, `place_x/y`, `use_sim_time`, `keep_alive` |

Status: TESTED in Gazebo (headless): 10 of 10 random picks (seeds 1 and 2; test script since removed). See `CLAUDE.md`.

## Develop: your own task
**Without code:** give the task other places. Start the stack, then:
```bash
ros2 launch simple_arm_mtc stack.launch.py sim:=false                 # terminal 1: fake hardware, no Gazebo
ros2 launch simple_arm_mtc pick_place.launch.py execute:=true cube_x:=0.40 cube_y:=-0.10 place_x:=0.40 place_y:=0.10
```
| Argument | Meaning |
|---|---|
| `execute` | `false` (default) only plans: use it first |
| `cube_x`, `cube_y`, `cube_yaw`, `cube_size` | where the object is and how big |
| `place_x`, `place_y` | where to put it |
| `obstacles:="x,y;x,y"` | other cubes to avoid |
| `end_joints:="j1,j2,j3,j4,j5,j6"` | where the arm waits afterwards (default: `home`) |
| `use_vision`, `use_sim_time` | `true` with Gazebo to take the cube pose from the camera |

**With code:** the task is the list of stages in `createTask()` in `src/pick_place_task.cpp`. Example: also visit the pose `ready`
before going home. Add this just before the last block (the one with `"go home"`):
```cpp
  {
    auto s = std::make_unique<mtc::stages::MoveTo>("go to ready", sampling);
    s->setGroup("arm");
    s->setGoal("ready");
    task.add(std::move(s));
  }
```
```bash
cd ~/work_ros2/simple_arm_ws && colcon build --symlink-install --packages-select simple_arm_mtc && source install/setup.bash
```
| You want | Stage type to copy |
|---|---|
| move to a named pose or joint values | `MoveTo` |
| straight line up, down or sideways | `MoveRelative` with the `line` solver (see `vertical`) |
| plan between two parts of the task | `Connect` |
| attach, detach, allow a contact | `ModifyPlanningScene` |
| open or close the gripper | `gripperTo` |

`ERROR` lines about `ValidateSolution` during planning are candidates that were rejected; the `RESULT:` line decides.
A failed plan prints the solutions per stage and the reason: read it from the top, at the first stage with 0.
Objects the arm must avoid are added in `setupScene()`.

## Tune (`config/task.yaml`, applied at the next run)
| Value | Raise it | Lower it |
|---|---|---|
| `arm_scaling` (0.2) | faster free moves; in Gazebo too fast aborts | slower, calmer |
| `line_scaling` (0.1) | faster approach and lift | gentler |
| `gripper_scaling` (0.1) | the action may end before a stall is reported | slower closing |
| `approach_min` / `approach_max` (0.06 / 0.10) | some places have no solution | less clearance above the object |
| `open_position` (0.03) | wider fingers, may hit neighbours; keep below 0.035 | fingers may not clear the object |
| `close_position` (0.020) | weaker or no grip | harder squeeze |
