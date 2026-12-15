# Lesson 11: Build your own world, task and settings

**Goal:** change the project yourself. Each package README has the details; this page is the map.

## Where to start
| You want to | Read |
|---|---|
| make a new Gazebo world or add objects | [simple_arm_sim](../src/simple_arm_sim/README.md) |
| write a motion script or add a named pose | [simple_arm_moveit_config](../src/simple_arm_moveit_config/README.md) |
| make a pick-and-place task | [simple_arm_mtc](../src/simple_arm_mtc/README.md) |
| change the arm itself | [simple_arm_description](../src/simple_arm_description/README.md) |
| change the game | [simple_arm_tictactoe](../src/simple_arm_tictactoe/README.md) |
| detect another marker or object | [simple_arm_vision](../src/simple_arm_vision/README.md) |
| tune the controllers | [simple_arm_control](../src/simple_arm_control/README.md) |
| make one launch for your project | [simple_arm_bringup](../src/simple_arm_bringup/README.md) |

## Work in this order
1. **World:** put the objects where the arm can reach them.
2. **Model check:** `check_model.py`, if you changed the arm.
3. **Task on fake hardware:** quick, no physics. Plan first, execute second.
4. **Task in Gazebo:** now gravity, contact and the camera matter.
5. **Tune one value at a time** and write down what changed.

## When to rebuild
| Change | Do |
|---|---|
| edit an existing YAML, Python or launch file | restart the launch (with `--symlink-install`) |
| add a new file, or edit C++ | `colcon build --symlink-install --packages-select <package>` |
| `joint.yaml` lengths or `link.yaml` radius | rebuild, then `regenerate_matrix.sh` |
| `tictactoe.yaml` | `make_tictactoe_world.py` |

## Tuning by symptom
| Symptom | First thing to try |
|---|---|
| goal aborts in Gazebo (path tolerance) | lower velocity scaling |
| no IK / no solution | move the object closer (x 0.34 to 0.46), check the tool direction |
| MTC: `eef in collision` at the grasp | open the fingers more (`open_position`) |
| MTC: `min_fraction not met` | lower `approach_min` |
| fingers close but the object stays | lower `close_position`; check the friction of the object |
| board cells read `?` | arm in the way, light, or `config/vision.yaml` limits |
| stack not ready in time | raise the delays in `bringup_common.py` |
