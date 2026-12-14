# Lesson 9: Play TicTacToe against the arm

**Goal:** join everything from the earlier lessons into one program that sees, decides and acts, and that checks its own work.
Simulation only.

```bash
source /opt/ros/jazzy/setup.bash && source ~/work_ros2/simple_arm_ws/install/setup.bash
ros2 run simple_arm_tictactoe play.py --level easy        # or hard; --first robot; --headless
```
One command: it starts Gazebo and MoveIt (about 1 minute), plays, and stops them when you quit. You are blue **O**, the robot is
red **X**. Cells are numbered as the camera sees them: 1 2 3 is the row farthest from the robot.

![camera view](images/tictactoe_camera.png)

## 1. One turn
```text
you type 5 --> your piece appears in cell 5 --> camera reads "....O...." --> game accepts the move
robot: minimax picks a cell --> MTC picks a red piece and places it --> camera reads the board again
       the reading must equal the expected board, else the game STOPS
```

| Part | File (package `simple_arm_tictactoe`) | Lesson it builds on |
|---|---|---|
| world, pieces | `simple_arm_sim/config/tictactoe.yaml` (the `.sdf` is generated) | 3 simulation |
| reach test | `scripts/check_reach.py` | 4 kinematics |
| pick and place | `scripts/mover.py` + `simple_arm_mtc` | 7 gripper, 8 MTC |
| board reading | `scripts/board_reader.py`, `board_vision.py`, `config/vision.yaml` | 3 camera |
| rules and choice | `scripts/game.py` | - |
| game loop | `scripts/match.py`, `play.py` | all |

## 2. Ideas worth teaching
- **Never trust "success".** MoveIt reports SUCCESS when the motions ran, not when a piece arrived. The camera checks every move.
- **"Cannot see" is not "empty".** A cell reads `.` only when bare table is seen. With the arm over it, it reads `?`.
- **Wait out of the way.** The arm rests low in front of the board (`rest_joints`, `config/game.yaml`), so all cells stay visible.
- **Gripper fits the task.** Fingers open to 2.2 cm, not to the limit: 11 mm to the next piece.
- **Perfect play.** `hard` is minimax and never loses; `easy` takes a win but otherwise plays at random.

## 3. Failures we really had
| Symptom | Cause | Fix |
|---|---|---|
| empty cells read `?` | the examined square was 80 % of the cell; grid lines got in (2-8 %) | 70 % (`roi`) |
| arm "home" stood over nothing useful between moves | upright pose, far from the board | a waiting pose beside the table |
| a game could not reset its pieces | Gazebo `set_pose` timed out (1 call in 300) | try up to 3 times |

## 4. Check it (each needs the simulation named in the package README)
| Check | Proves | Expected |
|---|---|---|
| `check_tictactoe_world.py` (`simple_arm_sim`) | pieces rest in place, camera sees the colours | `RESULT: PASS` |
| `check_reach.py` | every cell and supply slot can be grasped, neighbours present | 19 of 19 |
| `check_move.py` | nine real moves fill the board | within 5 mm, no neighbour moves |
| `check_board.py` | camera reading equals Gazebo; covered cells `?` | 22 of 22 boards |
| `colcon test --packages-select simple_arm_tictactoe` | rules; hard never loses | 11 tests pass |
| `check_game.py` | whole games, and two injected faults are noticed | `RESULT: PASS` |

**Measured (Gazebo headless):** placed within 0.4 mm, about 20 s per robot move.
**Unverified:** a person playing with the Gazebo window, a real camera or robot, other lighting, pieces placed by hand on a
grid line.

## Exercises
1. Set `open_position` to 0.035 and run `check_reach.py`. Which spots fail, and why?
2. Change `rest_joints` to a pose over the board. What does the camera report, and what does the game do?
3. Add a level `medium` to `game.py`: always block your win. Write its test first.
4. The robot's supply has five pieces. Make the arm put all pieces back after a game, instead of the instant reset.
