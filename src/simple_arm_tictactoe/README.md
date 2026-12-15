# simple_arm_tictactoe

Play TicTacToe against the arm in Gazebo (simulation only). Built step by step: 1 world (`simple_arm_sim`), **2 reach test**,
3 move one piece, 4 board vision, 5 game logic, 6 game loop, 7 launch and lesson page.

The test scripts of steps 2, 3, 4 and 6 were removed (2026-12-15); their results below are from before that.

## Play
```bash
ros2 run simple_arm_tictactoe play.py --level easy      # starts the simulation itself; lesson: docs/09_tictactoe.md
```

## Step 2: reach test (planning only, nothing moves)
```bash
ros2 launch simple_arm_moveit_config demo.launch.py gripper:=true rviz:=false
```
For every cell and supply slot, with all other spots occupied: tool-down IK at the grasp, a straight 6 cm line down to it
and a path from home. TESTED (fake hardware): 19 of 19 spots in both finger directions.
Fingers open to 2.2 cm each (`config/game.yaml`): 11 mm to the next piece; at 3.5 cm the neighbours are hit.

Not covered: carrying a held piece between two spots (step 3), Gazebo physics.

## Step 3: move one piece (Gazebo, the arm moves)
```bash
ros2 launch simple_arm_mtc stack.launch.py world:=tictactoe vision:=false     # wait ~50 s
```
`scripts/mover.py` runs the MTC pick and place for one piece, with the other pieces as collision objects. TESTED (headless, filling the board): 9 of 9 within 0.4 mm of the cell centre, no neighbour moved.
Between moves the arm waits low beside the table (`rest_joints` in `config/game.yaml`), not at `home`.
The robot is told nominal positions; nothing is read from the camera yet (step 4).

## Step 4: the camera reads the board
```bash
ros2 launch simple_arm_sim sim.launch.py world:=tictactoe gripper:=true
ros2 run simple_arm_tictactoe board_reader.py --ros-args -p use_sim_time:=true   # the node on its own
ros2 topic echo /tictactoe/board                                               # e.g. XO.OXO.X.  (cells 1..9)
```
`X` red, `O` blue, `.` bare table **seen**, `?` cannot tell (arm or shadow over the cell). A covered cell never reads as
empty. TESTED (headless): 22 of 22 boards (empty, random, full) equal to Gazebo's poses with seeds 1 and 2; arm over the
whole board or one side: covered cells `?`, none wrong. Colour thresholds (`config/vision.yaml`) fit this simulated
camera only. The arm over the board hides all nine cells, so read the board while it waits beside the table.


## Step 5: game logic (no ROS, no simulator)
```bash
python3 src/simple_arm_tictactoe/scripts/game.py hard          # play in the terminal (or: easy)
colcon test --packages-select simple_arm_tictactoe             # or: python3 -m pytest src/simple_arm_tictactoe/test
```
`hard` = minimax, never loses (tested against every possible opponent play, both symbols, either side starting).
`easy` = takes an immediate win, otherwise any free cell. `detect_move` turns a camera reading into your move and rejects
illegal changes (two pieces, wrong colour, a piece moved). TESTED: 11 unit tests pass.

## Step 6: play a game (Gazebo, the arm moves)
```bash
ros2 launch simple_arm_mtc stack.launch.py world:=tictactoe vision:=false     # wait ~50 s
ros2 run simple_arm_tictactoe play.py --level easy --first you                # second terminal
```
You are O (blue), the robot is X (red). Type a cell number: your piece appears there (instead of your hand), the camera
reads it, then the arm places a red piece. `scripts/match.py` accepts a move only if the camera reads the expected board;
otherwise the game stops with the reason. TESTED (headless, seed 2): 4 complete games, robot pieces within 0.4 mm, both
injected faults noticed; `play.py` with typed input. Gazebo sometimes lets a `set_pose` call time out (1 in 300
measured): retried. About 20 s per robot move.

## Develop: change the game
| You want | Edit |
|---|---|
| a new difficulty | `choose()` in `scripts/game.py`, the `--level` choices in `scripts/play.py` and in `simple_arm_bringup/launch/lesson14_tictactoe.launch.py`; add a test in `test/test_game.py` |
| another board game on the same pieces | rules in `scripts/game.py`; the turn loop is `scripts/match.py` |
| another board size or place | `simple_arm_sim/config/tictactoe.yaml`, then `ros2 run simple_arm_sim make_tictactoe_world.py`. `board.py`, the reader and the rules assume 3x3 |
| your own moves in a script | `mover.move(from_xy, to_xy, others)` in `scripts/mover.py` picks and places one piece |

After editing: `colcon test --packages-select simple_arm_tictactoe`.

## Tune
| File | Value | Note |
|---|---|---|
| `config/game.yaml` | `open_position` (0.022), `close_position` (0.010), `approach` | 0.035 hits the neighbouring pieces |
| `config/game.yaml` | `rest_joints` | keep the arm out of the camera's view of the board |
| `config/vision.yaml` | `table_grey`, `grey_tolerance`, colour count `min_colour_pixels`, `min_table_part` | cells read `?`: check the light and these limits |
| `config/vision.yaml` | `roi` (0.7) | 0.8 let the grid lines in |
| `config/vision.yaml` | `stable_frames` (5) | more: steadier but slower |
