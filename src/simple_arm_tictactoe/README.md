# simple_arm_tictactoe

Play TicTacToe against the arm in Gazebo (simulation only). Built step by step: 1 world (`simple_arm_sim`), **2 reach test**,
3 move one piece, 4 board vision, 5 game logic, 6 game loop, 7 launch and lesson page.

## Step 2: reach test (planning only, nothing moves)
```bash
ros2 launch simple_arm_moveit_config demo.launch.py gripper:=true rviz:=false
ros2 run simple_arm_tictactoe check_reach.py        # second terminal; expected: RESULT: PASS
```
For every cell and supply slot, with all other spots occupied: tool-down IK at the grasp, a straight 6 cm line down to it
and a path from home. TESTED (fake hardware): 19 of 19 spots in both finger directions.
Fingers open to 2.2 cm each (`config/game.yaml`): 11 mm to the next piece; at 3.5 cm the neighbours are hit.

Not covered: carrying a held piece between two spots (step 3), Gazebo physics.

## Step 3: move one piece (Gazebo, the arm moves)
```bash
ros2 launch simple_arm_mtc stack.launch.py world:=tictactoe vision:=false     # wait ~50 s
ros2 run simple_arm_tictactoe check_move.py                                   # second terminal; expected: RESULT: PASS
```
`scripts/mover.py` runs the MTC pick and place for one piece, with the other pieces as collision objects. The check fills the
board (9 moves) and judges from Gazebo. TESTED (headless): 9 of 9 within 0.4 mm of the cell centre, no neighbour moved.
Between moves the arm waits low beside the table (`rest_joints` in `config/game.yaml`), not at `home`.
The robot is told nominal positions; nothing is read from the camera yet (step 4).
