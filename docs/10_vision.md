# Lesson 10: Vision with one overhead camera

**Goal:** turn camera pictures into facts the robot can use: *where is the cube?* and *what is on the board?*
Simulation only.

Every terminal:
```bash
source /opt/ros/jazzy/setup.bash && source ~/work_ros2/simple_arm_ws/install/setup.bash
export ROS_DOMAIN_ID=77
```

## 1. The camera
A fixed camera at (0.40, 0, 0.80) looks straight down (`simple_arm_sim/config/cell.yaml`). It is not on the arm.

| Topic | Holds |
|---|---|
| `/camera/image_raw` | 640x480 `rgb8` picture, 15 Hz |
| `/camera/camera_info` | camera matrix `K` (fx = 554.4 pixels) and distortion `D` (zero in simulation) |

Image **up** is world **+x**, image **right** is world **-y**. Both topics are read with sensor-data QoS.

**From metres to pixels:** `pixels = fx * size / distance`. The cube's marker (0.0375 m) is 0.55 m below the camera:
554.4 x 0.0375 / 0.55 = **38 pixels**. A small target means little precision, which matters in part 2.

Two things every vision program needs:
- **`K`**, to turn a pixel into a ray (or a point into a pixel).
- **TF** from the camera frame (`camera_optical_frame`) to the robot, to turn that ray into a place the arm can reach.

## 2. Two ways to see
| | Cube with a marker | TicTacToe board |
|---|---|---|
| question | where is it, and how is it turned? | what is in each of 9 known squares? |
| method | ArUco marker (OpenCV) | count coloured pixels |
| direction | picture → world | world → picture |
| output | pose in `base_link` | nine characters |
| package | `simple_arm_vision` | `simple_arm_tictactoe` |

Use a marker when you do not know where the object is. When you already know **where to look**, checking a square is simpler.

## 3. Find the cube (ArUco)
```text
picture → marker corners → pose in the camera frame → base_link (TF at the picture's time) → cube centre
        → /vision/cube_pose  and a box "cube" in the MoveIt planning scene
```
```bash
ros2 launch simple_arm_sim sim.launch.py headless:=true                                       # terminal 1
ros2 launch simple_arm_moveit_config move_group.launch.py rviz:=false use_sim_time:=true      # terminal 2
ros2 launch simple_arm_vision vision.launch.py                                                # terminal 3
ros2 topic echo /vision/cube_pose --once                                                      # terminal 4
ros2 run rqt_image_view rqt_image_view /vision/debug_image                                    # terminal 4: the picture
```
Or everything in one launch: `ros2 launch simple_arm_bringup lesson12_vision.launch.py`.

![marker found](images/lesson12_debug_image.png)

**Check** (moves the cube in Gazebo and puts it back):
```bash
ros2 run simple_arm_vision check_vision        # expected: RESULT: PASS
```

**The accuracy lesson.** The marker size alone gave a height 14.5 mm wrong: at 38 pixels wide, one pixel is 2.6 % of the
distance. The fix is to intersect the camera ray with the **known** table height. The error drops below 1 mm, but the height
is now *assumed*, not measured. See the difference with `vision.launch.py use_height_prior:=false`.

Settings are in `simple_arm_vision/config/vision.yaml`.

## 4. Read the board (colour)
The squares are known, so the program projects each one **into** the picture and looks at the pixels inside it.
```text
cell centre (world) → four corners → TF + K → square in the picture → count red, blue and bare-table pixels
```
| Symbol | Meaning | Rule |
|---|---|---|
| `X` | red piece | enough red pixels, not enough blue |
| `O` | blue piece | enough blue pixels, not enough red |
| `.` | empty | no piece colour, and at least 95 % bare table |
| `?` | cannot tell | anything else: arm, shadow, part hidden |

The result is published only when 5 frames in a row agree. Cells are numbered as the camera sees them:
```text
1 2 3     far row
4 5 6
7 8 9     near the robot
```
```bash
ros2 launch simple_arm_sim sim.launch.py world:=tictactoe gripper:=true headless:=true        # terminal 1
ros2 run simple_arm_tictactoe board_reader.py --ros-args -p use_sim_time:=true                # terminal 2
ros2 topic echo /tictactoe/board --once                                                       # terminal 3: data: '.........'
ros2 run rqt_image_view rqt_image_view /tictactoe/debug_image                                 # terminal 3: the picture
```
The game (`play.py`) has its own copy of this reader, so you do not need to start one to play.

**Check** (teleports pieces, then **moves the simulated arm** over the board):
```bash
ros2 run simple_arm_tictactoe check_board.py   # expected: RESULT: PASS
```

Colour limits are in `simple_arm_tictactoe/config/vision.yaml`. They are **PLACEHOLDERS** that fit this simulated camera and
its lighting only.

## 5. Rules worth keeping
- **Publish nothing rather than something old.** When the marker is hidden, no pose is sent.
- **"Cannot see" is not "empty".** A covered cell reads `?`, never `.`.
- **Use the picture's time** in the TF lookup, not "latest".
- **Look from outside the work area.** The arm over the board hides it, so the game reads while the arm waits beside the table.
- **Check against the truth.** In simulation, Gazebo knows the real poses; both checks compare with them.

## 6. When it does not work
| Symptom | Look at |
|---|---|
| no pose and no board | is the simulation running, in the same `ROS_DOMAIN_ID`? |
| `ros2 topic hz` prints nothing for the camera | cause not investigated; `check_sim.py` receives 15 Hz |
| marker not found | open `/vision/debug_image`: is the whole marker in view? |
| empty cells read `?` | the examined square touches the grid lines: `roi` in `vision.yaml` |
| `?` on every cell | the arm is over the board, or the colour limits do not fit the picture |

**Unverified:** a real camera and its calibration, other lighting, a partly hidden or tilted marker, pieces on a grid line or stacked.

## Exercises
1. Move the cube in `cell.yaml`. Predict its pixel position, then check in the picture.
2. Run `check_vision` with `use_height_prior:=false`. Why is x, y still good while z is not?
3. Set `roi` to 0.8 and rebuild. Which cells change, and why?
4. Add a third colour (green) to `classify`. What else must change?
