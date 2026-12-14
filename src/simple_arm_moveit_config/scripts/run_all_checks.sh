#!/usr/bin/env bash
# Lesson 10: run EVERY lesson check in order (1-9, 11, 12, 13, bringup) and print one summary table. The arm moves in steps 9.
#   bash run_all_checks.sh [--build]        --build first rebuilds the eight packages (symlink install)
# Each step starts what it needs (fake hardware, move_group, Gazebo), runs the check, stops what it started (by PID / process group).
# Logs: a new directory, printed at the end. Exit code 0 only if all steps pass.
set -o pipefail
set -m          # job control: every background job gets its own process group (see stop)
WS="${SIMPLE_ARM_WS:-$HOME/work_ros2/simple_arm_ws}"
LOG="$(mktemp -d)"
source /opt/ros/jazzy/setup.bash
if [[ "${1:-}" == "--build" ]]; then
  (cd "$WS" && colcon build --symlink-install --packages-select simple_arm_description simple_arm_control simple_arm_moveit_config simple_arm_sim simple_arm_vision simple_arm_bringup simple_arm_mtc simple_arm_tictactoe 2>&1 | tail -1)
fi
source "$WS/install/setup.bash"
declare -a NAMES RESULTS

record() {  # name, log, marker. The marker must START the line and no line may start with FAIL:
  # (an optional leading [node-N] is the ros2 launch prefix; check_scripting.py prints the inner script's "RESULT: PASS" indented inside the log, which an unanchored match counted).
  if grep -qE "^(\[[^]]*\] )?$3" "$2" && ! grep -qE "^ +FAIL |^FAIL " "$2"; then RESULTS+=("PASS"); else RESULTS+=("FAIL"); fi
  NAMES+=("$1")
}
# Stop a background launch AND everything it started. Two traps found the hard way:
#  - without `set -m` a background job of a script ignores SIGINT (the first version hung for 2 hours);
#  - SIGTERM to the launch alone leaves move_group / ros2_control_node running as orphans.
# So: `set -m` (each job = own process group), SIGINT to the launch (clean shutdown), then TERM and KILL to the whole group.
stop() {
  local pid=$1
  kill -INT "$pid" 2>/dev/null || true
  for _ in $(seq 1 20); do kill -0 "$pid" 2>/dev/null || break; sleep 1; done
  kill -TERM -- "-$pid" 2>/dev/null || true; sleep 3          # anything left in the group
  kill -KILL -- "-$pid" 2>/dev/null || true
  wait "$pid" 2>/dev/null || true; sleep 2
}

# L1/L3 model, L2 FK
ros2 run simple_arm_description check_model.py > "$LOG/1_3_model.log" 2>&1;            record "L1+L3 model, inertia, limits (check_model)" "$LOG/1_3_model.log" "RESULT: PASS"
ros2 launch simple_arm_description fk_check.launch.py > "$LOG/2_fk.log" 2>&1;           record "L2 forward kinematics (fk_check)" "$LOG/2_fk.log" "RESULT: PASS"

# L4 control
ros2 launch simple_arm_control fake.launch.py rviz:=false > "$LOG/4_fake.log" 2>&1 & PID=$!
sleep 10
ros2 run simple_arm_control check_control.py > "$LOG/4_control.log" 2>&1;              record "L4 ros2_control (check_control)" "$LOG/4_control.log" "RESULT: PASS"
stop $PID

# optional gripper (placeholder): model with --gripper, then controller + mimic finger on fake hardware
ros2 run simple_arm_description check_model.py --gripper > "$LOG/g_model.log" 2>&1;    record "Gripper model (check_model --gripper)" "$LOG/g_model.log" "RESULT: PASS"
ros2 launch simple_arm_control fake.launch.py rviz:=false gripper:=true > "$LOG/g_fake.log" 2>&1 & PID=$!
sleep 10
ros2 run simple_arm_control check_gripper.py > "$LOG/g_gripper.log" 2>&1;              record "Gripper controller (check_gripper)" "$LOG/g_gripper.log" "RESULT: PASS"
stop $PID

# MoveIt with the gripper: group gripper, open/closed, collision model with fingers (own demo: gripper:=true loads simple_arm_gripper.srdf)
ros2 launch simple_arm_moveit_config demo.launch.py rviz:=false gripper:=true > "$LOG/g_demo.log" 2>&1 & PID=$!
sleep 16
ros2 run simple_arm_moveit_config check_gripper_moveit.py > "$LOG/g_moveit.log" 2>&1;  record "Gripper in MoveIt (check_gripper_moveit)" "$LOG/g_moveit.log" "RESULT: PASS"
stop $PID

# L5-L9 MoveIt (one demo for all)
ros2 launch simple_arm_moveit_config demo.launch.py rviz:=false > "$LOG/demo.log" 2>&1 & PID=$!
sleep 14
ros2 run simple_arm_moveit_config check_moveit.py > "$LOG/5_moveit.log" 2>&1;          record "L5 MoveIt setup (check_moveit)" "$LOG/5_moveit.log" "ALL PASSED"
ros2 run simple_arm_moveit_config check_planning.py > "$LOG/6_planning.log" 2>&1;      record "L6 planning (check_planning)" "$LOG/6_planning.log" "RESULT: PASS"
ros2 run simple_arm_moveit_config check_ik.py > "$LOG/7_ik.log" 2>&1;                  record "L7 IK and singularities (check_ik)" "$LOG/7_ik.log" "RESULT: PASS"
ros2 run simple_arm_moveit_config check_cartesian.py > "$LOG/8_cartesian.log" 2>&1;    record "L8 Cartesian motion (check_cartesian)" "$LOG/8_cartesian.log" "RESULT: PASS"
ros2 run simple_arm_moveit_config check_scripting.py > "$LOG/9_scripting.log" 2>&1;    record "L9 scripting (check_scripting)" "$LOG/9_scripting.log" "RESULT: PASS"
stop $PID

# L11 Gazebo + camera (own launch; a private GZ_PARTITION is set by the launch file; headless = no window)
ros2 launch simple_arm_sim sim.launch.py headless:=true > "$LOG/11_sim.log" 2>&1 & PID=$!
sleep 30
ros2 run simple_arm_sim check_sim.py > "$LOG/11_check_sim.log" 2>&1;                    record "L11 Gazebo + camera (check_sim)" "$LOG/11_check_sim.log" "RESULT: PASS"
stop $PID

# Gazebo grasp: sim with the gripper + move_group (IK only) + check_grasp. GRASP_RUNS=N repeats it N times on the same sim.
ros2 launch simple_arm_sim sim.launch.py headless:=true gripper:=true > "$LOG/g_sim.log" 2>&1 & PID_SIM=$!
sleep 30
ros2 launch simple_arm_moveit_config move_group.launch.py rviz:=false use_sim_time:=true > "$LOG/g_mg.log" 2>&1 & PID_MG=$!
sleep 14
for i in $(seq 1 "${GRASP_RUNS:-1}"); do
  ros2 run simple_arm_sim check_grasp.py > "$LOG/g_grasp_$i.log" 2>&1;                  record "Gazebo grasp, close/lift/release (check_grasp) run $i" "$LOG/g_grasp_$i.log" "RESULT: PASS"
done
stop $PID_MG
stop $PID_SIM

# L12 vision: sim + move_group (planning scene) + detector + check_vision (the check moves the cube in Gazebo and puts it back)
ros2 launch simple_arm_sim sim.launch.py headless:=true > "$LOG/12_sim.log" 2>&1 & PID_SIM=$!
sleep 30
ros2 launch simple_arm_moveit_config move_group.launch.py rviz:=false use_sim_time:=true > "$LOG/12_mg.log" 2>&1 & PID_MG=$!
sleep 14
ros2 launch simple_arm_vision vision.launch.py > "$LOG/12_vision.log" 2>&1 & PID_VIS=$!
sleep 6
ros2 run simple_arm_vision check_vision > "$LOG/12_check_vision.log" 2>&1;               record "L12 vision, ArUco cube (check_vision)" "$LOG/12_check_vision.log" "RESULT: PASS"
stop $PID_VIS
stop $PID_MG
stop $PID_SIM

# L13 pick and place: sim with gripper + move_group + vision + check_pick (PICK_RUNS=N random runs, default 10; moves the arm and the cube)
ros2 launch simple_arm_sim sim.launch.py headless:=true gripper:=true > "$LOG/13_sim.log" 2>&1 & PID_SIM=$!
sleep 30
ros2 launch simple_arm_moveit_config move_group.launch.py rviz:=false use_sim_time:=true > "$LOG/13_mg.log" 2>&1 & PID_MG=$!
sleep 14
ros2 launch simple_arm_vision vision.launch.py > "$LOG/13_vision.log" 2>&1 & PID_VIS=$!
sleep 6
ros2 run simple_arm_vision check_pick --runs "${PICK_RUNS:-10}" > "$LOG/13_check_pick.log" 2>&1;   record "L13 pick and place (check_pick)" "$LOG/13_check_pick.log" "RESULT: PASS"
stop $PID_VIS
stop $PID_MG
stop $PID_SIM

# bringup: every lesson launch file starts by itself and the guard refuses a second start (starts and stops its own launches, about 8 min)
ros2 run simple_arm_bringup check_bringup.py > "$LOG/14_bringup.log" 2>&1;                  record "Bringup launch files (check_bringup)" "$LOG/14_bringup.log" "RESULT: PASS"

# MTC pick and place: its own stack (Gazebo + gripper + move_group + detector); MTC_RUNS=N random picks, default 10 (about 6 min)
ros2 launch simple_arm_mtc stack.launch.py headless:=true > "$LOG/15_mtc_stack.log" 2>&1 & PID=$!
sleep 52
ros2 run simple_arm_mtc check_mtc.py --runs "${MTC_RUNS:-10}" > "$LOG/15_mtc.log" 2>&1;   record "MTC pick and place (check_mtc)" "$LOG/15_mtc.log" "RESULT: PASS"
stop $PID

# TicTacToe: rules (no simulator), world + camera reading, then whole games (about 9 min, the arm moves)
python3 -m pytest -q "$WS/src/simple_arm_tictactoe/test" > "$LOG/16_rules.log" 2>&1 && echo "RESULT: PASS" >> "$LOG/16_rules.log"
record "TicTacToe rules (unit tests)" "$LOG/16_rules.log" "RESULT: PASS"
ros2 launch simple_arm_sim sim.launch.py headless:=true gripper:=true world:=tictactoe > "$LOG/16_sim.log" 2>&1 & PID=$!
sleep 30
ros2 run simple_arm_sim check_tictactoe_world.py > "$LOG/16_world.log" 2>&1;          record "TicTacToe world (check_tictactoe_world)" "$LOG/16_world.log" "RESULT: PASS"
ros2 run simple_arm_tictactoe check_board.py > "$LOG/16_board.log" 2>&1;              record "TicTacToe board reading (check_board)" "$LOG/16_board.log" "RESULT: PASS"
stop $PID
ros2 launch simple_arm_tictactoe tictactoe.launch.py headless:=true > "$LOG/17_stack.log" 2>&1 & PID=$!
sleep 48
ros2 run simple_arm_tictactoe check_game.py > "$LOG/17_game.log" 2>&1;                record "TicTacToe complete games (check_game)" "$LOG/17_game.log" "RESULT: PASS"
stop $PID

echo; echo "SUMMARY"; bad=0
for i in "${!NAMES[@]}"; do printf "  %-4s %s\n" "${RESULTS[$i]}" "${NAMES[$i]}"; [[ "${RESULTS[$i]}" == PASS ]] || bad=1; done
echo "logs: $LOG"
[[ $bad == 0 ]] && echo "ALL CHECKS PASSED" || echo "SOME CHECKS FAILED (grep FAIL in the logs)"
exit $bad
