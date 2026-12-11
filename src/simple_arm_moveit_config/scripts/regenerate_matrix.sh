#!/usr/bin/env bash
# Lesson 10: rebuild config/simple_arm.srdf after ANY change of link lengths, collision shapes or named states.
#   bash regenerate_matrix.sh [samples]        (default 3000 samples, about 1-2 minutes)
# Steps: build description+moveit_config -> bootstrap SRDF (adjacent pairs only) -> start move_group on it -> sample -> rewrite SRDF.
# The generator also checks that every named state (home, ready, left, right, forward) is collision-free.
set -eo pipefail
set -m          # own process group for the demo, so it can be stopped completely
WS="${SIMPLE_ARM_WS:-$HOME/work_ros2/simple_arm_ws}"
SRDF="$WS/src/simple_arm_moveit_config/config/simple_arm.srdf"
SAMPLES="${1:-3000}"
LOG="$(mktemp -d)"
source /opt/ros/jazzy/setup.bash
cd "$WS" && colcon build --symlink-install --packages-select simple_arm_description simple_arm_moveit_config 2>&1 | tail -1
source "$WS/install/setup.bash"
cp "$SRDF" "$SRDF.bak"                                   # keep the old matrix for a diff
ros2 run simple_arm_moveit_config generate_collision_matrix.py --bootstrap --out "$SRDF"
ros2 launch simple_arm_moveit_config demo.launch.py rviz:=false > "$LOG/demo.log" 2>&1 &
DEMO=$!
trap 'kill -INT $DEMO 2>/dev/null || true; sleep 8; kill -TERM -- -$DEMO 2>/dev/null || true; sleep 2; kill -KILL -- -$DEMO 2>/dev/null || true; wait $DEMO 2>/dev/null || true' EXIT
sleep 12
ros2 run simple_arm_moveit_config generate_collision_matrix.py --samples "$SAMPLES" --out "$SRDF"
echo "old matrix saved as $SRDF.bak (delete it when you are happy); logs in $LOG"
