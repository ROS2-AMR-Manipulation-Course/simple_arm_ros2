#!/usr/bin/env python3
"""Step 3: move real pieces in Gazebo from the supply to the board, filling it cell by cell. The arm MOVES.

Needs: ros2 launch simple_arm_mtc stack.launch.py world:=tictactoe vision:=false   (same ROS_DOMAIN_ID)
The robot is told only nominal positions (supply slot, cell centre); Gazebo's poses are used to JUDGE:
each piece lands within 5 mm of its cell, lies flat, and no other piece moves more than 1 mm.
Usage: ros2 run simple_arm_tictactoe check_move.py [--moves 9]
"""
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
import board    # noqa: E402
import mover    # noqa: E402

# (piece, cell): centre, corners, then the edge cells, which have neighbours on three sides
MOVES = [("x1", 5), ("o1", 1), ("x2", 9), ("o2", 3), ("x3", 7), ("o3", 4), ("x4", 6), ("o4", 2), ("x5", 8)]
fails = []


def check(ok, text):
    print(("  PASS  " if ok else "  FAIL  ") + text, flush=True)
    if not ok:
        fails.append(text)


def main():
    n = int(sys.argv[sys.argv.index("--moves") + 1]) if "--moves" in sys.argv else len(MOVES)
    spots = board.spots(board.load()[0])
    if len(mover.poses()) != 10:
        print("  FAIL  no pieces in Gazebo: start stack.launch.py world:=tictactoe vision:=false first")
        sys.exit(1)
    mover.reset()
    check(mover.go_rest(), "arm at the waiting position beside the table")
    time.sleep(3.0)
    where = {s: spots[s] for s in spots if not s.startswith("cell")}      # what the robot believes
    worst_target = worst_other = 0.0
    for i, (piece, cell) in enumerate(MOVES[:n], 1):
        before = mover.poses()
        target = spots[f"cell{cell}"]
        t0 = time.time()
        result = mover.move(where[piece], target, [xy for s, xy in where.items() if s != piece])
        time.sleep(1.0)
        after = mover.poses()
        p = after.get(piece)
        dist = math.dist(p[:2], target) if p else 9.0
        others = max((math.dist(before[s][:3], after[s][:3]) for s in before if s != piece and s in after), default=9.0)
        ok = "PASS" in result and dist < 0.005 and p[3] < 0.05 and others < 0.001
        check(ok, f"move {i}: {piece} -> cell{cell}: {1000 * dist:.1f} mm from the centre, others moved "
                  f"{1000 * others:.2f} mm ({time.time() - t0:.0f} s; {result})")
        worst_target, worst_other = max(worst_target, dist), max(worst_other, others)
        if not ok:
            break       # the board is no longer what the robot believes
        where[piece] = target
    print(f"        worst: {1000 * worst_target:.1f} mm from a cell centre, {1000 * worst_other:.2f} mm neighbour movement")
    print("\nRESULT: PASS" if not fails else f"\nRESULT: FAIL ({len(fails)} problem(s))")
    sys.exit(0 if not fails else 1)


if __name__ == "__main__":
    main()
