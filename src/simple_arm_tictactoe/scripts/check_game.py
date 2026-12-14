#!/usr/bin/env python3
"""Step 6: complete games in Gazebo with an automatic opponent. The arm MOVES.

Needs: ros2 launch simple_arm_mtc stack.launch.py world:=tictactoe vision:=false   (same ROS_DOMAIN_ID)
After every move the camera (inside the game) and Gazebo (here) must agree with the game's board; the robot's piece must
land within 5 mm and no other piece may move. Two faults are injected: two pieces at once, and a robot move that never
happens; the game must notice both.
Usage: ros2 run simple_arm_tictactoe check_game.py [--games 4] [--seed 1]
"""
import math
import os
import random
import sys
import time

import rclpy

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
import game                                             # noqa: E402
import mover                                            # noqa: E402
from check_board import truth                           # noqa: E402
from match import GameError, Match, ROBOT, YOU          # noqa: E402

fails = []


def check(ok, text):
    print(("  PASS  " if ok else "  FAIL  ") + text, flush=True)
    if not ok:
        fails.append(text)


def arg(name, default):
    return int(sys.argv[sys.argv.index(name) + 1]) if name in sys.argv else default


def play(match, number, level, turn, rng):
    match.level = level
    t0, worst, moved, moves = time.time(), 0.0, 0.0, []
    try:
        match.new()
        while not game.winner(match.board):
            if turn == YOU:
                cell = game.choose(match.board, YOU, "easy", rng)
                match.your_move(cell)
            else:
                before = mover.poses()
                cell, _ = match.robot_move()
                after = mover.poses()
                piece = f"x{match.used['x']}"
                worst = max(worst, math.dist(after[piece][:2], match.cells[cell]))
                moved = max([moved] + [math.dist(before[s][:3], after[s][:3]) for s in before if s != piece])
            moves.append(f"{turn}{cell}")
            if truth() != match.board:
                raise GameError(f"Gazebo has {truth()}, the game {match.board}")
            turn = game.other(turn)
    except (GameError, KeyError) as e:
        check(False, f"game {number} ({level}): {e}; moves {' '.join(moves)}")
        return
    result = game.winner(match.board)
    ok = worst < 0.005 and moved < 0.001 and not (level == "hard" and result == YOU)
    check(ok, f"game {number} ({level}): {' '.join(moves)} -> {result}; robot pieces within {1000 * worst:.1f} mm, "
              f"others moved {1000 * moved:.2f} mm ({time.time() - t0:.0f} s)")


def main():
    games, rng = arg("--games", 4), random.Random(arg("--seed", 1))
    if len(mover.poses()) != 10:
        print("  FAIL  no pieces in Gazebo: start stack.launch.py world:=tictactoe vision:=false first")
        sys.exit(1)
    rclpy.init()
    match = Match("hard", rng)

    print(f"1. {games} complete games (your moves are automatic)")
    plan = [("hard", YOU), ("hard", ROBOT), ("easy", YOU), ("easy", ROBOT)]
    for i in range(games):
        level, first = plan[i % len(plan)]
        play(match, i + 1, level, first, rng)

    print("2. Faults the game must notice")
    match.new()
    mover.set_piece("o2", match.cells[9])           # a second piece slips in beside your move
    try:
        match.your_move(1)
        check(False, "two pieces at once were accepted")
    except GameError as e:
        check("more than one new piece" in str(e), f"two pieces at once: {e}")
    match.new()
    real_move, mover.move = mover.move, lambda *a, **k: "RESULT: PASS (injected: nothing was moved)"
    try:
        match.robot_move()
        check(False, "a robot move that never happened was accepted")
    except GameError as e:
        check(True, f"robot move that never happened: {e}")
    finally:
        mover.move = real_move

    mover.reset()
    print("\nRESULT: PASS" if not fails else f"\nRESULT: FAIL ({len(fails)} problem(s))")
    sys.exit(0 if not fails else 1)


if __name__ == "__main__":
    main()
