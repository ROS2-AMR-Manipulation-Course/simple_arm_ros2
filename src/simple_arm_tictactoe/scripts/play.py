#!/usr/bin/env python3
"""Play TicTacToe against the arm in Gazebo. You are O (blue), the robot is X (red).

Usage: ros2 run simple_arm_tictactoe play.py [--level easy|hard] [--first you|robot] [--headless]
It starts the simulation if none is running (and stops it again when you quit).
Cells are numbered as in the camera picture: 1 2 3 is the row farthest from the robot.
"""
import argparse
import os
import signal
import sys

import rclpy
from rclpy.signals import SignalHandlerOptions

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
import game                                             # noqa: E402
from match import GameError, Match, ROBOT, YOU          # noqa: E402
from stack import Stack                                 # noqa: E402


def ask(prompt):
    try:
        return input(prompt).strip().lower()
    except EOFError:
        return "q"


def one_game(match, turn):
    match.new()
    while not game.winner(match.board):
        if turn == YOU:
            print("\n" + game.show(match.board))
            answer = ask("your cell (1-9, q to quit): ")
            if answer == "q":
                return False
            if not answer.isdigit() or int(answer) not in game.free_cells(match.board):
                print("not a free cell")
                continue
            match.your_move(int(answer))
        else:
            print("robot is moving ...", flush=True)
            cell, _ = match.robot_move()
            print(f"robot took cell {cell}")
        turn = game.other(turn)
    print("\n" + game.show(match.board))
    print({YOU: "YOU WIN", ROBOT: "THE ROBOT WINS", "draw": "DRAW"}[game.winner(match.board)])
    return True


def _interrupt(*_):
    raise KeyboardInterrupt


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--level", choices=["easy", "hard"], default="hard")
    ap.add_argument("--first", choices=["you", "robot"], default="you")
    ap.add_argument("--headless", action="store_true", help="no Gazebo window if the simulation is started here")
    args, _ = ap.parse_known_args()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)       # Ctrl+C must reach this program, also at a prompt
    signal.signal(signal.SIGTERM, _interrupt)
    signal.signal(signal.SIGHUP, _interrupt)                         # the terminal was closed
    turn = YOU if args.first == "you" else ROBOT
    stack = Stack()
    try:
        stack.ensure(args.headless)
        match = Match(args.level)
        while one_game(match, turn) and ask("play again? (y/N): ") == "y":
            turn = game.other(turn)                     # take turns to start
    except (GameError, RuntimeError) as e:
        print(f"GAME STOPPED: {e}")
        sys.exit(1)
    except KeyboardInterrupt:
        print()
    finally:
        stack.stop()


if __name__ == "__main__":
    main()
