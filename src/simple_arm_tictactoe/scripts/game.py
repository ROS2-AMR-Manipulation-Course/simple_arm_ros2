#!/usr/bin/env python3
"""TicTacToe rules and the robot's choice of move. Plain Python: no ROS, no simulator.

A board is a string of nine characters for cells 1..9 (row by row, as the camera sees them): X, O or . (empty).
Levels: "hard" plays perfectly (minimax, never loses). "easy" takes a win when it has one, otherwise plays any empty
cell, so a student can beat it.
Play it in a terminal:  python3 game.py [easy|hard]
"""
import random
import sys
from functools import lru_cache

EMPTY = "." * 9
LINES = ((1, 2, 3), (4, 5, 6), (7, 8, 9), (1, 4, 7), (2, 5, 8), (3, 6, 9), (1, 5, 9), (3, 5, 7))


def other(symbol):
    return "O" if symbol == "X" else "X"


def free_cells(board):
    return [n for n in range(1, 10) if board[n - 1] == "."]


def put(board, cell, symbol):
    if not 1 <= cell <= 9 or board[cell - 1] != ".":
        raise ValueError(f"cell {cell} is not free on {board}")
    return board[:cell - 1] + symbol + board[cell:]


def winner(board):
    """"X", "O", "draw", or None while the game goes on."""
    for a, b, c in LINES:
        if board[a - 1] != "." and board[a - 1] == board[b - 1] == board[c - 1]:
            return board[a - 1]
    return None if "." in board else "draw"


@lru_cache(maxsize=None)
def score(board, to_move):
    """Value for `to_move` with perfect play from both: > 0 win, 0 draw, < 0 loss. Faster wins and slower losses score
    higher (the number of free cells left is added)."""
    w = winner(board)
    if w:
        return 0 if w == "draw" else (1 + board.count(".")) * (1 if w == to_move else -1)
    return max(-score(put(board, c, to_move), other(to_move)) for c in free_cells(board))


def best_moves(board, symbol):
    """All equally good cells for `symbol`."""
    values = {c: -score(put(board, c, symbol), other(symbol)) for c in free_cells(board)}
    top = max(values.values())
    return [c for c, v in values.items() if v == top]


def choose(board, symbol, level="hard", rng=random):
    """The cell the robot plays. The game must not be over."""
    if winner(board):
        raise ValueError(f"game over on {board}")
    if level == "hard":
        return rng.choice(best_moves(board, symbol))
    if level != "easy":
        raise ValueError(f"unknown level {level!r}: easy or hard")
    wins = [c for c in free_cells(board) if winner(put(board, c, symbol)) == symbol]
    return rng.choice(wins or free_cells(board))


def detect_move(before, reading, symbol):
    """Which cell did the player with `symbol` just fill? `before`: the board the game knows, `reading`: what the camera
    sees now. Returns (cell, "ok"), (None, "wait") when there is nothing to act on yet, or (None, reason) when the board
    changed in a way that is not one legal move."""
    if "?" in reading:
        return None, "wait"                                 # something covers the board
    changed = [n for n in range(1, 10) if reading[n - 1] != before[n - 1]]
    if not changed:
        return None, "wait"
    if any(before[n - 1] != "." for n in changed):
        return None, "a piece that was already on the board was moved or removed"
    if len(changed) > 1:
        return None, "more than one new piece"
    if reading[changed[0] - 1] != symbol:
        return None, f"the new piece is not {symbol}"
    return changed[0], "ok"


def show(board):
    cells = [board[i] if board[i] != "." else str(i + 1) for i in range(9)]
    return "\n-+-+-\n".join("|".join(cells[r:r + 3]) for r in (0, 3, 6))


def main():
    level = sys.argv[1] if len(sys.argv) > 1 else "hard"
    board, turn = EMPTY, "O"                                # you are O (blue) and start; the robot is X (red)
    while not winner(board):
        if turn == "O":
            print(show(board))
            answer = input("your cell (1-9, q to quit): ").strip()
            if answer == "q":
                return
            if not answer.isdigit() or int(answer) not in free_cells(board):
                print("not a free cell")
                continue
            board = put(board, int(answer), turn)
        else:
            cell = choose(board, turn, level)
            print(f"robot takes {cell}")
            board = put(board, cell, turn)
        turn = other(turn)
    print(show(board))
    print({"O": "you win", "X": "the robot wins", "draw": "draw"}[winner(board)])


if __name__ == "__main__":
    main()
