import os
import random
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "scripts"))
import game                                                                    # noqa: E402
from game import EMPTY, best_moves, choose, detect_move, free_cells, other, put, winner   # noqa: E402


def test_winner_every_line_and_draw():
    for line in game.LINES:
        board = EMPTY
        for c in line:
            board = put(board, c, "O")
        assert winner(board) == "O"
    assert winner(EMPTY) is None
    assert winner("XOXXOOOXX") == "draw"


def test_put_refuses_taken_or_missing_cell():
    with pytest.raises(ValueError):
        put("X........", 1, "O")
    with pytest.raises(ValueError):
        put(EMPTY, 10, "O")


def outcomes(board, turn, robot, seen):
    """Every way a game can end if the robot plays ANY of its best moves and the opponent plays anything."""
    if (board, turn) in seen:
        return set()
    seen.add((board, turn))
    if winner(board):
        return {winner(board)}
    moves = best_moves(board, turn) if turn == robot else free_cells(board)
    return set().union(*(outcomes(put(board, c, turn), other(turn), robot, seen) for c in moves))


@pytest.mark.parametrize("robot", ["X", "O"])
@pytest.mark.parametrize("starter", ["X", "O"])
def test_hard_never_loses_against_any_play(robot, starter):
    results = outcomes(EMPTY, starter, robot, set())
    assert other(robot) not in results
    assert results == {robot, "draw"}                  # and it does win when the opponent slips


def test_perfect_against_perfect_is_a_draw():
    assert game.score(EMPTY, "X") == 0


def test_hard_takes_the_win_and_blocks():
    assert choose("XX.OO....", "X") == 3
    assert choose("OO..X....", "X") == 3


def test_easy_takes_a_win_but_can_be_beaten():
    rng = random.Random(1)
    assert all(choose("XX.OO....", "X", "easy", rng) == 3 for _ in range(20))
    assert len({choose("OO..X....", "X", "easy", rng) for _ in range(100)}) > 1      # does not always block
    lost = 0
    for seed in range(200):                             # against a perfect player it loses often
        rng, board, turn = random.Random(seed), EMPTY, "O"
        while not winner(board):
            board = put(board, choose(board, turn, "hard" if turn == "O" else "easy", rng), turn)
            turn = other(turn)
        lost += winner(board) == "O"
    assert lost > 100


def test_choose_refuses_a_finished_game_and_unknown_level():
    with pytest.raises(ValueError):
        choose("XXX......", "O")
    with pytest.raises(ValueError):
        choose(EMPTY, "X", "medium")


def test_detect_move():
    before = "X...O...."
    assert detect_move(before, "XO..O....", "O") == (2, "ok")
    assert detect_move(before, before, "O") == (None, "wait")
    assert detect_move(before, "XO??O....", "O") == (None, "wait")     # covered: do not act on it
    assert detect_move(before, "XOO.O....", "O")[1] == "more than one new piece"
    assert detect_move(before, "XX..O....", "O")[1] == "the new piece is not O"
    assert "moved or removed" in detect_move(before, "....O....", "O")[1]
