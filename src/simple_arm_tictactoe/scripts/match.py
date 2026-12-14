"""One game on the simulated table: you are O (blue), the robot is X (red).

The game keeps its own board. Every move, yours and the robot's, must be confirmed by the camera before it counts, so a
missed grasp or a disturbed piece stops the game instead of going unnoticed.
Needs: ros2 launch simple_arm_mtc stack.launch.py world:=tictactoe vision:=false
"""
import random

from rclpy.parameter import Parameter

import board as layout
import game
import mover
from board_reader import BoardReader

YOU, ROBOT = "O", "X"


class GameError(RuntimeError):
    pass


class Match:
    def __init__(self, level="hard", rng=random):
        """rclpy must be initialised."""
        self.level, self.rng = level, rng
        cfg = layout.load()[0]
        self.spots, self.cells = layout.spots(cfg), layout.cells(cfg)
        self.reader = BoardReader(parameter_overrides=[Parameter("use_sim_time", value=True)])

    def new(self):
        """Arm to the waiting position (from home or from there), all pieces back to the supply, empty board."""
        if not mover.go_rest():
            raise GameError("the arm did not reach the waiting position (is the stack running?)")
        if not mover.reset():
            raise GameError("could not put the pieces back (is Gazebo running in partition simple_arm_sim?)")
        self.board = game.EMPTY
        self.where = {s: xy for s, xy in self.spots.items() if not s.startswith("cell")}    # where each piece is
        self.used = {"x": 0, "o": 0}
        self._confirm(self.board, "after the reset")

    def _next_piece(self, symbol):
        k = symbol.lower()
        self.used[k] += 1
        return f"{k}{self.used[k]}"

    def _confirm(self, expected, when):
        reading = self.reader.read(settle=1.0)
        if reading != expected:
            raise GameError(f"{when}: the camera reads {reading}, expected {expected}")

    def your_move(self, cell):
        """Put your next piece on `cell` (this stands in for your hand) and accept it once the camera sees it."""
        after = game.put(self.board, cell, YOU)                 # raises ValueError if the cell is not free
        piece = self._next_piece(YOU)
        target = self.cells[cell]
        if not mover.set_piece(piece, target):
            raise GameError("could not place your piece in Gazebo")
        self.where[piece] = target
        reading = self.reader.read(settle=1.0)
        seen, why = game.detect_move(self.board, reading or "?" * 9, YOU)
        if seen != cell:
            raise GameError(f"your move was not seen as cell {cell}: camera {reading} ({why})")
        self.board = after

    def robot_move(self):
        """Choose a cell, move a red piece there with the arm, check with the camera. Returns (cell, task result)."""
        cell = game.choose(self.board, ROBOT, self.level, self.rng)
        piece = self._next_piece(ROBOT)
        target = self.cells[cell]
        result = mover.move(self.where[piece], target, [xy for s, xy in self.where.items() if s != piece])
        self._confirm(game.put(self.board, cell, ROBOT), f"after the robot's move to cell {cell} (task: {result})")
        self.where[piece] = target
        self.board = game.put(self.board, cell, ROBOT)
        return cell, result
