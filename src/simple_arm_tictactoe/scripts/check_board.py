#!/usr/bin/env python3
"""Step 4: does the camera read the board like Gazebo knows it? Pieces are teleported, and at the end the arm MOVES.

Needs: ros2 launch simple_arm_sim sim.launch.py world:=tictactoe gripper:=true   (same ROS_DOMAIN_ID)
Random boards (pieces up to 8 mm off centre, any yaw); truth comes from Gazebo's poses. Then the arm is held over the
board: a covered cell may read "?", never "." or the wrong symbol.
Usage: ros2 run simple_arm_tictactoe check_board.py [--boards 20] [--seed 1] [--image FILE.png]
"""
import math
import os
import random
import sys
import time

import cv2
import numpy as np
import rclpy
from rclpy.parameter import Parameter
from sensor_msgs.msg import Image

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
import board                            # noqa: E402
import mover                            # noqa: E402
from board_reader import BoardReader    # noqa: E402

OVER_BOARD = [0.0, 0.351, 1.075, 0.0, 1.716, 0.0]      # tool down, gripper at (0.40, 0, 0.33): above the pieces
fails = []


def check(ok, text):
    print(("  PASS  " if ok else "  FAIL  ") + text, flush=True)
    if not ok:
        fails.append(text)


def arg(name, default):
    return type(default)(sys.argv[sys.argv.index(name) + 1]) if name in sys.argv else default


def truth():
    """The board as Gazebo knows it."""
    cfg, cell, _ = board.load()
    half, top = cfg["board"]["cell"] / 2, cell["table"]["size"][2] + cfg["piece"]["size"] / 2
    out = ["."] * 9
    for slot, (x, y, z, _) in mover.poses().items():
        for n, (cx, cy) in board.cells(cfg).items():
            if abs(x - cx) < half and abs(y - cy) < half and abs(z - top) < 0.005:
                out[n - 1] = slot[0].upper()
    return "".join(out)


def place(rng, wanted):
    """Teleport pieces so that the board shows `wanted` (9 characters X O .); the others go back to the supply."""
    cfg = board.load()[0]
    cells, spots = board.cells(cfg), board.spots(cfg)
    free = {k: [f"{k}{i}" for i in range(1, 6)] for k in "xo"}
    for n, sym in enumerate(wanted, 1):
        if sym != ".":
            x, y = cells[n]
            mover.set_piece(free[sym.lower()].pop(0), (x + rng.uniform(-0.008, 0.008), y + rng.uniform(-0.008, 0.008)),
                            rng.uniform(-math.pi, math.pi))
    for slot in free["x"] + free["o"]:
        mover.set_piece(slot, spots[slot])


class Reader:
    def __init__(self):
        rclpy.init()
        self.node = BoardReader(parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.image = None
        self.node.create_subscription(Image, "/tictactoe/debug_image", lambda m: setattr(self, "image", m), 2)

    def read(self, settle=1.0, timeout=10.0):
        """A stable reading taken from pictures after `settle` seconds, or None."""
        end = time.time() + settle
        while time.time() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)
        self.node.restart()
        end = time.time() + timeout
        while self.node.stable is None and time.time() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)
        return self.node.stable


def random_board(rng):
    n = rng.randint(1, 9)
    x = rng.randint(max(0, n - 5), min(5, n))
    syms = ["X"] * x + ["O"] * (n - x) + ["."] * (9 - n)
    rng.shuffle(syms)
    return "".join(syms)


def main():
    boards, rng = arg("--boards", 20), random.Random(arg("--seed", 1))
    if len(mover.poses()) != 10:
        print("  FAIL  no pieces in Gazebo: start sim.launch.py world:=tictactoe gripper:=true first")
        sys.exit(1)
    mover.reset()
    check(mover.go_to(board.load()[2]["rest_joints"]), "arm at the waiting position")
    reader = Reader()

    print(f"1. Empty board, {boards} random boards, a full board")
    cases = ["." * 9] + [random_board(rng) for _ in range(boards)] + ["XOXOXOXOX"]
    right = 0
    for i, wanted in enumerate(cases):
        place(rng, wanted)
        got, real = reader.read(), truth()
        ok = got == real == wanted
        right += ok
        if not ok:
            print(f"        case {i}: wanted {wanted}, Gazebo {real}, camera {got}")
    check(right == len(cases), f"{right} of {len(cases)} boards read exactly as Gazebo has them")

    print("2. The arm held over the board")
    for label, wanted in (("empty board", "." * 9), ("pieces on the board", "XO.OXO.X.")):
        place(rng, wanted)
        check(mover.go_to(board.load()[2]["rest_joints"]) and mover.go_to(OVER_BOARD), f"{label}: arm moved over the board")
        got = reader.read(settle=2.0)
        hidden = got.count("?") if got else 0
        honest = got is not None and all(g in (w, "?") for g, w in zip(got, wanted))
        check(honest and hidden > 0, f"{label} {wanted}: camera {got} ({hidden} cells hidden, none read wrongly)")
        if "--image" in sys.argv and reader.image:
            m = reader.image
            cv2.imwrite(arg("--image", ""), cv2.cvtColor(np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3), cv2.COLOR_RGB2BGR))
        check(mover.go_to(board.load()[2]["rest_joints"]), "arm back at the waiting position")
        got = reader.read(settle=2.0)
        check(got == wanted, f"with the arm away again the camera reads {got}")

    print("3. The arm over one side of the board: the rest must still be read")
    wanted = "XO.OXO.X."
    place(rng, wanted)
    for joint_1 in (0.22, -0.22):
        side = "left (+y)" if joint_1 > 0 else "right (-y)"
        check(mover.go_to([joint_1] + OVER_BOARD[1:]), f"arm moved beside the board, {side}")
        got = reader.read(settle=2.0)
        hidden = got.count("?") if got else 9
        honest = got is not None and all(g in (w, "?") for g, w in zip(got, wanted))
        check(honest and 0 < hidden < 9, f"{side}: camera {got} of {wanted} ({hidden} hidden, {9 - hidden} read, none wrong)")
        check(mover.go_to(board.load()[2]["rest_joints"]), "arm back at the waiting position")

    mover.reset()
    print("\nRESULT: PASS" if not fails else f"\nRESULT: FAIL ({len(fails)} problem(s))")
    sys.exit(0 if not fails else 1)


if __name__ == "__main__":
    main()
