"""Board geometry shared by the TicTacToe scripts. Reads the installed YAML of simple_arm_sim and this package."""
import os

import yaml
from ament_index_python.packages import get_package_share_directory


def _load(package, name):
    with open(os.path.join(get_package_share_directory(package), "config", name)) as f:
        return yaml.safe_load(f)


def load_yaml(name):
    """A file from this package's config folder."""
    return _load("simple_arm_tictactoe", name)


def load():
    """(tictactoe.yaml, cell.yaml, game.yaml)"""
    return (_load("simple_arm_sim", "tictactoe.yaml"), _load("simple_arm_sim", "cell.yaml"),
            _load("simple_arm_tictactoe", "game.yaml"))


def cells(cfg):
    """{1..9: (x, y)}. Numbered as seen by the camera: 1 2 3 is the far row (largest x), 1 4 7 the left column (+y)."""
    (cx, cy), d = cfg["board"]["center"], cfg["board"]["cell"]
    return {3 * r + c + 1: (cx + (1 - r) * d, cy + (1 - c) * d) for r in range(3) for c in range(3)}


def spots(cfg):
    """Every place a piece can be: cell1..cell9 and the supply slots o1..o5, x1..x5."""
    out = {f"cell{n}": xy for n, xy in cells(cfg).items()}
    for k in ("o", "x"):
        out.update({f"{k}{i + 1}": tuple(xy) for i, xy in enumerate(cfg["supply"][k])})
    return out
