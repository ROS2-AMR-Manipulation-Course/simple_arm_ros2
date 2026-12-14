"""Read the nine cells from one camera image. Pure functions (no ROS), so they can be tried on a saved picture.
Each cell reads "X" (red), "O" (blue), "." (bare table seen) or "?" (anything else: the arm or its shadow, a hidden or
doubtful cell). "?" matters: a covered cell must never read as empty."""
import cv2
import numpy as np


def cell_polygon(center, size, height, K, R, t):
    """Pixel corners of the square of side `size` around `center` (x, y) at world height `height`. R, t: world -> camera
    optical frame."""
    h = size / 2.0
    pts = np.array([[center[0] + a * h, center[1] + b * h, height] for a, b in ((1, 1), (1, -1), (-1, -1), (-1, 1))])
    cam = pts @ R.T + t
    uvw = cam @ np.asarray(K).reshape(3, 3).T
    return uvw[:, :2] / uvw[:, 2:]


def classify(rgb, polygon, p):
    """(symbol, (red, blue, table part)) for the pixels inside `polygon`. p = config/vision.yaml."""
    mask = np.zeros(rgb.shape[:2], np.uint8)
    cv2.fillConvexPoly(mask, np.round(polygon).astype(np.int32), 1)
    px = rgb[mask == 1].astype(int)
    if len(px) == 0:
        return "?", (0, 0, 0.0)
    r, g, b = px[:, 0], px[:, 1], px[:, 2]
    red = int(((r > 90) & (r > 2 * g) & (r > 2 * b)).sum())
    blue = int(((b > 90) & (b > 1.6 * r) & (b > 1.4 * g)).sum())
    table = float((np.abs(px - p["table_grey"]).max(axis=1) <= p["grey_tolerance"]).mean())
    if red >= p["min_colour_pixels"] and blue < p["min_colour_pixels"]:
        symbol = "X"
    elif blue >= p["min_colour_pixels"] and red < p["min_colour_pixels"]:
        symbol = "O"
    elif table >= p["min_table_part"]:
        symbol = "."
    else:
        symbol = "?"
    return symbol, (red, blue, table)
