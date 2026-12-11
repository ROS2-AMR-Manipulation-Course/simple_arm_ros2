"""Small pure-numpy geometry helpers for the ArUco detector (no ROS, easy to test by hand)."""
import math

import numpy as np


def quat_to_matrix(x, y, z, w):
    """3x3 rotation matrix of a unit quaternion (x, y, z, w)."""
    n = math.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def yaw_to_quat(yaw):
    """Quaternion (x, y, z, w) of a rotation about z."""
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def tool_down_quat(yaw):
    """Quaternion (x, y, z, w) of a tool that points straight down with its y axis (the finger axis) turned by `yaw`
    about the world z axis. yaw = 0 gives (0, 1, 0, 0): tool x = -world x, y = world y, z = -world z."""
    c, s = math.cos(yaw), math.sin(yaw)
    R = np.array([[-c, -s, 0.0], [-s, c, 0.0], [0.0, 0.0, -1.0]])      # columns = tool x, y, z axes in the world frame
    t = np.trace(R)
    if t > 0:
        w = math.sqrt(1 + t) / 2
        return ((R[2, 1] - R[1, 2]) / (4 * w), (R[0, 2] - R[2, 0]) / (4 * w), (R[1, 0] - R[0, 1]) / (4 * w), w)
    i = int(np.argmax(np.diag(R)))
    j, k = (i + 1) % 3, (i + 2) % 3
    r = math.sqrt(1 + R[i, i] - R[j, j] - R[k, k]) * 2
    q = [0.0] * 4
    q[i], q[3] = r / 4, (R[k, j] - R[j, k]) / r
    q[j], q[k] = (R[j, i] + R[i, j]) / r, (R[k, i] + R[i, k]) / r
    return tuple(q)


def ray_plane(origin, direction, plane_z):
    """Point where the ray origin + t*direction (t > 0) meets the horizontal plane z = plane_z, or None."""
    if abs(direction[2]) < 1e-9:
        return None
    t = (plane_z - origin[2]) / direction[2]
    return None if t <= 0 else origin + t * direction


def wrap(angle):
    """Angle in (-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))
