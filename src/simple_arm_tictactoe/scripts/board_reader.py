#!/usr/bin/env python3
"""Publish what the overhead camera sees on the board.

/tictactoe/board (std_msgs/String): nine characters, cells 1..9, each X, O, . (empty) or ? (cannot tell).
    Published only when `stable_frames` frames in a row agree.
/tictactoe/debug_image (sensor_msgs/Image): the picture with the examined squares and what was read.
Usage: ros2 run simple_arm_tictactoe board_reader.py --ros-args -p use_sim_time:=true
"""
import os
import sys
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
import board                                        # noqa: E402
from board_vision import cell_polygon, classify     # noqa: E402


class BoardReader(Node):
    def __init__(self, **kwargs):
        super().__init__("board_reader", **kwargs)
        self.cfg, self.cell, _ = board.load()
        self.p = board.load_yaml("vision.yaml")
        self.K, self.recent, self.stable = None, [], None
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.pub = self.create_publisher(String, "/tictactoe/board", 10)
        self.debug = self.create_publisher(Image, "/tictactoe/debug_image", 2)
        self.create_subscription(CameraInfo, "/camera/camera_info", lambda m: setattr(self, "K", list(m.k)), qos_profile_sensor_data)
        self.create_subscription(Image, "/camera/image_raw", self.on_image, qos_profile_sensor_data)

    def restart(self):
        """Forget earlier frames: the next stable reading comes from new pictures only."""
        self.recent, self.stable = [], None

    def read(self, settle=1.0, timeout=10.0):
        """A stable reading made from pictures taken after `settle` seconds, or None. Spins this node."""
        end = time.time() + settle
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
        self.restart()
        end = time.time() + timeout
        while self.stable is None and time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
        return self.stable

    def on_image(self, msg):
        if self.K is None or msg.encoding != "rgb8":
            return
        try:
            tf = self.buffer.lookup_transform(msg.header.frame_id, "world", Time())
        except Exception:                                  # static TF not there yet
            return
        q, v = tf.transform.rotation, tf.transform.translation
        x, y, z, w = q.x, q.y, q.z, q.w
        R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                      [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                      [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
        t = np.array([v.x, v.y, v.z])
        rgb = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
        height = self.cell["table"]["size"][2] + self.cfg["piece"]["size"]           # the marks are on top of the pieces
        side = self.cfg["board"]["cell"] * self.p["roi"]
        polys = [cell_polygon(xy, side, height, self.K, R, t) for _, xy in sorted(board.cells(self.cfg).items())]
        reading = "".join(classify(rgb, poly, self.p)[0] for poly in polys)
        n = self.p["stable_frames"]
        self.recent = (self.recent + [reading])[-n:]
        if len(self.recent) == n and len(set(self.recent)) == 1:
            self.stable = reading
            self.pub.publish(String(data=reading))
        if self.debug.get_subscription_count():
            img = rgb.copy()
            for i, (poly, sym) in enumerate(zip(polys, reading), 1):
                cv2.polylines(img, [np.round(poly).astype(np.int32)], True, (0, 255, 0), 1)
                cv2.putText(img, f"{i}{sym}", tuple(np.round(poly.min(axis=0)).astype(int) + (1, 10)), cv2.FONT_HERSHEY_PLAIN, 0.8, (0, 255, 0))
            out = Image(header=msg.header, height=msg.height, width=msg.width, encoding="rgb8", step=msg.step)
            out.data = img.tobytes()
            self.debug.publish(out)


def main():
    rclpy.init()
    node = BoardReader()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except Exception:          # Ctrl+C can also surface as an RCLError from a context that is already shut down
        if rclpy.ok():
            raise


if __name__ == "__main__":
    main()
