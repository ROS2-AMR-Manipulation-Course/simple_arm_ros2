#!/usr/bin/env python3
"""Write textures/marker_<id>.png: an ArUco marker with a one-module white margin (cv2.aruco, OpenCV 4.6 API).
    python3 scripts/make_marker.py            # reads config/cell.yaml, overwrites the PNG
The PNG is committed; run this only when marker_id or the dictionary changes."""
import os
import sys

import cv2
import numpy as np
import yaml

here = os.path.dirname(os.path.abspath(__file__))
cell = yaml.safe_load(open(os.path.join(here, "..", "config", "cell.yaml")))["cube"]
mod = int(cell["marker_modules"])
px = 50                                              # pixels per module
aruco = cv2.aruco
img = aruco.drawMarker(aruco.getPredefinedDictionary(getattr(aruco, cell["marker_dictionary"])),
                       int(cell["marker_id"]), (mod - 2) * px)          # marker without margin
img = cv2.copyMakeBorder(img, px, px, px, px, cv2.BORDER_CONSTANT, value=255)
out = os.path.join(here, "..", "textures", f"marker_{cell['marker_id']}.png")
cv2.imwrite(out, img)
print(f"wrote {os.path.normpath(out)} {img.shape[1]}x{img.shape[0]} px")
