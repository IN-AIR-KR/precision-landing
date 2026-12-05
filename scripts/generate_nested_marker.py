#!/usr/bin/env python3
"""Regenerate Gazebo textures: 90 cm ID 35 with concentric 10 cm ID 228.

Source scripts/env.sh first to use the project's OpenCV runtime on Linux.
The 110 cm texture includes 10 cm of white margin on each side.
"""
from pathlib import Path

import cv2
import numpy as np


def marker_image():
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_7X7_250)
    cell = 180  # Both outer and inner cells have integer pixel widths.
    marker = cv2.aruco.generateImageMarker(dictionary, 35, 9 * cell)
    marker[4*cell:5*cell, 4*cell:5*cell] = cv2.aruco.generateImageMarker(dictionary, 228, cell)
    return np.pad(marker, cell, constant_values=255)


if __name__ == '__main__':
    root = Path(__file__).resolve().parents[1]
    for model in ('arucotag', 'aruco_moving_target'):
        path = root / 'simulation/gz/models' / model / 'arucotag.png'
        if not cv2.imwrite(str(path), marker_image()):
            raise RuntimeError(f'Could not write {path}')
        print(path)
