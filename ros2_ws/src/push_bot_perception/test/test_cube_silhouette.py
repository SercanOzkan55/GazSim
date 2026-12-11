"""Unit test: a same-color floor line touching the cube blob must not move the cube's bottom edge."""

import pathlib
import sys

import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))

from push_bot_perception.cube_geometry import cube_silhouette_bottom


def test_floor_line_touching_cube_is_ignored():
    mask = np.zeros((60, 80), np.uint8)
    mask[0:30, 30:50] = 1          # standing cube: rows 0-29, columns 30-49
    mask[20:24, 0:80] = 1          # far border line passing behind/beside the cube
    mask[24:60, 0:6] = 1           # side border running down to the image bottom
    col, bottom = cube_silhouette_bottom(mask)
    assert bottom == 29
    assert abs(col - 40.0) < 0.6


def test_plain_cube_uses_its_box():
    mask = np.zeros((40, 40), np.uint8)
    mask[:, 5:35] = 1
    col, bottom = cube_silhouette_bottom(mask)
    assert bottom == 39 and abs(col - 20.0) < 0.6


if __name__ == '__main__':
    test_floor_line_touching_cube_is_ignored()
    test_plain_cube_uses_its_box()
    print('ALL SILHOUETTE TESTS PASSED!')
