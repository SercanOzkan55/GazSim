"""
Pinhole + ground-plane geometry for locating cubes from a single RGB camera (no ROS imports).

The lowest pixel row of a cube's bounding box is where its near face touches the floor.
Back-projecting that pixel through the camera intrinsics (camera_info) and intersecting the
ray with the floor (z = 0 in base_footprint, via the TF camera pose) gives the near face
position directly. Unlike the box-height estimate, this is not biased by the cube's top face,
which the camera sees from above and which inflates the box height at close range.
"""

import math
from typing import Optional

import numpy as np


def cube_silhouette_bottom(mask, top_band: float = 0.25) -> Optional[tuple[float, int]]:
    """Center column and bottom row of the cube itself inside a blob's bounding-box mask.

    Target-zone border lines share the cube color and can touch its blob (near the zone they
    are thick enough to survive filtering), dragging the box bottom toward the camera. Only
    the standing cube reaches up to the box top, so keep the columns whose first set pixel lies
    in the top band and follow each down while it stays set; the floor between the cube and a
    border line is unset, so the run ends at the cube's own bottom edge.
    """
    m = np.asarray(mask) > 0
    h = m.shape[0]
    if h == 0 or not m.any():
        return None
    has = m.any(axis=0)
    first = np.where(has, m.argmax(axis=0), h)
    cols = np.nonzero(first <= first.min() + max(2, int(round(top_band * h))))[0]
    bottom = 0
    for c in cols:
        run = m[first[c]:, c]
        length = int(run.argmin()) if not run.all() else run.size
        bottom = max(bottom, int(first[c]) + length - 1)
    return float(cols.mean()) + 0.5, bottom


def quat_to_matrix(x: float, y: float, z: float, w: float) -> list[list[float]]:
    return [
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ]


def ground_hit(
    u: float, v: float, fx: float, fy: float, cx: float, cy: float,
    rot: list[list[float]], trans: tuple[float, float, float],
) -> Optional[tuple[float, float]]:
    """Floor point (base frame x, y) seen at pixel (u, v); None if the ray does not hit the floor."""
    ray_opt = ((u - cx) / fx, (v - cy) / fy, 1.0)
    ray = [sum(rot[r][c] * ray_opt[c] for c in range(3)) for r in range(3)]
    if ray[2] >= -1e-6:
        return None
    s = -trans[2] / ray[2]
    return (trans[0] + s * ray[0], trans[1] + s * ray[1])


def cube_center_from_bbox(
    u_center: float, v_bottom: float, fx: float, fy: float, cx: float, cy: float,
    rot: list[list[float]], trans: tuple[float, float, float], cube_half: float,
) -> Optional[tuple[float, float, float]]:
    """Cube center (base x, y) and horizontal camera-to-near-face distance from a bounding box."""
    hit = ground_hit(u_center, v_bottom, fx, fy, cx, cy, rot, trans)
    if hit is None:
        return None
    dx, dy = hit[0] - trans[0], hit[1] - trans[1]
    dist = math.hypot(dx, dy)
    if dist < 1e-6:
        return None
    return (hit[0] + cube_half * dx / dist, hit[1] + cube_half * dy / dist, dist)
