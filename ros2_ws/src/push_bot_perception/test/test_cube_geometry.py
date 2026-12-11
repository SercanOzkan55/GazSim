"""Unit tests for ground-plane cube localization (camera_info intrinsics + TF camera pose)."""

import math
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))

from push_bot_perception.cube_geometry import cube_center_from_bbox, ground_hit, quat_to_matrix

FX = FY = 221.765
CX, CY = 160.0, 120.0


def _q_axis(axis, angle):
    s = math.sin(angle / 2.0)
    return (axis[0] * s, axis[1] * s, axis[2] * s, math.cos(angle / 2.0))


def _q_mul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


# camera_optical_link in base_footprint from the URDF: (0.145, 0, 0.205), pitch 0.12 down,
# optical rpy (-pi/2, 0, -pi/2) -> Ry(0.12) * Rz(-pi/2) * Rx(-pi/2)
CAM_QUAT = _q_mul(
    _q_axis((0, 1, 0), 0.12),
    _q_mul(_q_axis((0, 0, 1), -math.pi / 2), _q_axis((1, 0, 0), -math.pi / 2)),
)
CAM_T = (0.145, 0.0, 0.205)


def _project(rot, point):
    """Base-frame point -> pixel (u, v) with the same pinhole model."""
    d = [point[i] - CAM_T[i] for i in range(3)]
    p = [sum(rot[r][c] * d[r] for r in range(3)) for c in range(3)]  # R^T * d
    return FX * p[0] / p[2] + CX, FY * p[1] / p[2] + CY


def test_quaternion_matches_urdf_camera_axes():
    rot = quat_to_matrix(*CAM_QUAT)
    optical_z_in_base = [rot[r][2] for r in range(3)]  # optical +Z (forward)
    assert abs(optical_z_in_base[0] - math.cos(0.12)) < 1e-9
    assert abs(optical_z_in_base[2] + math.sin(0.12)) < 1e-9  # pitched down
    optical_x_in_base = [rot[r][0] for r in range(3)]  # optical +X (image right) = base -Y
    assert abs(optical_x_in_base[1] + 1.0) < 1e-9


def test_ground_hit_round_trip():
    rot = quat_to_matrix(*CAM_QUAT)
    for gx, gy in ((0.50, 0.0), (0.90, 0.25), (1.60, -0.40)):
        u, v = _project(rot, (gx, gy, 0.0))
        hx, hy = ground_hit(u, v, FX, FY, CX, CY, rot, CAM_T)
        assert abs(hx - gx) < 1e-6 and abs(hy - gy) < 1e-6


def test_cube_center_from_near_face_bottom():
    rot = quat_to_matrix(*CAM_QUAT)
    # Cube centered 0.70 m ahead: near-face bottom-center is at x = 0.61 on the floor
    u, v = _project(rot, (0.61, 0.0, 0.0))
    bx, by, dist = cube_center_from_bbox(u, v, FX, FY, CX, CY, rot, CAM_T, 0.09)
    assert abs(bx - 0.70) < 1e-6 and abs(by) < 1e-6
    assert abs(dist - (0.61 - 0.145)) < 1e-6


def test_ray_above_horizon_has_no_ground_hit():
    rot = quat_to_matrix(*CAM_QUAT)
    assert ground_hit(CX, 0.0, FX, FY, CX, CY, rot, CAM_T) is None


if __name__ == '__main__':
    test_quaternion_matches_urdf_camera_axes()
    test_ground_hit_round_trip()
    test_cube_center_from_near_face_bottom()
    test_ray_above_horizon_has_no_ground_hit()
    print('ALL CUBE GEOMETRY TESTS PASSED!')
