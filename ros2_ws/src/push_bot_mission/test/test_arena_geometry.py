"""Unit tests for arena geometry helpers: delivery check, final push, LiDAR corridor, recovery poses."""

import math
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))

from push_bot_mission.arena_geometry import (
    corridor_clearance,
    cube_in_target_zone,
    recovery_approach_poses,
    straight_final_approach,
    wall_clearance,
)


def test_cube_in_target_zone_limits():
    assert cube_in_target_zone((2.35, 1.20), 'red')
    assert cube_in_target_zone((2.35 + 0.21, 1.20 - 0.21), 'red')
    assert not cube_in_target_zone((2.35, 1.20 + 0.22), 'red')
    assert not cube_in_target_zone((2.35, 0.00), 'blue')
    assert cube_in_target_zone((2.35, 0.23), 'green', tolerance=0.03)


def test_straight_final_approach_ends_with_plus_x_run_in():
    # Diagonal A* tail toward red (the case that shifts the cube ~0.18 m sideways)
    path = [(0.90, -0.40), (1.25, -0.05), (1.55, 0.35), (1.80, 0.80), (2.00, 1.05)]
    out = straight_final_approach(path, (2.12, 1.18), run_in=0.45, start=(0.50, -0.40))
    assert out[-2:] == [(1.67, 1.18), (2.12, 1.18)]
    assert all(p[0] < 1.67 for p in out[:-2])
    xs = [p[0] for p in out]
    assert xs == sorted(xs), 'path must not double back in x'


def test_straight_final_approach_never_turns_back_past_run_in():
    # Re-push of a cube already near the zone: going back to the run-in start would drop the cube
    out = straight_final_approach([(2.0, 1.3)], (2.12, 1.18), run_in=0.45, start=(1.94, 1.55))
    assert out == [(2.12, 1.18)]


def test_corridor_clearance_sees_cube_wall_contact():
    # Wall 0.40 m ahead straight in front; side wall 0.30 m to the left must be ignored
    n = 360
    inc = 2.0 * math.pi / n
    ranges = []
    for i in range(n):
        a = -math.pi + i * inc
        r = math.inf
        if abs(a) < math.radians(60.0):
            r = 0.40 / math.cos(a)
        if a > 0.0 and math.sin(a) > 1e-3:
            r = min(r, 0.30 / math.sin(a))
        ranges.append(r)
    front, rear = corridor_clearance(ranges, -math.pi, inc, 0.12, 10.0, half_width=0.17)
    assert abs(front - 0.40) < 0.01
    assert rear == 10.0
    # Guard = cube front (0.34) + margin (0.08): wall at 0.40 must trip it
    assert front < 0.34 + 0.08


def test_recovery_poses_go_around_cube_and_avoid_walls():
    cube = (-1.20, -0.30)
    robot = (-0.70, -0.20)  # robot ended up on the far side of the cube
    poses = recovery_approach_poses(cube, 'blue', robot, standoff=0.60,
                                    min_clearance=0.30, cube_keepout=0.40)
    assert len(poses) == 2, 'needs a side via-point so Nav2 does not drive through the cube'
    via, pre = poses
    assert math.hypot(via[0] - cube[0], via[1] - cube[1]) >= 0.40
    assert abs(math.hypot(pre[0] - cube[0], pre[1] - cube[1]) - 0.60) < 1e-6
    for x, y, _ in poses:
        assert wall_clearance(x, y) >= 0.30


def test_recovery_pose_rotates_away_from_wall():
    # Cube near the south wall in the right zone: straight-behind pose would be outside the arena
    cube = (1.80, -1.60)
    poses = recovery_approach_poses(cube, 'blue', (1.60, -1.00), standoff=0.60,
                                    min_clearance=0.30, cube_keepout=0.40)
    pre = poses[-1]
    assert -3.0 < pre[0] < 3.0 and -2.0 < pre[1] < 2.0
    assert wall_clearance(pre[0], pre[1]) >= 0.30


def test_recovery_gives_up_when_cube_is_pinned_in_corner():
    poses = recovery_approach_poses((2.88, 1.88), 'red', (2.0, 1.0), standoff=0.60,
                                    min_clearance=0.30, cube_keepout=0.40)
    assert poses == []


def test_recovery_rejects_push_that_scrapes_a_wall():
    # Cube stopped 8 cm from the x=-0.35 wall face: any push past the wall end would rub the robot
    poses = recovery_approach_poses((-0.57, 0.80), 'green', (-0.82, 0.80), standoff=0.60,
                                    min_clearance=0.30, cube_keepout=0.40)
    for x, y, yaw in poses:
        assert wall_clearance(x, y) >= 0.30
    if poses:
        x, y, yaw = poses[-1]
        for s in range(18):
            px, py = x + 0.05 * s * math.cos(yaw), y + 0.05 * s * math.sin(yaw)
            assert wall_clearance(px, py) >= 0.20


if __name__ == '__main__':
    test_cube_in_target_zone_limits()
    test_straight_final_approach_ends_with_plus_x_run_in()
    test_straight_final_approach_never_turns_back_past_run_in()
    test_corridor_clearance_sees_cube_wall_contact()
    test_recovery_poses_go_around_cube_and_avoid_walls()
    test_recovery_pose_rotates_away_from_wall()
    test_recovery_gives_up_when_cube_is_pinned_in_corner()
    test_recovery_rejects_push_that_scrapes_a_wall()
    print('ALL ARENA GEOMETRY TESTS PASSED!')
