"""
Fixed competition-arena geometry (Project Brief page 3) and pure helpers for the mission FSM.

Kept free of ROS imports so every rule (delivery check, straight final push, LiDAR
corridor guard, recovery approach poses) can be unit-tested without a simulator.
"""

import math
from typing import Optional

CUBE_HALF = 0.09
TARGET_HALF = 0.30
TARGET_CENTERS = {
    'red': (2.35, 1.20),
    'green': (2.35, 0.00),
    'blue': (2.35, -1.20),
}

# Gate centers in the inner walls: x=-0.35 open for y in (-0.55, 0.55), x=0.90 open for y in (-1.00, 0.20)
GATE_1 = (-0.35, 0.00)
GATE_2 = (0.90, -0.40)

# Wall rectangles (xmin, xmax, ymin, ymax), 0.10 m thick
WALLS = (
    (-3.10, 3.10, 2.00, 2.10),
    (-3.10, 3.10, -2.10, -2.00),
    (3.00, 3.10, -2.10, 2.10),
    (-3.10, -3.00, -2.10, 2.10),
    (-0.40, -0.30, -2.00, -0.55),
    (-0.40, -0.30, 0.55, 2.00),
    (0.85, 0.95, -2.00, -1.00),
    (0.85, 0.95, 0.20, 2.00),
)

Point = tuple[float, float]
Pose = tuple[float, float, float]


def wall_clearance(x: float, y: float) -> float:
    """Distance from (x, y) to the nearest wall surface (0 inside a wall or outside the arena)."""
    if not (-3.0 < x < 3.0 and -2.0 < y < 2.0):
        return 0.0
    best = math.inf
    for xmin, xmax, ymin, ymax in WALLS:
        dx = max(xmin - x, 0.0, x - xmax)
        dy = max(ymin - y, 0.0, y - ymax)
        best = min(best, math.hypot(dx, dy))
    return best


def cube_in_target_zone(cube: Point, color: str, tolerance: float = 0.0) -> bool:
    """True if a 0.18 m cube centered at `cube` lies fully inside the 0.60 m target zone."""
    zx, zy = TARGET_CENTERS[color]
    limit = TARGET_HALF - CUBE_HALF + tolerance
    return abs(cube[0] - zx) <= limit and abs(cube[1] - zy) <= limit


def straight_final_approach(
    waypoints: list[Point], final: Point, run_in: float, start: Point,
) -> list[Point]:
    """End the push path with a straight +X segment of length `run_in` into `final`.

    Points at or beyond the run-in start are dropped so the robot never doubles back. If the
    robot (`start`) is already past the run-in start, it heads straight for `final` instead of
    turning back and leaving the cube behind.
    """
    fx, fy = final
    run_in_start = (round(fx - run_in, 3), fy)
    if start[0] >= run_in_start[0] - 0.10:
        return [final]
    kept = [p for p in waypoints if p[0] < run_in_start[0] - 0.10]
    return kept + [run_in_start, final]


def corridor_clearance(
    ranges, angle_min: float, angle_increment: float,
    range_min: float, range_max: float, half_width: float,
) -> tuple[float, float]:
    """Nearest LiDAR hit straight ahead / behind inside a corridor of +/- half_width.

    Returns (front, rear) distances along the robot x axis; 10.0 when the corridor is clear.
    """
    front = rear = 10.0
    for i, r in enumerate(ranges):
        if not math.isfinite(r) or r < range_min or r > range_max:
            continue
        ang = angle_min + i * angle_increment
        px, py = r * math.cos(ang), r * math.sin(ang)
        if abs(py) > half_width:
            continue
        if px > 0.0:
            front = min(front, px)
        else:
            rear = min(rear, -px)
    return front, rear


def push_heading(cube: Point, color: str) -> float:
    """Direction to push a cube from wherever it is: toward the next gate, then the target."""
    if cube[0] < GATE_1[0]:
        gx, gy = GATE_1
    elif cube[0] < GATE_2[0]:
        gx, gy = GATE_2
    else:
        gx, gy = TARGET_CENTERS[color]
    return math.atan2(gy - cube[1], gx - cube[0])


def _push_line_clear(x: float, y: float, yaw: float, travel: float, clearance: float) -> bool:
    """True if the robot center can travel `travel` metres along `yaw` keeping `clearance` to walls."""
    steps = int(travel / 0.05) + 1
    return all(
        wall_clearance(x + s * 0.05 * math.cos(yaw), y + s * 0.05 * math.sin(yaw)) >= clearance
        for s in range(steps)
    )


def pre_push_pose(
    cube: Point, color: str, standoff: float, min_clearance: float, line_clearance: float = 0.20,
) -> Optional[Pose]:
    """Pose `standoff` behind the cube facing the push direction, turned up to 90 deg away from
    walls if needed. The robot's path through the cube's spot must also clear the walls
    (half-width 0.17 m + margin). None when the cube is pinned at a wall."""
    base = push_heading(cube, color)
    for k in (0, 1, -1, 2, -2, 3, -3, 4, -4, 5, -5, 6, -6, 7, -7, 8, -8, 9, -9):
        yaw = base + k * math.radians(10.0)
        x = cube[0] - standoff * math.cos(yaw)
        y = cube[1] - standoff * math.sin(yaw)
        if wall_clearance(x, y) >= min_clearance and _push_line_clear(
            x, y, yaw, standoff + 0.25, line_clearance
        ):
            return (x, y, yaw)
    return None


def _segment_point_distance(a: Point, b: Point, p: Point) -> float:
    ax, ay = a
    bx, by = b
    vx, vy = bx - ax, by - ay
    seg2 = vx * vx + vy * vy
    t = 0.0 if seg2 < 1e-12 else max(0.0, min(1.0, ((p[0] - ax) * vx + (p[1] - ay) * vy) / seg2))
    return math.hypot(p[0] - (ax + t * vx), p[1] - (ay + t * vy))


def recovery_approach_poses(
    cube: Point, color: str, robot: Point, standoff: float,
    min_clearance: float, cube_keepout: float,
) -> list[Pose]:
    """Nav2 goals to get behind a displaced cube without driving through it.

    Nav2 cannot see cubes (the LiDAR scans above them), so when the straight line from the
    robot to the pre-push pose passes within `cube_keepout` of the cube, a side via-point
    is inserted first. Empty when no reachable pre-push pose exists.
    """
    pre = pre_push_pose(cube, color, standoff, min_clearance)
    if pre is None:
        return []
    if _segment_point_distance(robot, pre[:2], cube) >= cube_keepout:
        return [pre]

    yaw = pre[2]
    nx, ny = -math.sin(yaw), math.cos(yaw)
    side = 1.0 if (robot[0] - cube[0]) * nx + (robot[1] - cube[1]) * ny >= 0.0 else -1.0
    via: Optional[Pose] = None
    for s in (side, -side):
        vx = cube[0] + s * (cube_keepout + 0.15) * nx
        vy = cube[1] + s * (cube_keepout + 0.15) * ny
        if wall_clearance(vx, vy) >= min_clearance:
            via = (vx, vy, math.atan2(pre[1] - vy, pre[0] - vx))
            break
    return [via, pre] if via is not None else [pre]
