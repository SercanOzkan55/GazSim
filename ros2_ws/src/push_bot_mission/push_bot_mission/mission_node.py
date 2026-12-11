#!/usr/bin/env python3
"""
Faz 6 — Autonomous Object-Pushing Mission Executive (Recovery-Enabled FSM).

Key Engineering Capabilities (aligned with Course Slides & Project Brief):
  1. Cube-safe Nav2 navigation (`NavigateToPose` with A* Global Planner) routing
     through already-cleared corridors so undelivered cubes are NEVER knocked.
  2. Real-time RGB Camera + TF2 (`map -> camera_link`) projection estimating
     the target cube's (x, y) coordinates in the `map` frame from OpenCV
     bearing (`cx_norm`) and pinhole distance (`est_distance_m`).
  3. Dynamic Nav2 A* pushing path generation (`ComputePathToPose`) from the
     engaged cube pose through both inner-wall gates to the matching target zone,
     always ending with a straight 0.45 m +X run-in so the cube enters the zone
     square-on, tracked by a low-speed curvature-regulated discrete-time PID
     controller with proportional differential-drive wheel-speed scaling.
  4. LiDAR corridor guard that accounts for the cube sticking out 0.34 m ahead of
     the LiDAR, so pushing stops before the cube reaches a wall.
  5. Camera-verified delivery: after backing out, the cube must be seen fully
     inside the matching target zone before it counts as delivered.
  6. Recovery state (`RECOVER`) with bounded retries that re-locates the cube with
     the camera and approaches it where it is now (not where it started).

FSM Flow:
  WAIT_READY -> NAV_TO_PRE_PUSH -> VISUAL_ALIGN -> ENGAGE_CUBE
             -> PLAN_PUSH_PATH (Nav2 A*) -> PUSH_TO_TARGET
             -> RELEASE_AND_BACKOUT -> VERIFY_DELIVERY -> (next cube) -> MISSION_COMPLETE
"""

from enum import Enum
import json
import math
import statistics
from typing import Optional

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import ComputePathToPose, NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
import tf2_ros

from push_bot_mission.arena_geometry import (
    corridor_clearance,
    cube_in_target_zone,
    recovery_approach_poses,
    straight_final_approach,
)
from push_bot_mission.pid_controller import DiscretePID, clamp, scale_diff_drive_cmd, wrap_angle


class MissionState(Enum):
    WAIT_READY = 'WAIT_READY'
    NAV_TO_PRE_PUSH = 'NAV_TO_PRE_PUSH'
    VISUAL_ALIGN = 'VISUAL_ALIGN'
    ENGAGE_CUBE = 'ENGAGE_CUBE'
    PLAN_PUSH_PATH = 'PLAN_PUSH_PATH'
    PUSH_TO_TARGET = 'PUSH_TO_TARGET'
    RELEASE_AND_BACKOUT = 'RELEASE_AND_BACKOUT'
    VERIFY_DELIVERY = 'VERIFY_DELIVERY'
    RECOVER = 'RECOVER'
    MISSION_COMPLETE = 'MISSION_COMPLETE'


# Official Fixed Competition Arena Task Geometry (Project Brief Page 3)
# Approach sequences route strictly through cleared lanes so Nav2 (whose 0.25m LiDAR
# clears the 0.18m cubes) NEVER drives into undelivered cubes on return trips.
CUBE_MISSIONS = {
    'blue': {
        'nominal_cube_pos': (-1.60, -1.20),
        'target_delivery_pose': (2.10, -1.20, 0.0),  # Stops 0.25m before (2.35, -1.20)
        # Robot starts at (-2.4, -1.4): go directly behind blue cube, square to its face.
        # The cubes are axis-aligned; at a 32-degree approach a cube is 0.248 m wide to the
        # pusher, wider than the 0.24 m pocket, so it rides a wing tip ~0.13 m off-center.
        'approach_poses': [
            (-2.22, -1.20, 0.0),
        ],
        'fallback_push_waypoints': [
            (-1.05, -0.55),
            (-0.35, -0.05),
            (0.30, -0.25),
            (0.90, -0.45),
            (1.50, -1.15),
            (2.10, -1.20),
        ],
    },
    'green': {
        'nominal_cube_pos': (-1.60, 0.00),
        'target_delivery_pose': (2.10, 0.00, 0.0),   # Stops 0.25m before (2.35, 0.00)
        # After Blue is cleared, route via the empty south/west corridor BELOW Green
        # so the robot never touches Green at (-1.60, 0.00) while getting behind it!
        'approach_poses': [
            (-1.10, -0.85, 3.14),
            (-2.30, -0.85, 1.57),
            (-2.22, 0.00, 0.0),
        ],
        'fallback_push_waypoints': [
            (-0.35, 0.00),
            (0.30, -0.25),
            (0.90, -0.35),
            (1.55, -0.05),
            (2.10, 0.00),
        ],
    },
    'red': {
        'nominal_cube_pos': (-1.60, 1.20),
        'target_delivery_pose': (2.10, 1.20, 0.0),   # Stops 0.25m before (2.35, 1.20)
        # After Blue and Green are cleared, route via the empty center/west corridor
        # to get cleanly behind Red (square to its face) without touching it!
        'approach_poses': [
            (-2.30, 0.00, 1.57),
            (-2.22, 1.20, 0.0),
        ],
        'fallback_push_waypoints': [
            (-1.05, 0.55),
            (-0.35, 0.05),
            (0.30, -0.20),
            (0.90, -0.35),
            (1.45, 0.35),
            (1.70, 1.05),
            (2.10, 1.20),
        ],
    },
}

CAMERA_HFOV_RAD = 1.25


class AutonomousMissionNode(Node):
    def __init__(self):
        super().__init__('mission_node')

        self.declare_parameter('cube_order', ['blue', 'green', 'red'])
        self.declare_parameter('control_rate_hz', 20.0)
        self.declare_parameter('align_kp', 1.10)
        self.declare_parameter('align_ki', 0.05)
        self.declare_parameter('align_kd', 0.12)
        self.declare_parameter('align_max_w', 0.55)
        self.declare_parameter('align_tolerance_norm', 0.08)
        self.declare_parameter('align_timeout_s', 15.0)
        self.declare_parameter('engage_speed', 0.16)
        self.declare_parameter('engage_standoff_m', 0.14)
        self.declare_parameter('seat_distance_m', 0.22)
        self.declare_parameter('push_speed_straight', 0.22)
        self.declare_parameter('push_speed_turn', 0.11)
        self.declare_parameter('push_heading_kp', 1.25)
        self.declare_parameter('push_heading_ki', 0.04)
        self.declare_parameter('push_heading_kd', 0.15)
        self.declare_parameter('push_max_w', 0.45)
        self.declare_parameter('push_min_turn_radius_m', 0.35)
        self.declare_parameter('waypoint_tolerance_m', 0.14)
        self.declare_parameter('final_target_tolerance_m', 0.07)
        self.declare_parameter('final_run_in_m', 0.80)
        self.declare_parameter('final_lookahead_m', 0.30)
        self.declare_parameter('backout_speed', -0.20)
        self.declare_parameter('backout_distance_m', 0.45)
        self.declare_parameter('cube_front_offset_m', 0.34)
        self.declare_parameter('robot_rear_offset_m', 0.26)
        self.declare_parameter('guard_half_width_m', 0.17)
        self.declare_parameter('wall_margin_m', 0.08)
        self.declare_parameter('verify_timeout_s', 3.0)
        self.declare_parameter('verify_min_samples', 5)
        self.declare_parameter('verify_zone_tolerance_m', 0.0)
        self.declare_parameter('recover_locate_s', 1.5)
        self.declare_parameter('recover_standoff_m', 0.60)
        self.declare_parameter('max_retries_per_cube', 2)
        self.declare_parameter('max_mission_time_s', 480.0)

        self.cube_order = list(self.get_parameter('cube_order').value)
        rate_hz = float(self.get_parameter('control_rate_hz').value)
        self.dt = 1.0 / rate_hz

        self.align_pid = DiscretePID(
            kp=float(self.get_parameter('align_kp').value),
            ki=float(self.get_parameter('align_ki').value),
            kd=float(self.get_parameter('align_kd').value),
            u_min=-float(self.get_parameter('align_max_w').value),
            u_max=float(self.get_parameter('align_max_w').value),
        )
        self.push_pid = DiscretePID(
            kp=float(self.get_parameter('push_heading_kp').value),
            ki=float(self.get_parameter('push_heading_ki').value),
            kd=float(self.get_parameter('push_heading_kd').value),
            u_min=-float(self.get_parameter('push_max_w').value),
            u_max=float(self.get_parameter('push_max_w').value),
        )

        self.align_tol = float(self.get_parameter('align_tolerance_norm').value)
        self.align_timeout = float(self.get_parameter('align_timeout_s').value)
        self.engage_speed = float(self.get_parameter('engage_speed').value)
        # Gap left between pusher and cube when ENGAGE stops; contact happens at push speed
        self.engage_standoff = float(self.get_parameter('engage_standoff_m').value)
        # Straight travel at the start of PUSH_TO_TARGET: closes the standoff and seats the cube
        self.seat_distance = float(self.get_parameter('seat_distance_m').value)
        self.push_v_straight = float(self.get_parameter('push_speed_straight').value)
        self.push_v_turn = float(self.get_parameter('push_speed_turn').value)
        self.push_min_radius = float(self.get_parameter('push_min_turn_radius_m').value)
        self.wp_tol = float(self.get_parameter('waypoint_tolerance_m').value)
        self.final_tol = float(self.get_parameter('final_target_tolerance_m').value)
        self.final_run_in = float(self.get_parameter('final_run_in_m').value)
        self.final_lookahead = float(self.get_parameter('final_lookahead_m').value)
        self.backout_speed = float(self.get_parameter('backout_speed').value)
        self.backout_dist = float(self.get_parameter('backout_distance_m').value)
        # LiDAR guards measured from the LiDAR (base_link x = 0): stop before the cube front
        # (0.34 m ahead) or the robot rear (0.26 m behind) gets within wall_margin of a wall
        wall_margin = float(self.get_parameter('wall_margin_m').value)
        self.front_guard = float(self.get_parameter('cube_front_offset_m').value) + wall_margin
        self.rear_guard = float(self.get_parameter('robot_rear_offset_m').value) + wall_margin
        self.guard_half_width = float(self.get_parameter('guard_half_width_m').value)
        self.verify_timeout = float(self.get_parameter('verify_timeout_s').value)
        self.verify_min_samples = int(self.get_parameter('verify_min_samples').value)
        self.verify_tol = float(self.get_parameter('verify_zone_tolerance_m').value)
        self.recover_locate_s = float(self.get_parameter('recover_locate_s').value)
        self.recover_standoff = float(self.get_parameter('recover_standoff_m').value)
        self.max_retries = int(self.get_parameter('max_retries_per_cube').value)
        self.max_mission_time = float(self.get_parameter('max_mission_time_s').value)

        # ROS 2 interfaces
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.state_pub = self.create_publisher(String, '/mission/state', 10)
        self.det_sub = self.create_subscription(
            String, '/perception/cube_detections', self._det_cb, 10
        )
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self._scan_cb, 10)
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.path_client = ActionClient(self, ComputePathToPose, 'compute_path_to_pose')

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # Runtime state
        self.state = MissionState.WAIT_READY
        self.cube_idx = 0
        self.approach_idx = 0
        self.retries_for_cube = 0
        self.delivered_cubes = []
        self.mission_start_time = None
        self.state_enter_time = self._now_sec()

        self.latest_detections: dict = {}
        self.last_det_time = -1.0
        self._det_seq = 0
        self.front_clear = 10.0
        self.rear_clear = 10.0

        self._approach_poses: list[tuple[float, float, float]] = []
        self._last_known_cube_pos: Optional[tuple[float, float]] = None
        self._cube_samples: list[tuple[float, float]] = []
        self._sample_seq = 0
        self._recover_backed_out = False
        self._recover_locate_start = 0.0

        self._nav_goal_sent = False
        self._nav_result_status: Optional[int] = None
        self._path_goal_sent = False
        self._computed_push_waypoints: list[tuple[float, float]] = []
        self._path_ready = False

        self._align_stable_ticks = 0
        self._estimated_cube_map_pos: Optional[tuple[float, float]] = None
        self._wp_idx = 0
        self._action_start_pose: Optional[tuple[float, float, float]] = None
        self._recover_reason = ''

        self.timer = self.create_timer(self.dt, self._control_loop)
        self.get_logger().info(
            f'AutonomousMissionNode started. Queue: {self.cube_order}. '
            'Waiting for Nav2 (NavigateToPose + ComputePathToPose), TF2, and camera...'
        )

    # ==================== HELPERS ====================
    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _current_color(self) -> str:
        return self.cube_order[self.cube_idx]

    def _current_mission(self) -> dict:
        return CUBE_MISSIONS[self._current_color()]

    def _transition(self, new_state: MissionState, reason: str = ''):
        old_state = self.state
        self.state = new_state
        self.state_enter_time = self._now_sec()
        self.align_pid.reset()
        self.push_pid.reset()
        self._nav_goal_sent = False
        self._nav_result_status = None
        self._path_goal_sent = False
        self._path_ready = False
        self._align_stable_ticks = 0
        self._action_start_pose = None
        self._cube_samples = []
        self._recover_backed_out = False

        if new_state == MissionState.NAV_TO_PRE_PUSH:
            self.approach_idx = 0
            self._estimated_cube_map_pos = None
        if new_state != MissionState.PUSH_TO_TARGET:
            self._wp_idx = 0

        msg = String()
        cube_label = self._current_color() if self.cube_idx < len(self.cube_order) else 'none'
        msg.data = f'{new_state.value}:{cube_label}'
        self.state_pub.publish(msg)

        suffix = f' — {reason}' if reason else ''
        self.get_logger().info(
            f'[FSM] {old_state.value} -> {new_state.value} (cube={cube_label}){suffix}'
        )

    def _start_approach(self, poses, reason: str):
        self._approach_poses = list(poses)
        self._transition(MissionState.NAV_TO_PRE_PUSH, reason)

    def _finish_cube(self, delivered: bool, reason: str):
        """Close out the current cube (delivered or given up) and move to the next one."""
        color = self._current_color()
        if delivered:
            self.delivered_cubes.append(color)
        self.retries_for_cube = 0
        self._last_known_cube_pos = None
        self.cube_idx += 1

        total_elapsed = self._now_sec() - (self.mission_start_time or self._now_sec())
        summary = (
            f'Delivered {len(self.delivered_cubes)}/{len(self.cube_order)} '
            f'({self.delivered_cubes}) in {total_elapsed:.1f}s'
        )
        if self.cube_idx >= len(self.cube_order):
            self._transition(MissionState.MISSION_COMPLETE, f'{reason}. {summary}')
        else:
            self._start_approach(
                self._current_mission()['approach_poses'],
                f'{reason}. {summary}; next cube: {self._current_color()}',
            )

    def _collect_cube_sample(self) -> None:
        """Add one map-frame cube estimate from each new camera frame of the current color."""
        if self._det_seq == self._sample_seq:
            return
        self._sample_seq = self._det_seq
        det = self.latest_detections.get(self._current_color(), {'detected': False})
        est = self._estimate_cube_map_pos(det)
        if est is not None:
            self._cube_samples.append(est)

    def _median_cube_sample(self) -> tuple[float, float]:
        return (
            statistics.median(p[0] for p in self._cube_samples),
            statistics.median(p[1] for p in self._cube_samples),
        )

    def _send_cmd(self, v: float, w: float):
        v_safe, w_safe = scale_diff_drive_cmd(v, w)
        msg = Twist()
        msg.linear.x = float(v_safe)
        msg.angular.z = float(w_safe)
        self.cmd_pub.publish(msg)

    def _stop_robot(self):
        self._send_cmd(0.0, 0.0)

    def _lookup_2d_pose(self, target_frame: str, source_frame: str) -> Optional[tuple[float, float, float]]:
        try:
            tf = self.tf_buffer.lookup_transform(
                target_frame, source_frame, rclpy.time.Time(), timeout=Duration(seconds=0.05)
            )
            x = tf.transform.translation.x
            y = tf.transform.translation.y
            q = tf.transform.rotation
            siny = 2.0 * (q.w * q.z + q.x * q.y)
            cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
            yaw = math.atan2(siny, cosy)
            return (x, y, yaw)
        except Exception:
            return None

    def _estimate_cube_map_pos(self, det: dict) -> Optional[tuple[float, float]]:
        """Project the OpenCV camera detection into the `map` frame via TF2."""
        if not det.get('detected', False):
            return None
        dist = float(det['est_distance_m'])
        if not (0.15 <= dist <= 3.5):
            return None

        if 'base_x' in det:
            # Ground-plane estimate from the detector, already in base_footprint
            robot = self._lookup_2d_pose('map', 'base_footprint')
            if robot is None:
                return None
            rx, ry, ryaw = robot
            bx, by = float(det['base_x']), float(det['base_y'])
            est_x = rx + bx * math.cos(ryaw) - by * math.sin(ryaw)
            est_y = ry + bx * math.sin(ryaw) + by * math.cos(ryaw)
        else:
            cam_pose = self._lookup_2d_pose('map', 'camera_link')
            if cam_pose is None:
                return None
            # Horizontal bearing angle in camera_link (+Y left, +X forward)
            bearing = -math.atan(float(det['cx_norm']) * math.tan(CAMERA_HFOV_RAD * 0.5))
            cam_x, cam_y, cam_yaw = cam_pose
            world_angle = cam_yaw + bearing
            # Add half cube size (0.09 m) from front face to cube center
            center_dist = dist + 0.09
            est_x = cam_x + center_dist * math.cos(world_angle)
            est_y = cam_y + center_dist * math.sin(world_angle)

        if -2.9 <= est_x <= 2.9 and -1.9 <= est_y <= 1.9:
            return (est_x, est_y)
        return None

    # ==================== SUBSCRIBER CALLBACKS ====================
    def _det_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
            self.latest_detections = data.get('cubes', {})
            self.last_det_time = self._now_sec()
            self._det_seq += 1
        except Exception as exc:
            self.get_logger().warning(f'Invalid perception JSON: {exc}')

    def _scan_cb(self, msg: LaserScan):
        # Only hits inside the robot-width corridor count, so gate posts beside the path
        # do not trip the guard but a wall in front of the cube does
        self.front_clear, self.rear_clear = corridor_clearance(
            msg.ranges, msg.angle_min, msg.angle_increment,
            msg.range_min, msg.range_max, self.guard_half_width,
        )

    # ==================== NAV2 ACTION HELPERS ====================
    def _make_pose_stamped(self, x: float, y: float, yaw: float) -> PoseStamped:
        ps = PoseStamped()
        ps.header.frame_id = 'map'
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.pose.position.x = float(x)
        ps.pose.position.y = float(y)
        ps.pose.orientation.z = math.sin(yaw * 0.5)
        ps.pose.orientation.w = math.cos(yaw * 0.5)
        return ps

    def _send_nav2_goal(self, x: float, y: float, yaw: float):
        goal = NavigateToPose.Goal()
        goal.pose = self._make_pose_stamped(x, y, yaw)
        self._nav_goal_sent = True
        self._nav_result_status = None
        send_future = self.nav_client.send_goal_async(goal)
        send_future.add_done_callback(self._on_nav_goal_response)

    def _on_nav_goal_response(self, future):
        goal_handle = future.result()
        if not goal_handle or not goal_handle.accepted:
            self.get_logger().error('Nav2 rejected NavigateToPose goal — triggering RECOVER')
            self._nav_result_status = GoalStatus.STATUS_ABORTED
            return
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._on_nav_result)

    def _on_nav_result(self, future):
        result = future.result()
        self._nav_result_status = result.status if result else GoalStatus.STATUS_ABORTED

    def _request_astar_push_path(self, gx: float, gy: float, gyaw: float):
        goal = ComputePathToPose.Goal()
        goal.goal = self._make_pose_stamped(gx, gy, gyaw)
        goal.planner_id = 'GridBased'  # Configured as NavfnPlanner with use_astar: true
        goal.use_start = False         # Uses current localized robot pose automatically
        self._path_goal_sent = True
        self._path_ready = False
        self._computed_push_waypoints = []
        send_future = self.path_client.send_goal_async(goal)
        send_future.add_done_callback(self._on_path_goal_response)

    def _on_path_goal_response(self, future):
        goal_handle = future.result()
        if not goal_handle or not goal_handle.accepted:
            self.get_logger().warning(
                'Nav2 ComputePathToPose rejected — using fallback waypoints for robustness'
            )
            self._computed_push_waypoints = self._fallback_push_waypoints()
            self._path_ready = True
            return
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._on_path_result)

    def _fallback_push_waypoints(self) -> list[tuple[float, float]]:
        tx, ty, _ = self._current_mission()['target_delivery_pose']
        pose = self._lookup_2d_pose('map', 'base_footprint') or (-3.0, 0.0, 0.0)
        return straight_final_approach(
            list(self._current_mission()['fallback_push_waypoints']), (tx, ty),
            self.final_run_in, (pose[0], pose[1]),
        )

    def _on_path_result(self, future):
        result = future.result()
        tx, ty, _ = self._current_mission()['target_delivery_pose']
        if result and result.status == GoalStatus.STATUS_SUCCEEDED and len(result.result.path.poses) >= 2:
            raw_poses = result.result.path.poses
            sampled: list[tuple[float, float]] = []
            start_x = raw_poses[0].pose.position.x
            start_y = raw_poses[0].pose.position.y
            last_x, last_y = start_x, start_y

            for ps in raw_poses[1:-1]:
                px = ps.pose.position.x
                py = ps.pose.position.y
                # Skip very close initial points and space waypoints ~0.42 m apart for smooth pushing
                if math.hypot(px - start_x, py - start_y) < 0.25:
                    continue
                if math.hypot(px - last_x, py - last_y) >= 0.42:
                    sampled.append((round(px, 3), round(py, 3)))
                    last_x, last_y = px, py

            # A diagonal last leg would shift the cube sideways (0.25 m * sin(heading)), so the
            # path always ends with a straight +X run-in to the delivery pose
            sampled = straight_final_approach(sampled, (tx, ty), self.final_run_in, (start_x, start_y))
            self._computed_push_waypoints = sampled
            self.get_logger().info(
                f'[A* PLAN] Nav2 ComputePathToPose produced {len(raw_poses)} raw poses '
                f'-> {len(sampled)} smooth push waypoints for {self._current_color()} cube.'
            )
        else:
            self.get_logger().warning(
                'Nav2 ComputePathToPose failed — falling back to precomputed gate waypoints'
            )
            self._computed_push_waypoints = self._fallback_push_waypoints()

        self._path_ready = True

    # ==================== MAIN FSM LOOP ====================
    def _control_loop(self):
        if (
            self.mission_start_time is not None
            and self.state != MissionState.MISSION_COMPLETE
            and (self._now_sec() - self.mission_start_time) >= self.max_mission_time
        ):
            self._stop_robot()
            self._transition(
                MissionState.MISSION_COMPLETE,
                f'Reached 8-minute time limit ({self.max_mission_time:.0f}s)',
            )
            return

        if self.state == MissionState.WAIT_READY:
            pose = self._lookup_2d_pose('map', 'base_footprint')
            nav_ready = self.nav_client.server_is_ready()
            path_ready = self.path_client.server_is_ready()
            det_ready = self.last_det_time > 0.0
            if pose is not None and nav_ready and path_ready and det_ready:
                self.mission_start_time = self._now_sec()
                self.get_logger().info(
                    f'All subsystems ready (pose={pose[0]:.2f},{pose[1]:.2f}). Starting timed mission!'
                )
                self._start_approach(self._current_mission()['approach_poses'], 'System ready')
            return

        if self.state == MissionState.MISSION_COMPLETE:
            self._stop_robot()
            return

        pose = self._lookup_2d_pose('map', 'base_footprint')
        if pose is None:
            self._stop_robot()
            self.get_logger().warning('TF map -> base_footprint unavailable; holding position.')
            return

        if self.state == MissionState.NAV_TO_PRE_PUSH:
            self._handle_nav_to_pre_push()
        elif self.state == MissionState.VISUAL_ALIGN:
            self._handle_visual_align()
        elif self.state == MissionState.ENGAGE_CUBE:
            self._handle_engage_cube(pose)
        elif self.state == MissionState.PLAN_PUSH_PATH:
            self._handle_plan_push_path()
        elif self.state == MissionState.PUSH_TO_TARGET:
            self._handle_push_to_target(pose)
        elif self.state == MissionState.RELEASE_AND_BACKOUT:
            self._handle_release_and_backout(pose)
        elif self.state == MissionState.VERIFY_DELIVERY:
            self._handle_verify_delivery()
        elif self.state == MissionState.RECOVER:
            self._handle_recover(pose)

    def _handle_nav_to_pre_push(self):
        poses = self._approach_poses
        if not self._nav_goal_sent:
            px, py, pyaw = poses[self.approach_idx]
            self.get_logger().info(
                f"Sending Nav2 A* goal {self.approach_idx + 1}/{len(poses)} "
                f"for {self._current_color()} cube: ({px:.2f}, {py:.2f}, yaw={pyaw:.2f})"
            )
            self._send_nav2_goal(px, py, pyaw)
            return

        if self._nav_result_status is None:
            return

        if self._nav_result_status == GoalStatus.STATUS_SUCCEEDED:
            self.approach_idx += 1
            if self.approach_idx >= len(poses):
                self._transition(MissionState.VISUAL_ALIGN, 'Arrived at pre-push pose')
            else:
                self._nav_goal_sent = False
                self._nav_result_status = None
        else:
            self._recover_reason = (
                f'Nav2 failed at approach step {self.approach_idx + 1} '
                f'(status={self._nav_result_status})'
            )
            self._transition(MissionState.RECOVER, self._recover_reason)

    def _handle_visual_align(self):
        elapsed = self._now_sec() - self.state_enter_time
        if elapsed > self.align_timeout:
            self._stop_robot()
            self._recover_reason = (
                f'Visual alignment timed out after {self.align_timeout:.1f}s '
                f'for {self._current_color()} cube'
            )
            self._transition(MissionState.RECOVER, self._recover_reason)
            return

        color = self._current_color()
        det = self.latest_detections.get(color, {'detected': False})

        if not det.get('detected', False):
            sweep_dir = 1.0 if int(elapsed / 2.5) % 2 == 0 else -1.0
            self._send_cmd(0.0, 0.30 * sweep_dir)
            self._align_stable_ticks = 0
            return

        cx_norm = float(det['cx_norm'])
        w_cmd = self.align_pid.update(-cx_norm, self.dt)

        if abs(cx_norm) <= self.align_tol:
            self._stop_robot()
            self._align_stable_ticks += 1
            est_pos = self._estimate_cube_map_pos(det)
            if est_pos is not None:
                self._estimated_cube_map_pos = est_pos
                self._last_known_cube_pos = est_pos
            if self._align_stable_ticks >= 6:
                if self._estimated_cube_map_pos is not None:
                    ex, ey = self._estimated_cube_map_pos
                    self.get_logger().info(
                        f'[PERCEPTION] Estimated {color.upper()} cube in map frame via Camera+TF2: '
                        f'({ex:.2f}, {ey:.2f})'
                    )
                self._transition(
                    MissionState.ENGAGE_CUBE,
                    f"Aligned {color} cube (cx_norm={cx_norm:+.3f}, d~{det.get('est_distance_m', 0):.2f}m)",
                )
        else:
            self._align_stable_ticks = 0
            self._send_cmd(0.0, w_cmd)

    def _handle_engage_cube(self, pose: tuple[float, float, float]):
        if self.front_clear < self.front_guard:
            self._stop_robot()
            self._recover_reason = f'Wall too close during engage ({self.front_clear:.2f}m ahead)'
            self._transition(MissionState.RECOVER, self._recover_reason)
            return

        x, y, yaw = pose
        # Prefer real-time Camera+TF2 cube coordinates, then the last sighting, then the nominal start
        cx, cy = (
            self._estimated_cube_map_pos
            or self._last_known_cube_pos
            or self._current_mission()['nominal_cube_pos']
        )

        dist_to_cube = math.hypot(cx - x, cy - y)
        # Pocket center is 0.25 m ahead of base_footprint; stop engage_standoff before contact
        if dist_to_cube <= (0.25 + self.engage_standoff):
            self._stop_robot()
            self._transition(
                MissionState.PLAN_PUSH_PATH,
                f'{self._current_color()} cube engaged (dist_to_cube={dist_to_cube:.2f}m)',
            )
            return

        color = self._current_color()
        det = self.latest_detections.get(color, {'detected': False})
        if det.get('detected', False) and det.get('est_distance_m', 9.9) > 0.28:
            w_cmd = clamp(self.align_pid.update(-float(det['cx_norm']), self.dt), -0.35, 0.35)
        else:
            desired_yaw = math.atan2(cy - y, cx - x)
            yaw_err = wrap_angle(desired_yaw - yaw)
            w_cmd = clamp(0.8 * yaw_err, -0.30, 0.30)

        self._send_cmd(self.engage_speed, w_cmd)

    def _handle_plan_push_path(self):
        self._stop_robot()
        if not self._path_goal_sent:
            tx, ty, tyaw = self._current_mission()['target_delivery_pose']
            self._request_astar_push_path(tx, ty, tyaw)
            return

        if self._path_ready:
            self._wp_idx = 0
            self._transition(
                MissionState.PUSH_TO_TARGET,
                f'Following A* push path ({len(self._computed_push_waypoints)} waypoints)',
            )

    def _handle_push_to_target(self, pose: tuple[float, float, float]):
        if self.front_clear < self.front_guard:
            self._stop_robot()
            self._recover_reason = (
                f'LiDAR wall guard tripped: wall {self.front_clear:.2f}m ahead '
                f'< {self.front_guard:.2f}m (cube front + margin)'
            )
            self._transition(MissionState.RECOVER, self._recover_reason)
            return

        x, y, yaw = pose
        if self._action_start_pose is None:
            self._action_start_pose = pose
        sx, sy, syaw = self._action_start_pose
        if math.hypot(x - sx, y - sy) < self.seat_distance:
            # Drive straight until the cube sits against the back plate. Turning while it is
            # still in the pocket mouth lets it catch a wing tip and ride outside the pocket,
            # which shifts it ~0.13 m sideways at delivery.
            w_cmd = self.push_pid.update(wrap_angle(syaw - yaw), self.dt)
            self._send_cmd(self.engage_speed, w_cmd)
            return

        waypoints = self._computed_push_waypoints
        if self._wp_idx >= len(waypoints):
            self._stop_robot()
            self._transition(
                MissionState.RELEASE_AND_BACKOUT,
                f'Reached target delivery pose for {self._current_color()} cube',
            )
            return

        tx, ty = waypoints[self._wp_idx]
        dist = math.hypot(tx - x, ty - y)
        is_final = self._wp_idx == len(waypoints) - 1
        tol = self.final_tol if is_final else self.wp_tol
        # Also count a waypoint once the robot has passed it along the path direction: with the
        # minimum turning radius below, a sharp corner could otherwise make the robot circle it
        px, py = waypoints[self._wp_idx - 1] if self._wp_idx > 0 else (sx, sy)
        passed = (tx - px) * (x - tx) + (ty - py) * (y - ty) > 0.0

        if dist <= tol or passed:
            self.get_logger().info(
                f'[{self._current_color()}] Reached A* push waypoint '
                f'{self._wp_idx + 1}/{len(waypoints)} ({tx:.2f}, {ty:.2f})'
            )
            self._wp_idx += 1
            return

        if is_final:
            # Pure pursuit along the y = ty line: heading converges to +X instead of swinging
            # toward the target point, so the cube stays centered in the zone
            desired_yaw = math.atan2(ty - y, max(tx - x, self.final_lookahead))
        else:
            desired_yaw = math.atan2(ty - y, tx - x)
        yaw_err = wrap_angle(desired_yaw - yaw)
        w_cmd = self.push_pid.update(yaw_err, self.dt)

        if abs(yaw_err) > 0.22:
            v_cmd = self.push_v_turn
        else:
            v_cmd = self.push_v_straight

        if is_final and dist < 0.35:
            v_cmd = min(v_cmd, max(0.08, 0.55 * dist))

        # Never turn tighter than push_min_turn_radius while carrying the cube: in a near pivot
        # the back plate stops pushing it and it slides out along a wing (seen in Gazebo as a
        # ~0.13 m sideways offset at delivery)
        w_max = v_cmd / self.push_min_radius
        self._send_cmd(v_cmd, clamp(w_cmd, -w_max, w_max))

    def _handle_release_and_backout(self, pose: tuple[float, float, float]):
        elapsed = self._now_sec() - self.state_enter_time
        if elapsed < 0.4:
            self._stop_robot()
            return

        if self._action_start_pose is None:
            self._action_start_pose = pose

        moved = math.hypot(
            pose[0] - self._action_start_pose[0],
            pose[1] - self._action_start_pose[1],
        )

        if moved >= self.backout_dist or self.rear_clear < self.rear_guard:
            self._stop_robot()
            self._transition(
                MissionState.VERIFY_DELIVERY,
                f'Backed out {moved:.2f}m; checking {self._current_color()} cube with camera',
            )
            return

        self._send_cmd(self.backout_speed, 0.0)

    def _handle_verify_delivery(self):
        """Count the cube only if the camera sees it fully inside the matching target zone."""
        self._stop_robot()
        color = self._current_color()
        elapsed = self._now_sec() - self.state_enter_time
        if elapsed >= 0.5:  # let the robot settle after backing out
            self._collect_cube_sample()

        if len(self._cube_samples) >= self.verify_min_samples:
            ex, ey = self._median_cube_sample()
            self._last_known_cube_pos = (ex, ey)
            if cube_in_target_zone((ex, ey), color, self.verify_tol):
                total_elapsed = self._now_sec() - (self.mission_start_time or self._now_sec())
                self.get_logger().info(
                    f'DELIVERED {color.upper()} cube! Camera sees it inside the target zone '
                    f'at ({ex:.2f}, {ey:.2f}) after {total_elapsed:.1f}s'
                )
                self._finish_cube(True, f'{color} delivery verified')
            else:
                self._recover_reason = f'{color} cube seen outside target zone at ({ex:.2f}, {ey:.2f})'
                self._transition(MissionState.RECOVER, self._recover_reason)
            return

        if elapsed > self.verify_timeout:
            self.get_logger().warning(
                f'{color} cube not visible after release — delivery NOT confirmed, moving on'
            )
            self._finish_cube(False, f'{color} delivery not confirmed')

    def _handle_recover(self, pose: tuple[float, float, float]):
        if self._action_start_pose is None:
            self._action_start_pose = pose

        if not self._recover_backed_out:
            moved = math.hypot(
                pose[0] - self._action_start_pose[0],
                pose[1] - self._action_start_pose[1],
            )
            elapsed = self._now_sec() - self.state_enter_time
            if moved < 0.25 and elapsed < 1.5 and self.rear_clear > self.rear_guard:
                self._send_cmd(-0.18, 0.0)
                return
            self._recover_backed_out = True
            self._recover_locate_start = self._now_sec()

        # Re-locate the cube with the camera: after an interrupted push it is no longer
        # where it started, and Nav2 cannot see it
        self._stop_robot()
        self._collect_cube_sample()
        locating = self._now_sec() - self._recover_locate_start < self.recover_locate_s
        if len(self._cube_samples) < 3 and locating:
            return
        if self._cube_samples:
            self._last_known_cube_pos = self._median_cube_sample()

        self.retries_for_cube += 1
        color = self._current_color()
        if self.retries_for_cube > self.max_retries:
            self.get_logger().error(f'[RECOVER] Max retries exceeded for {color} cube — skipping.')
            self._finish_cube(False, f'Skipped {color}')
            return

        if self._last_known_cube_pos is not None:
            cube = self._last_known_cube_pos
            poses = recovery_approach_poses(
                cube, color, (pose[0], pose[1]), self.recover_standoff,
                min_clearance=0.30, cube_keepout=0.40,
            )
            where = f'cube at ({cube[0]:.2f}, {cube[1]:.2f})'
            if not poses:
                self.get_logger().error(
                    f'[RECOVER] {color} cube at ({cube[0]:.2f}, {cube[1]:.2f}) is pinned at a wall; '
                    'no pre-push pose reachable — skipping.'
                )
                self._finish_cube(False, f'Skipped {color}')
                return
        else:
            poses = self._current_mission()['approach_poses']
            where = 'cube not located, using nominal approach'
        self.get_logger().warning(
            f'[RECOVER] Retry {self.retries_for_cube}/{self.max_retries} for {color} cube '
            f'(cause: {self._recover_reason}; {where})'
        )
        self._start_approach(poses, f'Recovery retry for {color} ({where})')


def main(args=None):
    # Let Ctrl-C arrive as KeyboardInterrupt while the context is still valid, so the
    # node can shut down cleanly instead of racing rclpy's own signal handler
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = AutonomousMissionNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # On Ctrl-C rclpy may already have shut the context down; publishing would then raise
        if rclpy.ok():
            node._stop_robot()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
