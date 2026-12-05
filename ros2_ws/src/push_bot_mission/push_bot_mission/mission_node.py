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
     tracked by a low-speed curvature-regulated discrete-time PID controller with
     proportional differential-drive wheel-speed scaling and LiDAR wall guard.
  4. Recovery state (`RECOVER`) with bounded retries for robustness.

FSM Flow:
  WAIT_READY -> NAV_TO_PRE_PUSH -> VISUAL_ALIGN -> ENGAGE_CUBE
             -> PLAN_PUSH_PATH (Nav2 A*) -> PUSH_TO_TARGET
             -> RELEASE_AND_BACKOUT -> (next cube) -> MISSION_COMPLETE
"""

from enum import Enum
import json
import math
from typing import Optional

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import ComputePathToPose, NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
import tf2_ros

from push_bot_mission.pid_controller import DiscretePID, clamp, scale_diff_drive_cmd, wrap_angle


class MissionState(Enum):
    WAIT_READY = 'WAIT_READY'
    NAV_TO_PRE_PUSH = 'NAV_TO_PRE_PUSH'
    VISUAL_ALIGN = 'VISUAL_ALIGN'
    ENGAGE_CUBE = 'ENGAGE_CUBE'
    PLAN_PUSH_PATH = 'PLAN_PUSH_PATH'
    PUSH_TO_TARGET = 'PUSH_TO_TARGET'
    RELEASE_AND_BACKOUT = 'RELEASE_AND_BACKOUT'
    RECOVER = 'RECOVER'
    MISSION_COMPLETE = 'MISSION_COMPLETE'


# Official Fixed Competition Arena Task Geometry (Project Brief Page 3)
# Approach sequences route strictly through cleared lanes so Nav2 (whose 0.25m LiDAR
# clears the 0.18m cubes) NEVER drives into undelivered cubes on return trips.
CUBE_MISSIONS = {
    'blue': {
        'nominal_cube_pos': (-1.60, -1.20),
        'target_delivery_pose': (2.10, -1.20, 0.0),  # Stops 0.25m before (2.35, -1.20)
        # Robot starts at (-2.4, -1.4): go directly behind blue cube, angled toward Gate 1
        'approach_poses': [
            (-2.12, -1.52, 0.56),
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
        'target_delivery_pose': (2.12, 1.18, 0.0),   # Places cube inside (2.35+/-0.21, 1.20+/-0.21)
        # After Blue and Green are cleared, route via the empty center/west corridor
        # to get cleanly behind Red without touching it!
        'approach_poses': [
            (-2.30, 0.00, 1.57),
            (-2.12, 1.52, -0.56),
        ],
        'fallback_push_waypoints': [
            (-1.05, 0.55),
            (-0.35, 0.05),
            (0.30, -0.20),
            (0.90, -0.35),
            (1.45, 0.35),
            (1.70, 1.05),
            (2.12, 1.18),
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
        self.declare_parameter('engage_extra_push_m', 0.14)
        self.declare_parameter('push_speed_straight', 0.22)
        self.declare_parameter('push_speed_turn', 0.11)
        self.declare_parameter('push_heading_kp', 1.25)
        self.declare_parameter('push_heading_ki', 0.04)
        self.declare_parameter('push_heading_kd', 0.15)
        self.declare_parameter('push_max_w', 0.45)
        self.declare_parameter('waypoint_tolerance_m', 0.14)
        self.declare_parameter('final_target_tolerance_m', 0.07)
        self.declare_parameter('backout_speed', -0.20)
        self.declare_parameter('backout_distance_m', 0.45)
        self.declare_parameter('wall_safety_dist_m', 0.28)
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
        self.engage_extra = float(self.get_parameter('engage_extra_push_m').value)
        self.push_v_straight = float(self.get_parameter('push_speed_straight').value)
        self.push_v_turn = float(self.get_parameter('push_speed_turn').value)
        self.wp_tol = float(self.get_parameter('waypoint_tolerance_m').value)
        self.final_tol = float(self.get_parameter('final_target_tolerance_m').value)
        self.backout_speed = float(self.get_parameter('backout_speed').value)
        self.backout_dist = float(self.get_parameter('backout_distance_m').value)
        self.wall_safety = float(self.get_parameter('wall_safety_dist_m').value)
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
        self.front_min_wall = 10.0
        self.rear_min_wall = 10.0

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
        """Project OpenCV camera detection (cx_norm, est_distance_m) into `map` frame via TF2."""
        cam_pose = self._lookup_2d_pose('map', 'camera_link')
        if cam_pose is None or not det.get('detected', False):
            return None

        cx_norm = float(det['cx_norm'])
        dist = float(det['est_distance_m'])
        if not (0.15 <= dist <= 3.5):
            return None

        # Horizontal bearing angle in camera_link (+Y left, +X forward)
        bearing = -math.atan(cx_norm * math.tan(CAMERA_HFOV_RAD * 0.5))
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
        except Exception as exc:
            self.get_logger().warning(f'Invalid perception JSON: {exc}')

    def _scan_cb(self, msg: LaserScan):
        front_min = 10.0
        rear_min = 10.0
        for i, r in enumerate(msg.ranges):
            if not math.isfinite(r) or r < msg.range_min or r > msg.range_max:
                continue
            ang = wrap_angle(msg.angle_min + i * msg.angle_increment)
            if abs(ang) <= math.radians(25.0):
                front_min = min(front_min, r)
            elif abs(ang) >= math.radians(155.0):
                rear_min = min(rear_min, r)
        self.front_min_wall = front_min
        self.rear_min_wall = rear_min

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
            self._computed_push_waypoints = list(self._current_mission()['fallback_push_waypoints'])
            self._path_ready = True
            return
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._on_path_result)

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

            sampled.append((tx, ty))
            self._computed_push_waypoints = sampled
            self.get_logger().info(
                f'[A* PLAN] Nav2 ComputePathToPose produced {len(raw_poses)} raw poses '
                f'-> {len(sampled)} smooth push waypoints for {self._current_color()} cube.'
            )
        else:
            self.get_logger().warning(
                'Nav2 ComputePathToPose failed — falling back to precomputed gate waypoints'
            )
            self._computed_push_waypoints = list(self._current_mission()['fallback_push_waypoints'])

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
                self._transition(MissionState.NAV_TO_PRE_PUSH, 'System ready')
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
        elif self.state == MissionState.RECOVER:
            self._handle_recover(pose)

    def _handle_nav_to_pre_push(self):
        poses = self._current_mission()['approach_poses']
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
        if self.front_min_wall < self.wall_safety:
            self._stop_robot()
            self._recover_reason = f'Wall too close during engage ({self.front_min_wall:.2f}m)'
            self._transition(MissionState.RECOVER, self._recover_reason)
            return

        x, y, yaw = pose
        # Prefer real-time Camera+TF2 estimated cube coordinates; fallback to nominal only if unavailable
        cx, cy = (
            self._estimated_cube_map_pos
            if self._estimated_cube_map_pos is not None
            else self._current_mission()['nominal_cube_pos']
        )

        dist_to_cube = math.hypot(cx - x, cy - y)
        if dist_to_cube <= (0.25 + self.engage_extra):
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
        if self.front_min_wall < self.wall_safety:
            self._stop_robot()
            self._recover_reason = (
                f'LiDAR wall clearance safety tripped ({self.front_min_wall:.2f}m < {self.wall_safety:.2f}m)'
            )
            self._transition(MissionState.RECOVER, self._recover_reason)
            return

        waypoints = self._computed_push_waypoints
        if self._wp_idx >= len(waypoints):
            self._stop_robot()
            self._transition(
                MissionState.RELEASE_AND_BACKOUT,
                f'Reached target delivery pose for {self._current_color()} cube',
            )
            return

        x, y, yaw = pose
        tx, ty = waypoints[self._wp_idx]
        dist = math.hypot(tx - x, ty - y)
        is_final = self._wp_idx == len(waypoints) - 1
        tol = self.final_tol if is_final else self.wp_tol

        if dist <= tol:
            self.get_logger().info(
                f'[{self._current_color()}] Reached A* push waypoint '
                f'{self._wp_idx + 1}/{len(waypoints)} ({tx:.2f}, {ty:.2f})'
            )
            self._wp_idx += 1
            return

        desired_yaw = math.atan2(ty - y, tx - x)
        yaw_err = wrap_angle(desired_yaw - yaw)
        w_cmd = self.push_pid.update(yaw_err, self.dt)

        if abs(yaw_err) > 0.45:
            v_cmd = 0.07
        elif abs(yaw_err) > 0.22:
            v_cmd = self.push_v_turn
        else:
            v_cmd = self.push_v_straight

        if is_final and dist < 0.35:
            v_cmd = min(v_cmd, max(0.08, 0.55 * dist))

        self._send_cmd(v_cmd, w_cmd)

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

        if moved >= self.backout_dist or self.rear_min_wall < self.wall_safety:
            self._stop_robot()
            finished_color = self._current_color()
            self.delivered_cubes.append(finished_color)
            self.retries_for_cube = 0
            self.cube_idx += 1

            total_elapsed = self._now_sec() - (self.mission_start_time or self._now_sec())
            self.get_logger().info(
                f'DELIVERED {finished_color.upper()} cube! '
                f'Delivered: {len(self.delivered_cubes)}/{len(self.cube_order)} '
                f'in {total_elapsed:.1f}s'
            )

            if self.cube_idx >= len(self.cube_order):
                summary = (
                    f'ALL {len(self.cube_order)} CUBES DELIVERED ({self.delivered_cubes}) '
                    if len(self.delivered_cubes) == len(self.cube_order)
                    else f'Delivered {len(self.delivered_cubes)}/{len(self.cube_order)} ({self.delivered_cubes}) '
                )
                self._transition(
                    MissionState.MISSION_COMPLETE,
                    f'{summary}in {total_elapsed:.1f}s!',
                )
            else:
                self._transition(
                    MissionState.NAV_TO_PRE_PUSH,
                    f'Proceeding to next cube: {self._current_color()}',
                )
            return

        self._send_cmd(self.backout_speed, 0.0)

    def _handle_recover(self, pose: tuple[float, float, float]):
        if self._action_start_pose is None:
            self._action_start_pose = pose

        moved = math.hypot(
            pose[0] - self._action_start_pose[0],
            pose[1] - self._action_start_pose[1],
        )
        elapsed = self._now_sec() - self.state_enter_time

        if moved < 0.25 and elapsed < 1.5 and self.rear_min_wall > self.wall_safety:
            self._send_cmd(-0.18, 0.0)
            return

        self._stop_robot()
        self.retries_for_cube += 1
        color = self._current_color()

        if self.retries_for_cube <= self.max_retries:
            self.get_logger().warning(
                f'[RECOVER] Retry {self.retries_for_cube}/{self.max_retries} for {color} cube '
                f'(cause: {self._recover_reason})'
            )
            self._transition(MissionState.NAV_TO_PRE_PUSH, f'Recovery retry for {color}')
        else:
            self.get_logger().error(
                f'[RECOVER] Max retries exceeded for {color} cube — skipping.'
            )
            self.retries_for_cube = 0
            self.cube_idx += 1
            if self.cube_idx >= len(self.cube_order):
                total_elapsed = self._now_sec() - (self.mission_start_time or self._now_sec())
                self._transition(
                    MissionState.MISSION_COMPLETE,
                    f'Delivered {len(self.delivered_cubes)}/{len(self.cube_order)} '
                    f'({self.delivered_cubes}) in {total_elapsed:.1f}s',
                )
            else:
                self._transition(
                    MissionState.NAV_TO_PRE_PUSH,
                    f'Skipped {color}; moving to {self._current_color()}',
                )


def main(args=None):
    rclpy.init(args=args)
    node = AutonomousMissionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._stop_robot()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
