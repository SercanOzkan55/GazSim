#!/usr/bin/env python3
"""
Faz 6 — Autonomous Object-Pushing Mission Executive (Recovery-Enabled FSM).

Architecture (aligned with Week 6 Design Principles & Project Brief):
  States:
    WAIT_READY -> NAV_TO_PRE_PUSH -> VISUAL_ALIGN -> ENGAGE_CUBE
               -> PUSH_TO_TARGET -> RELEASE_AND_BACKOUT -> (next cube)
               -> MISSION_COMPLETE
    Any failure / lost cube / wall-clearance trip -> RECOVER -> retry or skip.

Interfaces:
  Action Client: /navigate_to_pose (nav2_msgs/action/NavigateToPose)
  Subscribes:    /perception/cube_detections (std_msgs/msg/String)
                 /scan (sensor_msgs/msg/LaserScan)
                 TF2: map -> base_footprint
  Publishes:     /cmd_vel (geometry_msgs/msg/Twist)
                 /mission/state (std_msgs/msg/String)
"""

from enum import Enum
import json
import math
from typing import Optional

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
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
    PUSH_TO_TARGET = 'PUSH_TO_TARGET'
    RELEASE_AND_BACKOUT = 'RELEASE_AND_BACKOUT'
    RECOVER = 'RECOVER'
    MISSION_COMPLETE = 'MISSION_COMPLETE'


# Official Fixed Competition Arena Task Geometry (Project Brief Page 3)
# All coordinates are in the aligned `map` frame (origin at arena center).
CUBE_MISSIONS = {
    'blue': {
        'cube_pos': (-1.60, -1.20),
        'target_pos': (2.35, -1.20),
        # Pre-push pose behind blue cube, already angled gently toward Gate 1
        'pre_push': (-2.12, -1.52, 0.56),
        'engage_point': (-1.78, -1.31),
        'push_waypoints': [
            (-1.05, -0.55),
            (-0.35, -0.05),   # Gate 1 center (y in [-0.55, +0.55])
            (0.30, -0.25),
            (0.90, -0.45),    # Gate 2 center (y in [-1.00, +0.20])
            (1.50, -1.15),
            (2.10, -1.20),    # Stops 0.25 m before (2.35, -1.20) -> cube centered in target
        ],
    },
    'green': {
        'cube_pos': (-1.60, 0.00),
        'target_pos': (2.35, 0.00),
        'pre_push': (-2.20, 0.00, 0.0),
        'engage_point': (-1.82, 0.00),
        'push_waypoints': [
            (-0.35, 0.00),    # Gate 1 center
            (0.30, -0.25),
            (0.90, -0.35),    # Gate 2
            (1.55, -0.05),
            (2.10, 0.00),     # Cube lands at (2.35, 0.00)
        ],
    },
    'red': {
        'cube_pos': (-1.60, 1.20),
        'target_pos': (2.35, 1.20),
        'pre_push': (-2.12, 1.52, -0.56),
        'engage_point': (-1.78, 1.31),
        'push_waypoints': [
            (-1.05, 0.55),
            (-0.35, 0.05),    # Gate 1 center
            (0.30, -0.20),
            (0.90, -0.35),    # Gate 2
            (1.45, 0.35),     # Clear of delivered green cube at (2.35, 0.00)
            (1.70, 1.05),
            (2.12, 1.18),     # Cube lands squarely inside (2.35 +/- 0.21, 1.20 +/- 0.21)
        ],
    },
}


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
        self.declare_parameter('waypoint_tolerance_m', 0.12)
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

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # Runtime state
        self.state = MissionState.WAIT_READY
        self.cube_idx = 0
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
        self._align_stable_ticks = 0
        self._wp_idx = 0
        self._action_start_pose: Optional[tuple[float, float, float]] = None
        self._recover_reason = ''

        self.timer = self.create_timer(self.dt, self._control_loop)
        self.get_logger().info(
            f'AutonomousMissionNode started. Queue: {self.cube_order}. Waiting for Nav2 + TF + sensors...'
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
        self._align_stable_ticks = 0
        self._action_start_pose = None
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

    def _get_robot_pose(self) -> Optional[tuple[float, float, float]]:
        try:
            tf = self.tf_buffer.lookup_transform(
                'map', 'base_footprint', rclpy.time.Time(), timeout=Duration(seconds=0.05)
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
    def _send_nav2_goal(self, x: float, y: float, yaw: float):
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        goal.pose.pose.orientation.z = math.sin(yaw * 0.5)
        goal.pose.pose.orientation.w = math.cos(yaw * 0.5)

        self._nav_goal_sent = True
        self._nav_result_status = None
        send_future = self.nav_client.send_goal_async(goal)
        send_future.add_done_callback(self._on_nav_goal_response)

    def _on_nav_goal_response(self, future):
        goal_handle = future.result()
        if not goal_handle or not goal_handle.accepted:
            self.get_logger().error('Nav2 rejected pre-push goal — triggering RECOVER')
            self._nav_result_status = GoalStatus.STATUS_ABORTED
            return
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._on_nav_result)

    def _on_nav_result(self, future):
        result = future.result()
        self._nav_result_status = result.status if result else GoalStatus.STATUS_ABORTED

    # ==================== MAIN FSM LOOP ====================
    def _control_loop(self):
        # Global competition time guard (8 minutes = 480 s)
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
            pose = self._get_robot_pose()
            nav_ready = self.nav_client.server_is_ready()
            det_ready = self.last_det_time > 0.0
            if pose is not None and nav_ready and det_ready:
                self.mission_start_time = self._now_sec()
                self.get_logger().info(
                    f'All subsystems ready (pose={pose[0]:.2f},{pose[1]:.2f}). Starting timed mission!'
                )
                self._transition(MissionState.NAV_TO_PRE_PUSH, 'System ready')
            return

        if self.state == MissionState.MISSION_COMPLETE:
            self._stop_robot()
            return

        pose = self._get_robot_pose()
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
        elif self.state == MissionState.PUSH_TO_TARGET:
            self._handle_push_to_target(pose)
        elif self.state == MissionState.RELEASE_AND_BACKOUT:
            self._handle_release_and_backout(pose)
        elif self.state == MissionState.RECOVER:
            self._handle_recover(pose)

    def _handle_nav_to_pre_push(self):
        if not self._nav_goal_sent:
            px, py, pyaw = self._current_mission()['pre_push']
            self.get_logger().info(
                f"Sending Nav2 pre-push goal for {self._current_color()} cube: "
                f"({px:.2f}, {py:.2f}, yaw={pyaw:.2f})"
            )
            self._send_nav2_goal(px, py, pyaw)
            return

        if self._nav_result_status is None:
            return

        if self._nav_result_status == GoalStatus.STATUS_SUCCEEDED:
            self._transition(MissionState.VISUAL_ALIGN, 'Arrived at pre-push pose')
        else:
            self._recover_reason = f'Nav2 failed with status {self._nav_result_status}'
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
            # Gentle alternating search sweep (+/- 0.30 rad/s) to re-acquire cube
            sweep_dir = 1.0 if int(elapsed / 2.5) % 2 == 0 else -1.0
            self._send_cmd(0.0, 0.30 * sweep_dir)
            self._align_stable_ticks = 0
            return

        cx_norm = float(det['cx_norm'])
        # Negative cx_norm (cube on left) requires positive angular velocity (CCW / left)
        w_cmd = self.align_pid.update(-cx_norm, self.dt)

        if abs(cx_norm) <= self.align_tol:
            self._stop_robot()
            self._align_stable_ticks += 1
            if self._align_stable_ticks >= 6:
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

        x, y, _ = pose
        ex, ey = self._current_mission()['engage_point']
        cx, cy = self._current_mission()['cube_pos']

        # Target engage point slightly past cube rear so cube seats cleanly inside U-pusher
        dist_to_cube = math.hypot(cx - x, cy - y)
        # Cube center is 0.25 m ahead of base_footprint when seated against pusher back bar
        if dist_to_cube <= (0.25 + self.engage_extra):
            self._wp_idx = 0
            self._transition(
                MissionState.PUSH_TO_TARGET,
                f'{self._current_color()} cube engaged (dist_to_cube={dist_to_cube:.2f}m)',
            )
            return

        # Keep visual centering while cube is clearly visible ahead
        color = self._current_color()
        det = self.latest_detections.get(color, {'detected': False})
        w_cmd = 0.0
        if det.get('detected', False) and det.get('est_distance_m', 9.9) > 0.28:
            w_cmd = clamp(self.align_pid.update(-float(det['cx_norm']), self.dt), -0.35, 0.35)
        else:
            # Fall back to heading toward cube position once very close
            desired_yaw = math.atan2(ey - y, ex - x)
            yaw_err = wrap_angle(desired_yaw - pose[2])
            w_cmd = clamp(0.8 * yaw_err, -0.30, 0.30)

        self._send_cmd(self.engage_speed, w_cmd)

    def _handle_push_to_target(self, pose: tuple[float, float, float]):
        if self.front_min_wall < self.wall_safety:
            self._stop_robot()
            self._recover_reason = (
                f'LiDAR wall clearance safety tripped ({self.front_min_wall:.2f}m < {self.wall_safety:.2f}m)'
            )
            self._transition(MissionState.RECOVER, self._recover_reason)
            return

        waypoints = self._current_mission()['push_waypoints']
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
                f'[{self._current_color()}] Reached push waypoint '
                f'{self._wp_idx + 1}/{len(waypoints)} ({tx:.2f}, {ty:.2f})'
            )
            self._wp_idx += 1
            return

        desired_yaw = math.atan2(ty - y, tx - x)
        yaw_err = wrap_angle(desired_yaw - yaw)
        w_cmd = self.push_pid.update(yaw_err, self.dt)

        # Smooth curvature-regulated forward speed: keep pushing forward gently on turns
        # so the cube stays seated inside the passive U-pusher without dropping out
        if abs(yaw_err) > 0.45:
            v_cmd = 0.07
        elif abs(yaw_err) > 0.22:
            v_cmd = self.push_v_turn
        else:
            v_cmd = self.push_v_straight

        # Gently slow down on final approach into the 0.60m x 0.60m target zone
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
                f'Total delivered: {len(self.delivered_cubes)}/{len(self.cube_order)} '
                f'in {total_elapsed:.1f}s'
            )

            if self.cube_idx >= len(self.cube_order):
                self._transition(
                    MissionState.MISSION_COMPLETE,
                    f'All cubes delivered ({self.delivered_cubes}) in {total_elapsed:.1f}s!',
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

        # Back away safely up to 0.25 m (or 1.5 s) if rear is clear
        if moved < 0.25 and elapsed < 1.5 and self.rear_min_wall > self.wall_safety:
            self._send_cmd(-0.18, 0.0)
            return

        self._stop_robot()
        self.retries_for_cube += 1
        color = self._current_color()

        if self.retries_for_cube <= self.max_retries:
            self.get_logger().warning(
                f'[RECOVER] Retry {self.retries_for_cube}/{self.max_retries} for {color} cube '
                f'(previous cause: {self._recover_reason})'
            )
            self._transition(MissionState.NAV_TO_PRE_PUSH, f'Recovery retry for {color}')
        else:
            self.get_logger().error(
                f'[RECOVER] Max retries exceeded for {color} cube — skipping to preserve remaining score.'
            )
            self.retries_for_cube = 0
            self.cube_idx += 1
            if self.cube_idx >= len(self.cube_order):
                self._transition(MissionState.MISSION_COMPLETE, 'No remaining cubes')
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
