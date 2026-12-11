#!/usr/bin/env python3
"""
Hands-free automatic SLAM mapping sweep (pre-mission preparation helper).

Drives push_bot slowly through all three arena zones and both inner-wall gates
(enabling SLAM Toolbox loop closure) while staying completely clear of
the three colored cubes at (-1.6, +/-1.2 / 0.0). The whole loop is driven
`laps` times (default 2) so every wall is re-observed after loop closure.

The route is tracked with the SLAM-corrected pose (TF map -> base_footprint), not
raw wheel odometry: in Gazebo the wheel odometry drifted 1-2 m over one loop, the
robot left the planned route and ended up pushing against an inner wall, and the
contradicting odometry/scans tore the map apart (rotated "ghost" walls). Raw /odom
is only used until SLAM publishes the map frame. Turns are also capped at a slow
rate, the robot pauses briefly at every waypoint, and the open right zone is
covered with a 90-degree-corner loop instead of 180-degree spins.

Usage (while Gazebo + slam.launch.py are running):
  ros2 run push_bot_mission auto_mapper
  ros2 run push_bot_mission auto_mapper --ros-args -p laps:=3
Then save the map:
  /workspace/scripts/save_map.sh
"""

import math
from typing import Optional

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
import tf2_ros

from push_bot_mission.pid_controller import DiscretePID, scale_diff_drive_cmd, wrap_angle


# Official spawn pose in Gazebo: (-2.4, -1.4, yaw=0), where /odom and the SLAM map frame start at (0, 0, 0).
SPAWN_X = -2.4
SPAWN_Y = -1.4

# Arena-frame waypoints carefully routed between cubes and through both gates
# (left corridor x=-2.4 -> gap between blue/green y=-0.6 -> Gate 1 -> Gate 2 -> right zone -> loop back)
MAPPING_LOOP_ARENA = [
    (-2.40, -0.60),   # Between blue (-1.2) and green (0.0)
    (-1.00, -0.60),   # Clear of cubes at x=-1.6
    (-0.35, 0.00),    # Gate 1 center
    (0.30, -0.35),    # Middle zone
    (0.90, -0.40),    # Gate 2 center
    # Right zone: one counter-clockwise rectangle with 90-degree corners (target zones are
    # flat decals, so driving over them is fine); every corner sees two walls
    (1.50, -0.40),
    (1.50, -1.40),    # South-west corner of the loop
    (2.50, -1.40),    # South-east
    (2.50, 1.40),     # North-east
    (1.50, 1.40),     # North-west
    (1.50, -0.40),    # Close the right-zone loop (loop closure!)
    (0.90, -0.40),    # Gate 2 return (loop closure!)
    (0.30, -0.20),    # Middle zone return
    (-0.35, 0.00),    # Gate 1 return (loop closure!)
    (-1.00, 0.60),    # Clear between green (0.0) and red (+1.2)
    (-2.40, 0.60),    # Scan north-west corner
    (-2.40, -1.35),   # Return near start pose (final loop closure!)
]

MAX_TURN_RATE = 0.35   # rad/s; slow spins keep odometry heading drift small for scan matching
SETTLE_TIME_S = 0.8    # pause at each waypoint so SLAM integrates a few stationary scans


class AutoMapperNode(Node):
    def __init__(self):
        super().__init__(
            'auto_mapper',
            parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)],
        )
        self.declare_parameter('laps', 2)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self._odom_cb, 10)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.using_slam_pose = False

        laps = max(1, int(self.get_parameter('laps').value))
        self.route = MAPPING_LOOP_ARENA * laps
        self.pose: Optional[tuple[float, float, float]] = None
        self.wp_idx = 0
        self.done = False
        self.dt = 0.05
        self.settle_until = 0.0
        self.heading_pid = DiscretePID(
            kp=1.2, ki=0.0, kd=0.15, u_min=-MAX_TURN_RATE, u_max=MAX_TURN_RATE
        )

        self.timer = self.create_timer(self.dt, self._step)
        self.get_logger().info(
            f'auto_mapper started ({laps} laps, {len(self.route)} waypoints). '
            'Waiting for /odom...'
        )

    def _odom_cb(self, msg: Odometry):
        x = SPAWN_X + msg.pose.pose.position.x
        y = SPAWN_Y + msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny, cosy)
        self.pose = (x, y, yaw)

    def _publish(self, v: float, w: float):
        v_s, w_s = scale_diff_drive_cmd(v, w)
        msg = Twist()
        msg.linear.x = float(v_s)
        msg.angular.z = float(w_s)
        self.cmd_pub.publish(msg)

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _slam_pose(self) -> Optional[tuple[float, float, float]]:
        """SLAM-corrected pose in arena coordinates, or None before SLAM publishes `map`."""
        try:
            tf = self.tf_buffer.lookup_transform('map', 'base_footprint', Time())
        except Exception:
            return None
        q = tf.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return (SPAWN_X + tf.transform.translation.x, SPAWN_Y + tf.transform.translation.y, yaw)

    def _step(self):
        if self.done or self.pose is None:
            return

        slam_pose = self._slam_pose()
        if slam_pose is not None and not self.using_slam_pose:
            self.using_slam_pose = True
            self.get_logger().info('Tracking the route with the SLAM pose (map -> base_footprint).')

        if self._now() < self.settle_until:
            self._publish(0.0, 0.0)
            return

        if self.wp_idx >= len(self.route):
            self._publish(0.0, 0.0)
            self.done = True
            self.get_logger().info(
                'SLAM mapping sweep COMPLETE! Run /workspace/scripts/save_map.sh now.'
            )
            return

        x, y, yaw = slam_pose if slam_pose is not None else self.pose
        tx, ty = self.route[self.wp_idx]
        dist = math.hypot(tx - x, ty - y)

        if dist <= 0.14:
            self.get_logger().info(
                f'Reached mapping waypoint {self.wp_idx + 1}/{len(self.route)} '
                f'({tx:.2f}, {ty:.2f})'
            )
            self.wp_idx += 1
            self.heading_pid.reset()
            self.settle_until = self._now() + SETTLE_TIME_S
            self._publish(0.0, 0.0)
            return

        desired_yaw = math.atan2(ty - y, tx - x)
        yaw_err = wrap_angle(desired_yaw - yaw)
        w_cmd = self.heading_pid.update(yaw_err, self.dt)

        # Rotate in place first if heading error is large (keeps SLAM scan matching crisp!)
        if abs(yaw_err) > 0.35:
            v_cmd = 0.0
        elif abs(yaw_err) > 0.15:
            v_cmd = 0.10
        else:
            v_cmd = 0.20

        self._publish(v_cmd, w_cmd)


def main(args=None):
    # Let Ctrl-C arrive as KeyboardInterrupt while the context is still valid, so the
    # node can shut down cleanly instead of racing rclpy's own signal handler
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = AutoMapperNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node._publish(0.0, 0.0)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
