#!/usr/bin/env python3
"""
Hands-free automatic SLAM mapping sweep (pre-mission preparation helper).

Drives push_bot slowly through all three arena zones and both inner-wall gates
twice (enabling SLAM Toolbox loop closure) while staying completely clear of
the three colored cubes at (-1.6, +/-1.2 / 0.0).

Usage (while Gazebo + slam.launch.py are running):
  ros2 run push_bot_mission auto_mapper
Then save the map:
  /workspace/scripts/save_map.sh
"""

import math
from typing import Optional

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter

from push_bot_mission.pid_controller import DiscretePID, scale_diff_drive_cmd, wrap_angle


# Official spawn pose in Gazebo: (-2.4, -1.4, yaw=0), where /odom starts at (0, 0, 0).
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
    (1.85, -0.40),    # Right zone center
    (1.85, 1.20),     # Scan north-east corner
    (1.85, -1.20),    # Scan south-east corner
    (1.85, -0.40),    # Re-align to Gate 2
    (0.90, -0.40),    # Gate 2 return (loop closure!)
    (0.30, -0.20),    # Middle zone return
    (-0.35, 0.00),    # Gate 1 return (loop closure!)
    (-1.00, 0.60),    # Clear between green (0.0) and red (+1.2)
    (-2.40, 0.60),    # Scan north-west corner
    (-2.40, -1.35),   # Return near start pose (final loop closure!)
]


class AutoMapperNode(Node):
    def __init__(self):
        super().__init__(
            'auto_mapper',
            parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)],
        )
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self._odom_cb, 10)

        self.pose: Optional[tuple[float, float, float]] = None
        self.wp_idx = 0
        self.done = False
        self.dt = 0.05
        self.heading_pid = DiscretePID(kp=1.5, ki=0.0, kd=0.15, u_min=-0.65, u_max=0.65)

        self.timer = self.create_timer(self.dt, self._step)
        self.get_logger().info(
            f'auto_mapper started ({len(MAPPING_LOOP_ARENA)} waypoints). '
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

    def _step(self):
        if self.done or self.pose is None:
            return

        if self.wp_idx >= len(MAPPING_LOOP_ARENA):
            self._publish(0.0, 0.0)
            self.done = True
            self.get_logger().info(
                'SLAM mapping sweep COMPLETE! Run /workspace/scripts/save_map.sh now.'
            )
            return

        x, y, yaw = self.pose
        tx, ty = MAPPING_LOOP_ARENA[self.wp_idx]
        dist = math.hypot(tx - x, ty - y)

        if dist <= 0.14:
            self.get_logger().info(
                f'Reached mapping waypoint {self.wp_idx + 1}/{len(MAPPING_LOOP_ARENA)} '
                f'({tx:.2f}, {ty:.2f})'
            )
            self.wp_idx += 1
            self.heading_pid.reset()
            return

        desired_yaw = math.atan2(ty - y, tx - x)
        yaw_err = wrap_angle(desired_yaw - yaw)
        w_cmd = self.heading_pid.update(yaw_err, self.dt)

        # Rotate in place first if heading error is large (keeps SLAM scan matching crisp!)
        if abs(yaw_err) > 0.45:
            v_cmd = 0.0
        elif abs(yaw_err) > 0.20:
            v_cmd = 0.16
        else:
            v_cmd = 0.28

        self._publish(v_cmd, w_cmd)


def main(args=None):
    rclpy.init(args=args)
    node = AutoMapperNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._publish(0.0, 0.0)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
