#!/usr/bin/env python3
"""
Turkish-keyboard friendly WASD / Arrow-key teleop node for mapping & testing.
Strictly enforces competition speed limits (0.8 m/s linear, 1.5 rad/s angular).
Used ONLY during SLAM mapping / pre-run testing (never during timed mission).
"""

import select
import sys
import termios
import tty

from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node


HELP_TEXT = """
==================================================
  push_bot WASD / Arrow-Key Teleop (SLAM Mapping)
==================================================
  W / Up    : Forward        S / Down  : Backward
  A / Left  : Turn Left      D / Right : Turn Right
  Q         : Forward-Left   E         : Forward-Right
  Space / X : Immediate Stop
  + / -     : Increase / Decrease speed
  Ctrl+C    : Quit
==================================================
"""


class WasdTeleopNode(Node):
    def __init__(self):
        super().__init__('wasd_teleop')
        self.declare_parameter('linear_speed', 0.30)
        self.declare_parameter('angular_speed', 0.80)
        self.declare_parameter('max_linear', 0.80)
        self.declare_parameter('max_angular', 1.50)

        self.linear_speed = float(self.get_parameter('linear_speed').value)
        self.angular_speed = float(self.get_parameter('angular_speed').value)
        self.max_linear = float(self.get_parameter('max_linear').value)
        self.max_angular = float(self.get_parameter('max_angular').value)

        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.target_v = 0.0
        self.target_w = 0.0

    def publish_cmd(self, v: float, w: float):
        msg = Twist()
        msg.linear.x = max(-self.max_linear, min(self.max_linear, v))
        msg.angular.z = max(-self.max_angular, min(self.max_angular, w))
        self.pub.publish(msg)

    def read_key(self, timeout=0.1) -> str:
        rlist, _, _ = select.select([sys.stdin], [], [], timeout)
        if not rlist:
            return ''
        ch = sys.stdin.read(1)
        if ch == '\x1b':
            # Handle arrow-key escape sequences (\x1b[A, B, C, D)
            rlist2, _, _ = select.select([sys.stdin], [], [], 0.02)
            if rlist2:
                ch += sys.stdin.read(2)
        return ch

    def run(self):
        settings = termios.tcgetattr(sys.stdin)
        print(HELP_TEXT)
        print(f'Speed: linear={self.linear_speed:.2f} m/s, angular={self.angular_speed:.2f} rad/s')
        try:
            tty.setraw(sys.stdin.fileno())
            while rclpy.ok():
                key = self.read_key(timeout=0.1)
                if key == '\x03':  # Ctrl+C
                    break
                elif key in ('w', 'W', '\x1b[A'):
                    self.target_v, self.target_w = self.linear_speed, 0.0
                elif key in ('s', 'S', '\x1b[B'):
                    self.target_v, self.target_w = -self.linear_speed, 0.0
                elif key in ('a', 'A', '\x1b[D'):
                    self.target_v, self.target_w = 0.0, self.angular_speed
                elif key in ('d', 'D', '\x1b[C'):
                    self.target_v, self.target_w = 0.0, -self.angular_speed
                elif key in ('q', 'Q'):
                    self.target_v, self.target_w = self.linear_speed, 0.6 * self.angular_speed
                elif key in ('e', 'E'):
                    self.target_v, self.target_w = self.linear_speed, -0.6 * self.angular_speed
                elif key in (' ', 'x', 'X'):
                    self.target_v, self.target_w = 0.0, 0.0
                elif key in ('+', '='):
                    self.linear_speed = min(self.max_linear, self.linear_speed + 0.05)
                    self.angular_speed = min(self.max_angular, self.angular_speed + 0.10)
                    sys.stdout.write(
                        f'\rSpeed: linear={self.linear_speed:.2f} m/s, '
                        f'angular={self.angular_speed:.2f} rad/s   \r\n'
                    )
                    sys.stdout.flush()
                elif key in ('-', '_'):
                    self.linear_speed = max(0.05, self.linear_speed - 0.05)
                    self.angular_speed = max(0.20, self.angular_speed - 0.10)
                    sys.stdout.write(
                        f'\rSpeed: linear={self.linear_speed:.2f} m/s, '
                        f'angular={self.angular_speed:.2f} rad/s   \r\n'
                    )
                    sys.stdout.flush()

                self.publish_cmd(self.target_v, self.target_w)
        finally:
            self.publish_cmd(0.0, 0.0)
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
            print('\nTeleop stopped (0.0 velocity sent).')


def main(args=None):
    rclpy.init(args=args)
    node = WasdTeleopNode()
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
