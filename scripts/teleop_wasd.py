#!/usr/bin/env python3
"""Minimal keyboard teleop for TurtleBot3 Burger: W/A/S/D to drive, SPACE to stop.

Each key press sets the velocity (it keeps moving until you press another key).
Any other key is ignored. Ctrl-C stops the robot and exits.
Set STAMPED=true to publish TwistStamped (needed by some Jazzy TB3 builds).
"""
import os
import select
import sys
import termios
import tty

import rclpy
from geometry_msgs.msg import Twist, TwistStamped

LIN = 0.12   # m/s  (Burger max 0.22)
ANG = 0.6    # rad/s (Burger max 2.84)

KEYS = {
    'w': (LIN, 0.0),
    's': (-LIN, 0.0),
    'a': (0.0, ANG),
    'd': (0.0, -ANG),
    ' ': (0.0, 0.0),
}

HELP = "W=forward  S=back  A=left  D=right  SPACE=stop  Ctrl-C=quit\r\n"


def main():
    stamped = os.environ.get('STAMPED', 'false').lower() == 'true'
    rclpy.init()
    node = rclpy.create_node('teleop_wasd')
    pub = node.create_publisher(TwistStamped if stamped else Twist, '/cmd_vel', 10)

    def send(lin, ang):
        if stamped:
            msg = TwistStamped()
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.header.frame_id = 'base_link'
            msg.twist.linear.x, msg.twist.angular.z = lin, ang
        else:
            msg = Twist()
            msg.linear.x, msg.angular.z = lin, ang
        pub.publish(msg)

    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    lin = ang = 0.0
    sys.stdout.write(HELP)
    try:
        tty.setcbreak(fd)
        while rclpy.ok():
            if select.select([sys.stdin], [], [], 0.1)[0]:
                key = sys.stdin.read(1).lower()
                if key == '\x03':
                    break
                if key in KEYS:
                    lin, ang = KEYS[key]
            send(lin, ang)  # re-publish ~10 Hz so the robot keeps the command
    finally:
        send(0.0, 0.0)
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
