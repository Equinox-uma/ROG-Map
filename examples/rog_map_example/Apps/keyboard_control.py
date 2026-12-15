#!/usr/bin/env python3
"""Keyboard teleoperation node.

ROS2 (rclpy) port of the original ROS1 script. It keeps the same topic
(/planning/pos_cmd), message type (quadrotor_msgs/PositionCommand), key
mapping (w/s/a/d/r/f, space to stop, q to quit), 10 Hz publishing rate and
the same terminal output.

The keyboard is read from the terminal in raw mode on the main thread, while
rclpy spins in a background thread so that the 10 Hz timer keeps publishing.
"""

import sys
import termios
import threading
import tty

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from quadrotor_msgs.msg import PositionCommand


class KeyboardControlNode(Node):

    def __init__(self):
        super().__init__('keyboard_position_command_node')

        self.pub = self.create_publisher(PositionCommand, '/planning/pos_cmd', 10)

        self.velocity = [0.0, 0.0, 0.0]  # [vx, vy, vz]
        self.position_command = PositionCommand()
        self.position_command.position.x = 0.0
        self.position_command.position.y = 0.0
        self.position_command.position.z = 1.5

        self.last_time = None
        # Call publish_position_command at 10 Hz, like the ROS1
        # rospy.Timer(rospy.Duration(0.1), publish_position_command).
        self.timer = self.create_timer(0.1, self.publish_position_command)

    def publish_position_command(self):
        """Timer callback: integrate the velocity and publish the command."""
        now = self.get_clock().now()

        # First callback call has no previous stamp: assume 0.1 s (10 Hz),
        # matching event.last_real is None in the original rospy version.
        if self.last_time is None:
            delta_time = 0.1
        else:
            delta_time = (now - self.last_time).nanoseconds / 1e9
        self.last_time = now

        # Update position based on velocity
        self.position_command.position.x += self.velocity[0] * delta_time
        self.position_command.position.y += self.velocity[1] * delta_time
        self.position_command.position.z += self.velocity[2] * delta_time

        # Update the message fields
        self.position_command.header.stamp = now.to_msg()
        self.position_command.velocity.x = self.velocity[0]
        self.position_command.velocity.y = self.velocity[1]
        self.position_command.velocity.z = self.velocity[2]

        self.pub.publish(self.position_command)

    @staticmethod
    def get_key():
        """Capture keyboard input."""
        fd = sys.stdin.fileno()
        old_settings = termios.tcgetattr(fd)
        try:
            tty.setraw(fd)
            key = sys.stdin.read(1)
        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
        return key

    def update_velocity(self):
        """Update velocity based on keyboard input. Returns False on quit."""
        key = self.get_key()

        if key == 'w':  # Increase forward velocity
            self.velocity[0] += 0.1
        elif key == 's':  # Decrease forward velocity
            self.velocity[0] -= 0.1
        elif key == 'a':  # Increase left velocity
            self.velocity[1] += 0.1
        elif key == 'd':  # Decrease left velocity
            self.velocity[1] -= 0.1
        elif key == 'r':  # Increase upward velocity
            self.velocity[2] += 0.1
        elif key == 'f':  # Decrease upward velocity
            self.velocity[2] -= 0.1
        elif key == 'q':  # Quit
            rclpy.shutdown()
        # press space to stop
        elif key == ' ':
            self.velocity = [0.0, 0.0, 0.0]

        # clear the terminal and print help information
        # including : current postion, current velocity, how to stop and how to quit
        print("\033c")
        print("Current Position: ({:.2f}, {:.2f}, {:.2f})".format(
            self.position_command.position.x,
            self.position_command.position.y,
            self.position_command.position.z))
        print("Current Velocity: ({:.2f}, {:.2f}, {:.2f})".format(
            self.velocity[0], self.velocity[1], self.velocity[2]))
        print("Press 'Space' to stop the drone")
        print("Press 'Q' to quit the program")

        return rclpy.ok()


def _spin(node):
    try:
        rclpy.spin(node)
    except (ExternalShutdownException, KeyboardInterrupt):
        pass


def main(args=None):
    if not sys.stdin.isatty():
        print('keyboard_control.py needs an interactive terminal for the keyboard input; '
              'run it from a terminal (or remap the velocity commands yourself).')
        return
    rclpy.init(args=args)
    node = KeyboardControlNode()

    # Spin in the background so the 10 Hz timer keeps running while the main
    # thread blocks on get_key().
    spin_thread = threading.Thread(target=_spin, args=(node,), daemon=True)
    spin_thread.start()

    try:
        while rclpy.ok():
            if not node.update_velocity():
                break
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()
        spin_thread.join(timeout=1.0)
        node.destroy_node()


if __name__ == '__main__':
    main()
