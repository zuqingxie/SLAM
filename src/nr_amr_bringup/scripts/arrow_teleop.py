#!/usr/bin/env python3

import os
import select
import sys
import termios
import time
import tty

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


INSTRUCTIONS = """
Arrow keys drive the robot:
  Up    : forward
  Down  : reverse
  Left  : rotate left
  Right : rotate right

Other controls:
  Space : stop
  w / s : increase / decrease linear speed
  a / d : increase / decrease angular speed
  q     : quit
"""


class ArrowTeleop(Node):
    def __init__(self) -> None:
        super().__init__("arrow_teleop")
        self.publisher = self.create_publisher(Twist, "cmd_vel", 10)
        self.linear_speed = 0.35
        self.angular_speed = 1.2
        self.current_linear = 0.0
        self.current_angular = 0.0

    def publish_current(self) -> None:
        msg = Twist()
        msg.linear.x = self.current_linear
        msg.angular.z = self.current_angular
        self.publisher.publish(msg)

    def stop(self) -> None:
        self.current_linear = 0.0
        self.current_angular = 0.0
        self.publish_current()

    def handle_key(self, key: str) -> bool:
        if key == "\x1b[A":
            self.current_linear = self.linear_speed
            self.current_angular = 0.0
        elif key == "\x1b[B":
            self.current_linear = -0.6 * self.linear_speed
            self.current_angular = 0.0
        elif key == "\x1b[D":
            self.current_linear = 0.0
            self.current_angular = self.angular_speed
        elif key == "\x1b[C":
            self.current_linear = 0.0
            self.current_angular = -self.angular_speed
        elif key == " ":
            self.stop()
        elif key == "w":
            self.linear_speed *= 1.1
            print(
                f"linear speed: {self.linear_speed:.2f} m/s, angular speed: {self.angular_speed:.2f} rad/s"
            )
        elif key == "s":
            self.linear_speed = max(0.05, self.linear_speed / 1.1)
            print(
                f"linear speed: {self.linear_speed:.2f} m/s, angular speed: {self.angular_speed:.2f} rad/s"
            )
        elif key == "a":
            self.angular_speed *= 1.1
            print(
                f"linear speed: {self.linear_speed:.2f} m/s, angular speed: {self.angular_speed:.2f} rad/s"
            )
        elif key == "d":
            self.angular_speed = max(0.2, self.angular_speed / 1.1)
            print(
                f"linear speed: {self.linear_speed:.2f} m/s, angular speed: {self.angular_speed:.2f} rad/s"
            )
        elif key in ("q", "\x03"):  # q or Ctrl+C
            self.stop()
            return False

        self.publish_current()
        return True


def read_key(timeout: float = 0.1) -> str:
    fd = sys.stdin.fileno()
    ready, _, _ = select.select([fd], [], [], timeout)
    if not ready:
        return ""

    first = os.read(fd, 1).decode("utf-8", errors="replace")
    if first != "\x1b":
        return first

    sequence = first
    time.sleep(0.01)
    while True:
        ready, _, _ = select.select([fd], [], [], 0.02)
        if not ready:
            break
        sequence += os.read(fd, 1).decode("utf-8", errors="replace")
    return sequence


def main() -> None:
    if not sys.stdin.isatty():
        raise RuntimeError("arrow_teleop must be run from an interactive terminal.")

    rclpy.init()
    node = ArrowTeleop()
    print(INSTRUCTIONS)
    print(
        f"linear speed: {node.linear_speed:.2f} m/s, angular speed: {node.angular_speed:.2f} rad/s"
    )

    settings = termios.tcgetattr(sys.stdin)
    try:
        tty.setcbreak(sys.stdin.fileno())  # cbreak: char-at-a-time, but keeps Ctrl+C → SIGINT
        running = True
        while running and rclpy.ok():
            key = read_key()
            if key:
                normalized_key = key.lower() if len(key) == 1 else key
                running = node.handle_key(normalized_key)
            else:
                node.stop()
            rclpy.spin_once(node, timeout_sec=0.0)
            node.publish_current()
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
