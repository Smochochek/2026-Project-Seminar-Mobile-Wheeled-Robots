#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
import math


class CircleDrive(Node):
    def __init__(self):
        super().__init__("circle_drive")

        self.linear_speed = 0.2
        self.angular_speed = 0.16
        self.start_time = None
        self.publisher_ = self.create_publisher(TwistStamped, "/cmd_vel", 10)
        self.timer = self.create_timer(0.1, self.timer_callback)

    def timer_callback(self):
        now = self.get_clock().now()
        if now.nanoseconds == 0:
            return

        if self.start_time is None:
            self.start_time = now

        elapsed = (now - self.start_time).nanoseconds / 1e9
        target_time = (2 * math.pi / self.angular_speed) * 4

        if elapsed >= target_time:
            self.linear_speed = 0.0
            self.angular_speed = 0.0

        msg = TwistStamped()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = "base_link"
        msg.twist.linear.x = self.linear_speed
        msg.twist.angular.z = self.angular_speed
        self.publisher_.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = CircleDrive()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
