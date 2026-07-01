#!/usr/bin/env python3
import math

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from rclpy.node import Node


class PathPublisher(Node):
    def __init__(self):
        super().__init__('path_publisher')
        self.publisher_ = self.create_publisher(Path, '/global_path', 10)
        self.timer = self.create_timer(1.0, self.timer_callback)
        self.path_msg = self.generate_oval_path()
        self.get_logger().info('가상 타원형 트랙 경로 발행을 시작합니다!')

    def generate_oval_path(self):
        path = Path()
        path.header.frame_id = 'odom'

        rx = 20.0
        ry = 15.0

        for i in range(100):
            theta = (i / 100.0) * 2.0 * math.pi
            pose = PoseStamped()
            pose.pose.position.x = rx * math.sin(theta)
            pose.pose.position.y = ry * (1.0 - math.cos(theta))
            path.poses.append(pose)

        return path

    def timer_callback(self):
        self.path_msg.header.stamp = self.get_clock().now().to_msg()
        self.publisher_.publish(self.path_msg)


def main(args=None):
    rclpy.init(args=args)
    node = PathPublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()