#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped
import math

class PathPublisher(Node):
    def __init__(self):
        super().__init__('path_publisher')
        # /global_path 토픽으로 경로를 발행합니다.
        self.publisher_ = self.create_publisher(Path, '/global_path', 10)
        # 1초마다 경로를 쏴줍니다.
        self.timer = self.create_timer(1.0, self.timer_callback)
        self.path_msg = self.generate_oval_path()
        self.get_logger().info("가상 타원형 트랙 경로 발행을 시작합니다!")

    def generate_oval_path(self):
        path = Path()
        path.header.frame_id = 'odom' # 로봇의 기준 좌표계 (odom 또는 map)
        
        # 타원의 크기 설정 (X축으로 20m, Y축으로 15m)
        rx = 20.0
        ry = 15.0
        
        # 0도부터 360도까지 100개의 점을 찍어 타원을 만듭니다.
        for i in range(100):
            theta = (i / 100.0) * 2 * math.pi
            pose = PoseStamped()
            # (0,0)에서 부드럽게 출발하도록 수식을 조정했습니다.
            pose.pose.position.x = rx * math.sin(theta)
            pose.pose.position.y = ry * (1 - math.cos(theta))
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