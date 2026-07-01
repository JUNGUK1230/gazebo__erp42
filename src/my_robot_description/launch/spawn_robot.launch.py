import os
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    # 패키지를 찾지 않고, URDF 파일이 있는 절대 경로를 직접 입력합니다.
    urdf_file_path = '/home/junguk/target_ws/src/my_robot_description/urdf/my_robot.urdf'
    
    with open(urdf_file_path, 'r') as infp:
        robot_desc = infp.read()

    # 1. robot_state_publisher 노드
    rsp_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_desc}]
    )

    # 2. 가제보 로봇 소환 노드
    spawn_node = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=['-topic', 'robot_description', 
                   '-entity', 'erp42',
                   '-z', '0.5'],
        output='screen'
    )

    return LaunchDescription([
        rsp_node,
        spawn_node
    ])