import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, ExecuteProcess, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    
    # 1. 가제보 런칭
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
            get_package_share_directory('gazebo_ros'), 'launch', 'gazebo.launch.py'
        )])
    )

    # 2. 로봇 소환 런치 파일 (경로 직접 지정)
    spawn_robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource('/home/junguk/target_ws/src/my_robot_description/launch/spawn_robot.launch.py')
    )

    # 3. 알비즈 실행
    rviz2 = ExecuteProcess(
        cmd=['rviz2'],
        output='screen'
    )

    # 4. 경로 퍼블리셔 파이썬 스크립트 실행
    path_pub = ExecuteProcess(
        cmd=['python3', '/home/junguk/target_ws/src/path_publisher.py'],
        output='screen'
    )

    # 5. 컨트롤러 노드 실행
    controller = Node(
        package='my_controller',
        executable='controller_node',
        output='screen'
    )

    # TimerAction을 써서 가제보가 켜진 후 순차적으로 실행되게 만듭니다.
    return LaunchDescription([
        gazebo,
        TimerAction(period=4.0, actions=[spawn_robot]),
        TimerAction(period=6.0, actions=[rviz2, path_pub]),
        TimerAction(period=8.0, actions=[controller])
    ])