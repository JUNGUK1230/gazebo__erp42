from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution, TextSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [PathJoinSubstitution([
                FindPackageShare('ros_gz_sim'),
                'launch',
                'gz_sim.launch.py',
            ])]
        ),
        launch_arguments={
            'gz_args': [
                '-r ',
                PathJoinSubstitution([
                    FindPackageShare('my_robot_description'),
                    'worlds',
                    'track.world',
                ]),
            ]
        }.items(),
    )

    spawn_robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [PathJoinSubstitution([
                FindPackageShare('my_robot_description'),
                'launch',
                'spawn_robot.launch.py',
            ])]
        ),
        launch_arguments={
            'world': TextSubstitution(text='track'),
            'model_name': TextSubstitution(text='erp42'),
            'x': TextSubstitution(text='0.0'),
            'y': TextSubstitution(text='0.0'),
            'z': TextSubstitution(text='0.5'),
            'roll': TextSubstitution(text='0.0'),
            'pitch': TextSubstitution(text='0.0'),
            'yaw': TextSubstitution(text='0.0'),
        }.items(),
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        output='screen',
        arguments=[
            '/cmd_vel@geometry_msgs/msg/Twist@gz.msgs.Twist',
            '/odom@nav_msgs/msg/Odometry@gz.msgs.Odometry',
        ],
    )

    path_pub = Node(
        package='my_robot_description',
        executable='path_publisher',
        output='screen',
    )

    controller = Node(
        package='my_controller',
        executable='controller_node',
        output='screen'
    )

    return LaunchDescription([
        gazebo,
        bridge,
        TimerAction(period=2.0, actions=[spawn_robot]),
        TimerAction(period=4.0, actions=[path_pub]),
        TimerAction(period=6.0, actions=[controller])
    ])