from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    world = LaunchConfiguration('world')
    model_name = LaunchConfiguration('model_name')
    x = LaunchConfiguration('x')
    y = LaunchConfiguration('y')
    z = LaunchConfiguration('z')
    roll = LaunchConfiguration('roll')
    pitch = LaunchConfiguration('pitch')
    yaw = LaunchConfiguration('yaw')

    model_file = PathJoinSubstitution([
        FindPackageShare('my_robot_description'),
        'models',
        'erp42',
        'model.sdf',
    ])

    declare_world = DeclareLaunchArgument(
        'world', default_value='track', description='Gazebo Sim world name'
    )
    declare_model_name = DeclareLaunchArgument(
        'model_name', default_value='erp42', description='Spawned model name'
    )
    declare_x = DeclareLaunchArgument('x', default_value='0.0')
    declare_y = DeclareLaunchArgument('y', default_value='0.0')
    declare_z = DeclareLaunchArgument('z', default_value='0.5')
    declare_roll = DeclareLaunchArgument('roll', default_value='0.0')
    declare_pitch = DeclareLaunchArgument('pitch', default_value='0.0')
    declare_yaw = DeclareLaunchArgument('yaw', default_value='0.0')

    spawn_node = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        parameters=[{
            'world': world,
            'file': model_file,
            'name': model_name,
            'allow_renaming': False,
            'x': x,
            'y': y,
            'z': z,
            'R': roll,
            'P': pitch,
            'Y': yaw,
        }],
    )

    return LaunchDescription([
        declare_world,
        declare_model_name,
        declare_x,
        declare_y,
        declare_z,
        declare_roll,
        declare_pitch,
        declare_yaw,
        spawn_node
    ])