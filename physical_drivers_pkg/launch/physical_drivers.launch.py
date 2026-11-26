from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('port', description='MyCobot serial port'),
        DeclareLaunchArgument('baud', default_value='1000000'),
        DeclareLaunchArgument('speed', default_value='10'),
        DeclareLaunchArgument('enable_motion', default_value='false'),
        Node(
            package='physical_drivers_pkg', executable='mycobot_arm_driver', output='screen',
            parameters=[{
                'port': LaunchConfiguration('port'),
                'baud': ParameterValue(LaunchConfiguration('baud'), value_type=int),
                'speed': ParameterValue(LaunchConfiguration('speed'), value_type=int),
                'enable_motion': ParameterValue(LaunchConfiguration('enable_motion'), value_type=bool),
            }],
        ),
    ])