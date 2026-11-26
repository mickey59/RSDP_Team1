import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    simulation_share = get_package_share_directory('rover_simulation')
    navigation_share = get_package_share_directory('navigation_pkg')
    return LaunchDescription([
        DeclareLaunchArgument('ros_domain_id', default_value='84'),
        DeclareLaunchArgument('gz_args', default_value='-r navigation_test.sdf'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(simulation_share, 'launch', 'simulation_backend.launch.py')),
            launch_arguments={'ros_domain_id': LaunchConfiguration('ros_domain_id'),
                              'gz_args': LaunchConfiguration('gz_args')}.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(navigation_share, 'launch', 'robot_controllers.launch.py')),
            launch_arguments={'use_sim_time': 'true', 'autonomous': 'true',
                              'nav2_autostart': 'true'}.items(),
        ),
    ])