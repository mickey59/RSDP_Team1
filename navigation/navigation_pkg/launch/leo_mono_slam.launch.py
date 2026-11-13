import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    arguments = [
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('publish_ekf_tf', default_value='false'),
        DeclareLaunchArgument('publish_map_tf', default_value='true'),
        DeclareLaunchArgument('map_frame_id', default_value='map'),
        DeclareLaunchArgument('odom_topic', default_value='/odom'),
        DeclareLaunchArgument('imu_topic', default_value='/imu/data_raw'),
        DeclareLaunchArgument('rgb_topic', default_value='/camera/image_raw'),
        DeclareLaunchArgument('camera_info_topic', default_value='/camera/camera_info'),
        DeclareLaunchArgument('qos', default_value='2'),
        DeclareLaunchArgument('database_path', default_value='~/.ros/leo_mono_slam.db'),
    ]
    forwarded = {name: LaunchConfiguration(name) for name in (
        'use_sim_time', 'publish_ekf_tf', 'publish_map_tf', 'map_frame_id',
        'odom_topic', 'imu_topic',
        'rgb_topic', 'camera_info_topic', 'qos', 'database_path')}
    forwarded.update({
        'depth': 'false',
        'rtabmap_args': '--Mem/StereoFromMotion true --Mem/DepthAsMask false '
                '--RGBD/CreateOccupancyGrid false '
                        '--Rtabmap/ImagesAlreadyRectified false',
    })
    launch_path = os.path.join(
        get_package_share_directory('navigation_pkg'), 'launch', 'leo_slam.launch.py')
    return LaunchDescription(arguments + [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(launch_path), launch_arguments=forwarded.items())])