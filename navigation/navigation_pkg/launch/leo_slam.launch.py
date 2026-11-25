import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def sensor_transforms(context):
    nodes = []
    for sensor in ('camera', 'imu'):
        enabled = LaunchConfiguration('publish_' + sensor + '_tf').perform(context)
        if enabled.lower() not in ('true', '1'):
            continue
        values = []
        for component in ('x', 'y', 'z', 'roll', 'pitch', 'yaw'):
            name = sensor + '_' + component
            value = LaunchConfiguration(name).perform(context)
            try:
                number = float(value)
                if not math.isfinite(number):
                    raise ValueError
            except ValueError:
                raise RuntimeError(f'{name} must be a finite measured value') from None
            values.append(value)
        nodes.append(Node(
            package='tf2_ros', executable='static_transform_publisher',
            name=sensor + '_static_transform',
            arguments=[
                '--x', values[0], '--y', values[1], '--z', values[2],
                '--roll', values[3], '--pitch', values[4], '--yaw', values[5],
                '--frame-id', 'base_link',
                '--child-frame-id', LaunchConfiguration(sensor + '_frame'),
            ],
        ))
    return nodes


def generate_launch_description():
    package_share = get_package_share_directory('navigation_pkg')
    rtabmap_share = get_package_share_directory('rtabmap_launch')
    arguments = [
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('publish_ekf_tf', default_value='true'),
        DeclareLaunchArgument('publish_map_tf', default_value='true'),
        DeclareLaunchArgument('map_frame_id', default_value='map'),
        DeclareLaunchArgument('map_topic', default_value='map'),
        DeclareLaunchArgument('odom_topic', default_value='/odom'),
        DeclareLaunchArgument('imu_topic', default_value='/imu/data'),
        DeclareLaunchArgument('rgb_topic', default_value='/camera/image_raw'),
        DeclareLaunchArgument('depth_topic', default_value='/camera/depth/image_rect'),
        DeclareLaunchArgument('camera_info_topic', default_value='/camera/camera_info'),
        DeclareLaunchArgument('qos', default_value='0'),
        DeclareLaunchArgument('depth', default_value='true'),
        DeclareLaunchArgument('rtabmap_args', default_value=''),
        DeclareLaunchArgument('database_path', default_value='~/.ros/rtabmap.db'),
    ]
    for sensor in ('camera', 'imu'):
        arguments.append(DeclareLaunchArgument('publish_' + sensor + '_tf', default_value='false'))
        arguments.append(DeclareLaunchArgument(sensor + '_frame', default_value=sensor + '_link'))
        for component in ('x', 'y', 'z', 'roll', 'pitch', 'yaw'):
            arguments.append(DeclareLaunchArgument(sensor + '_' + component, default_value=''))

    ekf = Node(
        package='robot_localization', executable='ekf_node', name='ekf_filter_node',
        output='screen',
        parameters=[
            os.path.join(package_share, 'config', 'ekf.yaml'),
            {
                'use_sim_time': ParameterValue(
                    LaunchConfiguration('use_sim_time'), value_type=bool),
                'publish_tf': ParameterValue(
                    LaunchConfiguration('publish_ekf_tf'), value_type=bool),
                'odom0': LaunchConfiguration('odom_topic'),
                'imu0': LaunchConfiguration('imu_topic'),
            },
        ],
    )
    rtabmap = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(rtabmap_share, 'launch', 'rtabmap.launch.py')),
        launch_arguments={
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'frame_id': 'base_link',
            'publish_tf_map': LaunchConfiguration('publish_map_tf'),
            'map_frame_id': LaunchConfiguration('map_frame_id'),
            'map_topic': LaunchConfiguration('map_topic'),
            'visual_odometry': 'false',
            'odom_topic': '/odometry/filtered',
            'rgb_topic': LaunchConfiguration('rgb_topic'),
            'depth_topic': LaunchConfiguration('depth_topic'),
            'camera_info_topic': LaunchConfiguration('camera_info_topic'),
            'depth': LaunchConfiguration('depth'),
            'subscribe_rgb': 'true',
            'args': LaunchConfiguration('rtabmap_args'),
            'database_path': LaunchConfiguration('database_path'),
            'qos': LaunchConfiguration('qos'),
            'approx_sync': 'true',
            'rtabmap_viz': 'false',
            'rviz': 'false',
        }.items(),
    )
    return LaunchDescription(
        arguments + [OpaqueFunction(function=sensor_transforms), ekf, rtabmap])
