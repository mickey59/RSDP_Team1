import atexit
import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    package_share = get_package_share_directory('navigation_pkg')
    slam_directory = tempfile.TemporaryDirectory(prefix='rover_sim_slam_')
    atexit.register(slam_directory.cleanup)
    use_sim_time = LaunchConfiguration('use_sim_time')
    clock_parameter = ParameterValue(use_sim_time, value_type=bool)
    params = RewrittenYaml(
        source_file=LaunchConfiguration('nav2_params'),
        param_rewrites={'use_sim_time': use_sim_time},
        convert_types=True,
    )
    command_remap = [('/cmd_vel', LaunchConfiguration('cmd_vel_topic'))]
    cloud_remap = [('/camera/depth/points', LaunchConfiguration('cloud_topic'))]
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('autonomous', default_value='false'),
        DeclareLaunchArgument('nav2_autostart', default_value='false'),
        DeclareLaunchArgument('nav2_params', default_value=os.path.join(package_share, 'config', 'sim_nav2.yaml')),
        DeclareLaunchArgument('odom_topic', default_value='/odom'),
        DeclareLaunchArgument('imu_topic', default_value='/imu/data_raw'),
        DeclareLaunchArgument('rgb_topic', default_value='/camera/image_raw'),
        DeclareLaunchArgument('depth_topic', default_value='/camera/depth/image_raw'),
        DeclareLaunchArgument('camera_info_topic', default_value='/camera/camera_info'),
        DeclareLaunchArgument('cloud_topic', default_value='/camera/depth/points'),
        DeclareLaunchArgument('cmd_vel_topic', default_value='/cmd_vel'),
        DeclareLaunchArgument('qos', default_value='2'),
        DeclareLaunchArgument('publish_ekf_tf', default_value='false'),
        DeclareLaunchArgument('database_path', default_value=os.path.join(slam_directory.name, 'map.db')),
        Node(package='rtabmap_util', executable='point_cloud_xyz',
             name='front_depth_cloud', output='screen',
             parameters=[{'use_sim_time': clock_parameter, 'qos': ParameterValue(LaunchConfiguration('qos'), value_type=int),
                          'approx_sync': True, 'decimation': 4, 'max_depth': 5.0}],
             remappings=[('depth/image', LaunchConfiguration('depth_topic')),
                         ('depth/camera_info', LaunchConfiguration('camera_info_topic')),
                         ('cloud', LaunchConfiguration('cloud_topic'))]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(package_share, 'launch', 'leo_slam.launch.py')),
            launch_arguments={
                'use_sim_time': use_sim_time,
                'publish_ekf_tf': LaunchConfiguration('publish_ekf_tf'),
                'publish_map_tf': 'true', 'map_frame_id': 'map', 'map_topic': '/map',
                'odom_topic': LaunchConfiguration('odom_topic'),
                'imu_topic': LaunchConfiguration('imu_topic'),
                'rgb_topic': LaunchConfiguration('rgb_topic'),
                'depth_topic': LaunchConfiguration('depth_topic'),
                'camera_info_topic': LaunchConfiguration('camera_info_topic'),
                'qos': LaunchConfiguration('qos'),
                'database_path': LaunchConfiguration('database_path'),
                'rtabmap_args': '--Rtabmap/ImagesAlreadyRectified false '
                                '--RGBD/LinearUpdate 0 --RGBD/AngularUpdate 0 '
                                '--Grid/3D false --Grid/RayTracing true '
                                '--DbSqlite3/InMemory true',
            }.items(),
        ),
        Node(package='navigation_pkg', executable='sim_navigation', output='screen',
             condition=IfCondition(LaunchConfiguration('autonomous')),
             parameters=[{'use_sim_time': clock_parameter}], remappings=command_remap),
        Node(package='nav2_planner', executable='planner_server', name='planner_server',
             output='screen', parameters=[params], remappings=cloud_remap),
        Node(package='nav2_controller', executable='controller_server', name='controller_server',
             output='screen', parameters=[params], remappings=command_remap + cloud_remap),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', output='screen',
             parameters=[{'use_sim_time': clock_parameter,
                          'autostart': ParameterValue(LaunchConfiguration('nav2_autostart'), value_type=bool),
                          'node_names': ['planner_server', 'controller_server']}]),
    ])