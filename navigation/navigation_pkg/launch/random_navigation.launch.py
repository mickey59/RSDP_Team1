import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node
import xacro


def generate_launch_description():
    package_share = get_package_share_directory('navigation_pkg')
    gazebo_share = get_package_share_directory('ros_gz_sim')
    params = os.path.join(package_share, 'config', 'sim_nav2.yaml')
    robot_path = os.path.join(package_share, 'robot_description', 'leo_rgbd.urdf.xacro')
    robot_description = xacro.process_file(robot_path).toxml()
    return LaunchDescription([
          DeclareLaunchArgument('ros_domain_id', default_value='84'),
          DeclareLaunchArgument('gz_args', default_value='-r navigation_test.sdf'),
          SetEnvironmentVariable('ROS_DOMAIN_ID', LaunchConfiguration('ros_domain_id')),
        SetEnvironmentVariable('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST'),
     DeclareLaunchArgument('slam_database_path', default_value='~/.ros/leo_rgbd_sim.db'),
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', [
            os.path.join(package_share, 'worlds'), ':',
            EnvironmentVariable('GZ_SIM_RESOURCE_PATH', default_value=''),
        ]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(gazebo_share, 'launch', 'gz_sim.launch.py')),
               launch_arguments={'gz_args': LaunchConfiguration('gz_args'),
                                     'on_exit_shutdown': 'true'}.items(),
        ),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'use_sim_time': True, 'robot_description': robot_description}]),
        Node(package='ros_gz_sim', executable='create',
             arguments=['-topic', 'robot_description', '-name', 'leo_rover', '-z', '1.65'],
             output='screen'),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             arguments=[
                 '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
                 '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
                 '/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
                 '/imu/data_raw@sensor_msgs/msg/Imu[gz.msgs.IMU',
                 '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
                 '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
             ], output='screen'),
        Node(package='ros_gz_image', executable='image_bridge',
             arguments=['/camera/image_raw', '/camera/depth/image_raw'], output='screen'),
        Node(package='rtabmap_util', executable='point_cloud_xyz',
             name='front_depth_cloud', output='screen',
             parameters=[{'use_sim_time': True, 'qos': 2, 'approx_sync': True,
                          'decimation': 4, 'max_depth': 5.0}],
             remappings=[('depth/image', '/camera/depth/image_raw'),
                         ('depth/camera_info', '/camera/camera_info'),
                         ('cloud', '/camera/depth/points')]),
          IncludeLaunchDescription(
               PythonLaunchDescriptionSource(os.path.join(package_share, 'launch', 'leo_slam.launch.py')),
               launch_arguments={
                    'use_sim_time': 'true',
                    'publish_ekf_tf': 'false',
                    'publish_map_tf': 'false',
                    'map_frame_id': 'visual_map',
                    'imu_topic': '/imu/data_raw',
                    'depth_topic': '/camera/depth/image_raw',
                    'qos': '2',
                     'database_path': LaunchConfiguration('slam_database_path'),
                    'rtabmap_args': '--Rtabmap/ImagesAlreadyRectified false',
               }.items(),
          ),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='simulation_clock',
             arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'], output='screen'),
        Node(package='navigation_pkg', executable='sim_navigation', output='screen',
             parameters=[{'use_sim_time': True}]),
        Node(package='nav2_planner', executable='planner_server', name='planner_server',
             output='screen', parameters=[params]),
        Node(package='nav2_controller', executable='controller_server', name='controller_server',
             output='screen', parameters=[params]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', output='screen',
             parameters=[{'use_sim_time': True, 'autostart': True,
                          'node_names': ['planner_server', 'controller_server']}]),
    ])