import os
import uuid

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from rover_simulation.arm_model import ARM_PREFIX, URDF_JOINT_NAMES
from rover_simulation.robot_model import merge_mycobot_description
import xacro


def generate_launch_description():
    package_share = get_package_share_directory('rover_simulation_pkg')
    gazebo_share = get_package_share_directory('ros_gz_sim')
    worlds_share = package_share
    mycobot_share = get_package_share_directory('mycobot_description')
    robot_path = os.path.join(package_share, 'robot_description', 'leo_rgbd.urdf.xacro')
    arm_path = os.path.join(mycobot_share, 'urdf', 'mycobot_280_pi', 'mycobot_280_pi.urdf')
    robot_description = merge_mycobot_description(xacro.process_file(robot_path).toxml(), arm_path)
    joint_bridges = [
        f'/model/leo_rover/joint/{ARM_PREFIX}{joint}/cmd_pos@std_msgs/msg/Float64]gz.msgs.Double'
        for joint in URDF_JOINT_NAMES.values()
    ]
    return LaunchDescription([
        DeclareLaunchArgument('ros_domain_id', default_value='84'),
        DeclareLaunchArgument('gz_partition', default_value=f'rsdp_{uuid.uuid4().hex}'),
        DeclareLaunchArgument('world', default_value='blocks'),
        DeclareLaunchArgument('gz_args', default_value=['-r ', LaunchConfiguration('world'), '.sdf']),
        DeclareLaunchArgument('spawn_x', default_value=PythonExpression([
            "'0.08' if '", LaunchConfiguration('world'), "' == 'one_block' else '0.0'",
        ])),
        DeclareLaunchArgument('spawn_z', default_value=PythonExpression([
            "'0.0' if '", LaunchConfiguration('world'), "' == 'one_block' else '1.65'",
        ])),
        SetEnvironmentVariable('ROS_DOMAIN_ID', LaunchConfiguration('ros_domain_id')),
        SetEnvironmentVariable('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST'),
        SetEnvironmentVariable('GZ_PARTITION', LaunchConfiguration('gz_partition')),
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', [
            os.path.join(worlds_share, 'worlds'), ':', os.path.dirname(mycobot_share), ':',
            EnvironmentVariable('GZ_SIM_RESOURCE_PATH', default_value=''),
        ]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(gazebo_share, 'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': LaunchConfiguration('gz_args'),
                              'on_exit_shutdown': 'true'}.items(),
        ),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'use_sim_time': True, 'robot_description': robot_description}]),
           Node(package='rover_simulation_pkg', executable='ground_truth_map', output='screen',
               parameters=[{'use_sim_time': True, 'world': LaunchConfiguration('world')}]),
        Node(package='ros_gz_sim', executable='create',
             arguments=['-world', LaunchConfiguration('world'), '-topic', 'robot_description',
                        '-name', 'leo_rover', '-x', LaunchConfiguration('spawn_x'),
                        '-z', LaunchConfiguration('spawn_z')], output='screen'),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             arguments=[
                 '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
                 '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
                 '/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
                 '/imu/data_raw@sensor_msgs/msg/Imu[gz.msgs.IMU',
                 '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
                 '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
                 '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
                 '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
             ] + joint_bridges, output='screen'),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             name='arm_joint_state_bridge',
             arguments=['/arm/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model'],
             remappings=[('/arm/joint_states', '/joint_states')], output='screen'),
           Node(package='ros_gz_bridge', executable='parameter_bridge',
               name='arm_sim_feedback_bridge',
               arguments=['/arm/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model'],
               remappings=[('/arm/joint_states', '/arm/sim_joint_states')], output='screen'),
        Node(package='rover_simulation_pkg', executable='sim_arm_driver', output='screen'),
        Node(package='ros_gz_image', executable='image_bridge',
             arguments=['/camera/image_raw', '/camera/depth/image_raw'], output='screen'),
    ])