import os
import uuid

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node

from rover_simulation.arm_model import ARM_PREFIX, URDF_JOINT_NAMES
from rover_simulation.robot_model import merge_mycobot_description


def generate_launch_description():
    gazebo_share = get_package_share_directory('ros_gz_sim')
    worlds_share = get_package_share_directory('rover_simulation_pkg')
    mycobot_share = get_package_share_directory('mycobot_description')
    arm_path = os.path.join(mycobot_share, 'urdf', 'mycobot_280_pi', 'mycobot_280_pi.urdf')
    base = '''<robot name="leo_rover">
      <link name="world"/>
      <link name="base_link">
        <inertial><mass value="1"/><inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/></inertial>
      </link>
      <joint name="world_mount" type="fixed"><parent link="world"/><child link="base_link"/></joint>
    </robot>'''
    robot_description = merge_mycobot_description(base, arm_path, standalone=True)
    joint_bridges = [
        f'/model/leo_rover/joint/{ARM_PREFIX}{joint}/cmd_pos@std_msgs/msg/Float64]gz.msgs.Double'
        for joint in URDF_JOINT_NAMES.values()
    ]
    return LaunchDescription([
        DeclareLaunchArgument('ros_domain_id', default_value='84'),
        DeclareLaunchArgument('gz_partition', default_value=f'rsdp_{uuid.uuid4().hex}'),
        DeclareLaunchArgument('gz_args', default_value='-r arm_test.sdf'),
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
               parameters=[{'use_sim_time': True, 'robot_description': robot_description}],
               remappings=[('/joint_states', '/arm/sim_joint_states')]),
        Node(package='ros_gz_sim', executable='create',
             arguments=['-world', 'arm_test', '-topic', 'robot_description',
                        '-name', 'leo_rover', '-z', '0.1'], output='screen'),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             arguments=joint_bridges + [
                 '/arm/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
                 '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
             ], remappings=[('/arm/joint_states', '/arm/sim_joint_states')], output='screen'),
            Node(package='rover_simulation_pkg', executable='sim_arm_driver', output='screen'),
    ])