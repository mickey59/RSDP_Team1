"""Launch the vendor MoveIt planner with the physical trajectory driver."""

import os
import sys
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, RegisterEventHandler, Shutdown
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import (
    generate_move_group_launch, generate_rsp_launch,
)


def scale_robot_meshes(description):
    robot = ET.fromstring(description)
    millimetre_meshes = {'G_base.dae', 'joint1_pi.dae', 'joint5.dae'}
    for mesh in robot.iter('mesh'):
        if os.path.basename(mesh.get('filename', '')) in millimetre_meshes:
            scale = [float(value) * 0.001 for value in mesh.get('scale', '1 1 1').split()]
            mesh.set('scale', ' '.join(str(value) for value in scale))
    return ET.tostring(robot, encoding='unicode')


def generate_launch_description():
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    description = os.path.join(get_package_share_directory('mycobot_description'),
                               'urdf', 'mycobot_280_pi', 'mycobot_280_pi.urdf')
    config = (MoveItConfigsBuilder('firefighter', package_name='mycobot_280_moveit2')
              .robot_description(file_path=description).to_moveit_configs())
    config.robot_description['robot_description'] = scale_robot_meshes(
        config.robot_description['robot_description'])
    config.trajectory_execution['trajectory_execution.allowed_goal_duration_margin'] = 6.0
    for joint in config.joint_limits['robot_description_planning']['joint_limits'].values():
        joint.update(has_velocity_limits=True, max_velocity=0.3,
                     has_acceleration_limits=True, max_acceleration=0.3)
    pythonpath = os.pathsep.join((os.path.join(root, 'physical_drivers'),
                                 os.path.join(root, 'control', 'arm_control_pkg'),
                                 os.environ.get('PYTHONPATH', '')))
    driver = ExecuteProcess(
        cmd=[sys.executable, os.path.join(root, 'physical_drivers', 'moveit_arm_driver.py'),
             '--ros-args', '-p', ['port:=', LaunchConfiguration('port')],
             '-p', ['baud:=', LaunchConfiguration('baud')],
             '-p', ['speed:=', LaunchConfiguration('speed')],
             '-p', ['command_rate:=', LaunchConfiguration('command_rate')],
             '-p', ['enable_motion:=', LaunchConfiguration('enable_motion')]],
        additional_env={'PYTHONPATH': pythonpath}, output='screen')
    return LaunchDescription([
        DeclareLaunchArgument('port', description='MyCobot serial device'),
        DeclareLaunchArgument('baud', default_value='1000000'),
        DeclareLaunchArgument('speed', default_value='10'),
        DeclareLaunchArgument('command_rate', default_value='20', description='Target command rate in Hz (1-30)'),
        DeclareLaunchArgument('enable_motion', default_value='false'),
        driver,
        RegisterEventHandler(OnProcessExit(target_action=driver, on_exit=[Shutdown()])),
        *generate_rsp_launch(config).entities,
        *generate_move_group_launch(config).entities,
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['0', '0', '0', '0', '0', '0', 'world', 'g_base']),
    ])