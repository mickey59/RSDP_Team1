from glob import glob

from setuptools import find_packages, setup

package_name = 'rover_simulation_pkg'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/robot_description', glob('robot_description/*.xacro')),
        ('share/' + package_name + '/rviz', glob('rviz/*.rviz')),
        ('share/' + package_name + '/worlds', glob('worlds/*.sdf')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='student',
    maintainer_email='student@todo.todo',
    description='Gazebo simulation for the Leo rover and MyCobot arm',
    license='TODO: License declaration',
    entry_points={
        'console_scripts': [
            'ground_truth_map = rover_simulation.ground_truth_node:main',
            'sim_arm_driver = rover_simulation.sim_arm_driver:main',
            'reset_simulation = rover_simulation.reset_simulation:main',
        ],
    },
)