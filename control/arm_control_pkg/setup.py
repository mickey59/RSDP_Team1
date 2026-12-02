from setuptools import find_packages, setup

package_name = 'arm_control_pkg'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='student',
    maintainer_email='student@todo.todo',
    description='Arm movement nodes',
    license='TODO: License declaration',
    entry_points={
        'console_scripts': [
            'move_arm = arm_control.arm_movement:main',
            'sweep_arm = arm_control.arm_sweep:main',
            'set_arm_joints = arm_control.arm_joint_angles:main',
        ],
    },
)