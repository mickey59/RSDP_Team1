from setuptools import setup

package_name = 'arm_control'

setup(
    name=package_name,
    version='0.0.0',
    packages=['arm_control', 'arm_control.physical', 'arm_control.simulation'],
    package_dir={'arm_control': '.'},
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='student',
    maintainer_email='student@todo.todo',
    description='Physical and simulated MyCobot arm interfaces',
    license='TODO: License declaration',
    entry_points={
        'console_scripts': [
            'mycobot_arm_driver = arm_control.physical.mycobot_arm_driver:main',
            'sim_arm_controller = arm_control.simulation.sim_arm_controller:main',
        ],
    },
)