from setuptools import find_packages, setup

package_name = 'rover_control_pkg'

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
    description='Rover movement nodes',
    license='TODO: License declaration',
    entry_points={
        'console_scripts': [
            'move_forward = rover_control.rover_movement:main',
        ],
    },
)