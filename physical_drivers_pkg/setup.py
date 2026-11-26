from glob import glob

from setuptools import find_packages, setup

package_name = 'physical_drivers_pkg'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='student',
    maintainer_email='student@todo.todo',
    description='Physical robot driver adapters',
    license='TODO: License declaration',
    entry_points={
        'console_scripts': [
            'mycobot_arm_driver = arm_drivers.mycobot_arm_driver:main',
        ],
    },
)