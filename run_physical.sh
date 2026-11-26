#!/usr/bin/env bash
set -e

project_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ros_setup="/opt/ros/jazzy/setup.bash"
if [[ ! -f "$ros_setup" ]]; then
    printf 'ROS 2 Jazzy not found: %s\nSee README.md for setup.\n' "$ros_setup" >&2
    exit 1
fi

source "$ros_setup"
cd "$project_root"
colcon build --base-paths arm_joint_conventions_pkg physical_drivers_pkg control --packages-up-to physical_drivers_pkg arm_control_pkg rover_control_pkg
source install/setup.bash
exec ros2 launch physical_drivers_pkg physical_drivers.launch.py "$@"