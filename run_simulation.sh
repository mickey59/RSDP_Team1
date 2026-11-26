#!/usr/bin/env bash
set -e

project_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ros_setup="/opt/ros/jazzy/setup.bash"
launch_file="random_navigation.launch.py"

if [[ "${1:-}" == "--arm" ]]; then
    launch_file="arm_simulation.launch.py"
    shift
fi

if [[ ! -f "$ros_setup" ]]; then
    printf 'ROS 2 Jazzy not found: %s\nSee README.md for setup.\n' "$ros_setup" >&2
    exit 1
fi

for path in external/leo_common/leo_description/package.xml \
            external/leo_simulator/leo_gz_plugins/package.xml \
            arm/mycobot_ros2/mycobot_description/package.xml; do
    if [[ ! -f "$project_root/$path" ]]; then
        printf 'Missing dependency: %s\nRun git submodule update --init --recursive.\n' "$path" >&2
        exit 1
    fi
done

source "$ros_setup"
cd "$project_root"
colcon build --base-paths arm navigation simulation worlds arm/mycobot_ros2/mycobot_description \
    external/leo_common external/leo_simulator --packages-up-to rover_simulation
source install/setup.bash
exec ros2 launch rover_simulation "$launch_file" "$@"