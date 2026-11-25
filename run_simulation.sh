#!/usr/bin/env bash
set -e

project_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
simulator_setup="$HOME/leosim_ws/install/setup.bash"

if [[ ! -f "$simulator_setup" ]]; then
    printf 'Leo simulator workspace not found: %s\n' "$simulator_setup" >&2
    exit 1
fi

source "$simulator_setup"
cd "$project_root"
colcon build --packages-select navigation_pkg simulation_worlds mycobot_description
source install/local_setup.bash
exec ros2 launch navigation_pkg random_navigation.launch.py "$@"