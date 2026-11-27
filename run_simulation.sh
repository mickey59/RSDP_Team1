#!/usr/bin/env bash
set -e

project_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ros_setup="/opt/ros/jazzy/setup.bash"
launch_file="simulation_backend.launch.py"

launch_args=()
while [[ $# -gt 0 ]]; do
    case "$1" in
        --arm) launch_file="arm_simulation.launch.py" ;;
        --simple) launch_args+=("world:=simple") ;;
        --one_block) launch_args+=("world:=one_block") ;;
        *) launch_args+=("$1") ;;
    esac
    shift
done
if [[ "$launch_file" == "arm_simulation.launch.py" && ( " ${launch_args[*]} " == *" world:=simple "* || " ${launch_args[*]} " == *" world:=one_block "* ) ]]; then
    printf '%s\n' '--simple and --one_block cannot be combined with --arm.' >&2
    exit 1
fi
if [[ " ${launch_args[*]} " == *" world:=simple "* && " ${launch_args[*]} " == *" world:=one_block "* ]]; then
    printf '%s\n' '--simple cannot be combined with --one_block.' >&2
    exit 1
fi

if [[ ! -f "$ros_setup" ]]; then
    printf 'ROS 2 Jazzy not found: %s\nSee README.md for setup.\n' "$ros_setup" >&2
    exit 1
fi

for path in external/leo_common/leo_description/package.xml \
            external/leo_simulator/leo_gz_plugins/package.xml \
            external/mycobot_ros2/mycobot_description/package.xml; do
    if [[ ! -f "$project_root/$path" ]]; then
        printf 'Missing dependency: %s\nRun git submodule update --init --recursive.\n' "$path" >&2
        exit 1
    fi
done

source "$ros_setup"
cd "$project_root"
colcon build --base-paths control rover_simulation_pkg external/mycobot_ros2/mycobot_description \
    external/leo_common external/leo_simulator --packages-up-to rover_simulation_pkg arm_control_pkg rover_control_pkg
source install/setup.bash

# gz_sim.launch.py starts gz through a ruby wrapper that forks the server and GUI,
# so killing only the wrapper orphans `gz sim -s`. Tag the run and reap it on exit.
partition="rsdp_$(date +%s)_$$"
launch_args+=("gz_partition:=$partition")

kill_gz() {
    local pid
    for env_file in /proc/[0-9]*/environ; do
        pid="${env_file#/proc/}"; pid="${pid%/environ}"
        if tr '\0' '\n' < "$env_file" 2>/dev/null | grep -qx "GZ_PARTITION=$partition"; then
            kill -TERM "$pid" 2>/dev/null || true
        fi
    done
}

cleanup() {
    trap - EXIT INT TERM HUP
    if [[ -n "${launch_pid:-}" ]] && kill -0 "$launch_pid" 2>/dev/null; then
        kill -INT "$launch_pid" 2>/dev/null || true
        wait "$launch_pid" 2>/dev/null || true
    fi
    kill_gz
    sleep 2
    # Anything that ignored SIGTERM gets SIGKILL.
    for env_file in /proc/[0-9]*/environ; do
        pid="${env_file#/proc/}"; pid="${pid%/environ}"
        if tr '\0' '\n' < "$env_file" 2>/dev/null | grep -qx "GZ_PARTITION=$partition"; then
            kill -KILL "$pid" 2>/dev/null || true
        fi
    done
}
trap cleanup EXIT
trap 'exit 130' INT TERM HUP

ros2 launch rover_simulation_pkg "$launch_file" "${launch_args[@]}" &
launch_pid=$!
wait "$launch_pid" || true