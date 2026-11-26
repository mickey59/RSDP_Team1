#!/usr/bin/env bash

if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
    printf 'Source this script instead: source setup_inspection_terminal.sh [--simulation|--physical]\n' >&2
    exit 1
fi

rsdp_setup_inspection_environment() {
    local mode="${1:---simulation}" project_root ros_setup project_setup
    if [[ "$mode" != "--simulation" && "$mode" != "--physical" ]] || [[ $# -gt 1 ]]; then
        printf 'Usage: source setup_inspection_terminal.sh [--simulation|--physical]\n' >&2
        return 1
    fi
    project_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
    ros_setup="/opt/ros/jazzy/setup.bash"
    project_setup="$project_root/install/setup.bash"
    if [[ ! -f "$ros_setup" ]]; then
        printf 'ROS 2 Jazzy not found: %s\n' "$ros_setup" >&2
        return 1
    fi
    if [[ ! -f "$project_setup" ]]; then
        printf 'Project workspace not built: %s\nBuild the ROS workspace first.\n' "$project_setup" >&2
        return 1
    fi
    source "$ros_setup" || return
    source "$project_setup" || return
    if [[ "$mode" == "--simulation" ]]; then
        export ROS_DOMAIN_ID=84
        export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
    fi
}

rsdp_setup_inspection_environment "$@"