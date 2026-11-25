#!/usr/bin/env bash

if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
    printf 'Source this script instead: source setup_simulation_inspection_terminal.sh\n' >&2
    exit 1
fi

rsdp_setup_simulation_environment() {
    local project_root simulator_setup project_setup
    project_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
    simulator_setup="$HOME/leosim_ws/install/setup.bash"
    project_setup="$project_root/install/local_setup.bash"

    if [[ ! -f "$simulator_setup" ]]; then
        printf 'Leo simulator workspace not found: %s\n' "$simulator_setup" >&2
        return 1
    fi
    if [[ ! -f "$project_setup" ]]; then
        printf 'Project workspace not built: %s\nRun ./run_simulation.sh first.\n' "$project_setup" >&2
        return 1
    fi

    source "$simulator_setup" || return
    source "$project_setup" || return
    export ROS_DOMAIN_ID=84
    export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
}

rsdp_setup_simulation_environment