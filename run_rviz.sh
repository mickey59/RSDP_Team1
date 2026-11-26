#!/usr/bin/env bash
set -e

project_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
mode="${1:---simulation}"
if [[ "$mode" != "--simulation" && "$mode" != "--physical" ]] || [[ $# -gt 1 ]]; then
    printf 'Usage: ./run_rviz.sh [--simulation|--physical]\n' >&2
    exit 1
fi
source "$project_root/setup_inspection_terminal.sh" "$mode"
use_sim_time=false
if [[ "$mode" == "--simulation" ]]; then
    use_sim_time=true
fi
exec ros2 run rviz2 rviz2 -d "$project_root/rover_simulation_pkg/rviz/inspection.rviz" \
    --ros-args -p "use_sim_time:=$use_sim_time"