# RSDP_Team1

## Start the simulation

```bash
./run_simulation.sh
```

Leave this terminal running. Press Ctrl+C to stop the simulation.

## Inspect the simulation

In another terminal:

```bash
source setup_simulation.sh
ros2 topic list --no-daemon
rviz2 --ros-args -p use_sim_time:=true
```

## Design

Design CAD sources are under `design/cad`. Panel and ramp build instructions are
in [design/panel/rover_panel_design/README.md](design/panel/rover_panel_design/README.md).
