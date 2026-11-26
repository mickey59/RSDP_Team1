# RSDP_Team1

## Setup

Use Ubuntu 24.04 with ROS 2 Jazzy and Gazebo Harmonic. First follow the
[ROS 2 Jazzy Ubuntu installation guide](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)
to install ROS 2 Desktop and its development tools. Then, from the project root:

```bash
source /opt/ros/jazzy/setup.bash
sudo apt install python3-rosdep python3-colcon-common-extensions
git submodule update --init --recursive
sudo rosdep init
rosdep update
rosdep install --from-paths arm navigation simulation worlds arm/mycobot_ros2/mycobot_description \
	external/leo_common/leo_description external/leo_simulator/leo_gz_plugins \
	--ignore-src -r -y -t build -t buildtool -t build_export -t buildtool_export -t exec
```

Run `sudo rosdep init` only once per machine; skip it if already initialized.
The submodules contain pinned upstream Leo and MyCobot sources. No separate
`~/leosim_ws` is required. The launcher builds the required packages on first run.

## Start the simulation

```bash
./run_simulation.sh
```

Leave this terminal running. Press Ctrl+C to stop the simulation.

This starts both the simulator and autonomous navigation. To start them
separately, see [navigation/README.md](navigation/README.md#separate-simulation-and-controllers).

## Inspect the simulation

In another terminal:

```bash
source setup_simulation_inspection_terminal.sh
ros2 topic list --no-daemon
rviz2 --ros-args -p use_sim_time:=true
```

## Arm simulation

```bash
./run_simulation.sh --arm
```

For joint commands, the example script and hardware precautions, see
[arm/README.md](arm/README.md). The simulation commands work in both worlds.

## Design

Reference CAD and the brush clamp source are in `design/cad`. The generators
and fabrication instructions are in `design/panel`; see
[design/panel/rover_panel_design/README.md](design/panel/rover_panel_design/README.md).
The simulation uses its own URDF and simplified geometry, not these CAD files.
Generated STEP, DXF and SVG files are ignored; CAD inputs and design sources
are not. The rover reference STEP is approximately 25 MB.

## Project layout

`arm` contains the physical and simulated arm interfaces, `navigation` contains
the driving and mapping stack, `simulation` contains the Gazebo robot and
launches, and `worlds` contains the Gazebo scenes. `external` holds the pinned
Leo dependencies; `arm/mycobot_ros2` supplies the upstream arm description.
