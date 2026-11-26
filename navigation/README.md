# Navigation

The full simulation uses Nav2 for random goals, robot_localization for wheel/IMU
odometry, and RTAB-Map for RGB-D mapping. The world contains walls, three
colored blocks, pedestals and bins. Block detection and sorting are not yet
implemented. Start it with `./run_simulation.sh` from the repository root.

The camera only observes the area in front of the rover; mapping and obstacle
avoidance are not fully validated. The raw depth image includes the arm and
rover, which may appear as obstacles. The simulation starts with a fresh
temporary map database and uses ROS domain 84 with local-only discovery.

## Separate simulation and controllers

The backend runs Gazebo and the rover and arm interfaces without mapping or
navigation. After the project has been built, run in one terminal:

```bash
source setup_simulation_inspection_terminal.sh
ros2 launch rover_simulation simulation_backend.launch.py
```

In another terminal:

```bash
source setup_simulation_inspection_terminal.sh
ros2 launch navigation_pkg robot_controllers.launch.py
```

This starts mapping and Nav2 nodes, but leaves Nav2 inactive and does not send
autonomous goals. Add `nav2_autostart:=true autonomous:=true` to reproduce the
full demo. Do not start these alongside `./run_simulation.sh`.

The controller launch supports topic, QoS, TF and Nav2 configuration arguments;
see `ros2 launch navigation_pkg robot_controllers.launch.py --show-args`.
Its defaults are for simulation, not the physical rover. Hardware topics,
frames, transforms, calibration and QoS require verification. The existing
RGB-D stack requires a depth camera and is not ready to drive the physical rover.