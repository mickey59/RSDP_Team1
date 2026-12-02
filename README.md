# RSDP

## Layout

- `external/`: pinned third-party Leo Rover and MyCobot repositories.
- `physical_drivers/`: stored physical hardware driver experiments; not currently integrated into the ROS workspace.
- `rover_simulation_pkg/`: Gazebo models, bridges, simulated drivers and worlds.
- `control/arm_control_pkg/` and `control/rover_control_pkg/`: robot behaviors that communicate with either backend over ROS topics.
- `design/cad/`: CAD generators, fabrication designs and their documentation.

Only the simulation backend is currently integrated into the workspace.

## Simulation

Requires ROS 2 Jazzy and Gazebo Harmonic. Initialize the third-party source checkouts:

```bash
git submodule update --init --recursive
```

Run one:

```bash
./run_simulation.sh          # blocks world
./run_simulation.sh --simple # empty world
./run_simulation.sh --one_block # one block in front of the rover
./run_simulation.sh --arm    # arm only
```

To run Gazebo without its GUI, use `./run_simulation.sh 'gz_args:=-r -s blocks.sdf'`.
The simulation runs until stopped with Ctrl+C. In each new control or inspection terminal:

```bash
source setup_inspection_terminal.sh
```

Then run one:

```bash
./run_rviz.sh
ros2 run rover_control_pkg move_forward
ros2 run arm_control_pkg move_arm
```

Movement has no obstacle avoidance.

Move the tool tip in the arm base frame with any combination of coordinates in
metres and fixed-axis roll, pitch and yaw in degrees:

```bash
ros2 run arm_control_pkg sweep_arm --x 0.3 --z 0.05
ros2 run arm_control_pkg sweep_arm --x 0.3 --y 0.0 --z 0.05 --yaw 45
```

Unspecified coordinates stay at their current values; unspecified orientation
angles are free. The command reports the measured position and orientation after
the move and warns if the arm has not reached the commanded joint angles. All
six joints may move. The default tool tip is the brush head; use
`--tool-offset X Y Z` to change it. For partial
orientation targets, pitch must be between -90 and 90 degrees. Targets are
subject to joint limits and may be unreachable.

## Physical Hardware

No physical hardware driver is currently integrated or launched by this workspace.
Experimental MyCobot drivers and older hardware scripts are stored in
`physical_drivers/` for future integration. The workspace does not build or run them.

## ROS Interfaces

| Topic | Type | Purpose |
| --- | --- | --- |
| `/arm/joint_commands` | `sensor_msgs/msg/JointState` | Arm joint position commands in radians. |
| `/arm/joint_states` | `sensor_msgs/msg/JointState` | Arm joint feedback in radians. |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Rover velocity command. |
| `/odom` | `nav_msgs/msg/Odometry` | Rover odometry feedback. |

The arm interface uses names `arm_joint_1` through `arm_joint_6`; commands may specify
one or more unique joints. For example, with a simulation running:

```bash
ros2 topic pub --once /arm/joint_commands sensor_msgs/msg/JointState \
	"{name: ['arm_joint_1'], position: [0.5]}"
ros2 topic echo /arm/joint_states
```

These are project interfaces, not claims about the physical rover's native topics.
Physical adapters or ROS remappings will be needed once those interfaces are known.
The `/ground_truth/` topics and `/clock` are simulation-specific; control software
intended for hardware must not rely on ground truth. Nodes using ROS time should set
`use_sim_time` when running against the simulation. The model approximates the real
robot and should not be treated as proof that a movement is safe on hardware.