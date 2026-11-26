# RSDP

## Layout

- `external/`: pinned third-party Leo Rover and MyCobot repositories.
- `arm_joint_conventions_pkg/`: the shared arm joint names, limits and command validation.
- `physical_drivers_pkg/`: physical hardware adapters and older hardware experiments.
- `rover_simulation_pkg/`: Gazebo models, bridges, simulated drivers and worlds.
- `control/arm_control_pkg/` and `control/rover_control_pkg/`: robot behaviors that communicate with either backend over ROS topics.
- `design/cad/`: CAD generators, fabrication designs and their documentation.

The physical and simulated drivers are alternatives. Run only one backend for a robot
at a time: both arm drivers subscribe to the same commands.

## Simulation

Requires ROS 2 Jazzy and Gazebo Harmonic. Initialize the third-party source checkouts:

```bash
git submodule update --init --recursive
```

Run one:

```bash
./run_simulation.sh          # blocks world
./run_simulation.sh --simple # empty world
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

## Physical Hardware

The physical backend currently starts only the experimental MyCobot 280 arm driver;
rover, camera and other physical drivers have not been integrated. Install `pymycobot`
for the Python interpreter used by ROS, connect the arm, and supply its serial port:

```bash
./run_physical.sh port:=/dev/ttyAMA0
```

Choose the port for the actual hardware. The driver starts read-only. Enabling motion
requires `enable_motion:=true` and valid recent joint feedback; verify the robot is safe
to move before doing so. The driver and its joint calibration have not been verified
against the physical robot. The older scripts in `physical_drivers_pkg/arm_drivers/` communicate
directly with hardware and are not part of this backend.

In a new terminal, source `setup_inspection_terminal.sh --physical` before running
control nodes. Use a fresh terminal: simulation mode sets ROS domain 84 and restricts
discovery to localhost. Physical nodes must use the domain and discovery settings of
the actual robot.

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