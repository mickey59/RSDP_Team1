# Arm

`physical/` contains the serial hardware scripts and ROS driver; `simulation/`
contains the Gazebo controller and movement example. `mycobot_ros2` supplies the
model used by both simulations. The backends share joint names, limits and a ROS
interface, but have separate implementations.

## Simulation

Start `./run_simulation.sh --arm` for the arm-only world, or
`./run_simulation.sh` for the rover and blocks. In a second terminal:

```bash
source setup_simulation_inspection_terminal.sh
python3 arm/simulation/sim_arm_movement.py
```

The example publishes joint angles in radians on `/arm/joint_commands` as
`sensor_msgs/msg/JointState`; feedback is on `/arm/joint_states`. The simulation
uses ROS domain 84 and local-only discovery.

## Physical arm

The scripts in `physical/` directly access serial hardware and can move the arm.
Check their port, baud rate and movement commands before running them. The
slider launcher depends on the upstream `mycobot_280pi` package, which is not
included in the current trimmed local checkout.

An experimental ROS driver is also available after building the project:

```bash
source install/setup.bash
ros2 run arm_control mycobot_arm_driver --ros-args -p port:=/dev/ttyAMA0
```

Choose the actual serial port and baud rate for your arm. The driver starts
read-only; `-p enable_motion:=true` enables motion only with recent valid
feedback. It has not been validated on hardware. Check clearances and limits,
and keep hardware and simulation on separate ROS domains; never run both
drivers on the same command topics. Installing `pymycobot` is required.