## Leo RGB-D SLAM

The `navigation_pkg` package starts a planar wheel/IMU EKF and RTAB-Map.

### Random navigation in a flat world

See the [top-level README](../README.md) to start and inspect the simulation.

Gazebo opens a 3 m by 5 m flat arena with 5 cm thick boundary walls and
75 cm by 5 cm internal wall sections. All walls are 40 cm high. The rover
chooses random destinations up to 1 m away in the connected traversable region
of Nav2's global costmap and uses Nav2 to plan through known free space. Failed
destinations are temporarily avoided while it tries other goals. It stops after approximately
30 cm of accumulated filtered odometry, waits until stationary and a newer map
is available, then replans and resumes. The camera and obstacle layers continue
running while moving and stopped. If no safe goal or fresh map is available,
the rover remains stopped and retries as the costmap changes.
The world source is in `worlds/navigation_test.sdf`, in the separate
`simulation_worlds` package.
Press Ctrl+C in the launch terminal to stop the simulation. The launch uses ROS
domain 84 and local-only discovery so it does not command the physical rover.

The world also contains three 4 cm colored blocks on white 15 x 15 x 20.4 cm
pedestals and three matching 15 x 15 x 20.4 cm open-top bins (red, green, and
blue) as sorting-task scene fixtures. Block detection and block approach are
not launched in this mode.
The rover has a fixed, collision-enabled ramp matching the panel design, with a
10 mm stop at its low end and approximately 71-74 mm clear width.

The rover model includes the six-joint MyCobot 280Pi from the cloned
`arm/mycobot_ros2` description package, mounted near the front of the top deck.
The official meshes are used for visuals; primitive collision proxies avoid
unstable DAE collisions in Gazebo. The model has no gripper. Command joint
positions in radians on `/arm/joint_commands` using
`sensor_msgs/JointState`; see `arm/README.md` for an example and joint limits.
The existing serial slider controller remains for hardware and is not launched
in simulation.
The simulated front camera has an added depth channel. Its point cloud feeds
the Nav2 global and local obstacle layers. RTAB-Map integrates RGB-D images
with the wheel/IMU EKF odometry and publishes the occupancy grid and map
transform used by navigation. Before either receives depth data, the filter
removes points on the arm and within the rover's rectangular footprint plus
10 cm on each side, at all heights. Obstacles inside that margin are therefore
not detected by this camera. Mapping runs continuously, including while the
rover is stopped. Each simulation starts with a fresh temporary database, which
is removed when the launch exits.

The forward-facing camera cannot see every obstacle, and map quality and
dynamic obstacle avoidance are not fully validated. RTAB-Map may fail to build
a useful map in poorly observed or textureless areas, leaving the rover stopped.
This is simulation-only and is not suitable for a real rover. The simulated
suspension also has an unsupported mimic constraint.

### Experimental monocular visual SLAM

The standard Leo simulator's front camera is RGB-only. The `leo_mono_slam` launch combines
wheel velocity and IMU yaw rate in the existing EKF, then passes the filtered
odometry and camera images to RTAB-Map. RTAB-Map triangulates sparse visual
features from successive images and metric odometry, and can use those features
for loop closures. This is not visual odometry: the motion estimate comes from
the wheels and IMU. Triangulation needs movement and sufficient visual texture;
its accuracy depends on camera calibration, TF and odometry quality.

Start the simulator separately, not with `random_navigation.launch.py` or
`run_simulation.sh`: that demo runs its own SLAM and publishes a `map`
transform, which would conflict. In one terminal:

```bash
source ~/leosim_ws/install/setup.bash
export ROS_DOMAIN_ID=84 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 launch leo_gz_bringup leo_gz.launch.py \
	sim_world:="$(ros2 pkg prefix --share leo_gz_worlds)/worlds/marsyard2021.sdf"
```

Press play in Gazebo if paused. In another terminal:

```bash
cd ~/Desktop/Design\ Project/RSDP_Team1
colcon build --packages-select navigation_pkg
source ~/leosim_ws/install/setup.bash
source install/local_setup.bash
export ROS_DOMAIN_ID=84 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 launch navigation_pkg leo_mono_slam.launch.py
```

The launch defaults to simulation time, `/camera/image_raw`,
`/camera/camera_info`, `/imu/data_raw` and `/odom`. It assumes the simulator
publishes `odom -> base_footprint` and the robot description publishes the
sensor transforms; it does not publish a second EKF odometry transform. For
other setups, check `ros2 launch navigation_pkg leo_mono_slam.launch.py
--show-args`, topic QoS, timestamps and TF before changing the launch options.
Only enable `publish_ekf_tf:=true` when no other node publishes the odometry
transform. On real hardware use `use_sim_time:=false` and the actual IMU topic;
do not use the simulator's local-only discovery settings to connect to the rover.

Check `/odometry/filtered`, `/rtabmap/info`, and the TF tree with `ros2 topic
list`, `ros2 topic echo /odometry/filtered`, and `ros2 run tf2_tools view_frames`.
With a safely controlled slow drive in a textured environment, inspect RTAB-Map
statistics for triangulated features and accepted loop closures. In a short test
the node triangulated features, but no loop closure was confirmed. The database is
saved to `~/.ros/leo_mono_slam.db`; choose a different `database_path` for a new
experiment.

This mode does **not** produce a dense depth map or a Nav2 obstacle occupancy
grid. It has not been validated for autonomous navigation or collision avoidance.

### Leo simulator with obstacles

The Leo simulator is a separate workspace; `navigation_pkg` is this project's
package. The Marsyard world includes rocks and uneven terrain with collisions.
Start the simulation in one terminal:

```bash
source ~/leosim_ws/install/setup.bash
export ROS_DOMAIN_ID=84 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 launch leo_gz_bringup leo_gz.launch.py \
	sim_world:="$(ros2 pkg prefix --share leo_gz_worlds)/worlds/marsyard2021.sdf"
```

Press play in Gazebo if the simulation is paused. In another terminal, run the
project's connection test:

```bash
source ~/Desktop/Design\ Project/RSDP_Team1/install/setup.bash
export ROS_DOMAIN_ID=84 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 run navigation_pkg leo_bridge --ros-args -r /imu/data:=/imu/data_raw
```

Use the same domain and discovery settings for other local simulation nodes.
Local-only discovery cannot connect to the physical rover. The default simulated
rover has a camera and IMU, but no lidar or depth camera for measuring obstacle
distance. Gazebo also reports an unsupported suspension mimic constraint, so
the simulated suspension does not exactly match the real rover.

### Install and build

```bash
sudo apt update
sudo apt install ros-$ROS_DISTRO-robot-localization ros-$ROS_DISTRO-rtabmap-ros ros-$ROS_DISTRO-tf2-tools
cd ~/Desktop/Design\ Project/RSDP_Team1
colcon build --packages-select navigation_pkg
source install/setup.bash
```

### Configure sensors and TF

First start the rover's existing drivers, without sending motion commands.
Check their actual topic names, message frame IDs, timestamps, and TF tree:

```bash
ros2 topic list
ros2 topic echo --once /odom
ros2 topic echo --once /imu/data
ros2 topic echo --once /camera/camera_info
ros2 run tf2_tools view_frames
```

Then we need to run the actual navigation:

```bash
ros2 launch navigation_pkg leo_slam.launch.py
```

### Stationary verification

Keep the rover stationary and run the following in sourced terminals:

```bash
ros2 run tf2_tools view_frames
ros2 topic echo /odometry/filtered
ros2 topic list | grep -E 'rtabmap|map'
```

### 