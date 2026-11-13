## Leo RGB-D SLAM

The `navigation_pkg` package starts a planar wheel/IMU EKF and RTAB-Map.

### Random navigation in a flat world

With the Leo simulator workspace installed, run:

```bash
cd ~/Desktop/Design\ Project/RSDP_Team1
./run_simulation.sh
```

The script builds the package and starts the simulation. To run it manually:

```bash
cd ~/Desktop/Design\ Project/RSDP_Team1
colcon build --packages-select navigation_pkg
source ~/leosim_ws/install/setup.bash
source install/local_setup.bash
ros2 launch navigation_pkg random_navigation.launch.py
```

Gazebo opens a 3 m by 5 m flat arena with 5 cm thick boundary walls and
75 cm by 5 cm internal wall sections. All walls are 40 cm high. The rover repeatedly
plans to random clear destinations using Nav2. Press Ctrl+C in the launch
terminal to stop the simulation. The launch uses ROS domain 84 and local-only
discovery so it does not command the physical rover.

The simulated front camera has an added depth channel. Its point cloud feeds
the Nav2 global and local obstacle layers, while a wheel/IMU EKF and RGB-D
RTAB-Map run alongside navigation. RTAB-Map publishes its own map in the
`visual_map` frame and saves `~/.ros/leo_rgbd_sim.db`.

Navigation still uses the map generated from the static boxes in the Gazebo
world and the rover's Gazebo ground-truth position, not the RTAB-Map map or
localization. The camera only observes the area in front of the rover; dynamic
obstacle avoidance has not been fully validated. A test box was marked in the
costmap, but SLAM also reported empty depth clouds and rejected loop closures.
This is simulation-only and
is not suitable for a real rover. The simulated suspension also has an
unsupported mimic constraint.

To inspect the running simulation in another terminal:

```bash
source install/local_setup.bash
export ROS_DOMAIN_ID=84 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 topic hz /camera/depth/points
ros2 topic echo --once /rtabmap/info --field ref_id
```

### Experimental monocular visual SLAM

The standard Leo simulator's front camera is RGB-only. The `leo_mono_slam` launch combines
wheel velocity and IMU yaw rate in the existing EKF, then passes the filtered
odometry and camera images to RTAB-Map. RTAB-Map triangulates sparse visual
features from successive images and metric odometry, and can use those features
for loop closures. This is not visual odometry: the motion estimate comes from
the wheels and IMU. Triangulation needs movement and sufficient visual texture;
its accuracy depends on camera calibration, TF and odometry quality.

Start the simulator separately, not with `random_navigation.launch.py` or
`run_simulation.sh`: that demo publishes its own ground-truth `map` transform
and static map, which would conflict with SLAM. In one terminal:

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