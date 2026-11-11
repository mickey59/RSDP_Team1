## Leo RGB-D SLAM

The `navigation_pkg` package starts a planar wheel/IMU EKF and RTAB-Map.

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