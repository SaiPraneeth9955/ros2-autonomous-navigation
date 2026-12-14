# Demonstration capture

The [native trajectory panel](../benchmarks/native/trajectories.png) shows recorded fixed-step experiment telemetry for wheel-only versus EKF under wheel degradation, an indoor A* route, and a stop short of an unmapped obstacle. The [planning comparison](../benchmarks/native/planning.png) plots the expansion count and latency recorded across all five planner maps.

The [Gazebo screenshot](../benchmarks/gazebo/demo/gazebo.png) and [recorded indoor navigation](../benchmarks/gazebo/demo/navigation.gif) are captures of the live Gazebo WSLg window. The [RViz screenshot](../benchmarks/gazebo/demo/rviz.png) shows the live navigation pipeline on a private Xvfb display. The [camera image](../benchmarks/gazebo/demo/camera.png) is a captured 320 × 240 RGB ROS image. The [Gazebo trajectory plots](../benchmarks/gazebo/trajectories.png) come from the headless trial CSVs. To reproduce application captures on Ubuntu, launch these combinations in separate runs.

```bash
ros2 launch mobile_navigation navigation.launch.py layout:=indoor headless:=false rviz:=true
ros2 launch mobile_navigation navigation.launch.py layout:=stop headless:=false rviz:=true
```

Frame the robot and corridor in Gazebo. In RViz, the default occupancy display uses cube markers generated from the same inflated grid. The preset hides RViz's 3D covariance overlay for this planar model. Odometry still carries the covariance, including high uncertainty for unobserved axes. The optional occupancy texture uses RViz's Map display and may need a graphics driver with compatible shader support. Use the desktop recorder or `tools/capture_window.py` for individual X11 window captures. The Python capture tool needs Pillow and Python Xlib, available through Ubuntu's `python3-pil` and `python3-xlib` packages.

```bash
ros2 topic echo /navigation/status --qos-durability transient_local
ros2 run tf2_ros tf2_echo odom base_link
ros2 topic hz /sensors/camera/image_raw
ros2 topic echo /cmd_vel
# Optional full ROS message recording with the rosbag2 CLI installed:
ros2 bag record /clock /tf /tf_static /navigation/path /navigation/status \
  /cmd_vel /evaluation/ground_truth /odometry/wheel /odometry/filtered /sensors/scan
```

The automated Gazebo probe collects the same core pose, path, scan, and command evidence as CSV and verifies RGB frames without storing large image payloads. [Run instructions](../README.md#run-the-ros-2-and-gazebo-pipeline)
