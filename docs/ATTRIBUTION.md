# License and third-party attribution

This repository's original source, robot and world definitions, and documentation are released under the [MIT License](../LICENSE). Screenshots and the recorded demo show this project running in Gazebo and RViz. The recorded benchmarks and telemetry were generated locally.

The build and simulation use separately installed dependencies. Each dependency retains its upstream license and notices. The repository does not bundle dependency binaries or redistribute their source.

| Upstream project | Role |
| --- | --- |
| [ROS 2](https://github.com/ros2), [TF2](https://github.com/ros2/geometry2), [Robot State Publisher](https://github.com/ros/robot_state_publisher), and [Xacro](https://github.com/ros/xacro) | Middleware, coordinate transforms, robot state publication, and robot description generation |
| [Gazebo Sim](https://github.com/gazebosim/gz-sim) and [ros_gz](https://github.com/gazebosim/ros_gz) | Physics, simulated sensors and actuation, and message bridging |
| [RViz](https://github.com/ros2/rviz) | Visualization of the live ROS graph |
| [Eigen](https://gitlab.com/libeigen/eigen) | Quaternion operations in the ROS IMU adapter |
| [CMake](https://github.com/Kitware/CMake), [Colcon](https://github.com/colcon), and [ament](https://github.com/ament/ament_cmake) | Build and test tooling |
| [Matplotlib](https://github.com/matplotlib/matplotlib), [Pillow](https://github.com/python-pillow/Pillow), and [Python Xlib](https://github.com/python-xlib/python-xlib) | Experiment plots and optional image capture |
