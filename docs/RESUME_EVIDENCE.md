# Resume evidence

**Autonomous Mobile Robot Navigation, Multi-Sensor Fusion and Closed-Loop Control**

The verified stack is C++17, Python, Bash, ROS 2 Jazzy, Eigen 3.4, Gazebo Harmonic, RViz2, TF2, CMake/CTest, Colcon, Xacro, and Matplotlib on Ubuntu 24.04.5 WSL2 and Windows for the original native harness.

The project implements planar localization, collision-aware grid planning, and feedback control for differential drive. A deterministic C++ harness directly exercises the shared algorithms. Python tools run scripted experiments, retain failed trials, and produce metrics and plots.

## Resume bullets

- Built a C++17 wheel–IMU EKF in ROS 2 Jazzy with Eigen quaternion processing and separate sensor callback groups on a two-thread executor. In a Gazebo Harmonic navigation run, reduced truth-aligned position RMSE from **0.272 m to 0.024 m** versus wheel odometry. [Live result](../benchmarks/gazebo/trial-0-11/result.json)
- Implemented footprint-aware A* and differential-drive feedback control. Matched Dijkstra on reachability and path cost across **300 timed searches**, then reached **four of five** Gazebo goals, including the noise and IMU-dropout scenarios. [Planner data](../benchmarks/native/planning.csv) · [Physics trials](../benchmarks/gazebo/RESULTS.md)
- Instrumented a **20 Hz** ROS 2 control loop and built a stamped-command watchdog. Verified a **32 ms** simulation-time LiDAR-to-zero response and a **300 ms** wall-time command-expiration response in separate live tests. [Obstacle run](../benchmarks/gazebo/trial-6-11/result.json) · [ROS watchdog test](../benchmarks/gazebo/watchdog.json)

## Numerical claims and boundaries

- Estimation medians come from samples with seed 11, 23, and 37. The noise baseline and fusion medians are approximately 0.2315 m and 0.0271 m. Keep the kinematic trial context with the number. [Benchmarks](../benchmarks/native/RESULTS.md)
- Planner calls total 5 grids × 2 algorithms × 30 timed repetitions. Expansions are counts within search. Timing includes search initialization and excludes grid construction. [Raw samples](../benchmarks/native/planning.csv)
- Goal-seeking results are 12/15. Three slip trials stopped short. The overall 21 navigation trials also include three deliberate unmapped-obstacle stops and three deliberate blocked routes. No sampled collision occurred. [Trial JSON](../benchmarks/native/trials.json)
- Original work includes kinematics, the EKF, grid and search, path reduction, controller, watchdog checks, ROS orchestration, world geometry, and Python tooling. Gazebo systems provide physics, actuation and sensors. ROS 2, ros_gz, TF2, Robot State Publisher, and RViz provide middleware and visualization.
- Supported keywords include C++, Python, Bash, Linux, ROS 2, Colcon, CMake, Eigen, Gazebo, RViz, TF2, multithreading, QoS, latency, sensor fusion, IMU, camera, LiDAR, wheel odometry, dynamics fundamentals, differential-drive kinematics, A*, feedback control, motion planning, state estimation, and EKF.
- Limits include simulated hardware, one seed per physics matrix case, and persistent position error during wheel degradation. Hard real-time guarantees, physical deployment, global drift correction, Nav2, MoveIt2, Isaac Sim, and certified safety remain outside the evidence.
