# Autonomous Mobile Robot Navigation, Multi-Sensor Fusion and Closed-Loop Control

A C++17 and Python navigation project for a differential-drive robot in **ROS 2 Jazzy and Gazebo Harmonic**. A wheel–IMU extended Kalman filter (EKF) estimates planar pose, A* plans on a footprint-inflated occupancy grid, and a closed-loop waypoint controller sends bounded velocity commands through a watchdog. Python runs the experiment matrix, checks live ROS topics and TF, and generates reports from captured telemetry.

**Verified on Ubuntu 24.04.5 under WSL2.** The robot reached **four of five Gazebo goals** and passed both deliberate safety checks. The open-world run measured **0.024 m EKF position RMSE** versus **0.272 m** for wheel odometry and a **50.0 ms median control period**. The degraded-odometry failure remains in the published results. [Gazebo benchmarks](benchmarks/gazebo/RESULTS.md) · [Verification and audit](docs/VERIFICATION.md)

## Live demonstration

[![Recorded indoor navigation of the differential-drive robot in Gazebo Harmonic](benchmarks/gazebo/demo/navigation.gif)](benchmarks/gazebo/demo/navigation.gif)

| Gazebo Harmonic physics simulation | RViz2 navigation view |
| --- | --- |
| [![Gazebo showing the robot and indoor obstacles](benchmarks/gazebo/demo/gazebo.png)](benchmarks/gazebo/demo/gazebo.png) | [![RViz showing the robot, LiDAR scan, inflated occupancy cells and A* path](benchmarks/gazebo/demo/rviz.png)](benchmarks/gazebo/demo/rviz.png) |

[Camera frame](benchmarks/gazebo/demo/camera.png) · [Live trajectory plot](benchmarks/gazebo/trajectories.png) · [Native planner comparison](benchmarks/native/planning.png) · [Capture and reproduction guide](docs/DEMONSTRATION.md)

## Architecture

- **C++17** implements differential-drive kinematics, the planar EKF, A* and Dijkstra, waypoint tracking, and command validation. The ROS 2 estimator runs wheel and IMU callbacks in separate mutually exclusive groups on a two-thread executor. Eigen handles quaternion processing on the IMU path. [Core](src/mobile_navigation/core) · [ROS 2 nodes](src/mobile_navigation/ros)
- **Python** generates worlds from scenario geometry and runs benchmarks, sensor and TF probes, and telemetry reporting. The native harness and Gazebo trials produce separate datasets. [World generation](src/mobile_navigation/nav_experiments/world.py) · [Experiment tools](tools)

```mermaid
flowchart LR
  Sim[Gazebo Harmonic] -->|wheel odometry and IMU| Bridge[ros_gz_bridge]
  Sim -->|LiDAR and camera| Bridge
  Bridge -->|wheel twist and IMU heading| EKF[C++ estimator]
  EKF -->|odom pose and covariance| Planner[C++ A* and waypoint control]
  World[Shared world geometry] --> Planner
  Bridge -->|LiDAR scan| Planner
  Planner -->|stamped candidate twist| Guard[C++ command watchdog]
  Guard -->|final cmd_vel| Bridge
  Bridge -->|twist| Sim
  EKF -->|odom to base_link| RViz[RViz2 and TF2]
  Planner -->|grid and path| RViz
  Bridge -->|camera, joints and scan| View[Telemetry and visualization]
  Bridge -->|ground-truth odometry| Eval[Evaluation only]
```

## Measured native evidence

| Experiment | Observed result |
| --- | --- |
| State estimation | 12 fixed-seed trials across four profiles. In the Gaussian-noise profile, median position RMSE was 0.2315 m for wheel odometry and 0.0271 m for the EKF. |
| Planning | 300 timed calls. A* and Dijkstra had matching optimal grid lengths across all reachable pairs. In the open layout they expanded 214 and 907 cells respectively. |
| Goal navigation | 12 of 15 goal-seeking trials reached the estimated goal tolerance. All three narrow-passage runs with odometry degradation stopped on proximity while short of the goal. |
| Safety and invalid routes | The three unmapped-obstacle trials ended in a stop. The three full-barrier trials rejected the route. Across all 21 native navigation trials the sampled collision model observed zero collision events. |

![Measured trajectories from the native C++ experiment harness](benchmarks/native/trajectories.png)

[Full benchmark tables](benchmarks/native/RESULTS.md) · [Planner comparison plot](benchmarks/native/planning.png) · [Trial outcomes and metrics](benchmarks/native/trials.json) · [Raw planning samples](benchmarks/native/planning.csv)

## Gazebo physics and live ROS evidence

| Check | Observed result |
| --- | --- |
| Closed loop | Open, indoor, narrow with Gaussian noise, and open with an IMU outage reached their goals. Truth-based final errors were 0.060, 0.070, 0.057, and 0.107 m, respectively. |
| Degraded odometry | The narrow-passage run stopped on proximity 1.898 m from the goal. The run and its telemetry are retained. |
| Safety | The unmapped-obstacle run reached a zero command 32 ms after the observed scan breach in simulation time. The blocked-route run stayed stopped. The separate live ROS watchdog test observed expiration after 300 ms wall time. |
| Sensor fusion | Open-route median control candidate period was 50.0 ms. Truth-aligned position RMSE was 0.272 m for the wheel-only baseline and 0.024 m for the EKF in that run. |
| Live interfaces | The nominal probe measured IMU at 100 Hz, LiDAR at 20 Hz, RGB at 10 Hz, and wheel and EKF odometry at 50 Hz, in simulation time. All six queried TF chains resolved. |

![Gazebo ground truth, EKF, wheel odometry, and A* paths](benchmarks/gazebo/trajectories.png)

[Physics results and raw telemetry](benchmarks/gazebo/RESULTS.md) · [ROS topic QoS](benchmarks/gazebo/qos.log) · [First simulation bringup](benchmarks/gazebo-bringup/gazebo_trials.json)

## Run the native core

Requires a C++17 compiler, CMake 3.20+, and Python 3.10+. The commands use Linux executable paths. On Windows, append `.exe` and use the generator's configuration subdirectory if applicable.

```bash
cmake -S . -B out/native -DCMAKE_BUILD_TYPE=Release
cmake --build out/native --parallel
ctest --test-dir out/native --output-on-failure -V
python3 -m unittest discover -s tools -v
python3 tools/benchmark.py --exe out/native/src/mobile_navigation/core/nav_trial --out out/results
python3 tools/report.py --output out/results
```

Install Matplotlib in your environment to add `--plots` to the last command. The benchmark writes aligned CSV telemetry, waypoint coordinates, and machine-readable outcomes including timed-out and failed subprocesses.

## Run the ROS 2 and Gazebo pipeline

Use **Ubuntu 24.04, ROS 2 Jazzy, and Gazebo Harmonic**. The setup script configures the official ROS apt repository, installs the simulator and RViz, and resolves ROS package dependencies. It prompts for sudo directly in your terminal. The display-free LiDAR and camera path needs working Mesa EGL or a compatible driver. [ROS 2 Ubuntu installation](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Installation/Ubuntu-Install-Debs.rst) · [Gazebo ROS pairing](https://gazebosim.org/docs/harmonic/ros_installation/) · [Gazebo headless rendering](https://gazebosim.org/api/sim/8/headless_rendering.html)

```bash
bash tools/setup_jazzy.sh
bash tools/build_jazzy.sh
source /opt/ros/jazzy/setup.bash
source "${XDG_CACHE_HOME:-$HOME/.cache}/ros2-autonomous-navigation/jazzy/install/setup.bash"

# Headless, with software rendering when the host lacks a usable GPU driver
LIBGL_ALWAYS_SOFTWARE=1 ros2 launch mobile_navigation navigation.launch.py layout:=indoor

# With a graphical session and working rendering
ros2 launch mobile_navigation navigation.launch.py layout:=narrow headless:=false rviz:=true
```

A scripted goal starts automatically by default. Use `auto_goal:=false` to choose a position in RViz using **2D Goal Pose**. Send `geometry_msgs/PoseStamped` to `/goal_pose` in the `odom` frame for programmatic goals. Each trial defines the spawn yaw and goal position. The controller has no final yaw target.

```bash
# Stop interactive launches before running the isolated smoke matrix
python3 tools/gazebo_benchmark.py --output out/gazebo
# Three presets: open completion, blocked route, and unmapped-obstacle stop.
python3 tools/report_gazebo.py --output out/gazebo --plots
# Optional broader run, including the difficult slip case:
python3 tools/gazebo_benchmark.py --output out/gazebo-expanded --trials 0 1 2 3 4 5 6 --seeds 11 23 37
```

Outputs include ROS launch logs, timestamped stream records, and result JSON. The probe checks the live sensors, TF, A* path, terminal state, stopped commands, and truth-based final goal error. Short launch commands and recording instructions are in the [demonstration guide](docs/DEMONSTRATION.md).

The runner records every attempted case and returns a nonzero exit status when an expected outcome is missed. The recorded wheel-degradation case retains this failure status.

On WSL, open `wsl -d Ubuntu-24.04` explicitly. `build_jazzy.sh` keeps build, install, and log data under the Linux user's cache directory, including when the source lives on `/mnt/c`.

## Design limits

The planning grid and spawn pose come from the scenario. Wheel and IMU fusion cannot observe absolute x/y drift. The controller stops for close front returns and pauses until the path is clear or a new goal arrives. It does no dynamic bypass, trajectory optimization, or scan matching. The dead-man timer protects against stale candidates while the watchdog and bridge are alive. The native backend uses ideal wheel actuation, a disc footprint, sampled obstacle checks, and synthetic measurement error. These checks provide simulation evidence. Physical safety and hard real-time operation require separate validation.

[Technical design](docs/TECHNICAL.md) · [Verification and audit](docs/VERIFICATION.md) · [Role traceability](docs/TRACEABILITY.md) · [Resume evidence](docs/RESUME_EVIDENCE.md) · [Interview guide](docs/INTERVIEW_GUIDE.md) · [MIT license](LICENSE) · [Third-party attribution](docs/ATTRIBUTION.md)
