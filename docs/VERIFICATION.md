# Verification and engineering audit

**Project 1 complete as of 13 December 2026.** The Jazzy workspace builds and runs the hardware-independent navigation pipeline in Gazebo Harmonic on Ubuntu 24.04.5 WSL2. Core tests pass, the seven-case physics matrix is documented, and the live RViz rendering was captured. The public repository includes the source and recorded evidence.

## Environment and commands

The original native environment was Windows 11 x64, build 26300, with an AMD64 processor and 16 logical CPUs visible to Python. Native tools were Zig 0.14.1 with Clang 19.1.7, CMake 4.5.1, Ninja 1.13.2, and Python 3.14.9. Matplotlib 3.11.2 rendered the native plots, and Xacro 2.2.0 expanded the robot. The subsequent Linux session used `wsl -d Ubuntu-24.04`, Ubuntu 24.04.5 Noble and kernel `6.18.58.1-microsoft-standard-WSL2`. WSLg exposes X11 and Wayland displays. The native result directory is the original Windows evidence.

| Check | Executed command or scope | Observed outcome |
| --- | --- | --- |
| Windows native configure | `cmake --fresh -S . -B out/native -G Ninja -DCMAKE_MAKE_PROGRAM=<ninja.exe> "-DCMAKE_CXX_COMPILER=<zig.exe>;c++" -DCMAKE_BUILD_TYPE=Release` | Passed with external compiler access. The original sandboxed compiler probe failed. |
| Native compile and link | `cmake --build out/native` | Passed. The first external build lacked an archiver for the toolchain. Linking the reusable CMake object library resolved that requirement. |
| C++ | `ctest --test-dir out/native --output-on-failure -V` | One CTest executable passed 16 of 16 named behavior cases. |
| Python | `python3 -m unittest discover -s tools -v` | 7 tests passed in Ubuntu 24.04. |
| Python syntax | `python -m compileall -q tools src/mobile_navigation` | Passed, including the ROS-facing scripts and launch file. |
| Model and interface checks | `python tools/check_model.py` | Xacro expanded at overridden rates. Five generated SDF layouts and the declared bridge contract passed static checks. |
| Benchmarks | `python tools/benchmark.py --exe out/native/src/mobile_navigation/core/nav_trial.exe --out benchmarks/native` | Five planner jobs with 300 calls, 12 estimation trials and 21 navigation trials. All run outcomes are recorded. |
| Determinism | Same benchmark command with `--out out/repeat` and comparison of CSV files | All 33 estimation/navigation telemetry files and all path CSVs matched after excluding call durations. |
| Plot generation | `python tools/report.py --output benchmarks/native --plots` | Both PNGs regenerated from raw CSV and were visually inspected. |
| WSL | `wsl -d Ubuntu-24.04 -- bash -lc …` | Ubuntu 24.04.5, Linux user, WSLg, and package-manager access verified. The earlier WSL hypervisor failure has been resolved. |
| ROS build and CTest | `bash tools/build_jazzy.sh` in `Ubuntu-24.04` | First Colcon build completed in 23.5 s. The final rebuild ran Colcon and CTest with 16 C++ cases, seven Python cases, and the expanded-robot/five-world asset check. [Execution log](../benchmarks/gazebo/colcon.log) |
| Local package versions | `gz sim --versions` and `dpkg-query -W …` | Gazebo Sim 8.15.0, ros_gz 1.0.25, RViz2 14.1.24, Eigen 3.4.0 and GCC 13.3.0. [Environment](../benchmarks/gazebo/environment.txt) |
| Live Gazebo | `python3 tools/gazebo_benchmark.py --trials 0 5 6 1 2 3 4 --output …` | Seven revised-model runs. Four of five goal attempts reached. The obstacle-stop and blocked-route checks passed. [Results and raw evidence](../benchmarks/gazebo/RESULTS.md) |
| RViz rendering | Headless Gazebo with `rviz:=true` and a software-rendered Xvfb display | Inflated grid, path, robot and LiDAR visible. The post-visualization-change indoor mission also passed its live probe. [Capture](../benchmarks/gazebo/demo/rviz.png) · [Retest outcome](../benchmarks/gazebo/demo/rviz-run/result.json) |
| ROS graph | Timed topic inspection, TF2 echo, and the per-trial probe | RGB/intrinsics, IMU, LiDAR, encoder and EKF telemetry verified. Six TF chains resolved. Live DDS endpoint profiles recorded. [QoS](../benchmarks/gazebo/qos.log) · [TF2 echo](../benchmarks/gazebo/ros-graph.log) |
| Watchdog | `python3 tools/check_watchdog_ros.py <output-directory>` | The installed node forwarded a valid stamped Twist and expired it after 0.2999 s of wall time in an isolated ROS domain. [Raw record](../benchmarks/gazebo/watchdog.json) |
| CI | [Jazzy smoke workflow](../.github/workflows/verify.yml) | The results in this audit come from local execution. GitHub Actions reports its runs separately. |

## Separate engineering audit

| Audit question | Finding |
| --- | --- |
| Do experiment entry points exercise the custom algorithms? | The native executable calls the core library directly for EKF, A*, and closed-loop control. The estimator and navigator link the same implementation. Gazebo launch logs show A* expansions and the Twist bridge. The probes received filtered pose, paths, final commands, and independent truth while the robot moved in the physics engine. |
| Is simulated truth isolated? | In ROS source, the only subscribers to simulated truth are in evaluation tooling. The EKF receives wheel twist and IMU heading. Synthetic measurements are generated from the native reference plant and passed through the sensor model. |
| Is the baseline fair? | Audited 150 paired A*/Dijkstra repetitions for identical reachability and graph cost. Dijkstra and A* share rasterization, graph, clearance and reconstruction. Threats to timing comparison include host scheduling, clock granularity, and small map sizes. |
| What happened in the blocked case? | Both planners expanded 390 cells and rejected all calls. A* median was 18.00 µs versus 13.60 µs for Dijkstra. The heuristic has no route to prioritize on a fully separated map. |
| Are outcome counts and samples complete? | Independently counted 12 reached, six proximity, and three blocked terminal records. Checked the terminal twist was zero for all 21, collision flags matched trial records, and the repeated sensor and pose values matched. |
| Are frame and timestamp contracts consistent? | One estimator owns `odom → base_link`. Robot State Publisher owns joints and sensor mounts. Both wheels, the base, IMU, LiDAR and optical camera transforms were resolved in all seven runs. Brief stale states occurred when a received sensor stamp ran ahead of the local clock view. The controller issued zero and resumed when stamps aligned. |
| Did path reduction preserve geometry? | Indoor seed 11 reduced 58 cells to 12 waypoints with both lengths at 12.974 m. Narrow seed 11 reduced 37 to 10 at 8.360 m. Sampled reference tracking remains separate from the graph proof. |
| Are timing claims supported? | The native harness used a 20 Hz simulated schedule. The live nominal open run measured 50.0 ms median and 50.16 ms P95 candidate periods, 0.141 ms P95 controller work, and zero misses in 480 observed timer diagnostics. Software-renderer CPU/RSS and physical braking were outside the recorded timing experiment. |
| Can a failed process be diagnosed? | Python tests exercise missing executables, partial timeout output, and missing outcomes. The Gazebo wrapper records launch and probe logs for each attempt and stops its process group. |
| Are the resume claims scoped? | Resume figures are tied to named physics trials, a standalone ROS watchdog test, or the original native planner data. Independently recomputed all 14 truth-aligned live position RMSE values and checked terminal commands from the raw CSVs. [Recalculation log](../benchmarks/gazebo/numerical-audit.log) |

## Interpreting failures

- The goal-seeking success rate was **12/15 (80%)**. The three narrow-passage slip trials ended at the front-range guard, with median final goal error **3.694 m**. This reflects the maintained stop behavior under a biased wheel estimate and the absence of absolute position correction.
- The dedicated unmapped obstacle was introduced at t = 2.00 s, and the zero command occurred at t = 2.75 s in each native run. The first observed threshold breach and zero command occurred in the same 50 ms step. The timing excludes real actuation, ROS transport and braking.
- The median heading error immediately before IMU readings returned was 0.0422 rad across the three estimation dropout trials. The median at the first returned sample was 0.0110 rad. The estimator keeps predicting during the outage.
- The fully blocked layout produced a valid rejection. No sampled contact events occurred in 21 native navigation runs. The sampled 2D collision approximation cannot characterize Gazebo contacts.
- During the first Gazebo open-space bringup, the robot stopped only about 0.5 m from spawn with no mapped obstacle in its sector. Its IMU showed about 20.7° of non-yaw rotation, consistent with the forward scan seeing the floor. A front ball support with 1 mm clearance constrained pitch. The revised run reached the goal with 0.060 m final error. The original attempt remains in [bringup evidence](../benchmarks/gazebo-bringup/gazebo_trials.json).
- With revised dynamics and the injected wheel fault, the narrow trial stopped at about (5.82, 3.50) m with a 0.450 m forward return, near the second obstacle. The final goal error was 1.898 m and the EKF RMSE was 0.727 m. The wheel-only RMSE was 3.759 m. This reproduces the qualitative native failure under a different physical plant. With Gaussian noise alone the revised narrow scenario reached its goal.
- The dropout trial reached its goal with 0.107 m error. The raw IMU stream's largest timestamp gap was 0.010 s and the disturbed stream's gap was 7.010 s. [Dropout run](../benchmarks/gazebo/trial-3-11/result.json)
- The deliberate obstacle trial stopped at about (2.00, 2.90) m, before the box face at x = 2.55 m. The first observed breach and recorded zero command were separated by 32 ms in simulated time. Mechanical stopping time and physical contact count were outside the measurements.
- The physics matrix uses one seed per scenario. It demonstrates reproducible inputs and observed outcomes under this configuration. [Demonstration guide](DEMONSTRATION.md)
- RViz originally displayed a solid yellow viewport. Disabling the 3D covariance overlay for the planar odometry cleared it. A Marker display keeps the existing occupancy grid visible through the software renderer without requiring RViz's indexed-map shader. The published `Odometry` message still carries covariance. This visualization change was checked with a separate indoor mission after the main matrix.

## Publication review

The source, MIT license, build/test commands, native data, and physics evidence form the publication package. Linux build outputs and capture dependencies are outside the tracked source directories. Local home paths and host labels in published logs are redacted. Replace the example package maintainer contact with the project owner's intended public contact before releasing a ROS package.

[Generated results](../benchmarks/native/RESULTS.md) · [Role traceability](TRACEABILITY.md) · [Resume evidence](RESUME_EVIDENCE.md)
