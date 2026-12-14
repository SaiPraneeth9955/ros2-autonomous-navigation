# Technical design and experiment methodology

## Model and actuation

The robot has a 0.40 × 0.30 × 0.11 m, 5.0 kg box chassis. The two 0.42 kg wheels have 0.08 m radii, 0.047 m widths, and 0.34 m lateral separation. Wheel axes point along body +y and the forward axis is +x. The rear and front 0.12 kg supports are low-friction spheres. The front support has 1 mm clearance on a level surface to limit forward pitch while preserving wheel loading. The chassis and wheels have positive box/cylinder-scale inertias, and the supports use the solid sphere approximation. URDF fixed mounts carry ideal sensors. Gazebo loads its DiffDrive, joint-state, IMU, rendering-sensor and truth-odometry systems. Xacro places the LiDAR 0.10 m forward and 0.13 m above the axle origin. The base origin sits at axle height in the physical simulator and at z = 0 in the planar estimate. The map display and control are planar.

The static SDF worlds share JSON geometry with the planner. Open space has only perimeter walls. The indoor layout has offset partitions and an S-turn. The narrow layout has a 1.50 m opening and a second static obstacle. Dedicated variants contain a closed partition and an unmapped box. Gazebo's unmapped obstacle is present from startup. The native hazard trial inserts its box at simulated t = 2 s. The latter is a deterministic sensor/stop exercise.

## Kinematics and EKF

For wheel rates ωL, ωR, radius r and track b, the body twist is
`v = r(ωR + ωL)/2`, `ω = r(ωR − ωL)/b`. The inverse rates are
`(v − bω/2)/r` and `(v + bω/2)/r`. Pose is `[x, y, θ]`.
For a constant body twist over Δt, use `h = ωΔt/2`,
`L = vΔt sinc(h)` and `φ = θ + h`. The update adds
`[L cos φ, L sin φ, 2h]` and wraps yaw to `[−π, π)`. The sinc expansion keeps
straight-drive integration smooth as ω tends to zero. To express target q in the robot
frame, apply `R(−θ)(q − [x,y])`.

The analytic motion Jacobian F is the identity with
`F[0,2] = −L sin φ` and `F[1,2] = L cos φ`. G is the derivative of the update
with respect to the two-dimensional body twist, including the derivative of sinc.
Prediction uses `P ← F P Fᵀ + G diag(σv², σω²) Gᵀ + Δt D`, with
`D = diag(0.0001, 0.0001, 0.0016)`. Defaults are σv = 0.04 m/s and
σω = 0.12 rad/s. The fixed 3 × 3 arrays keep the small matrix operations dependency-free.

Yaw measurement uses H = [0, 0, 1], scalar R, wrapped innovation e, S = HPHᵀ + R,
and K = PHᵀ/S. Correction sets state to `x + Ke` and wraps yaw again.
Joseph covariance propagation uses
`(I−KH)P(I−KH)ᵀ + KRKᵀ`. The filter processes monotone wheel stamps and
uses the latest buffered IMU sample at or before the wheel stamp, within 75 ms.
Each heading sample contributes at most one correction. A stale measurement,
invalid variance, or large innovation is rejected. Missing heading updates leave
wheel prediction active. A wheel gap over 0.5 s re-anchors the clock, preserves
pose, and inflates covariance. A simulated clock rewind requires a fresh launch.

The ROS estimator uses a two-thread `MultiThreadedExecutor`. Separate mutually
exclusive groups handle wheel and IMU subscriptions. The wheel callback owns the
EKF and wheel-only integrator. The IMU callback owns its RNG and timestamp history.
A short mutex section protects the bounded heading queue. The ROS IMU adapter
composes the injected yaw offset with the measured orientation using Eigen
quaternions. The native C++ EKF stays dependency-free.

Gazebo IMU orientation defaults to initial-relative. The estimator adds configured
spawn yaw to align it with the experiment frame. The injected yaw perturbation is
independent of the injected wheel noise. Wheel-only and EKF trajectories receive the
same velocity samples and start pose. The EKF does not fuse the integrated wheel pose
again. The Gazebo ground-truth stream is only consumed by the evaluation probe. In
the native harness, synthetic heading and encoder observations are generated from
the reference motion and only noisy sensor values reach the estimator.

No global localization is available. Heading constrains orientation and can reduce
heading-induced lateral drift, while a persistent velocity scale bias remains
unobservable. Gazebo provides an ideal orientation reference with configurable
perturbations. Real hardware may need a heading estimator, further calibration and
bias modeling.

## Interfaces and TF2

| ROS topic | Type | Producer | Frame and timing |
| --- | --- | --- | --- |
| `/clock` | Clock | Gazebo bridge | Simulation time |
| `/sim/wheel` | Odometry | DiffDrive bridge | `wheel_origin`, body twist at 50 Hz default |
| `/sim/imu`, `/sensors/imu` | Imu | Bridge, estimator telemetry | `imu_link`, initial-relative orientation at 100 Hz default before dropout |
| `/sensors/scan` | LaserScan | bridge | `laser_link`, 20 Hz default |
| `/sensors/camera/image_raw`, `/sensors/camera/camera_info` | Image, CameraInfo | bridge | `camera_optical_frame`, 320 × 240 RGB, 10 Hz default |
| `/joint_states` | JointState | bridge | Wheel joint names and simulator stamp |
| `/odometry/wheel`, `/odometry/filtered` | Odometry | estimator | `odom → base_link`, wheel-stamped, planar covariance in the EKF message |
| `/evaluation/ground_truth` | Odometry | Gazebo truth bridge | Simulated world coordinates expressed in the experiment's initial `odom` convention |
| `/goal_pose` | PoseStamped | RViz or experiment | Position in `odom` |
| `/navigation/grid`, `/navigation/path` | OccupancyGrid, Path | navigator | `odom`, retained grid/path |
| `/navigation/occupied_cells` | Marker | navigator | `odom`, retained cubes generated from occupied grid cells for RViz |
| `/navigation/status` | String | navigator | Retained status transition |
| `/navigation/cmd_candidate` | TwistStamped | navigator | `base_link`, sim-stamped, nominal 50 ms wall timer |
| `/navigation/control_timing` | DiagnosticArray | navigator | Dispatch and work in wall ms, input age in simulation ms |
| `/cmd_vel` | Twist | watchdog | Sole actuation input into bridge |

Estimator owns dynamic `odom → base_link`. Robot State Publisher owns the static
mounts, optical frame rotation, and dynamic wheel children. Gazebo transport TF output
stays on its own unbridged topics. `odom` is initialized with the declared world
coordinates of the known start. The authored grid is expressed in that initial
coordinate convention and remains fixed while the estimate can drift. There is
no map-to-odom transform or correction source.

## Planning, control and stop logic

Each grid cell is blocked when its center is within `0.32 m + resolution/√2` of
a wall rectangle or map edge. The footprint allowance includes additional
tracking margin. Eight-connected search uses orthogonal cost 1 and diagonal cost √2.
The heuristic is octile distance. Both side cells must be traversable for a
diagonal. The priority queue uses deterministic tie-breaking. Zero heuristic yields
the Dijkstra baseline with the same adjacency, costs, and implementation. Collinear
waypoints are removed while preserving the polyline. A valid requested position can
be appended inside its traversable goal cell. An unreachable goal yields a zero
command and `blocked` status. A new goal triggers a fresh search.

The controller computes distance d and heading offset α to the current target,
rotates in place for |α| > 0.65 rad, and otherwise requests
`v = min(vmax, kd d) cos α`. It requests
`ω = clamp(kθ α, −ωmax, ωmax)`. The control is proportional and has no integral
or derivative terms. Defaults are kd = 1.2 s⁻¹, kθ = 2.4 s⁻¹, vmax = 0.45 m/s,
ωmax = 1.4 rad/s, acceleration limits 0.65 m/s² and 3 rad/s², and 0.09 m
waypoint tolerance. Tuning favors slow waypoint arrival and bounded turning. It was
tested numerically in the authored layouts and carried into the live Gazebo trials.

A return below 0.48 m in the ±0.5 rad LiDAR sector, timed-out pose at 0.25 s,
timed-out scan at 0.35 s, or invalid inputs overrides rate limits with zero.
The watchdog applies command magnitude, frame, planar-axis and timestamp checks,
and expires accepted commands after 0.28 s on either the simulation or monotonic
receipt time. Its 20 ms wall timer also emits zero during command loss. Gazebo stores
its last received command, so loss of watchdog, bridge or simulated actuation
communication is an uncovered failure mode. Geometry behind the robot lies outside
the LiDAR guard sector. There is no detour around an unmapped obstacle.

## Benchmarks and interpretation

- **A · State estimation.** Three seeds per profile over 24 simulated seconds.
  A varying forward speed and turn rate exercise alignment, steering and drift.
  Gaussian noise is independent across wheel and IMU streams. Dropout spans
  [5, 12) s. Wheel degradation in the same window multiplies v by 0.70 and adds
  0.18 rad/s to ω. The reduced odometry is a measurement fault model.
- **B · Planning.** Both algorithms use the same five inflated grids and endpoints.
  After three warm-ups per algorithm per layout, 30 measured calls alternate order.
  Wall timing starts after grid construction. It includes search allocations and path
  reconstruction. Expanded count includes the goal pop. Failure on the fully blocked
  layout is expected from each search. The motion route remains separate from the
  cost length measured on the planner graph.
- **C · Navigation.** Three seeds for each of seven goal/failure configurations.
  Native motion advances in 0.05 s steps with ideal twist actuation. The scan model
  raycasts the front sector against rectangles. A modeled collision is entry into
  obstacle clearance ≤ 0.25 m. It is sampled, and the run terminates on the first hit
  or proximity stop. Gazebo is designed to pause and resume from fresh scans.
  Clean deterministic replans reproduce the same trajectory across repeated seeds.

Position RMSE is the square root of the mean squared Euclidean pose residual.
Heading RMSE takes the wrapped angle residual in radians. The native backend aligns
samples at each step. The Gazebo probe interpolates truth to each estimator timestamp
within 120 ms reference gaps using shortest-arc yaw interpolation. Final position error
is measured from truth to the requested goal. Tracking RMSE is measured from truth to
the nearest processed reference segment. Travel sums distances between consecutive
truth samples. Goal time and hazard response in native runs use simulation time.
Safety latency is measured from the first sampled threshold violation to the first
zero command, so a 0.000 s discrete response means both occurred in one 50 ms step.
The probe uses ROS clock observations to estimate live scan-to-command latency.
P95 uses linear interpolation of the ordered samples.

Native controller and EKF durations measure their C++ calls using a monotonic wall
clock. The native 20 Hz value is the simulated scheduler cadence. The ROS wall
timer targets 20 Hz. Timing diagnostics compare its expected and actual dispatch
timestamps and measure callback work through the candidate publish. A deadline
miss means that dispatch lateness plus measured work exceeded one nominal control
period. The probe separately measures the observed wall and simulation periods of
candidate messages. Scan and state ages are simulation-time differences between
the current timer tick and the latest accepted input stamps. The ROS probe also
records rates and maximum gaps for the raw and processed sensor streams.

## References

[Gazebo Harmonic DiffDrive parameters](https://gazebosim.org/api/sim/8/classgz_1_1sim_1_1systems_1_1DiffDrive.html) ·
[Gazebo Harmonic sensor and URDF migration](https://gazebosim.org/docs/harmonic/migrating_gazebo_classic_ros2_packages/) ·
[Jazzy bridge types and configuration](https://github.com/gazebosim/ros_gz/blob/jazzy/ros_gz_bridge/README.md) ·
[Gazebo IMU orientation reference](https://github.com/gazebosim/gz-sim/blob/gz-sim8/src/systems/imu/Imu.cc) ·
[ROS coordinate conventions](https://www.ros.org/reps/rep-0103.html)
