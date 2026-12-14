# Interview guide

## 30-second introduction

I built a differential-drive navigation stack in C++17 and ROS 2 Jazzy with a wheel–IMU EKF, A* planner, waypoint controller, and command watchdog. The robot reached four of five goal configurations in Gazebo Harmonic, and both deliberate safety cases passed. In the nominal open run, the EKF reduced truth-aligned position RMSE from 0.272 m to 0.024 m versus wheel odometry.

## 90-second explanation

The robot estimates `[x, y, yaw]` with encoder-derived twist prediction and IMU yaw correction. Exact constant-twist integration and a wrapped innovation handle turning and ±π correctly. Joseph covariance updates preserve a well-conditioned covariance. IMU dropout leaves wheel prediction active, and heading alone cannot undo a wheel speed bias. A* expands the eight-connected inflated grid with an octile heuristic. It forbids cutting a diagonal beside a blocked side cell, and the same search with zero heuristic is the Dijkstra baseline.

The waypoint controller takes the EKF pose and issues bounded body velocities. A forward laser breach or stale inputs yield zero. The watchdog validates the stamped command and owns the final command topic. In native tests the robot reached 12 goals, stopped for three deliberately injected obstacles, and correctly found three maps unreachable. In three degraded-wheel runs it stopped in a narrow passage before reaching the goal. The [verification log](VERIFICATION.md) records the separate Linux and Gazebo results.

## Five-minute architecture walkthrough

1. Start with the JSON scenario. It defines rectangle obstacles, map bounds, the known spawn pose, goals, noise profiles, and fixed seeds. The launcher generates a self-contained SDF world and expands Xacro with sensor rates. That is how the planner and Gazebo share obstacle geometry.
2. Explain actuation and observation. Gazebo DiffDrive receives the final Twist and publishes wheel-derived odometry. The IMU gives initial-relative attitude, LiDAR observes ranges, and the camera publishes timestamped images and intrinsics. The estimator applies seeded disturbance profiles and initializes its axes from the known spawn.
3. Walk through the estimator. Its state is a planar pose. A wheel stamp anchors dt. Prediction uses constant twist and its Jacobians. A fresh asynchronous heading updates yaw and correlated planar terms. Only the evaluation probe subscribes to Gazebo truth. The estimator owns `odom → base_link`; Robot State Publisher provides the robot children.
4. Show the search. It rasterizes the world with a circular clearance budget, uses eight-neighbor octile A*, and reconstructs the path with parent indices. The controller uses a straight-segment reduction, target distance and heading. Retained ROS topics expose map, path, and state. A separate watchdog publishes the final Twist.
5. End with the results. Show the native equal-cost Dijkstra comparison and the live physics plots. Explain how the first Gazebo test exposed pitch-induced LiDAR returns, and how the anti-tip support changed the result. The narrow-passage slip trial retained a 1.898 m final goal error because heading fusion cannot observe the forward scale bias. Ground truth stays in the evaluation path.

## Files to know

| File | Responsibility |
| --- | --- |
| [navigation.cpp](../src/mobile_navigation/core/navigation.cpp) | Kinematics, covariance, grid, A*, controller and command validation |
| [trial.cpp](../src/mobile_navigation/core/trial.cpp) | Fixed-step numerical plant, synthetic sensors, benchmark instrumentation |
| [estimator.cpp](../src/mobile_navigation/ros/estimator.cpp) | Asynchronous measurement handling, covariance and TF output |
| [navigator.cpp](../src/mobile_navigation/ros/navigator.cpp) | Runtime A*, goal replacement, scan filtering, live waypoint control |
| [watchdog.cpp](../src/mobile_navigation/ros/watchdog.cpp) | Dual-clock command expiration and single actuation publisher |
| [navigation.launch.py](../src/mobile_navigation/launch/navigation.launch.py) | Configurable ROS, world, Xacro, bridge and RViz bringup |
| [benchmark.py](../tools/benchmark.py) and [gazebo_probe.py](../tools/gazebo_probe.py) | Native matrix and live ROS evidence |

## Technical interview questions

1. **Why differential drive?** Two independently driven wheels give direct forward and yaw actuation, with a simple planar model suitable for testing the estimation and control pipeline.
2. **What is the rolling assumption?** Body lateral velocity is zero and wheel rotation maps to tangential speed through a fixed radius. Slip breaks that mapping.
3. **What maps two wheel rates to twist?** Sum times r/2 gives v. Right-minus-left times r/b gives yaw rate.
4. **How would you command a turn in place?** Request v = 0 and opposite wheel rates from the inverse model.
5. **Why use sinc integration?** It integrates a circular arc for a held command and approaches straight motion continuously as angular velocity approaches zero.
6. **How is heading normalized?** The library wraps it to [−π, π) and wraps the innovation independently, keeping seam crossings short.
7. **What makes the filter extended?** The process model depends nonlinearly on yaw. F and G are evaluated at the current state and input.
8. **What does the process covariance represent?** It models uncertainty in wheel-derived velocity and a per-time floor for unmodeled disturbances.
9. **Why use a 3-state EKF?** Position and yaw are sufficient for waypoint control here. Wheel twist is the control input. Adding bias states would require informative measurements or maneuvers to estimate them well.
10. **Why use Joseph form?** It retains two additive positive semidefinite terms and improves numerical robustness under finite precision.
11. **How are covariance errors tested?** Tests check symmetry, nonnegative diagonal and principal minors, determinant tolerance and variance reduction after a valid heading update.
12. **What happens when IMU timestamps lag?** The wheel callback uses the latest buffered heading at or before its stamp within 75 ms. Older or duplicate samples are skipped.
13. **What does IMU dropout change?** The filter keeps predicting with wheels. Heading variance grows. The first accepted returned sample contracts that uncertainty.
14. **Why avoid treating wheel pose and wheel twist as separate observations?** Integrated wheel pose is derived from the same motion. Treating the two as independent would double-count information.
15. **How is ground-truth isolation enforced?** The bridge routes truth to an evaluation topic. The estimator subscribes only to wheel and IMU sensor inputs, and the navigator subscribes to the estimated pose and scan.
16. **Why does position drift during biased odometry?** Yaw constrains orientation, while absolute position and a persistent forward-velocity scale error remain unobserved.
17. **Why use an authored grid?** It gives deterministic, exactly specified geometry for testing planning and tracking. Live mapping and global localization are future work.
18. **Why is the global planning frame called odom?** The known initial world origin is used to express the local estimate and occupancy grid. The project has no separate corrected world-localization frame.
19. **Which node owns TF?** The EKF owns the dynamic root-to-base transform. Robot State Publisher owns the joints and fixed mounts.
20. **How do you choose an admissible heuristic?** Octile distance gives the obstacle-free shortest path for this eight-connected cost model. Obstacles can only raise the cost.
21. **What makes Dijkstra a fair baseline?** It runs the same search, neighbor policy, path reconstruction and endpoints with the heuristic set to zero.
22. **When might A* be slower?** It can explore the same reachable region on an unreachable target while paying extra heuristic and queue-ordering work. The blocked layout showed this pattern in the native samples.
23. **How do you block corner cutting?** A diagonal step is accepted only when both adjacent orthogonal cells are traversable.
24. **What does the grid inflation protect?** A circular footprint envelope and half-cell diagonal are added to obstacle and map extents to make free cells conservative for the path center.
25. **Could the controller still hit an obstacle along a valid path?** Yes. Tracking error, drift, discretization, and limited field of view affect the actual motion. A* only proves graph reachability within its discretized model.
26. **Why remove only collinear waypoints?** The path geometry is preserved, so compression requires no new line-of-sight test or clearance model.
27. **How is a goal outside the map handled?** It fails grid validation, produces an empty path and leaves the robot stopped.
28. **Why use proportional heading and distance control?** It is easy to tune, bounded and interpretable. Turning first reduces lateral overshoot for large target angles.
29. **Why is there no anti-windup?** The controller has no integral term.
30. **Why separate the watchdog from the navigator?** The watchdog can stop final commands when candidate delivery fails or malformed requests exceed limits, even if the navigator stops publishing.
31. **What distinguishes wall time and ROS simulation time?** Monotonic time measures execution and fresh command arrival. Simulation stamps align sensor data and represent plant time, which can pause or run at a different wall rate.
32. **What if the physics simulator resets its clock?** The current pipeline fails closed on nonmonotonic timestamps until a fresh launch establishes a new epoch.
33. **What is the hardest observed failure?** In the three wheel-degradation navigation trials, the estimated progress and true position diverged. The front sector saw a nearby wall and stopped the run with a median goal error around 3.69 m.
34. **How do the perturbations model sensors?** Independent Gaussian noise is added to wheel twist and yaw. Dropout suppresses IMU updates. The slip profile imposes a velocity scale error and yaw-rate offset.
35. **How are localization comparisons aligned?** Native samples share exact simulated stamps. The live probe interpolates truth at estimate timestamps and rejects gaps over 120 ms.
36. **How do you measure safety latency?** Native latency is the interval from the first sampled range breach to the zero decision. The 50 ms step means a same-step response is measured at 0 s. The live probe can estimate transport-inclusive latency from ROS clock observations.
37. **Why include failed trials?** Keeping stops, collisions, unreachable plans and timeouts preserves the denominator and exposes where the design requires improvement.
38. **What did the tests establish about real time?** They measured wall-clock computation and simulated loop cadence. Scheduling guarantees, ROS jitter, and end-to-end pipeline timing still require live measurement.
39. **How would you debug no RGB images on Ubuntu?** Check Gazebo's OGRE2 and EGL logs, confirm the raw Gazebo image topic, inspect the ROS bridge mapping, then verify image encoding, timestamps and optical frame.
40. **Which next test would you run?** Add multiple seeds and controlled floor-friction variants, then compare passage clearance, stop rates, and held-out start/goal routes with and without a position observation.
41. **What would improve behavior under slip?** Add observations that constrain position, such as LiDAR localization against a map. Compare the recovered trajectory and clearance against the same recorded fault profile.
42. **What did Gazebo provide and what did you implement?** Gazebo provides physics, actuation and synthetic sensors. I implemented state estimation, planning, feedback, command checks, orchestration, and experiment/analysis tooling.
43. **Why use two callback groups in the estimator?** IMU ingestion and wheel prediction can overlap. An exclusive wheel group serializes EKF updates, and an exclusive IMU group serializes its timestamp state and random number generator. The only shared mutable state is the bounded heading queue, protected by a mutex.
44. **Which QoS profiles suit the streams?** Sensor messages use best effort with shallow queues to favor recent measurements. The map, path and terminal state use transient-local durability so late observers can see the latest output. Final command validity also depends on timestamps and local expiration.
45. **Where does Eigen fit?** The live IMU adapter composes a yaw-axis rotation with the normalized measured quaternion. The EKF itself uses fixed arrays for small matrices, which keeps the standalone C++ tests independent of ROS and Eigen packages.
46. **How do you measure a missed control deadline?** Add timer dispatch lateness and measured per-tick work, then compare the total with the nominal period. Probe-observed message periods are a separate measure that also reflects middleware and subscriber scheduling.

[Equations and metrics](TECHNICAL.md) · [Raw evidence and benchmark tables](../benchmarks/native/RESULTS.md) · [Audit and limitations](VERIFICATION.md)
