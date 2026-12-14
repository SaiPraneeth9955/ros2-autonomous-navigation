# Native benchmark results

Backend is the C++ fixed-step kinematic harness. Timings are wall-clock samples within this process. Motion and deadlines use simulated time.

Source data are [planning.csv](planning.csv) and [trials.json](trials.json). Individual CSV files contain aligned pose samples.

## A. State estimation

Values are medians across the three seeds.

| Profile | Measured | Wheel position RMSE (m) | EKF position RMSE (m) | Wheel heading RMSE (rad) | EKF heading RMSE (rad) |
| --- | --- | --- | --- | --- | --- |
| clean | 3/3 | 0.0000 | 0.0000 | 0.0000 | 0.0000 |
| noise | 3/3 | 0.2315 | 0.0271 | 0.0685 | 0.0151 |
| dropout | 3/3 | 0.2315 | 0.0355 | 0.0685 | 0.0194 |
| slip | 3/3 | 2.6267 | 0.5113 | 1.0285 | 0.0210 |

## B. Planning

Each algorithm has 30 timed repetitions per layout. Grid construction and warm-up are excluded.

| Layout | Algorithm | Routes found | Length (m) | Expanded cells | Median (µs) | P95 (µs) |
| --- | --- | --- | --- | --- | --- | --- |
| open | astar | 30/30 | 7.657 | 214 | 11.10 | 13.42 |
| open | dijkstra | 30/30 | 7.657 | 907 | 34.30 | 39.34 |
| indoor | astar | 30/30 | 12.974 | 474 | 22.20 | 27.89 |
| indoor | dijkstra | 30/30 | 12.974 | 687 | 24.30 | 32.01 |
| narrow | astar | 30/30 | 8.360 | 284 | 14.20 | 16.22 |
| narrow | dijkstra | 30/30 | 8.360 | 706 | 26.00 | 30.77 |
| blocked | astar | 0/30 | — | 390 | 18.00 | 20.10 |
| blocked | dijkstra | 0/30 | — | 390 | 13.60 | 15.57 |
| stop | astar | 30/30 | 6.000 | 31 | 3.50 | 4.42 |
| stop | dijkstra | 30/30 | 6.000 | 776 | 28.60 | 33.38 |

## C. Closed-loop navigation

Terminal outcomes include expected safety and route-rejection tests. Error and time are medians over the rows with a corresponding measurement.

| Layout | Profile | Trials | Outcome | Collisions | Goal error (m) | Terminal time (sim s) | Tracking RMSE (m) | Travel (m) |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| open | clean | 3 | reached × 3 | 0 | 0.087 | 22.950 | 0.009 | 7.496 |
| indoor | clean | 3 | reached × 3 | 0 | 0.088 | 38.300 | 0.022 | 12.879 |
| narrow | noise | 3 | reached × 3 | 0 | 0.084 | 27.600 | 0.022 | 8.187 |
| open | dropout | 3 | reached × 3 | 0 | 0.067 | 22.950 | 0.032 | 7.296 |
| narrow | slip | 3 | proximity × 3 | 0 | 3.694 | 11.750 | 0.125 | 3.732 |
| blocked | clean | 3 | blocked × 3 | 0 | 7.272 | 0.000 | — | 0.000 |
| stop | clean | 3 | proximity × 3 | 0 | 4.921 | 2.750 | 0.000 | 1.079 |
