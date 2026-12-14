# Gazebo Harmonic navigation results

The table is regenerated from [gazebo_trials.json](gazebo_trials.json).
Pose errors and rates use simulation timestamps. Control callback timing uses the wall clock.

| Scenario | Seed | Outcome | Check | Final error (m) | Wheel RMSE (m) | EKF RMSE (m) | Candidate period median / P95 (ms) | Control work median / P95 (ms) | Callback lateness P95 (ms) | Deadlines missed / observed |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| [open / clean](trial-0-11/telemetry.csv) | 11 | reached | validated | 0.060 | 0.272 | 0.024 | 49.999 / 50.163 | 0.092 / 0.141 | 0.107 | 0/480 |
| [blocked / clean](trial-5-11/telemetry.csv) | 11 | blocked | validated | 7.272 | 0.000 | 0.000 | 49.984 / 150.039 | 0.077 / 0.218 | 0.127 | 0/17 |
| [stop / clean](trial-6-11/telemetry.csv) | 11 | proximity | validated | 4.899 | 0.026 | 0.026 | 50.112 / 50.742 | 0.085 / 0.133 | 0.114 | 0/126 |
| [indoor / clean](trial-1-11/telemetry.csv) | 11 | reached | validated | 0.070 | 0.694 | 0.017 | 50.002 / 50.147 | 0.084 / 0.109 | 0.111 | 0/834 |
| [narrow / noise](trial-2-11/telemetry.csv) | 11 | reached | validated | 0.057 | 0.109 | 0.019 | 50.005 / 50.187 | 0.086 / 0.101 | 0.106 | 0/571 |
| [open / dropout](trial-3-11/telemetry.csv) | 11 | reached | validated | 0.107 | 0.303 | 0.135 | 49.996 / 50.217 | 0.086 / 0.115 | 0.105 | 0/502 |
| [narrow / slip](trial-4-11/telemetry.csv) | 11 | proximity | probe_failed | 1.898 | 3.759 | 0.727 | 50.002 / 50.302 | 0.083 / 0.114 | 0.115 | 0/1304 |

Validated goal completions were 4/5 goal-seeking attempts.
Telemetry and launch logs record failed and timed-out trials.
