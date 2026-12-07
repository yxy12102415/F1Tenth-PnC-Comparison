# Low-speed physical tracking

Five controllers completed one recorded run each on the same F1TENTH car, with a common reference and nominal starting pose. The commanded moving speed was **0.6–1.0 m/s**. Each run used a **25 cm** finish tolerance, **50 cm** tracking deviation limit and **200 ms** outer control-compute deadline. [Trial data](trials.csv)

| Controller | Final distance to finish (cm) | Cross-track RMSE (cm) | Peak cross-track (cm) | Compute P95 (ms) | Compute max (ms) |
|---|---:|---:|---:|---:|---:|
| Pure Pursuit | 14.21 | 5.63 | 12.13 | 22.86 | 36.44 |
| LQR | 9.60 | 4.72 | 10.22 | 22.94 | 31.94 |
| Linear MPC | 20.02 | 8.83 | 20.23 | 64.38 | 80.47 |
| NMPC | 7.16 | 5.34 | 10.83 | 42.12 | 65.63 |
| MPPI | 13.27 | 5.64 | 10.42 | 46.97 | 62.62 |

Final distance is the Euclidean distance from the particle-filter pose to the finish at confirmed standstill. Cross-track RMSE, peak error and onboard compute time use controller-enabled updates with a logged cross-track error. Compute time includes reference and perception work inside the control update. P95 uses the nearest-rank method.

Each row shows the most recent completed run in this test session. The sample is one completed run per controller.
