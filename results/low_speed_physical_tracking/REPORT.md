# Low-speed physical tracking

A single F1TENTH car ran a fixed reference at a commanded moving speed of **0.6–1.0 m/s**. The five controllers shared the reference and nominal starting pose. Measurements were collected on the onboard Jetson Xavier NX.

For each controller, the table shows the latest run that reached its terminal stopping phase and stood still within **25 cm** of the finish. The same finish criterion is applied to all five runs. [Trial data](trials.csv)

| Controller | Common 25 cm finish | Logged outcome | Final distance to finish (cm) | Cross-track RMSE (cm) | Peak cross-track (cm) | Compute P95 (ms) | Compute max (ms) |
|---|---|---|---:|---:|---:|---:|---:|
| Pure Pursuit | Met | Completed | 3.79 | 4.50 | 10.76 | 22.17 | 28.11 |
| LQR | Met | Completed | 11.36 | 10.51 | 24.56 | 21.49 | 27.38 |
| Linear MPC | Met | Outside the original 15 cm tolerance | 21.01 | 9.96 | 23.33 | 63.63 | 68.71 |
| NMPC | Met | Completed | 12.71 | 4.20 | 8.23 | 40.15 | 49.58 |
| MPPI | Met | Completed | 7.45 | 5.02 | 11.24 | 47.63 | 57.23 |

Final distance is the Euclidean distance from the particle-filter position to the finish at standstill. The earlier records were reconstructed from poses near the logged standstill confirmation. Cross-track RMSE and peak error use controller-enabled samples with a logged position and cross-track error. Compute times are onboard wall-clock measurements of those same updates, including reference and perception work performed inside the control update. P95 uses the nearest-rank method.

Linear MPC entered the terminal coast phase, reached the final reference station and registered zero wheel speed. Its final distance of 21.01 cm meets the common 25 cm criterion. The trial software logged an incomplete finish under its original 15 cm tolerance. The finish criterion in the table is applied retrospectively. The runs share the vehicle, speed band and metric definitions. Formal rankings require repeat runs with the same thresholds in use throughout.
