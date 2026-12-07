# Low-speed physical tracking

A single F1TENTH car ran a fixed reference at a commanded moving speed of **0.6–1.0 m/s**. The five controllers shared the reference and nominal starting pose. Measurements were collected on the onboard Jetson Xavier NX.

Each row uses the latest recorded completion for that controller, selected by run order. [Trial data](trials.csv)

| Controller | Outcome | Final distance to finish (cm) | Cross-track RMSE (cm) | Peak cross-track (cm) | Compute P95 (ms) | Compute max (ms) |
|---|---|---:|---:|---:|---:|---:|
| Pure Pursuit | Completed | 3.79 | 4.50 | 10.76 | 22.17 | 28.11 |
| LQR | Completed | 11.36 | 10.51 | 24.56 | 21.49 | 27.38 |
| Linear MPC | Pending a qualifying run | — | — | — | — | — |
| NMPC | Completed | 12.71 | 4.20 | 8.23 | 40.15 | 49.58 |
| MPPI | Completed | 7.45 | 5.02 | 11.24 | 47.63 | 57.23 |

Final distance is the Euclidean distance from the particle-filter position to the finish at standstill. The earlier records were reconstructed from poses near the logged standstill confirmation. Cross-track RMSE and peak error use controller-enabled samples with a logged position and cross-track error. Compute times are onboard wall-clock measurements of those same updates, including reference and perception work performed inside the control update. P95 uses the nearest-rank method.

The runs share the vehicle, speed band and metric definitions. The finish tolerance was 15 cm for PP and LQR and 25 cm for NMPC and MPPI. These four results each have a measured finish distance under 15 cm. A formal controller ranking requires repeat runs with common thresholds and controller settings fixed in advance.
