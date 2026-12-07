# Low-speed physical tracking

A single F1TENTH car ran a fixed reference at a commanded moving speed of **0.6–1.0 m/s**. The five controllers shared the reference and nominal starting pose. Measurements were collected on the onboard Jetson Xavier NX.

The archive includes 12 attempted starts, with nine runs that registered wheel motion and five recorded completions. The table shows the latest run with wheel motion for each controller. [All 12 attempts](trials.csv)

| Controller | Trial | Outcome | Final distance to finish (cm) | Cross-track RMSE (cm) | Peak cross-track (cm) | Compute P95 (ms) | Compute max (ms) |
|---|---|---|---:|---:|---:|---:|---:|
| Pure Pursuit | T05 | Completed | 3.79 | 4.50 | 10.76 | 22.17 | 28.11 |
| LQR | T03 | Completed | 11.36 | 10.51 | 24.56 | 21.49 | 27.38 |
| Linear MPC | T10 | Stopped outside finish tolerance | 21.01 | 9.96 | 23.33 | 63.63 | 68.71 |
| NMPC | T11 | Completed | 12.71 | 4.20 | 8.23 | 40.15 | 49.58 |
| MPPI | T12 | Completed | 7.45 | 5.02 | 11.24 | 47.63 | 57.23 |

Final distance is the Euclidean distance from the particle-filter position to the finish at standstill. The earlier records were reconstructed from poses near the logged standstill confirmation. Cross-track RMSE and peak error use controller-enabled samples with a logged position and cross-track error. Compute times are onboard wall-clock measurements of those same updates, including reference and perception work performed inside the control update. P95 uses the nearest-rank method.

These are pilot runs. The test sequence included a Linear MPC gain change and revisions to the tracking and finish tolerances. Outcome labels use the requirements active during each attempt. Linear MPC reached the final segment on T10 and stopped 21.01 cm from the finish, outside the 15 cm tolerance active in that run. The subsequent NMPC and MPPI trials used a 25 cm finish tolerance. A ranked comparison would require repeat runs under one frozen protocol.
