# High-speed real-vehicle results

Four of the five controllers completed a lap on their **latest attempt**. The command cap was **3.0 m/s** and the route reference peaked at **2.73 m/s**. The finish criterion required a completed lap and a stop within **50 cm** of the endpoint.

| Controller | Result | Peak wheel speed (m/s) | Final distance (cm) | Cross-track RMSE (cm) | Compute P95 (ms) |
|---|---|---:|---:|---:|---:|
| Pure Pursuit | Completed | 2.773 | 19.42 | 6.82 | 37.70 |
| LQR | Completed | 2.774 | 24.34 | 6.92 | 38.44 |
| Linear MPC | Stopped early | 2.783 | 264.06 | 6.48 | 41.34 |
| NMPC | Completed | 2.767 | 22.74 | 4.73 | 49.81 |
| MPPI | Completed | 2.727 | 17.40 | 5.11 | 64.64 |

Linear MPC stopped at 40.03 m of 44.73 m when estimated clearance fell below 6.5 cm. Its tracking and timing metrics cover only the portion driven. Both MPPI runs finished, with final distances of 21.60 cm and 17.40 cm.

## Measurement and selection

[All 13 attempts](trials.csv) include tuning runs and retries. The latest chronological run for each controller has `selected=1`, regardless of outcome. Controller tuning and sensor synchronization settings changed during testing. These five runs describe individual outcomes and cannot establish completion rates under a fixed configuration.

The second Linear MPC attempt used a dedicated active-set quadratic solver, a first-order steering response model with a 200 ms time constant and a higher steering-rate penalty. Its first run exceeded the tracking envelope. The second stopped with 1.32 cm lateral error and 5.85 cm estimated footprint clearance. Clearance is a model estimate, not evidence of contact.

Final distance is the straight-line distance from the estimated stopped position to the endpoint. A blank indicates no recorded endpoint measurement. Progress measures distance along the reference. A stop near the starting point alone does not count as a completed lap.

For each run, we use controller-enabled updates with a recorded cross-track error. Peak speed is the largest absolute wheel-speed estimate in these updates. RMSE is the square root of mean squared lateral error. Compute P95 uses the nearest rank and includes perception and reference processing. The build column contains the first 12 characters of the on-car code fingerprint. The diagnostic column reports the first invalid update when available, otherwise the recorded stop reason or exception.
