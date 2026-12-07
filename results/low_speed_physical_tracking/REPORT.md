# Low-speed physical tracking

Three batches used the same F1TENTH vehicle, fixed reference, nominal start and **0.6–1.0 m/s** moving speed band. The results use one selected run per controller per batch and a common finish criterion of **25 cm at standstill**. [Fifteen run records](trials.csv)

| Controller | Within 25 cm | Mean final distance (cm) | Mean cross-track RMSE (cm) | Mean compute P95 (ms) |
|---|---:|---:|---:|---:|
| Pure Pursuit | 3/3 | 8.93 | 5.09 | 21.35 |
| LQR | 3/3 | 7.90 | 7.09 | 21.77 |
| Linear MPC | 3/3 | 20.02 | 8.94 | 63.36 |
| NMPC | 3/3 | 9.59 | 4.83 | 38.04 |
| MPPI | 3/3 | 9.76 | 5.46 | 45.84 |

LQR had the smallest mean final distance to the finish. NMPC had the lowest mean cross-track RMSE, and Pure Pursuit had the lowest mean compute P95. Each value averages three per-run measurements.

Batches 2 and 3 used a 25 cm finish tolerance, a 50 cm tracking deviation limit and a 200 ms outer compute deadline across all five controllers. Batch 1 used different limits. Its Linear MPC run stopped 21.01 cm from the finish and met the common criterion on re-evaluation. The on-car log preserves the original outcome under its 15 cm tolerance. The other fourteen selected runs recorded completion.

Final distance uses the particle-filter estimate at standstill. Some Batch 1 values were reconstructed from the estimate near the logged standstill confirmation. Cross-track and compute metrics use controller-enabled updates with a logged cross-track error. Compute time includes reference and perception work within the control update. Per-run P95 uses the nearest-rank method.

The 3/3 column counts selected runs meeting the common finish distance. Completion reliability requires accounting for all attempts under a fixed protocol.
