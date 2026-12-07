# Low-speed physical tracking

Two batches used the same F1TENTH vehicle, fixed reference, nominal start and **0.6–1.0 m/s** moving speed band. The results use one selected run per controller per batch and a common finish criterion of **25 cm at standstill**. [Ten run records](trials.csv)

| Controller | Within 25 cm | Mean final distance (cm) | Mean cross-track RMSE (cm) | Mean compute P95 (ms) |
|---|---:|---:|---:|---:|
| Pure Pursuit | 2/2 | 9.00 | 5.07 | 22.52 |
| LQR | 2/2 | 10.48 | 7.62 | 22.22 |
| Linear MPC | 2/2 | 20.52 | 9.40 | 64.01 |
| NMPC | 2/2 | 9.94 | 4.77 | 41.14 |
| MPPI | 2/2 | 10.36 | 5.33 | 47.30 |

Pure Pursuit had the smallest mean final distance to the finish. NMPC had the lowest mean cross-track RMSE, and LQR had the lowest mean compute P95. Each number is the arithmetic mean of two per-run measurements. The compute column averages the two per-run P95 values.

Batch 2 used a 25 cm finish tolerance, a 50 cm tracking deviation limit and a 200 ms outer compute deadline across all five controllers. Batch 1 used different limits during the session. Its Linear MPC run stopped 21.01 cm from the finish and met the common criterion on re-evaluation. The on-car log preserves the original outcome under its 15 cm tolerance. The other nine selected runs recorded completion.

Final distance uses the particle-filter estimate at standstill. For some Batch 1 runs it was reconstructed from the estimate near the logged standstill confirmation. Cross-track and compute metrics use controller-enabled updates with a logged cross-track error. The compute time is measured onboard and includes reference and perception work performed within the control update. Each run's P95 uses the nearest-rank method.

These results describe the ten selected runs. The 2/2 column counts selected runs meeting the common finish distance, and estimates of completion reliability require all attempts under a fixed protocol.
