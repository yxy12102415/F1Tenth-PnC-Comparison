# Fitzpatrick tracking at two speeds

Five single-car controllers ran three trials at each command cap in F1TENTH Gym. The low cap was **1.0 m/s** and the high cap was **3.0 m/s**. Both bands used the same route, center/left/right starting poses, seed 11 and stopped-finish rule. The campaign completed **15/15** low-speed trials and **15/15** high-speed trials. [All 30 trials](trials.csv) · [Aggregate CSV](comparison.csv)

| Controller | Low finished | High finished | Peak speed low / high (m/s) | Mean cross-track RMSE low / high (cm) | Mean compute P95 low / high (ms) |
|---|---:|---:|---:|---:|---:|
| Pure Pursuit | 3/3 | 3/3 | 1.00 / 3.00 | 2.09 / 2.49 | 0.76 / 0.75 |
| LQR | 3/3 | 3/3 | 1.00 / 3.00 | 2.66 / 2.96 | 0.82 / 0.86 |
| Linear MPC | 3/3 | 3/3 | 1.00 / 3.00 | 2.85 / 3.15 | 2.11 / 2.35 |
| NMPC | 3/3 | 3/3 | 1.00 / 3.00 | 1.48 / 1.96 | 7.13 / 7.02 |
| MPPI | 3/3 | 3/3 | 0.99 / 2.99 | 2.52 / 2.49 | 14.91 / 15.40 |

Peak speed is the highest measured speed across all three trials in a cell. RMSE and compute P95 average the per-trial values over completed runs. The time budget was 65 simulated seconds for every trial. P95 measures controller computation on Jetson Xavier NX. Gym advances synchronously, so this timing measures onboard simulation workload without injecting command delay.

The shared speed profile has zero endpoints and uses a 1.0 m/s² lateral acceleration reference limit, 1.0 m/s² acceleration and 0.8 m/s² deceleration. The controller parameters follow the Gym benchmark with a cap specific to each speed band. The software used the archived Gym revision, acados v0.4.0 and the Jetson ARM64 Python 3.8 environment. Solver generation used CasADi 3.6.7. [Low-speed manifest](low_manifest.json) · [High-speed manifest](high_manifest.json) · [Reproduction commands](../../docs/FITZPATRICK_FIXED_TRACKING.md#matched-low--and-high-speed-trials)
