# F1TENTH Planning and Control Comparison

## Onboard demo · Dynamic MPC waypoint following

The F1TENTH car follows a sequence of indoor waypoints using **Dynamic Model Predictive Control (DMPC)**. This clip illustrates a separate controller run and is excluded from the five-controller results below.

[![Onboard view of the F1TENTH car following an indoor route with DMPC](media/dmpc-waypoint-following.gif)](media/dmpc-waypoint-following.mp4)

[Full onboard video (MP4, 43 s)](media/dmpc-waypoint-following.mp4) · [Download video](https://raw.githubusercontent.com/yxy12102415/F1Tenth-PnC-Comparison/main/media/dmpc-waypoint-following.mp4)

## Obstacle-avoidance demo · Frenet Lattice + Dynamic MPC (DMPC) · External view

Frenet Lattice plans a path around the stationary obstacles, and Dynamic MPC tracks it on the F1TENTH car. This demonstration is separate from the benchmark results below.

[![External view of the F1TENTH car avoiding two obstacles](media/frenet-lattice-dmpc-avoidance.gif)](media/frenet-lattice-dmpc-avoidance.mp4)

[Full run with audio (MP4, 25.3 s)](media/frenet-lattice-dmpc-avoidance.mp4) · The preview combines two 6-second excerpts.

## High-speed real-vehicle results

Four of the five controllers completed a lap on their **latest attempt**. The command cap was **3.0 m/s** and the route reference peaked at **2.73 m/s**. The finish criterion required a completed lap and a stop within **50 cm** of the endpoint.

| Controller | Result | Peak wheel speed (m/s) | Final distance (cm) | Cross-track RMSE (cm) | Compute P95 (ms) |
|---|---|---:|---:|---:|---:|
| Pure Pursuit | Completed | 2.773 | 19.42 | 6.82 | 37.70 |
| LQR | Completed | 2.774 | 24.34 | 6.92 | 38.44 |
| Linear MPC | Stopped early | 2.783 | 264.06 | 6.48 | 41.34 |
| NMPC | Completed | 2.767 | 22.74 | 4.73 | 49.81 |
| MPPI | Completed | 2.727 | 17.40 | 5.11 | 64.64 |

Linear MPC stopped at 40.03 m of 44.73 m when estimated clearance fell below 6.5 cm. Its tracking and timing metrics cover only the portion driven. Both MPPI runs finished, with final distances of 21.60 cm and 17.40 cm.

[Measurement notes](results/high_speed_physical_tracking/REPORT.md) · [All 13 attempts](results/high_speed_physical_tracking/trials.csv)

## Low-speed real-vehicle results

Three batches at **0.6–1.0 m/s**, with one selected run per controller in each batch. The table averages the three per-run measurements.

| Controller | Within 25 cm | Mean final distance (cm) | Mean cross-track RMSE (cm) | Mean compute P95 (ms) |
|---|---:|---:|---:|---:|
| Pure Pursuit | 3/3 | 8.93 | 5.09 | 21.35 |
| LQR | 3/3 | 7.90 | 7.09 | 21.77 |
| Linear MPC | 3/3 | 20.02 | 8.94 | 63.36 |
| NMPC | 3/3 | 9.59 | 4.83 | 38.04 |
| MPPI | 3/3 | 9.76 | 5.46 | 45.84 |

All fifteen selected runs stopped within 25 cm of the finish. The first Linear MPC result was re-evaluated under this common criterion. [Measurement notes](results/low_speed_physical_tracking/REPORT.md) · [Values from all three batches](results/low_speed_physical_tracking/trials.csv)

## Simulation overview

This benchmark studies two questions on the 44.73 m Fitzpatrick circuit. How much tracking accuracy does each controller achieve for its computational cost? How reliably does each local planner guide the car around static obstacles, back onto its route, and to a stop? The experiments use a single Ackermann vehicle in F1TENTH Gym and hold the map, reference route, and finish criteria fixed within each comparison.

All five controllers completed three of three trials at each command cap, **1.0 m/s** and **3.0 m/s**. NMPC had the lowest mean cross-track RMSE at both speeds, **1.48 cm** and **1.96 cm**, respectively. Pure Pursuit had the shortest mean controller compute P95 at both speeds. In the obstacle experiment, the five planning and control configurations completed **112 of 120 trials**. Hybrid A* and the car-like timed elastic band completed all 24 trials assigned to each. [Controller results](results/fitzpatrick_tracking_speed_bands/REPORT.md) · [Planning trial records](results/fitzpatrick_local_design_20261120/campaign/trials.json)

## Experimental design

The simulator advances vehicle dynamics at **100 Hz** and updates control at **20 Hz**. The fixed-route tracking trials use **1.0 m/s** and **3.0 m/s** command caps. The static avoidance trials use a speed reference that peaks at **2.0 m/s**. A successful lap includes a stop at the finish. The obstacle experiment also requires the vehicle to return to the reference route after avoidance.

| Experiment | What varies | What the vehicle observes | Trials |
|---|---|---|---:|
| Fixed-route tracking | Five controllers, three start poses, two speed caps | Simulator vehicle state and a common route and speed reference within each band | 30 |
| Static obstacle avoidance | Five local planning configurations, eight layouts, three seeds | Simulator ego pose, the known background map, and obstacle estimates from noisy LiDAR scans | 120 |

Tracking trials start from rest, either centered or displaced 0.10 m left or right with a corresponding 4° heading offset. In the avoidance trials, obstacle ground truth is used for scene generation and independent clearance scoring. The planner receives the scan-derived estimates. Hybrid A*, Frenet lattice, kinematic RRT*, and the car-like timed elastic band (TEB) provide references to NMPC. The Ackermann dynamic window approach (DWA) selects speed and steering directly. The avoidance results therefore measure each complete planning and control configuration. [Tracking protocol](docs/FITZPATRICK_FIXED_TRACKING.md) · [Planning protocol](docs/FITZPATRICK_LOCAL_PLANNING.md)

## Results

### Fitzpatrick low- and high-speed simulation

We ran three matched starts per controller at **1.0 m/s** and **3.0 m/s** command caps. The low-speed set finished **15/15** trials and the high-speed set finished **15/15**. [Speed comparison report](results/fitzpatrick_tracking_speed_bands/REPORT.md) · [All 30 trials](results/fitzpatrick_tracking_speed_bands/trials.csv)

| Controller | Low finished | High finished | Peak speed low / high (m/s) | Mean cross-track RMSE low / high (cm) | Mean compute P95 low / high (ms) |
|---|---:|---:|---:|---:|---:|
| Pure Pursuit | 3/3 | 3/3 | 1.00 / 3.00 | 2.09 / 2.49 | 0.76 / 0.75 |
| LQR | 3/3 | 3/3 | 1.00 / 3.00 | 2.66 / 2.96 | 0.82 / 0.86 |
| Linear MPC | 3/3 | 3/3 | 1.00 / 3.00 | 2.85 / 3.15 | 2.11 / 2.35 |
| NMPC | 3/3 | 3/3 | 1.00 / 3.00 | 1.48 / 1.96 | 7.13 / 7.02 |
| MPPI | 3/3 | 3/3 | 0.99 / 2.99 | 2.52 / 2.49 | 14.91 / 15.40 |

Peak actual speed uses all scheduled runs. The error and timing columns average completed runs. The command caps and stopped-finish criterion are defined in the [tracking protocol](docs/FITZPATRICK_FIXED_TRACKING.md#matched-low--and-high-speed-trials).

#### Fitzpatrick map

![Fitzpatrick occupancy map used for both simulation speed bands](Code/sim_ws/src/f1tenth_gym_ros/maps/Fitzpatrick_sim.png)

[Map PNG](Code/sim_ws/src/f1tenth_gym_ros/maps/Fitzpatrick_sim.png) · [ROS map YAML](Code/sim_ws/src/f1tenth_gym_ros/maps/Fitzpatrick_sim.yaml)

### Free-progress MPCC

A separate MPCC experiment lets the car choose its progress speed along the same route. All six simulations (three distinct initial poses, each repeated) reached the stopped finish, with zero collisions or boundary violations. Mean elapsed time including the finish dwell was **24.73 s**, mean per-trial lateral RMSE **2.08 cm**, and mean per-trial compute P95 **32.23 ms**. Six of 2,968 calls exceeded the 50 ms control period. This experiment uses a different speed objective from the five fixed-reference trackers and has no hardware timing validation. The first development solver hit its iteration limit on the centered start; the archived run used local route linearization and a smooth actuator response. [Trajectories](results/fitzpatrick_mpcc_20261121/figures/mpcc.png) · [Trial data](results/fitzpatrick_mpcc_20261121/trials.json) · [Development failure](results/fitzpatrick_mpcc_20261121/development/first_center/summary.json)

### Static obstacle avoidance

Each cell gives the number of successful runs out of **three**. A and B are two separate sites for 0.10 m obstacles. The matched layouts use 0.40 m cylinders. Each staggered layout adds a second cylinder 2.50 m downstream on the opposite side of the line. Left and right are relative to travel direction. [Layout map and dimensions](results/fitzpatrick_local_design_20261120/layout.png)

| Configuration | Clear | A | B | A + B | Single left | Single right | Stagger left first | Stagger right first | Total |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| Hybrid A* + NMPC | 3 | 3 | 3 | 3 | 3 | 3 | 3 | 3 | **24/24** |
| Frenet lattice + NMPC | 3 | 2 | 3 | 1 | 3 | 3 | 3 | 3 | **21/24** |
| Kinematic RRT* + NMPC | 3 | 3 | 3 | 3 | 3 | 3 | 2 | 0 | **20/24** |
| Ackermann DWA | 3 | 3 | 3 | 3 | 3 | 3 | 3 | 2 | **23/24** |
| Car-like TEB + NMPC | 3 | 3 | 3 | 3 | 3 | 3 | 3 | 3 | **24/24** |

![Frenet lattice trajectories passing between the two staggered obstacles on the Fitzpatrick straight and returning to the dashed reference line.](results/fitzpatrick_local_design_20261120/campaign/figures/lattice_stagger_left_first_detail.png)

*Frenet lattice on the left-first stagger. Black discs mark the obstacles, the dashed line is the global reference, and the dotted line is the accepted plan for seed 11. The three simulated vehicle trajectories nearly coincide. All three runs passed.* [Per-layout results and figures](results/fitzpatrick_local_design_20261120/campaign/REPORT.md)

The staggered layouts exposed a difference hidden by the single-obstacle results. RRT* completed all six matched single-obstacle trials, then completed two of six when a second obstacle was added. Across all methods, the eight unsuccessful runs comprised **six controller rejections, one planner rejection, and one missed return to the reference route**. No collision or boundary violation was recorded before those trials terminated. [Paired layout results](results/fitzpatrick_local_design_20261120/campaign/paired_layouts.csv) · [All trial outcomes](results/fitzpatrick_local_design_20261120/campaign/trials.json)

## Embedded evaluation and limitations

On a Jetson Xavier NX, all ten methods produced valid outputs at all eight timestamps of a clear-track synthetic replay. In the obstacle replay, Hybrid A*, Frenet lattice, RRT*, and TEB took approximately **185, 73, 179, and 238 ms**, respectively, on their first active replan in the ten-method run. Each exceeded the **50 ms** control period, and the interface rejected its output. DWA returned valid outputs at all eight timestamps. These short replays measure computation and interface behavior on the target processor. [Jetson measurements](results/jetson_interface_20261120/replay_summary.json) · [Vehicle interface and capture procedure](vehicle_interface/README.md)

The campaigns use one mapped circuit, simulator ego pose, and three seeds per obstacle layout. The completion counts characterize these cases. A broader estimate of robustness would require additional tracks, localization errors, and repeated physical trials.

A supplementary closed-loop Gym experiment measures how sensor age and command delays affect all five fixed-reference controllers on Fitzpatrick. It includes synchronous, constant-mean, shuffled and burst-ordered synthetic timing. [Protocol and reproduction commands](docs/FITZPATRICK_TIMING.md) · [Fixed-reference results](results/fitzpatrick_timing_20261122/REPORT.md) · [Free-progress MPCC timing results](results/fitzpatrick_mpcc_timing_20261122/REPORT.md)

## Reproduction

Use Ubuntu 22.04 x86-64 and Python 3.10. Install the system packages listed in the setup guide, then run the following commands from the repository root. The GUI opens an interactive Frenet lattice trial with trajectory replay. [Installation and dependencies](docs/SIM_SETUP.md)

```bash
bash tools/setup_sim.sh
bash Code/sim_ws/run_fitz_tracking.sh --speed-cap 1 --cases center left right --seeds 11 --time-limit 65 --output /tmp/fitz_tracking_low
bash Code/sim_ws/run_fitz_tracking.sh --speed-cap 3 --cases center left right --seeds 11 --time-limit 65 --output /tmp/fitz_tracking_high
bash Code/sim_ws/run_fitz_tracking.sh --methods mpcc        # separate free-progress experiment
bash Code/sim_ws/run_fitz_local.sh --seeds 11 29 47          # 120 planning trials
bash Code/sim_ws/run_fitz_local.sh --gui                    # inspect a maneuver
```

The planning launcher saves successes and failures and returns a nonzero exit status when a scheduled trial fails. Trial traces, scenario definitions, and environment checksums are available for independent replay. [Tracking results and manifests](results/fitzpatrick_tracking_speed_bands/) · [Planning archive](results/fitzpatrick_local_design_20261120/) · [Reproduction files](results/fitzpatrick_local_design_20261120/reproduction/)
