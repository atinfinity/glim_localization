# S4b is the status evaluation, not a wait: the benchmark host, CPU and GPU ([#325](https://github.com/atinfinity/glim_localization/issues/325))

- **What**: the cause of S4b, the "pickup by the odometry thread" of the [host breakdown](2026-12-08-node-stage-breakdown-host.md) of [#272](https://github.com/atinfinity/glim_localization/issues/272). S4b was 3.53 ms on `glim` (CPU) and 2.55 ms on `glim_gpu`.
  - The probe is `finish_time` of [#340](https://github.com/atinfinity/glim_localization/pull/340) ([entry](2026-12-08-status-finish-time.md)). It moves the start of a frame from `t8 - processing_time` to `t8 - finish_time`. It also splits S5 into S5a, the estimate (`processing_time`), and S5b, the status evaluation that runs after it, before the status reaches the publisher.
  - The rule was [posted before any run](https://github.com/atinfinity/glim_localization/issues/325#issuecomment-7511221809).
- **Session**:
  - **Host**: i7-9800X (16 threads), RTX 2080 Ti, driver 595.99.02, CUDA 13.1.
  - **Code and command**: `5edaea3`, the merge commit of #340, with a clean tree. Run as `SIM_BENCH_METHODS=glim SIM_BENCH_GPU=1 SIM_BENCH_STAGE_TRACE=alternate scripts/sim_benchmark.sh host325 6`.
  - **Data**: the Gazebo room bag at 1x, with the shipped config and threads.
  - **Run order**: 6 runs per method, with the trace off on odd runs and on on even runs. The methods take turns run by run.
  - **Load and other containers**: the 1-minute load was below the limit of 1.0 before every run (0.22 to 0.97). No other container was running; the session's container check passed before every run.
  - **Result checks**:
    - All 12 runs are `pass` in `compare_methods.py`.
    - Every `glim_gpu` run has GPU evidence: a peak GPU memory of 241 MiB, 225 MiB above the idle 16 MiB.
    - Every traced run has `finish_time_s`, so the session mixes no kinds of trace.
  - **Duration**: the session took 1873 s.
- **Verdict of `stage_breakdown.py`: accounted for, both methods.** No run or session is void.

  | Check | `glim` | `glim_gpu` |
  |---|---|---|
  | Coverage (counted scans, share of the scans with a pose in the window) | 570, 567, 580 (100.0 %) | 576, 581, 573 (100.0 %) |
  | Closure | yes | yes |
  | The trace does not disturb (median latency with / without, tolerance) | 37.48 / 37.51 ms (1.13 ms) | 22.50 / 22.54 ms (1.00 ms) |
  | Resolved (S1 + S4b + S7, limit 25 %) | yes | yes |

- **Per run**: benchmark `latency_median_ms` (all answered scans; not used in any check).

  | Run | Trace | `glim` | `glim_gpu` |
  |---|---|---|---|
  | 1 | off | 37.55 | 22.60 |
  | 2 | on | 37.36 | 22.43 |
  | 3 | off | 37.23 | 22.47 |
  | 4 | on | 37.46 | 22.35 |
  | 5 | off | 37.48 | 22.21 |
  | 6 | on | 37.46 | 22.42 |

- **Cell**: the 3 traced runs. Each value is the median of the per-run means, with min..max. Beside it is the cell of #272, which had no `finish_time`.

  | Stage | `glim` [ms] | #272 | `glim_gpu` [ms] | #272 |
  |---|---|---|---|---|
  | S1 delivery in (signed) | -4.43 (-4.44..-4.41) | -4.41 | -4.49 (-4.50..-4.45) | -4.43 |
  | S2 convert | 0.42 (0.40..0.42) | 0.41 | 0.41 (0.40..0.41) | 0.41 |
  | S3 preprocess | 12.59 (12.48..12.70) | 12.65 | 12.73 (12.73..12.93) | 12.74 |
  | S4b pickup by the odometry thread | **0.54** (0.53..0.56) | 3.53 | **0.55** (0.53..0.56) | 2.55 |
  | S5 odometry | 27.66 (27.55..27.86) | 24.63 | 12.75 (12.73..12.79) | 10.71 |
  | – S5a estimate (`processing_time`) | 24.78 (24.67..24.99) | | 10.74 (10.73..10.80) | |
  | – S5b status evaluation | **2.87** (2.77..2.99) | | **2.00** (2.00..2.00) | |
  | S6 publish up to the pose | 0.06 | 0.07 | 0.08 | 0.08 |
  | S7 delivery out | 0.64 (0.63..0.64) | 0.64 | 0.67 (0.63..0.67) | 0.66 |

  S4a is 0.00 in both methods, as in #272. The p95 of S4b is 1.01 to 1.03 ms in every traced run of both methods.

- **Verdict of the rule**:
  - **Cause named: the status evaluation.** S5b is 84 % of S4b + S5b on `glim` (2.87 of 3.41 ms) and 78 % on `glim_gpu` (2.00 of 2.55 ms). The rule asks for at least 70 % on both backends. The status evaluation is the map quality step of `update_status`: the covariance is off in the shipped CPU config, and the GPU module does not support it.
  - **The pickup is the 1 ms sleep.** The real S4b is 0.54 ms (CPU) and 0.55 ms (GPU), at most the 1.0 ms of the rule. This matches GLIM's `AsyncOdometryEstimation`, which sleeps 1 ms when its queues are empty, so a frame waits about 0.5 ms on average and at most about 1 ms (the p95 is 1.01 to 1.03 ms).
  - S4b + S5b is 3.41 ms (CPU) and 2.55 ms (GPU), against 3.53 and 2.55 ms in #272: within 0.12 ms, so the time is the same and only its label moved.
- **The predictions stated before the data**: all four predictions held on both backends (eight ranges).

  | | Prediction `glim` | Measured | Prediction `glim_gpu` | Measured |
  |---|---|---|---|---|
  | S5b | 2.6 to 3.3 ms | 2.87 | 1.7 to 2.3 ms | 2.00 |
  | S4b mean | 0.3 to 0.9 ms | 0.54 | 0.3 to 0.9 ms | 0.55 |
  | S4b p95 | at most 1.5 ms | 1.01 to 1.03 | at most 1.5 ms | 1.01 to 1.03 |
  | S4b + S5b | 3.2 to 3.9 ms | 3.41 | 2.2 to 2.9 ms | 2.55 |

- **Consequences**:
  - **For the latency**: the pose is published after the status (t9 > t8), so S5b is in the latency of every scan: 7.6 % on the CPU and 8.8 % on the GPU. Publishing the pose before the map quality is evaluated would take it out. That is a change of behaviour, so it gets its own PR and its own rule, measured on this bench.
  - **For the pickup**: at 0.5 ms (1.4 % and 2.4 %) it is below the "no candidate" line of #272 (below 10 % and below 2 ms). No wrapper or patch of GLIM's queue is proposed.
  - **For [#273](https://github.com/atinfinity/glim_localization/issues/273) and the #272 figures**: S5 (`processing_time`) of #272 left out S5b. The odometry stage on this bag is 27.7 ms (CPU) and 12.8 ms (GPU), of which the estimate is 24.8 and 10.7 ms.
- **Deviations**:
  - The session used its own compose project (`glim325`) and image tags (`i325-*`), as #272 did. The node was built from `5edaea3` at the start of the session (`build.log`, `build_cuda.log`).
  - The recording, which is the bag and the map, was copied from the #272 session instead of being recorded again. So both sessions use the same clouds. The rule's "as in #272" did not say which.
  - Since [#339](https://github.com/atinfinity/glim_localization/pull/339), the shipped config builds the 3 m `~/map` and has a `~/local_map` publisher; the benchmark subscribes to neither. The stages outside S4b and S5 are within 0.1 ms of #272.
