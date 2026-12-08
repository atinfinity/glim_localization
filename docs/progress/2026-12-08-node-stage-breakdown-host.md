# Where the latency of a scan goes: the benchmark host, CPU and GPU ([#272](https://github.com/atinfinity/glim_localization/issues/272))

- **What**: the benchmark latency of one scan split into stages, on the benchmark host, for `glim` (CPU) and `glim_gpu`. The latency is the time the recorder receives the pose minus the time it receives the cloud. The method is the same as in the arm64 entry ([entry](2026-12-07-node-stage-breakdown-cpu-arm64.md)), which ranked nothing.
  - The stage trace is described in [this entry](2026-12-07-stage-trace.md), `scripts/stage_breakdown.py` in [this entry](2026-12-07-stage-breakdown.md), and the alternating session in [this entry](2026-12-08-bench-stage-trace-alternate.md).
  - The rule was [posted before any run](https://github.com/atinfinity/glim_localization/issues/272#issuecomment-7474070114). The [clarification on the 2 s window](https://github.com/atinfinity/glim_localization/issues/272#issuecomment-7475560426) was posted before any run too.
- **Session**:
  - **Host**: i7-9800X (16 threads), RTX 2080 Ti, driver 595.99.02, CUDA 13.1.
  - **Code and command**: `4ae44d4` with a clean tree. Run as `SIM_BENCH_METHODS=glim SIM_BENCH_GPU=1 SIM_BENCH_STAGE_TRACE=alternate scripts/sim_benchmark.sh host272 6`.
  - **Data**: the Gazebo room bag at 1x, with the shipped config and threads.
  - **Run order**: 6 runs per method, with the trace off on odd runs and on on even runs. The methods take turns run by run (`glim` run 1, `glim_gpu` run 1, `glim` run 2, ...).
  - **Load and other containers**: the 1-minute load was below the limit of 1.0 before every run (0.16 to 0.91). No other container was running; the session's container check passed before every run.
  - **Result checks**:
    - All 12 runs are `pass` in `compare_methods.py`.
    - The recorder got all 601 clouds in every run. The node did not receive some of them ("Not received" in the benchmark table, lost before its callback, [#129](https://github.com/atinfinity/glim_localization/issues/129)): 8 to 22 per run on `glim` (median 16) and 3 to 7 on `glim_gpu` (median 4). The coverage below is over the scans with a pose.
    - Every `glim_gpu` run has GPU evidence: a peak GPU memory of 225 to 257 MiB.
  - **Duration**: the session took 1831 s.
- **Verdict of `stage_breakdown.py`: accounted for, both methods.**

  | Check | `glim` | `glim_gpu` |
  |---|---|---|
  | Coverage (counted scans, share of the scans with a pose in the window) | 572, 563, 574 (100.0 %) | 577, 579, 575 (100.0 %) |
  | Closure | yes | yes |
  | The trace does not disturb (median latency with / without, tolerance) | 37.52 / 37.39 ms (1.12 ms) | 22.39 / 22.40 ms (1.00 ms) |
  | Resolved (S1 + S4b + S7, limit 25 %) | -0.6, -0.6, -0.6 % | -5.9, -5.0, -5.5 % |

  No run or session is void.
- **Per run**: benchmark `latency_median_ms` (all answered scans; not used in any check) and the 1-minute load before → after.

  | Run | Trace | `glim` | Load | `glim_gpu` | Load |
  |---|---|---|---|---|---|
  | 1 | off | 37.51 | 0.84 → 1.87 | 22.33 | 0.84 → 2.52 |
  | 2 | on | 37.77 | 0.85 → 2.17 | 22.32 | 0.91 → 0.42 |
  | 3 | off | 37.28 | 0.42 → 0.48 | 22.48 | 0.48 → 0.69 |
  | 4 | on | 37.52 | 0.69 → 2.01 | 22.47 | 0.87 → 0.38 |
  | 5 | off | 37.37 | 0.43 → 0.44 | 22.37 | 0.56 → 0.16 |
  | 6 | on | 37.41 | 0.16 → 0.69 | 22.28 | 0.69 → 0.81 |

- **Cell**: the 3 traced runs, each value the median of the per-run means and shares, with min..max. The mean latency of the runs is 37.55, 37.37 and 37.43 ms (`glim`) and 22.70, 22.82 and 22.61 ms (`glim_gpu`).

  | Stage | `glim` mean [ms] | Share | `glim_gpu` mean [ms] | Share |
  |---|---|---|---|---|
  | S1 delivery in (signed) | -4.41 (-4.41..-4.40) | -11.8 % (-11.8..-11.7) | -4.43 (-4.56..-4.35) | -19.6 % (-20.1..-19.1) |
  | S2 convert | 0.41 (0.40..0.41) | 1.1 % | 0.41 (0.40..0.43) | 1.8 % (1.8..1.9) |
  | S3 preprocess | 12.65 (12.45..12.67) | 33.7 % (33.3..33.8) | 12.74 (12.72..12.76) | 56.0 % (55.9..56.3) |
  | S4 queue wait | 3.53 (3.53..3.54) | 9.4 % (9.4..9.5) | 2.55 (2.53..2.56) | 11.2 % |
  | – S4a wait for IMU data | 0.00 | 0.0 % | 0.00 | 0.0 % |
  | – S4b pickup by the odometry thread | 3.53 (3.53..3.54) | 9.4 % (9.4..9.5) | 2.55 (2.53..2.56) | 11.2 % |
  | S5 odometry (`processing_time`) | 24.63 (24.54..24.68) | 65.6 % (65.6..66.0) | 10.71 (10.63..10.81) | 47.0 % (46.9..47.6) |
  | S6 publish up to the pose | 0.07 | 0.2 % | 0.08 | 0.3 % |
  | S7 delivery out | 0.64 (0.64..0.65) | 1.7 % | 0.66 (0.66..0.67) | 2.9 % |
  | After the pose (not in the latency) | 0.05 | | 0.06 | |

- **Ranking** (the rule: by the share of the stage, per backend). A stage gets no candidate if it is both below 10 % and below 2 ms.

  | Rank | `glim` | `glim_gpu` |
  |---|---|---|
  | 1 | S5 odometry, 24.6 ms (65.6 %) | S3 preprocess, 12.7 ms (56.0 %) |
  | 2 | S3 preprocess, 12.7 ms (33.7 %) | S5 odometry, 10.7 ms (47.0 %) |
  | 3 | S4b pickup, 3.5 ms (9.4 %, ranked for being above 2 ms) | S4b pickup, 2.6 ms (11.2 %) |

  S1 (negative), S2, S4a (0), S6 and S7 get no candidate. The candidates, one per stage:
  - **S3 preprocess.** It takes the same 12.7 ms on both backends, because preprocessing runs on the CPU in both. It is the largest stage of the GPU latency.
  - **S5 odometry.** It is already the subject of [#273](https://github.com/atinfinity/glim_localization/issues/273), which measures thread counts of the odometry, so it gets no new issue.
  - **S4b pickup.** All of S4 is pickup, because S4a is 0. Its cause is open: S4b is one of the stages the trace only bounds.
    - The 10 ms re-check of the rule's note does not apply here. In every traced scan of both methods, the IMU sample past the scan end reached the wrapper before the cloud reached the node (t5 < t1).
    - For reference, GLIM's `AsyncOdometryEstimation` at the pinned commit sleeps 1 ms when its queues are empty. That would bound the pickup at about 1 ms, and S4b is 3.5 ms on the CPU and 2.6 ms on the GPU, so the sleep alone does not explain it. This entry does not test it further.
- **The "18 ms" recomputed from the trace** (the rule's note): the latency minus S5, the median of the traced runs.
  - On the GPU it is 12.0 ms (11.9 to 12.1): S3 12.7 + S4b 2.6 + S7 0.7 + S2 0.4 + S6 0.1, minus 4.4 for S1.
  - On the CPU it is 12.9 ms (12.7 to 12.9).
  - The issue's 18 ms took S5 from the synthetic replay (3.2 ms on the GPU). On this bag S5 is 10.7 ms, so about 7.5 ms of the 18 ms is odometry, not the node path.
- **The guesses stated before the data**:
  - "S4a is a few ms": refuted. It is 0 in every scan of both methods. The IMU sample past the scan end always arrived before preprocessing ended.
  - "S2 + S3 exceed the 2 ms of the synthetic data": confirmed. They take about 13 ms.
  - "S1 + S7 are the same for both backends": confirmed. S1 is -4.41 and -4.43 ms; S7 is 0.64 and 0.66 ms.
  - "S5 on this bag may differ from the 3.2 / 14.4 ms of the synthetic replay": it does. S5 is 10.7 ms on the GPU and 24.6 ms on the CPU on this bag.
  - The issue's figures (23.6 / 40.3 ms, from `docs/benchmark.md`) were recorded on another day. This session's medians are 22.3 / 37.5 ms.
- **Observations**:
  - S1 is negative (about -4.4 ms). The node's callback runs before the recorder's callback for the same cloud. Both clocks are the monotonic clock of one host.
  - On the arm64 Mac, S3 was 7.2 ms (39 %).
- **Deviations**:
  - The session used its own compose project (`glim272h`) and image tags (`i272h-*`), to stay apart from other worktrees on the host. The node was built from `4ae44d4` at the start of the session (`build.log`, `build_cuda.log`).
  - The bag was recorded fresh by the session, as `sim_benchmark.sh` always does. So the absolute numbers are not those of `docs/benchmark.md`.
- **Next**: S3 preprocess in [#324](https://github.com/atinfinity/glim_localization/issues/324), the S4b pickup in [#325](https://github.com/atinfinity/glim_localization/issues/325), odometry (S5) in [#273](https://github.com/atinfinity/glim_localization/issues/273).
