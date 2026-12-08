# The pose before the status evaluation, measured: the benchmark host, CPU and GPU ([#325](https://github.com/atinfinity/glim_localization/issues/325))

- **What**: the before/after measurement of [#343](https://github.com/atinfinity/glim_localization/pull/343) ([entry](2026-12-08-early-frame-state.md)).
  - The change publishes the pose on the new frame-state callback, which comes after the inlier ratio. The residual, the conditioning and the covariance are evaluated after the pose.
  - [The result before it](2026-12-08-status-tail-result.md) found 2.87 ms (CPU) and 2.00 ms (GPU) of status evaluation in every scan's latency.
  - The rule was [posted before any run](https://github.com/atinfinity/glim_localization/issues/325#issuecomment-7513006665).
- **Sessions**: two sessions, back to back on the same day, on the benchmark host (i7-9800X, RTX 2080 Ti, driver 595.99.02, CUDA 13.1).
  - **Candidate**: `host325c` at `449d27e`, the head of #343, with a clean tree.
  - **Base**: `host325b` at `431ed1c`, the merge base, with a clean tree. It ran after the candidate.
  - **Command**: `SIM_BENCH_METHODS=glim SIM_BENCH_GPU=1 SIM_BENCH_STAGE_TRACE=alternate scripts/sim_benchmark.sh <session> 6`, with each session's own compose project and image tags.
  - **Data**: the recording of the `host325` session, copied, so the bag and map are the same: the Gazebo room bag at 1x, with the shipped config and threads.
- **Void checks: none void.**
  - The 1-minute load before every run was below 1.0: from 0.28 to 0.98 in the candidate session and from 0.14 to 0.97 in the base session.
  - No other container was running.
  - All 24 runs are `pass`.
  - Every `glim_gpu` run has GPU evidence, a peak of 225 MiB above idle.
  - `stage_breakdown.py` accounts for both methods in both sessions, and prints no void reason. The candidate was analysed with the candidate's script and the base with the base's.

- **The latency of `~/pose`**: `latency_median_ms` of the runs without the trace (runs 1, 3 and 5).

  | | `glim` base | `glim` candidate | `glim_gpu` base | `glim_gpu` candidate |
  |---|---|---|---|---|
  | Runs 1, 3, 5 [ms] | 37.36, 37.60, 37.45 | 35.74, 35.98, 35.62 | 22.32, 22.48, 22.51 | 21.73, 21.80, 21.58 |
  | Median [ms] | 37.45 | 35.74 | 22.48 | 21.73 |
  | **Drop** [ms] | | **1.71** | | **0.76** |
  | p95, median of the runs [ms] | 40.46 | 38.84 | 25.31 | 24.31 |

  Every untraced candidate run is below every untraced base run, in both methods. The p95 ratio is 0.96 in both.

- **Verdict of the rule**:
  - **`glim` (CPU): "the pose latency drops".** The drop of 1.71 ms is at least the 1.4 ms of the rule. Every candidate run is lower than every base run, and the p95 ratio is 0.96, within the limit of 1.05.
  - **`glim_gpu`: in between, so no gain is claimed.** The drop of 0.76 ms is below the 0.8 ms of the rule and above the 0.5 ms line for "no gain". The entry reports the figures only, although every candidate run is lower and the p95 ratio is 0.96.
  - **Accuracy: unchanged.** These are the medians of the 6 runs per method.

    | | ATE trans, base [mm] | ATE trans, candidate [mm] | RPE trans, base [mm/m] | RPE trans, candidate [mm/m] |
    |---|---|---|---|---|
    | `glim` | 3.46 | 3.47 | 1.93 | 1.96 |
    | `glim_gpu` | 3.47 | 3.46 | 1.90 | 1.89 |

    The ATE rotation is 0.038 deg in all four. These are far within the 5 % / 2 mm of the rule.
- **Where the time went** (candidate, the cell of the 3 traced runs; the median of the per-run means):

  | Stage [ms] | `glim` | `glim_gpu` |
  |---|---|---|
  | S5a, the estimate (`host325`: 24.78, 10.74) | 24.62 | 10.73 |
  | S5b, before the pose: the inlier ratio | 1.14 | 1.43 |
  | The evaluation after the pose | 1.95 | 0.70 |
  | S4b | 0.55 | 0.55 |

  - The inlier ratio, which the state needs, is the larger part of the evaluation on the GPU. It runs on the CPU in both backends (`map_inlier_ratio`). The residual, which the GPU computes, is the smaller part; the conditioning is off in the shipped CPU config and not computed on the GPU. That is why the GPU gains less.
  - The drop is close to the evaluation moved behind the pose: 1.71 against 1.95 ms on the CPU, and 0.76 against 0.70 ms on the GPU.
- **The predictions stated before the data**:

  | | Prediction `glim` | Measured | Held | Prediction `glim_gpu` | Measured | Held |
  |---|---|---|---|---|---|---|
  | Drop of the median latency | 1.8 to 2.6 ms | 1.71 | no | 0.9 to 1.7 ms | 0.76 | no |
  | Pre-pose S5b | 0.3 to 1.1 ms | 1.14 | no | 0.3 to 1.1 ms | 1.43 | no |
  | S5a against `host325` | within 0.3 ms | 0.16 lower | yes | within 0.3 ms | 0.01 lower | yes |
  | S4b | 0.3 to 0.9 ms | 0.55 | yes | 0.3 to 0.9 ms | 0.55 | yes |

  The predictions took the inlier ratio for a small part of the evaluation. It was not: 1.1 ms on the CPU and 1.4 ms on the GPU on this bag.
- **Not claimed**:
  - The time the odometry thread spends on a frame does not change, so the throughput does not change either.
  - `~/status` now comes after `~/pose`. The evaluation after the pose (1.95 and 0.70 ms) lies between them.
- **Deviations**: none from the rule. As in `host325`, the recording was copied rather than recorded again.
- **Open**: the inlier ratio is now the evaluation left before the pose (1.1 to 1.4 ms). Making it cheaper would change neither the state nor its threshold only if its value stays identical. That needs its own issue and rule.
