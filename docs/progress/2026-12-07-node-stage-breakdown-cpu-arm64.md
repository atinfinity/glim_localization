# Where the latency of a scan goes: CPU, arm64 ([#272](https://github.com/atinfinity/glim_localization/issues/272))

> [!WARNING]
> **arm64, Docker, shared Mac; not the benchmark host.** The rule ranks candidates on the benchmark host only, so this entry ranks nothing. The host CPU and GPU sessions follow in their own entry.

- **What**: the benchmark latency of one scan (the recorder receives the pose, minus the recorder receives the cloud) split into stages. The stages come from the opt-in stage trace ([entry](2026-12-07-stage-trace.md)) and `scripts/stage_breakdown.py` ([entry](2026-12-07-stage-breakdown.md)). The rule was [posted before any run](https://github.com/atinfinity/glim_localization/issues/272#issuecomment-7474070114), with [one clarification](https://github.com/atinfinity/glim_localization/issues/272#issuecomment-7475560426), also before any run: the 2 s window governs which scans are counted.
- **Session**: the Gazebo room bag, at 1x, with the shipped config and threads, method `glim`. 6 runs, trace off and on in turn (off first), at `af63e8f`, all with one dev image.
  - The 1-minute load was 1.39 to 2.12 before and after every run, against the Mac limit of 4.0. No other container was running.
  - All 6 runs are `pass` in `compare_methods.py`. The recorder got all 601 clouds in every run. The node did not receive 9 to 32 of them per run ("Not received" in the benchmark table, median 17; lost before its callback, [#129](https://github.com/atinfinity/glim_localization/issues/129)). The coverage below is over the scans with a pose.
  - This is the repeat the rule allows. The first session (`ff6191c`) was void: the harness killed the node before it could write the trace. The cause, the fix and that session's numbers are in [this entry](2026-12-07-bench-stop-node.md).
- **Verdict of `stage_breakdown.py`: accounted for.**
  - Coverage: 565, 569 and 573 counted scans, 100.0 % of the scans with a pose in the window.
  - Closure: yes.
  - The trace does not disturb: the median latency in the window is 18.26 ms with the trace and 18.38 ms without, against a tolerance of 1.00 ms.
  - Resolved: S1 + S4b + S7 = 4.8, 4.6 and 4.8 % of the mean latency, against the limit of 25 %.
  - Not void.
- **Per run**: benchmark `latency_median_ms` (all answered scans; not used in any check).

  | Run | Trace | `latency_median_ms` | Load before → after |
  |---|---|---|---|
  | 1 | off | 18.38 | 2.02 → 2.12 |
  | 2 | on | 18.31 | 2.12 → 1.97 |
  | 3 | off | 18.44 | 1.97 → 1.76 |
  | 4 | on | 18.27 | 1.76 → 1.87 |
  | 5 | off | 18.30 | 1.87 → 1.39 |
  | 6 | on | 18.26 | 1.39 → 1.68 |

- **Cell** (the 3 traced runs: the median of the per-run means and shares, with min..max). The mean latency of the runs is 18.43, 18.39 and 18.36 ms.

  | Stage | Mean [ms] | Share |
  |---|---|---|
  | S1 delivery in (signed) | -1.38 (-1.40..-1.36) | -7.5 % (-7.6..-7.4) |
  | S2 convert | 0.14 (0.14..0.15) | 0.8 % (0.7..0.8) |
  | S3 preprocess | 7.20 (7.20..7.22) | 39.2 % (39.1..39.3) |
  | S4 queue wait | 2.04 (2.04..2.06) | 11.1 % (11.1..11.2) |
  | – S4a wait for IMU data | 0.00 (0.00..0.00) | 0.0 % |
  | – S4b pickup by the odometry thread | 2.04 (2.04..2.06) | 11.1 % (11.1..11.2) |
  | S5 odometry (`processing_time`) | 10.15 (10.10..10.16) | 55.1 % (55.0..55.2) |
  | S6 publish up to the pose | 0.03 | 0.2 % |
  | S7 delivery out | 0.21 (0.20..0.21) | 1.1 % (1.1..1.2) |
  | After the pose (not in the latency) | 0.02 | |

- **Observations** (not a ranking):
  - Odometry and preprocessing make up about 94 % of the latency on this host.
  - S4a is 0 in every scan, and no scan lacks t5: the IMU sample past the scan end always arrived before preprocessing ended. The whole queue wait (about 2 ms) is the pickup by the odometry thread. For reference, GLIM's `AsyncOdometryEstimation` at the pinned commit sleeps 1 ms when it has no IMU data and no frame waiting. This entry does not test whether that sleep explains S4b.
  - S1 is negative (about -1.4 ms): the node's callback runs before the recorder's. Both are on the same monotonic clock in one container.
  - The issue's gap compared the node on the Gazebo bag with odometry on the synthetic replay. This session measures the node on the bag only, and the trace accounts for all of its latency on this host. It does not test the issue's gap, which is for the benchmark host.
- **Deviations**:
  - `docker compose` could not create a network on the shared host, so the services ran as plain `docker run` with the same environment (`ROS_DOMAIN_ID=42`, discovery on localhost).
  - `sim_benchmark.sh` would build images, so `bench_run.sh` was called directly. There is therefore no `host.json`.
  - The dev image differs from the current image inputs by one test-only dependency layer.
