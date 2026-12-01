# Benchmark with wrong initial poses: the session and the predictions ([#145](https://github.com/atinfinity/glim_localization/issues/145))

- **Change**: documentation only. Results in [docs/benchmark.md](../benchmark.md#results-wrong-initial-pose), "Not covered yet" updated. No code, no limit, no setting.
- **Decisions** (fixed before the session, in the [tooling entry](2026-12-02-bench-init-offset.md)): the six cases, the same pose for every method, the recovery outcomes and limits, the predictions and the acceptance. One start, no rerun, no changed rule.
- **Result**: `Session: valid`, exit 0, 72 of 72 runs, no error and no run left out. 54 runs `recovered`, 14 `wrong`, 4 `stopped`. Existing classifier (from 2 s): 49 `pass`, 23 `diverged`.
- **The unwelcome result: glim_localization fails `y_1` in all 6 runs (CPU and GPU), where both NDT rows recover 3 of 3.** The last pose is 2.514, 2.513, 2.511 m (CPU) and 2.510, 2.510, 2.511 m (GPU) off, all of it in y, with the rotation at 0.07 to 0.09 deg; the last bad pose is the last pose, and every pose after 25 s is bad (338, 344, 346; 346, 348, 350). The offline sweep had 2.498 m for `y_1` and 2.51 m for the full length.
  - In `yaw_30` glim_localization with the CPU odometry is 2 recovered and 1 stopped, with the GPU 3 recovered. n = 3: no rate, no CPU and GPU claim.
- **Acceptance** of the tooling entry:
  1. Session valid by "Session validity" with `exact` as the control, all six cases: met (`exact` 12 of 12 `pass`; `Session: valid`).
  2. Every run has the checked initial pose and an outcome, 3 runs per cell: met. 72 of 72 `init_ref.json` are the case's pose (recomputed by hand from the ground truth, below 1e-6); n = 3 in all 24 cells, no run not started for load.
  3. Shifted control ok, no limit changed afterwards: met (`outcome_shift_0.5m` `inaccurate`, `outcome_shift_2m` `diverged`, `recovery_shift_0p5m` `wrong`).
  4. Every result published, also where a prediction fails: this entry.
- **Predictions, 24 cells: 20 held, 2 missed, 2 partly missed.**

| Case | glim_localization | glim_localization (GPU) | NDT with IMU | NDT without IMU |
| --- | --- | --- | --- | --- |
| `exact` | held (recovered 3 of 3, settled 0.1 s) | held (the same) | held (3 of 3, 0.1 to 0.8 s) | held (3 of 3, 0.1 s) |
| `x_0p5` | held (3 of 3, 0.2 s) | held (3 of 3, 0.2 s) | held (3 of 3) | held (3 of 3) |
| `cross_x0p5_yaw10` | held (3 of 3, 0.3 s) | held (3 of 3, 0.3 s) | held (3 of 3; weak) | held (3 of 3; weak) |
| `x_2` | held (3 of 3, 0.6 to 0.9 s) | held (3 of 3, 0.6 to 0.9 s; weak) | held (0 of 3 recovered) | held (0 of 3 recovered) |
| `y_1` | held (3 `wrong`, 2.51 m in y) | held (3 `wrong`, 2.51 m in y; weak) | **missed** (3 of 3 recovered; weak) | **missed** (3 of 3 recovered; weak) |
| `yaw_30` | **partly missed** (2 recovered, at 8.0 and 9.6 s; 1 stopped) | held (3 of 3, 9.4 to 9.6 s; weak) | **partly missed** (predicted not recovered; 1 recovered, 1 `wrong`, 1 stopped) | held (0 of 3 recovered) |

- **Odd points, as facts** (no cause was measured):
  - The two labels can differ. The `yaw_30` runs of both odometries that recover are `diverged` in the existing classifier; they settle at 8.0 to 9.6 s, inside its window from 2 s. NDT run 1 (settled 1.8 s) is `pass`.
  - `yaw_30`, glim_localization run 1: 147 poses, the last at 16.6 s, 17.597 m and 32.20 deg (max 19.15 m); 56 scans not received, 398 received without a pose; the node did not exit. The log line "IMU prediction is not good" is in all six glim_localization runs of `yaw_30` (4 times in that run, once in each other one) and in none of the other 30 runs. Run 2 has one "input backlog: 10 frames queued" warning, no other run has it.
  - `x_2`, NDT: the three runs without IMU and runs 1 and 3 with IMU end at +2.528 to +2.537 m in x (final z -0.03 m). Run 2 with IMU ends at -4.224 m; it published its first pose at 0.8 s, and one pose, at 1.2 s, is inside the limits.
  - `yaw_30`, NDT: most runs `wrong` or `stopped` published few poses (not run 1 without IMU, below). Run 2 with IMU has 119 poses, the last at 59.8 s (7.302 m, 90.08 deg): it is `wrong` and not `stopped` only because of that late pose. Run 3 with IMU has 120, the last at 44.6 s (6.334 m, 16.13 deg). Without IMU: run 1 has 576 poses and a constant offset of -2.49 and -2.50 m in x and y (3.531 m, 0.27 deg); runs 2 and 3 have 13 (last at 4.1 s, 8.961 m) and 21 (last at 9.5 s, 6.302 m). The log line "Measurement gate: fitness_score_over_threshold_rejected" is there 474, 453 (IMU, runs 2 and 3), 574 and 578 times (no IMU, runs 2 and 3), 0 in run 1 with IMU and 20 in run 1 without.
  - In these failed NDT runs "bad after 25 s" counts poses, not scans (71 of 119 and 82 of 120 poses are late), so it is not comparable with the runs that answer every scan.
  - `cross_x0p5_yaw10`, no IMU, run 2: one bad pose (0.732 m at 0.5 s) after a first good one at 0.4 s; settled at 0.6 s.
  - NDT's first pose is at 0.4 to 0.8 s in seven runs instead of 0.1 s, and it is not the given pose (2.48 m off in `x_2` after a start 2 m off in 5 of 6 runs, 1.99 m in the sixth, 25.4 deg in `yaw_30`); glim_localization publishes the initial pose itself at 0.1 s (error 1.000 m in `y_1`, 30.0 deg in `yaw_30`). "Settled at" is therefore not a like-for-like speed comparison.
- **Verification**: Docker, amd64, Intel i7-9800X (`nproc` 16), RTX 2080 Ti (11264 MiB, driver 595.99.02), CUDA 13.1, governor schedutil. Commit `dfd0832413aa2169badd339757d2d7708f4bb573`, `dirty` false; docker/, third_party/ and C++ unchanged since `eeef24a`.
  - Session 2026-12-02: gates at 06:33:14, first run at 06:39:40, end 08:37:06 JST; 7430 s, exit 0, `SIM_BENCH_INIT_OFFSETS=all`, `SIM_BENCH_GPU=1`, one GPU process allowed (a desktop daemon, 158 MiB, seen), load limit 1.0, wait 300 s, no expected container; no foreign container recorded, GPU at 0 % before and after. It was started with `bench.sh` (sha256 `e6d4610c9db10c9aa418770df1dfa82790e658fec75bf676bf1e6fd72c0ee387`), a copy of `scripts/sim_benchmark.sh` with three lines changed: `repo_root` is set to the clone, `run --rm -T` became `run --rm -T --pull never`, and the image build became an `echo`, so **the images were not built** but used as they were (the image list is identical before and after).
  - Images: CPU `sha256:13eeec003456efbfbc761d20c3668ba8c30fa9840a7c956607322d7ea4130a62`, baseline `sha256:2910c151ecd8a098482003042f64c0f9ddb30ac8dda5388c9f84b1cecef8f54c`, CUDA `sha256:d52b25fbe82f0521769bf3ca5beff5bb5dc9325621f3490c025ec23beed1b8e1`. The workspaces were built in step 3 from the clone: 0 failed of 473 tests (CPU), 0 of 492 (CUDA).
  - Inputs: the stored room recording (601 clouds, 60 s), copied; 633 files equal to the source, checked before the session (the session's gate) and after it (the after-check is not in the stored logs). sha256: `bag_0.mcap` `bffb68690443f5f9a31dc3dfbb66a130107077b14da0718c88b469a8e26cd776`, `traj_gt.txt` `af19a442cd4a8f59af3127f6075a8c22c39ef6e42350407386a7fa3bbd687ea9`, `map_export.pcd` `932b68e4d10595aebb6193003db740f0f39c16e250934d3fe6154d90fee1bb90`; list of all `d111e1012720a09549650fba85c94630738bae43b845cf55fae638a20afcb736`.
  - **Before the session: smoke runs, not results**: `exact` only, one run per method, run number 99, no load wait, all exit 0; the session removed them.
  - **Recomputed from the raw run files** (`clouds.csv`, `poses.csv`, `init_ref.json`, `resources.json`, `traj_gt.txt`) with a separate script that does not import `compare_methods.py`: recovery, settled at, final error (m and deg), last bad pose, bad poses after 25 s, outcome, tracked share and pose count of the 72 runs, no mismatch, largest difference to the stored JSON 3e-10. `compare_methods.py --offsets` of main (8a11067) rerun on a copy without the two result files: exit 0, the same Markdown, the JSON the same to 4e-10 (another platform; all labels equal). Not recomputed separately: ATE, RPE, latency, CPU and memory (in the JSON, not published here).
  - Load records: 72, all measured at the first attempt; 1 min load before a run 0.12 to 0.99 (median 0.81), after a run 0.12 to 3.16.
  - Not run: `scripts/ci.sh`; any rerun; any other QoS or setting.
- **Limits**: one room, one trajectory, 3 runs, five offsets; counts, not rates; not a ranking.
- **Open**: fast rotation and the degenerate corridor of [#145](https://github.com/atinfinity/glim_localization/issues/145) (the issue stays open). Not planned: why the failing cells fail, and the yaw search of glim_localization in `yaw_30`.

### Every run

"Recovery" is judged from the first scan, "Outcome" (the existing classifier) from 2 s. "Last bad pose" is `-` when there is none. The scans not received and received without a pose are given by glim_localization only. The load is the 1 min value before and after. For NDT the published pose count can be small while the last pose is late.

| Case | Method | Run | Recovery | Outcome | Settled [s] | First / last pose [s] | Poses | Final error [m / deg] | Last bad pose [s] | Bad after 25 s (of poses) | Tracked share | Not received / no pose | Load before, after |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| `exact` | glim_localization | 1 | recovered | pass | 0.1 | 0.1 / 60.0 | 585 | 0.002 / 0.04 | - | 0 (343) | 0.974 | 16 / 0 | 0.91, 2.02 |
| `exact` | glim_localization | 2 | recovered | pass | 0.1 | 0.1 / 60.0 | 580 | 0.002 / 0.04 | - | 0 (338) | 0.966 | 21 / 0 | 0.86, 0.63 |
| `exact` | glim_localization | 3 | recovered | pass | 0.1 | 0.1 / 60.0 | 594 | 0.002 / 0.04 | - | 0 (346) | 0.990 | 7 / 0 | 0.28, 0.44 |
| `exact` | glim_localization (GPU) | 1 | recovered | pass | 0.1 | 0.1 / 60.0 | 592 | 0.003 / 0.04 | - | 0 (345) | 0.986 | 9 / 0 | 0.99, 0.65 |
| `exact` | glim_localization (GPU) | 2 | recovered | pass | 0.1 | 0.1 / 60.0 | 598 | 0.003 / 0.04 | - | 0 (348) | 0.997 | 3 / 0 | 0.96, 1.38 |
| `exact` | glim_localization (GPU) | 3 | recovered | pass | 0.1 | 0.1 / 60.0 | 599 | 0.002 / 0.04 | - | 0 (349) | 0.998 | 2 / 0 | 0.44, 0.12 |
| `exact` | NDT (IMU, default) | 1 | recovered | pass | 0.1 | 0.1 / 60.0 | 598 | 0.014 / 0.02 | - | 0 (349) | 0.997 | n/a | 0.87, 0.97 |
| `exact` | NDT (IMU, default) | 2 | recovered | pass | 0.8 | 0.8 / 60.0 | 590 | 0.015 / 0.02 | - | 0 (347) | 0.995 | n/a | 0.63, 0.45 |
| `exact` | NDT (IMU, default) | 3 | recovered | pass | 0.1 | 0.1 / 60.0 | 597 | 0.015 / 0.02 | - | 0 (348) | 0.995 | n/a | 0.44, 0.22 |
| `exact` | NDT, no IMU | 1 | recovered | pass | 0.1 | 0.1 / 60.0 | 594 | 0.011 / 0.08 | - | 0 (347) | 0.990 | n/a | 0.97, 1.92 |
| `exact` | NDT, no IMU | 2 | recovered | pass | 0.1 | 0.1 / 60.0 | 594 | 0.012 / 0.05 | - | 0 (344) | 0.990 | n/a | 0.45, 3.06 |
| `exact` | NDT, no IMU | 3 | recovered | pass | 0.1 | 0.1 / 60.0 | 600 | 0.012 / 0.07 | - | 0 (350) | 1.000 | n/a | 0.28, 0.39 |
| `x_0p5` | glim_localization | 1 | recovered | pass | 0.2 | 0.1 / 60.0 | 598 | 0.003 / 0.04 | 0.1 | 0 (349) | 0.997 | 3 / 0 | 0.68, 0.24 |
| `x_0p5` | glim_localization | 2 | recovered | pass | 0.2 | 0.1 / 60.0 | 562 | 0.002 / 0.04 | 0.1 | 0 (325) | 0.936 | 39 / 0 | 0.97, 1.12 |
| `x_0p5` | glim_localization | 3 | recovered | pass | 0.2 | 0.1 / 60.0 | 574 | 0.002 / 0.04 | 0.1 | 0 (336) | 0.957 | 27 / 0 | 0.12, 1.35 |
| `x_0p5` | glim_localization (GPU) | 1 | recovered | pass | 0.2 | 0.1 / 60.0 | 600 | 0.002 / 0.04 | 0.1 | 0 (350) | 1.000 | 1 / 0 | 0.85, 0.24 |
| `x_0p5` | glim_localization (GPU) | 2 | recovered | pass | 0.2 | 0.1 / 60.0 | 599 | 0.002 / 0.04 | 0.1 | 0 (349) | 0.998 | 2 / 0 | 0.93, 1.71 |
| `x_0p5` | glim_localization (GPU) | 3 | recovered | pass | 0.2 | 0.1 / 60.0 | 596 | 0.002 / 0.04 | 0.1 | 0 (348) | 0.993 | 5 / 0 | 0.57, 1.73 |
| `x_0p5` | NDT (IMU, default) | 1 | recovered | pass | 0.1 | 0.1 / 60.0 | 594 | 0.015 / 0.02 | - | 0 (347) | 0.991 | n/a | 0.38, 0.29 |
| `x_0p5` | NDT (IMU, default) | 2 | recovered | pass | 0.1 | 0.1 / 60.0 | 596 | 0.014 / 0.06 | - | 0 (346) | 0.993 | n/a | 0.94, 0.57 |
| `x_0p5` | NDT (IMU, default) | 3 | recovered | pass | 0.1 | 0.1 / 60.0 | 596 | 0.015 / 0.02 | - | 0 (349) | 0.993 | n/a | 0.96, 2.32 |
| `x_0p5` | NDT, no IMU | 1 | recovered | pass | 0.1 | 0.1 / 60.0 | 600 | 0.012 / 0.04 | - | 0 (350) | 1.000 | n/a | 0.43, 1.83 |
| `x_0p5` | NDT, no IMU | 2 | recovered | pass | 0.1 | 0.1 / 60.0 | 594 | 0.013 / 0.06 | - | 0 (346) | 0.991 | n/a | 0.57, 1.55 |
| `x_0p5` | NDT, no IMU | 3 | recovered | pass | 0.1 | 0.1 / 60.0 | 594 | 0.009 / 0.04 | - | 0 (345) | 0.990 | n/a | 0.85, 0.36 |
| `x_2` | glim_localization | 1 | recovered | pass | 0.6 | 0.1 / 60.0 | 596 | 0.002 / 0.04 | 0.5 | 0 (349) | 0.995 | 5 / 0 | 0.24, 0.24 |
| `x_2` | glim_localization | 2 | recovered | pass | 0.9 | 0.1 / 60.0 | 577 | 0.002 / 0.05 | 0.8 | 0 (329) | 0.962 | 24 / 0 | 0.89, 2.06 |
| `x_2` | glim_localization | 3 | recovered | pass | 0.6 | 0.1 / 60.0 | 584 | 0.003 / 0.04 | 0.5 | 0 (344) | 0.976 | 17 / 0 | 0.93, 1.73 |
| `x_2` | glim_localization (GPU) | 1 | recovered | pass | 0.9 | 0.1 / 60.0 | 592 | 0.003 / 0.04 | 0.8 | 0 (345) | 0.988 | 9 / 0 | 0.29, 0.23 |
| `x_2` | glim_localization (GPU) | 2 | recovered | pass | 0.6 | 0.1 / 60.0 | 591 | 0.002 / 0.04 | 0.5 | 0 (343) | 0.985 | 10 / 0 | 0.37, 1.71 |
| `x_2` | glim_localization (GPU) | 3 | recovered | pass | 0.6 | 0.1 / 60.0 | 596 | 0.002 / 0.04 | 0.5 | 0 (348) | 0.993 | 5 / 0 | 0.89, 0.47 |
| `x_2` | NDT (IMU, default) | 1 | wrong | diverged | - | 0.1 / 60.0 | 597 | 2.536 / 0.16 | 60.0 | 349 (349) | 0.000 | n/a | 0.24, 2.62 |
| `x_2` | NDT (IMU, default) | 2 | wrong | diverged | - | 0.8 / 60.0 | 590 | 4.224 / 0.04 | 60.0 | 349 (349) | 0.000 | n/a | 0.93, 1.25 |
| `x_2` | NDT (IMU, default) | 3 | wrong | diverged | - | 0.1 / 60.0 | 599 | 2.537 / 0.13 | 60.0 | 349 (349) | 0.000 | n/a | 0.85, 0.71 |
| `x_2` | NDT, no IMU | 1 | wrong | diverged | - | 0.1 / 60.0 | 600 | 2.534 / 0.12 | 60.0 | 350 (350) | 0.000 | n/a | 0.87, 0.29 |
| `x_2` | NDT, no IMU | 2 | wrong | diverged | - | 0.1 / 60.0 | 594 | 2.528 / 0.09 | 60.0 | 346 (346) | 0.000 | n/a | 0.90, 0.31 |
| `x_2` | NDT, no IMU | 3 | wrong | diverged | - | 0.1 / 60.0 | 598 | 2.534 / 0.12 | 60.0 | 350 (350) | 0.000 | n/a | 0.81, 3.16 |
| `y_1` | glim_localization | 1 | wrong | diverged | - | 0.1 / 60.0 | 579 | 2.514 / 0.09 | 60.0 | 338 (338) | 0.000 | 22 / 0 | 0.23, 0.22 |
| `y_1` | glim_localization | 2 | wrong | diverged | - | 0.1 / 60.0 | 588 | 2.513 / 0.08 | 60.0 | 344 (344) | 0.000 | 13 / 0 | 0.93, 0.42 |
| `y_1` | glim_localization | 3 | wrong | diverged | - | 0.1 / 60.0 | 594 | 2.511 / 0.08 | 60.0 | 346 (346) | 0.000 | 7 / 0 | 0.47, 0.34 |
| `y_1` | glim_localization (GPU) | 1 | wrong | diverged | - | 0.1 / 60.0 | 595 | 2.510 / 0.07 | 60.0 | 346 (346) | 0.000 | 6 / 0 | 0.42, 0.86 |
| `y_1` | glim_localization (GPU) | 2 | wrong | diverged | - | 0.1 / 60.0 | 595 | 2.510 / 0.07 | 60.0 | 348 (348) | 0.000 | 6 / 0 | 0.34, 0.16 |
| `y_1` | glim_localization (GPU) | 3 | wrong | diverged | - | 0.1 / 60.0 | 598 | 2.511 / 0.08 | 60.0 | 350 (350) | 0.000 | 3 / 0 | 0.28, 0.44 |
| `y_1` | NDT (IMU, default) | 1 | recovered | pass | 0.1 | 0.1 / 60.0 | 594 | 0.014 / 0.02 | - | 0 (346) | 0.990 | n/a | 0.22, 2.01 |
| `y_1` | NDT (IMU, default) | 2 | recovered | pass | 0.1 | 0.1 / 60.0 | 594 | 0.015 / 0.02 | - | 0 (347) | 0.993 | n/a | 0.42, 2.28 |
| `y_1` | NDT (IMU, default) | 3 | recovered | pass | 0.1 | 0.1 / 60.0 | 599 | 0.014 / 0.02 | - | 0 (350) | 0.998 | n/a | 0.48, 0.20 |
| `y_1` | NDT, no IMU | 1 | recovered | pass | 0.7 | 0.7 / 60.0 | 592 | 0.014 / 0.03 | - | 0 (348) | 0.997 | n/a | 0.98, 0.42 |
| `y_1` | NDT, no IMU | 2 | recovered | pass | 0.8 | 0.8 / 60.0 | 593 | 0.013 / 0.01 | - | 0 (350) | 1.000 | n/a | 0.98, 0.34 |
| `y_1` | NDT, no IMU | 3 | recovered | pass | 0.1 | 0.1 / 60.0 | 598 | 0.010 / 0.05 | - | 0 (348) | 0.997 | n/a | 0.58, 0.21 |
| `yaw_30` | glim_localization | 1 | stopped | diverged | - | 0.1 / 16.6 | 147 | 17.597 / 32.20 | 16.6 | 0 (0) | 0.000 | 56 / 398 | 0.86, 0.81 |
| `yaw_30` | glim_localization | 2 | recovered | diverged | 9.6 | 0.1 / 60.0 | 589 | 0.002 / 0.04 | 9.5 | 0 (347) | 0.855 | 12 / 0 | 0.16, 0.60 |
| `yaw_30` | glim_localization | 3 | recovered | diverged | 8.0 | 0.1 / 60.0 | 558 | 0.002 / 0.04 | 7.9 | 0 (326) | 0.831 | 43 / 0 | 0.44, 1.56 |
| `yaw_30` | glim_localization (GPU) | 1 | recovered | diverged | 9.6 | 0.1 / 60.0 | 594 | 0.002 / 0.04 | 9.5 | 0 (348) | 0.861 | 7 / 0 | 0.45, 1.43 |
| `yaw_30` | glim_localization (GPU) | 2 | recovered | diverged | 9.6 | 0.1 / 60.0 | 597 | 0.002 / 0.04 | 9.5 | 0 (350) | 0.867 | 4 / 0 | 0.69, 0.42 |
| `yaw_30` | glim_localization (GPU) | 3 | recovered | diverged | 9.4 | 0.1 / 60.0 | 597 | 0.002 / 0.04 | 9.3 | 0 (348) | 0.869 | 4 / 0 | 0.90, 1.60 |
| `yaw_30` | NDT (IMU, default) | 1 | recovered | pass | 1.8 | 0.8 / 60.0 | 588 | 0.013 / 0.01 | 1.7 | 0 (347) | 0.991 | n/a | 0.81, 2.25 |
| `yaw_30` | NDT (IMU, default) | 2 | wrong | diverged | - | 0.1 / 59.8 | 119 | 7.302 / 90.08 | 59.8 | 71 (71) | 0.000 | n/a | 0.60, 1.19 |
| `yaw_30` | NDT (IMU, default) | 3 | stopped | diverged | - | 0.1 / 44.6 | 120 | 6.334 / 16.13 | 44.6 | 82 (82) | 0.000 | n/a | 0.95, 0.91 |
| `yaw_30` | NDT, no IMU | 1 | wrong | diverged | - | 0.1 / 60.0 | 576 | 3.531 / 0.27 | 60.0 | 348 (348) | 0.000 | n/a | 0.98, 0.40 |
| `yaw_30` | NDT, no IMU | 2 | stopped | diverged | - | 0.8 / 4.1 | 13 | 8.961 / 39.46 | 4.1 | 0 (0) | 0.000 | n/a | 0.85, 0.48 |
| `yaw_30` | NDT, no IMU | 3 | stopped | diverged | - | 0.1 / 9.5 | 21 | 6.302 / 7.91 | 9.5 | 0 (0) | 0.000 | n/a | 0.91, 2.49 |
| `cross_x0p5_yaw10` | glim_localization | 1 | recovered | pass | 0.3 | 0.1 / 60.0 | 595 | 0.002 / 0.04 | 0.2 | 0 (349) | 0.991 | 6 / 0 | 0.87, 2.13 |
| `cross_x0p5_yaw10` | glim_localization | 2 | recovered | pass | 0.3 | 0.1 / 60.0 | 587 | 0.002 / 0.04 | 0.2 | 0 (345) | 0.981 | 14 / 0 | 0.47, 0.31 |
| `cross_x0p5_yaw10` | glim_localization | 3 | recovered | pass | 0.3 | 0.1 / 60.0 | 577 | 0.002 / 0.05 | 0.2 | 0 (335) | 0.962 | 24 / 0 | 0.97, 2.09 |
| `cross_x0p5_yaw10` | glim_localization (GPU) | 1 | recovered | pass | 0.3 | 0.1 / 60.0 | 597 | 0.002 / 0.04 | 0.2 | 0 (348) | 0.995 | 4 / 0 | 0.57, 1.98 |
| `cross_x0p5_yaw10` | glim_localization (GPU) | 2 | recovered | pass | 0.3 | 0.1 / 60.0 | 597 | 0.002 / 0.04 | 0.2 | 0 (347) | 0.995 | 4 / 0 | 0.38, 0.28 |
| `cross_x0p5_yaw10` | glim_localization (GPU) | 3 | recovered | pass | 0.3 | 0.1 / 60.0 | 597 | 0.002 / 0.04 | 0.2 | 0 (347) | 0.995 | 4 / 0 | 0.96, 1.75 |
| `cross_x0p5_yaw10` | NDT (IMU, default) | 1 | recovered | pass | 0.1 | 0.1 / 60.0 | 598 | 0.013 / 0.01 | - | 0 (349) | 0.998 | n/a | 0.98, 2.36 |
| `cross_x0p5_yaw10` | NDT (IMU, default) | 2 | recovered | pass | 0.1 | 0.1 / 60.0 | 596 | 0.013 / 0.02 | - | 0 (347) | 0.993 | n/a | 0.77, 2.16 |
| `cross_x0p5_yaw10` | NDT (IMU, default) | 3 | recovered | pass | 0.1 | 0.1 / 60.0 | 598 | 0.015 / 0.01 | - | 0 (348) | 0.997 | n/a | 0.90, 0.47 |
| `cross_x0p5_yaw10` | NDT, no IMU | 1 | recovered | pass | 0.1 | 0.1 / 60.0 | 600 | 0.013 / 0.05 | - | 0 (350) | 1.000 | n/a | 0.86, 0.57 |
| `cross_x0p5_yaw10` | NDT, no IMU | 2 | recovered | pass | 0.6 | 0.4 / 60.0 | 588 | 0.012 / 0.02 | 0.5 | 0 (345) | 0.985 | n/a | 0.90, 0.38 |
| `cross_x0p5_yaw10` | NDT, no IMU | 3 | recovered | pass | 0.1 | 0.1 / 60.0 | 589 | 0.015 / 0.03 | - | 0 (345) | 0.981 | n/a | 0.68, 1.37 |
