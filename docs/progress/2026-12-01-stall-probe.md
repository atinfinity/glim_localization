# Which setting the periodic stalls of the CPU odometry follow ([#80](https://github.com/atinfinity/glim_localization/issues/80))

## Change

- `sim/scripts/stall_probe.py`: replays a copy of the stored yard recording, one arm per replay and one config key per arm, and reads where the stalls are. `scripts/tests/test_stall_probe.py` (13 tests, no replay). One paragraph and two lines in `docs/benchmark.md`.
- Unchanged: every default and shipped config, the core, and the other sim scripts (it uses `map_sensitivity` and `scenarios` as they are).

## Decisions

- **Stall, fixed before the runs:** a frame with `t_odometry_ms` above 10 times the median of the run's estimated frames. Accuracy by the yard's rule (tracking ratio at least 0.9, below 0.05 m and 1 deg from 3 s on). An arm that misses it says nothing about the stalls. The base runs twice, and if the stall rows of the two runs differ, no arm is read. An arm is never run a second time.
- **Arms** (base: `smoother_lag` 5.0, `lru_thresh` 100, `isam2_relinearize_skip` 1): `lru_thresh` 50 and 1000, `smoother_lag` 3.0 and 8.0, `isam2_relinearize_skip` 10.
- **Keys checked in the code before running.** `smoother_lag` and `isam2_relinearize_skip` are read by GLIM (`odometry_estimation_imu.cpp`) and used for the smoother, also in our reset path. `lru_thresh` is parsed by `OdometryEstimationLocalizationCPU`, but only `init_local_model` uses it, and that returns at once unless `use_keyframes` is true. The shipped default and the recording have it false, so **the two `lru_thresh` arms are void** for the shipped configuration (the probe marks them so, and requires their stall rows to equal the base).
- **The expectation that the stalls follow `lru_thresh` cannot be tested** by these arms: the fact that the first stall is at frame 100, the value of `lru_thresh`, is also 2 times `smoother_lag` in frames.

## Prediction against result

Prediction (written before the runs): the stalls follow exactly one of `lru_thresh` (first stall near frame 50 and none in 601 frames) and `smoother_lag` (period about 30 and 80 frames), `lru_thresh` the more likely.

Result: the stall rows follow `smoother_lag`. The arm that was held more likely is void. `isam2_relinearize_skip` 10 moved nothing, its trajectory is byte-identical to the base, so it is not shown that the key had any effect in this run, and it is no evidence about relinearization.

| Arm | Change | Verdict | Stalls | Median / p95 / max [ms] | Stall rows (index in `frames.csv`, frames at 10 Hz) |
| --- | --- | --- | --- | --- | --- |
| base_a | none | pass | 12 | 9.9 / 12.3 / 312 | 100 150 201 251 284 333 384 423 456 489 522 555 |
| base_b | none | pass | 12 | 9.9 / 12.2 / 319 | same as base_a |
| lru_50 | `lru_thresh` 50 (void) | pass | 12 | 9.9 / 12.4 / 312 | same as base_a |
| lru_1000 | `lru_thresh` 1000 (void) | pass | 12 | 9.9 / 12.5 / 309 | same as base_a |
| lag_3 | `smoother_lag` 3.0 | pass | 24 | 9.9 / 12.8 / 198 | 60 90 120 140 169 200 220 240 260 280 310 341 371 391 411 431 451 471 491 511 531 551 571 600 |
| lag_8 | `smoother_lag` 8.0 | pass | 6 | 10.0 / 12.7 / 470 | 161 242 323 404 473 526 |
| skip_10 | `isam2_relinearize_skip` 10 | pass | 12 | 10.0 / 12.5 / 312 | same as base_a |

- Row numbers are frames.csv rows of the 601 frames (row 0 is the first). The first stall is at about 2 times the window (60, 100, 161), then the intervals are the window (lag 3: 29 to 31, base: 49 to 51, lag 8: 81 rows) or shorter (20; 33 and 39; 53 and 69), mostly the shorter one later in the run. The early intervals are the predicted 30 and 80 rows; the shorter ones were not predicted. The stalls grow with the window (at most 198, 312 to 319, 470 ms).
- Accuracy is the same in every arm: maximum translation error 8.013 mm and rotation error 0.0700 deg from 3 s on, tracking ratio 1.0. The trajectories are byte-identical in the base runs, both void arms and `skip_10`; with `smoother_lag` 3.0 and 8.0 they differ from the base in 2 and 4 of 600 poses, by at most 1e-9 m. The accuracy of this recording does not distinguish the windows, so it says nothing about a better or worse one.
- The base equals the stored run of the recording outside the timing columns (`scenarios.compare_runs`: no difference).

## What may be concluded

- The stalls follow `smoother_lag` in the offline replay of one recording with one thread.
- Not concluded: which code they are in (a smoother update was not profiled), a recommended value, that the online stalls of the benchmark are the same ones (same pattern, not shown identical), and anything about the GPU odometry (not run). Shorter windows also change the marginalization and the drift behaviour, which were not measured.

## Verification

Machine: Docker on a Mac, arm64, CPU only, image `glim_localization:main-4f81643` (`sha256:636e17f1a514...`). The core was a copy of an existing build (volume `glim_localization_i9_build`, `glim_localization_replay` sha256 `8dccdaa6...`): it contains the string of the tile-count warning, the only core code change between the head of the worktree of the recording (`cd06abb`) and `ccd295c` (a warning at load); the core was not rebuilt, and the `core_tree` in `results.json` (`20c8a6b8...`) is the tree of the checkout, not a proof of the build. Recording: the yard recording (dataset `d462fffb...`, map `cb839419...`), copied. Each replay ran alone (`docker ps` empty before each run, 1 min host load average 1.7 to 2.2, recorded per arm) and took 12.7 to 13.7 s. Tests 13 passed (in the same image). The load of the Mac was not zero: a quiet host was not used.

Mutants of the decision code, 10 of 10 killed: stall rule `>=` for `>`, skipped frames in the median, base rows not compared, a broken arm read, a void difference ignored, void never set, the moved test inverted, a change that changes nothing accepted, a re-run allowed, the base gate removed.

## Open

- One recording, one machine, one thread, no profiling of a stalling frame: where the time goes is a separate reading task.
- A recommended `smoother_lag` and any default change are not proposed.
