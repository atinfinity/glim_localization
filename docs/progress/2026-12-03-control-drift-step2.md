# Control corridor drift: step 2, the map voxel resolutions ([#187](https://github.com/atinfinity/glim_localization/issues/187))

- **Change**: documentation only. Step 2 of [#187](https://github.com/atinfinity/glim_localization/issues/187) on a Mac (Docker, arm64), CPU offline replays. The replay now builds its map from `map_voxel_resolutions` ([#189](https://github.com/atinfinity/glim_localization/issues/189), fixed in [#190](https://github.com/atinfinity/glim_localization/pull/190)), so the step-1 factor X2 could finally run. [Map voxel resolutions](../maps.md#map-voxel-resolutions) documents X2 as an option.
- **Result**: X2 (`map_voxel_resolutions` [0.25, 0.5, 1.0], nothing else changed) cures the control corridor alone and **passes X6**: K = 10 of 10 at one thread and in two rounds at two preprocess threads, with a spread of e_x at the end of A of 0.007 m or less, and 0.94x to 0.96x the time of today's default. Against today's default it is not worse in the yard and room worlds, and it uses less memory. But **the synthetic replay e2e fails with X2**: in one initial-pose case the yaw search converges elsewhere, and the pose is rejected for a low score instead of out of range. Under the rule written before the gates, **the CPU default stays [0.5, 1.0, 2.0]**, and X2 ships as a documented option.
- **Dropped**: the step-1 pair cure (scan `downsample_resolution` 0.25 with `map_factor_weight` 10) and the canonical point order (F2). Neither ships, as default or as option.

## Correction to step 1

The [step-1 entry](2026-12-03-control-drift-step1.md) said "no single factor cures on E0". That is wrong:
- X2 was not tested in step 1. The replay ignored the key ([#189](https://github.com/atinfinity/glim_localization/issues/189)), so its run was E0 again (deviation 1 there). The true statement was "none of the testable single factors cures; X2 is untested".
- With the fixed replay ([#190](https://github.com/atinfinity/glim_localization/pull/190)), X2 cures alone on E0: e_x at the end of A +0.013 m, max |e_x| over B 0.13 m. It also passes X6 (below).
- The step-1 prediction for X2 ("none") is now **failed**. Step 1's reading of X5, that the scan filter and the tiles are "the parts to fix", is superseded.
- The 17-pair search ran on an incomplete set of factors. Its result stands as run, and it is superseded.
- The leading hypothesis (scan downsampling drops the pillar faces) is not supported: a finer scan filter is neither necessary (X2 cures with the shipped scan filter) nor sufficient (scan 0.25 alone does not cure; the step-1 pair cure needed the weight too). A likely reading, **untested and only an interpretation**: a 0.5 m map voxel merges a 0.5 m pillar face with the wall behind it, so the finest level no longer sees the pillar.

## Setup

- Docker on a Mac (arm64), image `glim_localization:main-4f81643`, core build (Release, CUDA off). One replay at a time, with no other container of ours running.
- The corridor runs use the inputs of [#181](https://github.com/atinfinity/glim_localization/issues/181) (`corr_feat`, 50 m map) and the 10 drop sets k = 11 to 20 of [#183](https://github.com/atinfinity/glim_localization/issues/183) (S1'). They are read with rule v1 of `sim/scripts/corridor_readings.py`, as in step 1. K counts the runs that recover in C with max |e_x| over B <= 0.5 m. The spread is max - min of e_x at the end of A over the 10 runs.
- T1 has every thread count at 1. In the corridor runs, T2 has two preprocess threads and one odometry thread, as in S1'. Each rule (arms, pass lines, predictions) was written to a scratch file before its first run and not edited afterwards. Deviations of procedure were logged separately; none changed a line.

## Step 2a: repeatability and determinism arms (on the step-1 cure)

Run before X2 could be tested, on the X6 cure of step 1, to close its T2 spread (0.077 m against the 0.05 m line).

- **D1, repeatability.** The X6 T2 config was run five times on k11 and five times on k13. All 10 trajectories differ byte-wise, so the repeats are not identical: the two-thread run has a timing race. It is not only the random sampler: F1 (voxel grid, no random sampler) still differs between T2 rounds, and only F3 (with canonical order) is identical, so the threaded preprocessing also has an order-dependent source. e_x at the end of A was -0.037 to -0.045 m on k11, and +0.031, then -0.045 four times, on k13. So one run flipped sign. The prediction held. T2 was therefore run in two rounds from then on.
- **F1, voxel-grid scan filter at 0.25 m** (`use_random_grid_downsampling` false). All 30 runs (T1 and two T2 rounds) go LOST at 121.6 s (replay exit 1), with e_x end A +3.947 m and B 43.67 m, so K = 0. The preprocessed scan keeps a median of 3 740 points, against 8 209 with the random sampler at the same 0.25 m (6 230 at the shipped 1.0 m). The voxel-grid sampler is not a supported setting at 0.25 m here.
- **F2, canonical point order** at the odometry entry (a scratch code change, commit `a0dde87`, kept on a local branch and not pushed). It gives K = 10 at T1 and in both T2 rounds, but the T2 spread stays at 0.078 m and 0.075 m (T1 0.000 m), so it **fails**. Point order is not the mechanism of the spread. A gate showed that the option off reproduces X6 byte for byte. Beside the pass, it leaves 0.47 m of max |e_x| in A and 0.55 to 0.57 m in C.
- **F3, F1 plus canonical order.** It is byte-identical across T1 and both T2 rounds, but like F1 all 30 runs go LOST at 121.6 s, so K = 0.

| Arm | K T1 / T2 r1 / T2 r2 | Spread T1 / T2 r1 / T2 r2 [m] | Median preprocess + odometry T1 / T2 [ms] | Pass |
|---|---|---|---|---|
| F1 | 0 / 0 / 0 | 0.000 / 0.000 / 0.000 | 8.21 / 6.66 | no (LOST) |
| F2 | 10 / 10 / 10 | 0.000 / 0.078 / 0.075 | 17.36 / 14.65 | no (spread) |
| F3 | 0 / 0 / 0 | 0.000 / 0.000 / 0.000 | 8.64 / 7.32 | no (LOST) |

No arm passed, and the step stopped after D1 and the three arms (100 replays and one gate replay).

## X2 on X6

X2 is the S1' T1 and T2 configs with only `map_voxel_resolutions` changed, on the build of [#190](https://github.com/atinfinity/glim_localization/pull/190). The gate run of E0 with the default config reproduced E0 byte for byte (`5a211d85`). There were 30 replays: T1, then two T2 rounds.

| | T1 | T2 round 1 | T2 round 2 | Line |
|---|---|---|---|---|
| K | 10 of 10 | 10 of 10 | 10 of 10 | >= 9 |
| Max \|e_x\| over B (worst run) | 0.13 m | 0.13 m | 0.13 m | <= 0.5 m |
| e_x at the end of A | +0.008 to +0.015 m | +0.010 to +0.014 m | +0.010 to +0.014 m | |
| Spread of e_x at the end of A | 0.007 m | 0.004 m | 0.004 m | <= 0.05 m |
| Median preprocess + odometry | 12.60 ms (0.96x S1') | 10.69 ms (0.94x) | 10.60 ms (0.94x) | 26.18 / 22.68 ms |

**X2 passes X6.** Today's default (S1') has K = 2 of 10 at one thread and 0 of 10 at two threads.

Beside the pass, not judged:
- Max |e_x| is 0.044 m in A (at x 60.6 m) and 0.029 to 0.030 m in C. The per-pose spread over the 10 runs is at most 39.9 to 43.7 mm (median about 5 mm).
- At T1 the 10 runs differ byte-wise (10 distinct trajectories, 7 mm apart at the end of A). So the spread line is met by 10 different runs, not by one run repeated.
- The T2 race of D1 is still there: every k differs byte-wise between the rounds. With X2 it moves e_x at the end of A by at most 0.001 m. It is reported, not fixed.
- Three predictions broke: "T1 spread <= 0.001 m" (it expected the 10 T1 runs to collapse into one, not a failure of X2), "T2 spread > 0.05 m in at least one round" and "X2 fails X6 on the T2 spread only". The last two were against X2.

## Gates for the default

The CPU default was to become X2 only if every gate passed. D is the shipped CPU config of `4e7349d`. X2 is the same with only the key changed. Both run on one build of `4e7349d` (with [#190](https://github.com/atinfinity/glim_localization/pull/190)), D and X2 interleaved. T1 has every thread count at 1. T2 is the shipped thread settings (preprocess 2, odometry 2), run in two rounds. Each replay ran under `sim/scripts/rss_sampler.py` (0.2 s).

"Not worse" is X2 against D of the same arm and round:
1. no D TRACKING frame leaves TRACKING, with no new reset and no LOST;
2. ATE RMSE and max error each rise by at most 1 mm (`scripts/evaluate.py` defaults);
3. median preprocess + odometry <= 2x;
4. peak RSS <= 1.5x.

**Yard** (600 frames, 596 TRACKING in both; no reset; no LOST):

| Arm | ATE RMSE D / X2 [m] | ATE max D / X2 [m] | Median pre + odo D / X2 [ms] | Peak RSS D / X2 [MiB] | Map load D / X2 [s] | Pass |
|---|---|---|---|---|---|---|
| T1 | 0.0040 / 0.0041 | 0.0086 / 0.0094 | 15.67 / 16.44 (1.05x) | 866 / 763 (0.88x) | 0.174 / 0.083 | pass |
| T2 r1 | 0.0040 / 0.0041 | 0.0085 / 0.0093 | 10.48 / 10.85 (1.04x) | 859 / 766 (0.89x) | 0.067 / 0.079 | pass |
| T2 r2 | 0.0040 / 0.0041 | 0.0085 / 0.0093 | 10.50 / 10.90 (1.04x) | 862 / 767 (0.89x) | 0.065 / 0.078 | pass |

**Room** (600 frames, 596 TRACKING in both; no reset; no LOST):

| Arm | ATE RMSE D / X2 [m] | ATE max D / X2 [m] | Median pre + odo D / X2 [ms] | Peak RSS D / X2 [MiB] | Map load D / X2 [s] | Pass |
|---|---|---|---|---|---|---|
| T1 | 0.0025 / 0.0029 | 0.0077 / 0.0077 | 15.88 / 14.85 (0.94x) | 765 / 600 (0.78x) | 0.111 / 0.035 | pass |
| T2 r1 | 0.0025 / 0.0029 | 0.0074 / 0.0074 | 10.11 / 9.41 (0.93x) | 754 / 599 (0.79x) | 0.029 / 0.037 | pass |
| T2 r2 | 0.0025 / 0.0029 | 0.0074 / 0.0075 | 10.12 / 9.95 (0.98x) | 764 / 594 (0.78x) | 0.028 / 0.034 | pass |

The largest rise is 0.74 mm in the yard ATE max, under the 1 mm line. Map load time is reported, not judged (the first D run includes a cold start).

**Synthetic replay e2e** (`scripts/test_replay_e2e.sh`; D as the tree, X2 with only the CPU config replaced): D passes. **X2 fails** (exit 1) on one check of the quick replay robustness suite, `pose_t4_yaw0_search_mt2.5`: a 4 m offset with the yaw search and `init_yaw_search_max_translation` 2.5 m is expected to be rejected as out of range. With D, the search converges to a wrong pose 2.98 m from the given one (inlier ratio 0.959, yaw correction 179.9 degrees) and rejects it as out of range. With X2 no candidate converges beyond 2.5 m at all: the best is 0.458 at a yaw correction of -107 degrees, under `init_yaw_search_min_inlier_ratio` 0.7, so the pose is rejected for a low score. The script stops at this failure, so the later e2e checks (the far map with wheel odometry, and the exit codes) did not run with X2. Every other case of the suite, and the checks before it, passed.

So the failure is not the same alignment scoring lower: with X2 the registration converges somewhere else. A plausible reason, **untested**, is that without the 2.0 m level the basin of convergence is narrower.

A separate side effect, not the cause of this case: the inlier ratio is measured at the finest map level, which is 0.25 m with X2, so the same alignment scores lower:
- yard median 0.960 to 0.885;
- room 0.975 to 0.966;
- e2e map with half its points removed (mean) 0.897 to 0.578;
- e2e initial pose with 0.5 m and 10 degrees (mean) 0.997 to 0.916.

So X2 also changes what `degraded_inlier_ratio` (0.3) and `init_yaw_search_min_inlier_ratio` (0.7) mean.

**Map cache** (code reading): `scripts/smoke_map_cache.py` keys on the dataset, the mapping config, the extrinsics, the binaries, the modules and the arguments. The localization config is not an input. A cached map holds points and covariances only, with no voxel maps, so nothing cached depends on the resolutions, and no key change is needed.

| Gate | Result |
|---|---|
| Yard (T1, T2 r1, T2 r2) | pass |
| Room (T1, T2 r1, T2 r2) | pass |
| Synthetic replay e2e | **fail** (`pose_t4_yaw0_search_mt2.5`) |

**Outcome: the CPU default stays [0.5, 1.0, 2.0], and X2 is a documented option**, because the e2e gate failed. There was no retry with other values, and no threshold was changed.

References that would have moved with the default (edited in the trial, then reverted; nothing is committed): `test_replay_tool.cpp` lines 144 and 266 (the effective resolutions and the key text of the shipped config), `test_localization_backend.cpp` line 78 and its loop of non-default lists (these assert the C++ `Params` fallback in `odometry_estimation_localization.cpp`, so they move only if that fallback changes with the JSON), and `test_config.cpp` `GpuConfigSharesCommonKeysWithCpu`, which asserts that the CPU and GPU common keys are equal and would need `map_voxel_resolutions` exempted.

Predictions:
- "yard and room pass every item": held;
- "peak RSS rises but stays under 1.5x": **broken** (it falls to 0.78x to 0.89x, since the 2.0 m level is gone);
- "the e2e passes, with byte references moved": **broken** (it fails on a check, not on a reference).

Not run:
- the plain corridor, which has no replay dataset on the Mac (the host session);
- GPU runs and node runs.

## How strong the X2 evidence is

It is strong for the narrow claim and weak for the wide one.

For it:
- The factor and its value were fixed in the issue before any run.
- It is one of a handful of single factors, and the only one that cures, so the multiplicity is small.
- The 30 X6 replays are on drop sets it was not selected on, and the 10 T1 runs really differ from each other.
- Both predictions about it ("none", then "fails on the T2 spread") were against it, and both broke.

Against it:
- One world, one recording, one map compile and one speed.
- The drop sets redraw the sampler only. The geometry, the noise and the initial pose never change.
- CPU replay only.
- The mechanism is post hoc, since the prediction failed.

So "X2 cures the control corridor in CPU replay" is well supported. "X2 is a better default" is not established: the e2e gate failed, with the yaw search converging elsewhere in one case.

## Open

- The host session: the 80 replays of the issue and the node runs per world with X2 on CPU and GPU (GPU memory peak included), and the plain corridor. The old default stays in those tables as the failure it is (K = 2 and 0 of 10).
- Why the yaw search converges elsewhere with X2, and whether X2 can become a default. That needs its own pre-registered check, including the yaw-search cases of the e2e.

## Files

Scratch rules, deviations, configs, logs and run outputs stay outside the repository. No bag and no map is committed.
