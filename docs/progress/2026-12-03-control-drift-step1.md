# Control corridor drift: step 1, find the cause ([#187](https://github.com/atinfinity/glim_localization/issues/187))

> [!NOTE]
> 2026-12-03: X2 was void in this step: the replay ignored `map_voxel_resolutions` ([#189](https://github.com/atinfinity/glim_localization/issues/189)), so "no single factor cures" is wrong. With the fixed replay X2 cures alone and passes X6; see the [step-2 entry](2026-12-03-control-drift-step2.md).

- **Change**: documentation only. Step 1 of [#187](https://github.com/atinfinity/glim_localization/issues/187): CPU offline replays of the control corridor (`corr_feat`) on a Mac, with one change per run against E0 of [#181](https://github.com/atinfinity/glim_localization/issues/181) ([entry](2026-12-03-node-vs-replay-control.md)), using scratch configs and scratch maps. No code, world, rule or threshold changed. The thresholds, predictions and the method-or-world rule are those of the issue and were not edited.
- **Result**: no single factor cures on E0. The best pair, scan `downsample_resolution` 0.25 with `map_factor_weight` 10, cures on E0. On the 10 drop sets of [#183](https://github.com/atinfinity/glim_localization/issues/183) (S1', [entry](2026-12-03-sampler-redraw.md)) it gives **K = 10 of 10 at one and at two preprocess threads**, with max |e_x| over B <= 0.19 m in every run. **X6 passes.** The median preprocess plus odometry time rises from 13.1 to 15.7 ms (1.20x) at one thread, and from 11.3 to 13.1 ms (1.16x) at two threads. The leading hypothesis is only partly borne out: without downsampling, A holds (-0.07 m) but B still drifts (4.7 m). Caveat: the cure was chosen from 17 pairs on one draw (E0), and it has been tested in this one world only.
- **Branch**: **method**, because neither W1 nor W2 is met. W1 was not run (it needs node runs). W2 was not computed before step 1 looked at glim_localization results, so in its pre-registered form it is now spent.

## Step 1 plan (copied from the issue)

Step 1 runs on the Mac, as offline replay only, with one thread, changing one thing per run against E0. It uses scratch configs and changes nothing in the repo, the world or the rule.

**"Cures"** means |e_x| <= 0.10 m at the end of A **and** max |e_x| over B <= 0.5 m.

| Step | What | Predicted |
|---|---|---|
| X0 | No run. Over the 20 runs of #183, the spread of e_x at x = 47 m and at x = 71 m | <= 0.03 m and >= 0.2 m |
| X1 | Scan sampling: (a) no downsampling (`random_downsample_target` above the cloud size), (b) `downsample_resolution` 0.5, (c) 0.25 | (a) cures |
| X2 | Map resolution: `map_voxel_resolutions` [0.25, 0.5, 1.0] | none |
| X3 | Weighting: (a) `map_factor_weight` 10, (b) `fix_imu_bias` true | none |
| X4 | Tiles: (a) one 300 m tile, (b) 25 m tiles | no change |
| X5 | Code reading only: what the NDT arm of #180 consumes (inputs, voxel size, points per scan) | none |
| X6 | Every factor that cures (or the best pair, if none cures alone), on the 10 drop sets of #183 at 1 and at 2 preprocess threads | none |

**X6 passes** when K >= 9 of 10 at both thread counts, with max |e_x| over B <= 0.5 m in those runs. Report the median preprocess and odometry time.

**Method or world** (fixed in the issue):
- **Method is the default.** It is the branch whenever the world test below is not met, including when no factor cures.
- **World** may be taken only on evidence that uses no glim_localization result, at least one of:
  - **W1:** NDT, given the 10 drop sets of #183, fails the line glim_localization is held to (recovers in C and max |e_x| over B <= 0.5 m) in at least 2 of 10 runs. This needs node runs.
  - **W2:** computed from the SDF alone, before looking at any glim_localization result: at some pose in A or B, less than 1 % of the scan's points lie on x-facing surfaces within 50 m.
- "glim_localization fails there", "no factor cures" and any X1 to X6 outcome are **never** grounds for a world change. X5 informs the fix; it cannot open the world branch.

## Setup

- Docker on a Mac (arm64), image `glim_localization:main-4f81643`, the core build of [#181](https://github.com/atinfinity/glim_localization/issues/181). The [#181](https://github.com/atinfinity/glim_localization/issues/181) inputs (dataset, 50 m map, map PCD, config) and the S1' drop sets of [#183](https://github.com/atinfinity/glim_localization/issues/183) were mounted read-only.
- One replay at a time, with no other container running. The host's 1 min load was 1.6 to 3.2.
- Every run uses `--init-pose` with the first ground-truth pose, as E0 and S1'. A config change is one key in a copy of the E0 config.
- The evaluation is rule v1 of `sim/scripts/corridor_readings.py`, as in S1'. "e_x end A" is the last pose of A, "max |e_x| B" is over B, and "recovers C" means every pose of the last 5 s is within 0.1 m.
- Timing is the median of `t_preprocess_ms` and `t_odometry_ms` (and of their sum) from `frames.csv`, over the estimated frames. "Wall" is the replay's `wall_seconds` in `summary.json` (map load excluded) in every table.

**Gates**, both **pass**:
- **E0 rerun**: `5a211d85`, byte-identical to E0.
- **Map compile**: the 50 m map recompiled from the same PCD with the `localize.sh` options (`--grid-size 50 --voxel-size 0.1 --num-threads 1`) gives the E0 trajectory byte for byte (`5a211d85`). The 300 m and 25 m maps were compiled the same way.

## Deviations

1. **X2 is not testable by replay.** `glim_localization_replay` builds its `MapManager` with default parameters (`glim_localization/tools/glim_localization_replay.cpp:297`: `std::make_shared<MapManager>()`), so it ignores `map_voxel_resolutions` and always uses [0.5, 1.0, 2.0]. The ROS node reads the key (`glim_localization_ros2/src/localization_node.cpp:411-413`), and so does the GLIM module path (`load_localization_map`). The X2 run is byte-identical to E0 (`5a211d85`), which confirms this. X2 is reported as "not tested", and it was left out of the pairs. Fixing the replay is a code change and is out of step 1.
2. **X4a is four 300 m tiles, not one.** `map_compiler` aligns its grid at the origin. The map spans x -2.5 to 232.5 m and y -8.5 to 8.5 m, so a 300 m grid gives 4 tiles: two strips of the west wall (x -2.5 to -0.01 m, about 8 000 points each, split at y = 0) and two tiles that hold the rest of the lobby and the corridor (x 0 to 232.5 m, split at y = 0). The 50 m map has the same two strip tiles. All 4 are under `map_max_submaps` (5) and, while x < ~60 m, within `map_search_radius` (60 m, measured to each tile's bounding box, `map_manager.cpp:135`); beyond that the radius drops the strips. `select_map_tiles` drops a tile whose overlap with the scan is under `map_min_overlap` 0.1 (`map_factor_builder.cpp:30`), and the run used 2 tiles (the two x >= 0 tiles) in 1209 of 1240 frames. For the corridor the issue's intent holds: no tile boundary along x. There is no option to shift the grid.
3. **X4b is confounded by `map_max_submaps`.** At 25 m there are 22 tiles. Up to 10 are within the 60 m radius, but only the nearest 5 are used (the replay warns about this), so the map seen per frame covers about 50 m along x. See also [#170](https://github.com/atinfinity/glim_localization/issues/170) ([entry](2026-12-02-tiling-corridor-limit.md)). Today's 50 m map is short by one tile too (6 within the radius, 5 used). X4b changed only the grid, as the issue asks.
4. **"Best pair" was defined before any pair ran.** The issue does not define "best". The rule was written to a scratch file after X1 to X4 and before the first pair run:
   - Candidates are the single changes that ran and changed the result: X1a, X1b, X1c, X3a, X3b, X4a, X4b.
   - All 17 pairs were run, except those that set the same key or the same map (X1b+X1c, X4a+X4b), and X1a with X1b or X1c (with the target above the cloud size, the sampler returns the cloud whole, so the resolution has no effect).
   - The ranking is:
     1. a pair that cures beats one that does not;
     2. then the smaller worst normalised criterion, max(|e_x end A| / 0.10, max |e_x| B / 0.5);
     3. then the lower median time.
   - X6 runs only the top pair.
5. **X1a value.** `random_downsample_target` was set to 1 000 000. GLIM passes `target / cloud size` as the sampling rate, and with a rate above 1 the sampler keeps every point. The preprocessed scan had 31 156 points (median), against 6 230 in E0.
6. **The preprocessed point count is 6 230, not about 6 200** (median over E0). The issue's figure is rounded; nothing depends on it.

## X0 (no run)

The data is the 20 S1' runs (T1 and T2, k = 11 to 20), taking the pose nearest the true x.

| x [m] | e_x min [m] | e_x max [m] | Spread [m] | Predicted | |
|---|---|---|---|---|---|
| 47 | -0.001 | -0.000 | **0.001** | <= 0.03 | **held** |
| 71 | +1.133 | +1.350 | **0.217** | >= 0.2 | **held** |

x is pinned while the lobby is in range, and it is lost after that, in every draw.

## X1 to X4: one change each on E0

| Run | Change | md5 | e_x end A [m] | max \|e_x\| B [m] | Recovers C | Cures | Points / scan | Pre + odo median [ms] | Wall [s] |
|---|---|---|---|---|---|---|---|---|---|
| E0 (rerun) | none | `5a211d85` | +1.115 | 1.75 | yes | no | 6230 | 12.30 | 19.0 |
| X1a | `random_downsample_target` 1e6 (no downsampling) | `6f675081` | -0.066 | 4.72 | no | no | 31156 | 52.18 | 70.3 |
| X1b | `downsample_resolution` 0.5 | `a69d1a50` | +1.503 | 53.28 | no | no | 7284 | 14.65 | 20.7 |
| X1c | `downsample_resolution` 0.25 | `c9cd8f36` | +0.805 | 0.77 | yes | no | 8211 | 16.44 | 25.3 |
| X2 | `map_voxel_resolutions` [0.25, 0.5, 1.0] | `5a211d85` | (ignored by the replay, deviation 1) | | | not tested | 6230 | 12.14 | 18.2 |
| X3a | `map_factor_weight` 10 | `ee513967` | +0.025 | 1.78 | no | no | 6230 | 11.71 | 17.9 |
| X3b | `fix_imu_bias` true | `f128a1c2` | +1.116 | 1.66 | yes | no | 6230 | 12.19 | 18.3 |
| X4a | 300 m grid (4 tiles) | `d835925f` | +0.204 | 0.39 | yes | no | 6230 | 11.41 | 17.3 |
| X4b | 25 m grid (22 tiles) | `e301db2d` | -4.281 | 20.71 | no | no | 6230 | 13.27 | 19.0 |

**No single change cures.** Each change meets one criterion at most:
- X1a and X3a hold A: e_x at the end of A is within 0.10 m.
- X4a holds B: max |e_x| over B is under 0.5 m.

Neither the full scan (X1a) nor the stronger map weight (X3a) keeps B. Supplementary onset (the first pose with |e_x| > 0.5 m, true x): X1a 56.6 m, X3a 53.0 m, X1c 63.6 m, X4b 47.8 m; X4a never.

## Pairs on E0 (selection for X6)

| Pair | e_x end A [m] | max \|e_x\| B [m] | Recovers C | Cures | Worst ratio | Pre + odo [ms] |
|---|---|---|---|---|---|---|
| **X1c + X3a** | **+0.032** | **0.18** | yes | **yes** | **0.37** | 15.18 |
| X1c + X4a | +0.201 | 0.38 | yes | no | 2.01 | 14.67 |
| X3b + X4a | +0.204 | 0.39 | yes | no | 2.04 | 11.46 |
| X1a + X3b | -0.066 | 1.65 | no | no | 3.30 | 52.48 |
| X3a + X3b | +0.025 | 1.78 | no | no | 3.57 | 11.75 |
| X1c + X3b | +0.806 | 0.77 | yes | no | 8.06 | 15.31 |
| X3b + X4b | -4.281 | 20.71 | no | no | 42.8 | 13.25 |
| X1b + X4a | +0.254 | 58.20 | no (LOST at 110.6 s) | no | 116 | 13.08 |
| X1b + X3b | +1.493 | 60.69 | no | no | 121 | 14.98 |
| X1b + X3a | +3.187 | 61.50 | no | no | 123 | 13.72 |
| X1b + X4b | -5.860 | 73.66 | no | no | 147 | 15.17 |
| X1a + X4b | -1.715 | 80.04 | no | no | 160 | 58.43 |
| X1c + X4b | +0.382 | 82.34 | no | no | 165 | 16.69 |
| X3a + X4b | -10.936 | 118.37 | no | no | 237 | 11.11 |
| X3a + X4a | -0.053 | 132.58 | no (LOST at 94.3 s) | no | 265 | 11.38 |
| X1a + X4a | -0.010 | 136.21 | no (LOST at 79.8 s) | no | 272 | 51.88 |
| X1a + X3a | -0.005 | 155.66 | no | no | 311 | 52.53 |

One pair cures: **X1c + X3a** (`downsample_resolution` 0.25 and `map_factor_weight` 10). It goes to X6.

The landscape is not smooth. Three combinations of changes that each help alone (X3a + X4a, X1a + X4a, X1a + X3a) end LOST or diverge in B. One E0 draw is not a robustness reading. X6 is the test on new draws.

## X5 (code and output reading only)

The NDT arm of [#180](https://github.com/atinfinity/glim_localization/pull/180) (`lidar_localization_ros2`, `NDT_OMP`) is read from `bench/lidarloc/run*/params` and `node.log` of that session. Its image is not on this machine, so its source was not read; the filter is described by its logged parameters.

| | NDT arm (#180) | glim_localization (E0) |
|---|---|---|
| Scan input | the raw `/sim_eval/lidar/points` (31 k points), IMU preintegration on, continuous-time deskew | the same clouds (replay), IMU |
| Scan filter | voxel grid, `voxel_leaf_size` 0.2 m (`enable_scan_voxel_filter` 1), range 1 to 100 m; deterministic | random grid, 1.0 m voxels, target 10 000 points; RNG-dependent |
| Points per scan | median 4993 / 4993.5 / 4993.5 over runs 1 to 3 (min 4 709, max 9 731; "number of filtered cloud points") | median 6 230 |
| Map | `map_export.pcd` of the same compiled map, float32, 656 921 points, one cloud, no tiles | the same points in 12 tiles of 50 m (up to 5 used) |
| Map model | NDT cells of 1.0 m (`ndt_resolution`) | GICP voxel maps at 0.5, 1.0 and 2.0 m |

Findings:
- **NDT reaches a similar point budget by a different route.** It keeps about 5 000 points per scan, which is fewer than glim_localization keeps, but it gets there with a deterministic 0.2 m voxel grid. A 0.5 m pillar face then spans voxels of its own instead of sharing a 1 m voxel with the wall, and the result does not depend on a draw.
- **NDT uses the whole map at once**, with no tile boundaries and no tile cap (for the tile limit in this corridor see [#170](https://github.com/atinfinity/glim_localization/issues/170), [entry](2026-12-02-tiling-corridor-limit.md)).
- These findings point at the scan filter (X1c) and the tiles (X4a) as the parts of the method to fix. X5 cannot open the world branch.

## X6: X1c + X3a on the 10 drop sets of #183

The S1' datasets k = 11 to 20 were run with the E0 config plus `downsample_resolution` 0.25 and `map_factor_weight` 10. The E0 config differs from the shipped config in `num_threads`, `init_yaw_search_num_threads` and `T_lidar_imu`. Arm T1 has every thread count at 1. Arm T2 has preprocess `num_threads` 2 and odometry 1, as in S1'. Every replay exits 0, and each has 1240 - k poses.

| k | T1 e_x end A [m] | T1 max \|e_x\| B [m] | T1 recovers C | T2 e_x end A [m] | T2 max \|e_x\| B [m] | T2 recovers C |
|---|---|---|---|---|---|---|
| 11 | +0.032 | 0.19 | yes | -0.045 | 0.18 | yes |
| 12 | +0.032 | 0.19 | yes | -0.045 | 0.17 | yes |
| 13 | +0.032 | 0.19 | yes | +0.031 | 0.17 | yes |
| 14 | +0.032 | 0.19 | yes | -0.045 | 0.18 | yes |
| 15 | +0.032 | 0.19 | yes | -0.043 | 0.17 | yes |
| 16 | +0.032 | 0.19 | yes | +0.029 | 0.17 | yes |
| 17 | +0.032 | 0.19 | yes | +0.031 | 0.18 | yes |
| 18 | +0.032 | 0.19 | yes | +0.029 | 0.17 | yes |
| 19 | +0.032 | 0.19 | yes | +0.030 | 0.17 | yes |
| 20 | +0.032 | 0.19 | yes | +0.030 | 0.17 | yes |

| Arm | K (recovers C) | Recovers and max \|e_x\| B <= 0.5 m | Spread of e_x end A [m] | Median preprocess / odometry / sum [ms] | Wall (`wall_seconds`) per replay [s] |
|---|---|---|---|---|---|
| S1' T1 (today, one thread) | 2 | 0 | 0.373 | 4.46 / 8.66 / 13.09 | 18.6 to 19.6 |
| **X6 T1** | **10** | **10** | **0.000** | 5.96 / 9.68 / **15.65** (1.20x) | 23.5 to 25.7 |
| S1' T2 (today, two threads) | 0 | 0 | 0.360 | 2.66 / 8.69 / 11.34 | 16.4 to 17.9 |
| **X6 T2** | **10** | **10** | **0.077** | 3.49 / 9.55 / **13.13** (1.16x) | 20.3 to 21.5 |

The medians are over all 12 245 estimated frames of each arm. **X6 passes**: K >= 9 of 10 at both thread counts, with max |e_x| over B <= 0.5 m in all of those runs.

Beside the pass, not judged here:
- At one thread the 10 trajectories differ byte-wise, but they all reach e_x +0.032 m at the end of A.
- At two threads the values fall into two groups (-0.045 and +0.030 m). The spread, 0.077 m, is above the 0.05 m that the method acceptance requires. That acceptance item is **currently unmet**, and the method acceptance is not met until it is.
- **Selection caveat.** The cure was chosen from 17 pairs on one draw (E0). X6 at one thread lands almost exactly on the E0 pair result (+0.0318 m / 0.188 m against +0.0317 m / 0.183 m), so the drop sets barely perturb the cured run. Its independence from the selection draw is therefore weaker than the 20 new draws suggest. The cure has been tested in this one world only.

## Predictions

| Step | Predicted | Outcome |
|---|---|---|
| X0 | spread <= 0.03 m at x 47, >= 0.2 m at x 71 | **held** (0.001 m, 0.217 m) |
| X1 | (a) cures | **failed**: (a) holds A (-0.066 m) but not B (4.72 m). (b) and (c) do not cure either. |
| X2 | none | **not tested** (deviation 1) |
| X3 | none | **held**: neither cures. (a) moves e_x at the end of A from 1.115 to 0.025 m. |
| X4 | no change | **failed**: (a) B 0.39 m, recovers; (b) B 20.7 m, fails (confounded, deviation 3) |
| X5 | none | **held** (reading only; it informs the fix) |
| X6 | none | **failed**: X6 passes, K = 10 of 10 at both thread counts (selected from 17 pairs on one draw; see the selection caveat) |

## Method or world

- **W1** was not evaluated. It needs NDT node runs on the 10 drop sets, which step 1 does not include.
- **W2** was not computed. It needs a ray cast of the 32 x 360-degree beam pattern against the SDF, with occlusion, at poses along A and B. That is not trivial from the SDF, so the 1 % floor was not checked. W2 had to be computed before looking at any glim_localization result. Step 1 has now looked, so W2 in its pre-registered form is spent.
- Neither W1 nor W2 is met, so the fixed rule selects **method**. Under the issue, X1 to X6 outcomes are not grounds for either branch.

## Step 2 (method)

The fix is PR 2 of the issue. It would:
- **Make the cure a config.** Set `downsample_resolution` 0.25 and `map_factor_weight` 10 in the shipped CPU (and GPU) localization config, or ship them as a documented option. The cost is 1.16x to 1.20x the median preprocess plus odometry time, under the 2x line, so the default is allowed. Whether to change it is the step-2 choice. Untested with the cure: the GPU path and the shipped default threads (odometry 2).
- **Close the two-thread gap.** The 2-thread spread of e_x at the end of A is 0.077 m against the 0.05 m acceptance. That acceptance item is currently unmet, and the method acceptance is not met until it is.
- **Check the other worlds.** Rerun the synthetic replay e2e and the yard world (must not be worse), and rerun the plain corridor (reported, not judged).
- **Fix the replay's map resolutions.** Make `glim_localization_replay` honour `map_voxel_resolutions` (deviation 1), with a test. Then X2 can be run.
- **Consider the tile findings separately.** X4a recovers alone, and the 50 m map already exceeds `map_max_submaps` here. A warning already exists (`warn_if_tiles_exceed_max_submaps`, `odometry_estimation_localization.cpp:141-154`), so the candidate is a default change or documentation guidance on `map_max_submaps` and the grid size ([#170](https://github.com/atinfinity/glim_localization/issues/170)). It is not part of the cure.

## Files

All runs, configs, maps and scripts are in the session scratchpad (`i187/`) and are not committed. They include `rep.sh`, `ev.py`, `ev6.py`, `x0.py`, `pair_rule.md`, the logs, and per-run `traj_localization.txt` and `frames.csv`.
