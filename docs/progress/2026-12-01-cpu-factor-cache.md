# Cache of the CPU map factor linearizations ([#141](https://github.com/atinfinity/glim_localization/issues/141))

- **Change**: `CachedFactor` wraps each map factor of the CPU odometry. It keeps the pose and the Hessian of the last linearization and returns a copy of that Hessian when the pose is bit for bit the same. GLIM, gtsam_points, the GPU module and `WeightedFactor` are unchanged.
- **Why**: when 65 % or more of the variables are affected, the smoother recalculates everything (`ISAM2Ext::recalculateBatch` of gtsam_points 1.2.2) and linearizes every map factor of the window again, although no pose changed. The rules of both confirmation attempts were fixed before the runs.
  - First attempt (yard, lags 3, 5 and 8): **not confirmed** by its rule. All 42 stall frames were batch steps, but the counter of the rule also marked 36, 20 and 11 other frames. Another counter left only start-up frames, but that was seen after the fact and does not count.
  - Second attempt (a fresh 600 s loop recording, the other counter): **confirmed**. Stall and batch frames after the start-up cut are the same, 167 of 167 (lag 5) and 284 of 284 (lag 3). With one thread none of 69057 and 72480 repeats at a bit-identical pose gave a different Hessian.
  - The sawtooth in the resident memory ([#80](https://github.com/atinfinity/glim_localization/issues/80)) is not tied to the batch steps: in both runs 4 of 6 drops of 100 MiB or more lie within 1 s after one (limit 90 %, set before), and the placement of the drops in time is uncertain.
- **Decisions**:
  - In `OdometryEstimationLocalizationCPU::create_factors`, not in `create_map_factors`: the yaw search uses that too.
  - No tolerance. A non-finite pose never hits. One pose per factor object; a miss runs the wrapped factor as before. `clone()` starts with an empty cache. The wrapper is freed with the factor.
  - The weight is fixed when a factor is made (`WeightedFactor` has no setter), so a degraded weight is a new factor with an empty cache.
  - `error()` after a hit: the VGICP factor reads the correspondences left by its last `linearize()`, and they depend only on the pose and on immutable points and voxels. A hit leaves those of the same pose. A test compares Hessian and error with a factor that does the work again.
  - Threads: the cache is guarded by a mutex, which is not held while the wrapped factor runs (it may start TBB tasks). As before this change, one factor object must not be linearized from two threads. The smoother linearizes each factor once per pass. With the shipped two threads the instrumented loop run (lag 5 s) had no overlap in 116970 `linearize()` calls, and no `error()` calls. That is with GTSAM built without TBB; a TBB build was not measured.
  - With two threads a new linearization can differ from the kept one in the last bits (26408 of 69027 repeats did), so a hit returns the earlier bits. Byte comparisons hold with one thread only.
  - The switch for comparisons is `Params::cache_map_factors` (default true), not a config key.

## Verification (Docker, arm64, simulation recordings)

One thread. Each case ran with `main` (3f19653), with the cache, and with the cache off in a local build. The trajectory and the non-timing columns of `frames.csv` are byte-identical in all three. A local counter, not in the change, shows whether factors were linearized again at a changed pose. A stall is an odometry time above 10 times the median of the run.

| Case | Factors linearized again at a changed pose | Hits | Stalls, main / cache | p95 [ms] | Max [ms] |
|---|---|---|---|---|---|
| room | 0 of 5130 | 5346 | 12 / 0 | 12.8 / 11.3 | 314 / 12 |
| yard | 0 of 4275 | 4323 | 12 / 0 | 12.6 / 12.2 | 314 / 14 |
| room, `drops` base | 0 of 5130 | 5346 | 12 / 0 | 11.4 / 11.2 | 314 / 12 |
| yard, `drops` base | 0 of 4275 | 4323 | 12 / 0 | 12.4 / 12.2 | 313 / 14 |
| room, `offsets` (x +1 m, yaw +20 deg, 25 s) | **135 of 1980** | 3507 | 13 / 1 | 98.3 / 30.8 | 318 / 122 |
| room, `drops` with a reset (0.45 s IMU gap) | 0 of 5094 | 4704 | 10 / 0 | 11.7 / 11.2 | 324 / 16 |
| yard, `drops` with a reset (0.45 s IMU gap) | 0 of 4221 | 3444 | 10 / 0 | 12.7 / 11.9 | 298 / 16 |
| loop, 600 s, lag 5 s | not counted (0 poses in the confirmation run) | | 167 / 0 | 13.3 / 12.6 | 348 / 17 |

The `drops` base runs use the same data and the same configuration as the room and yard runs; only `--on-imu-gap` differs. For the loop, `main` is the stored run of the confirmation (byte-identical `libglim_localization.so`), and there is no run with the cache off. The stall that stays in the `offsets` case is frame 15 (1.6 s, 122 ms). 135 factors, the 15 frames of 9 factors before it, were linearized again at a changed pose in this run, so it is probably work that has to be done; this was not traced per frame.

Two threads, two runs each (no byte rule): the same accuracy with and without the cache. ATE is 0.0025 m (max 0.0074) in the room and 0.0040 m (max 0.0085) in the yard, all 600 of 600 frames estimated. Stalls 12 to 0 in every pair, max 200 to 213 ms to 9 to 11 ms. The median was 3 to 8 % higher with the cache in these four pairs; a check with one binary switched on and off (three runs each) had the medians of both overlapping (yard 6.8 to 7.2 off, 6.7 to 7.0 on; room 6.8 to 7.4 off, 7.2 to 7.3 on), so no difference is claimed.

Tests: `test_cached_factor` (10 tests) and `LocalizationOdometryTest.CachedMapFactorsDoNotChangeTheResult` (one thread, on and off, with a degraded window and a wrong initial pose; 9 of 1308 factors linearized again at a changed pose). Twelve mutants, each killed (library checksum changed every time and was back after the restore): tolerance, cache shared by `clone`, pose not compared, wrapped factor still called on a hit, finite check removed, hit not a copy, kept without a copy, cache not emptied on a miss, rotation not compared, first or last double of the key not compared, wrapper not applied.

## Online check (amd64, 2026-12-01)

The `same` map of the benchmark, CPU odometry, six interleaved runs (main first in each pair): main 4d48255 against ddc4c4c, same base image and flags, session valid by the rules of [#135](https://github.com/atinfinity/glim_localization/pull/135). A stall is counted as in the [GPU benchmark entry](2026-12-01-gpu-benchmark.md). The evaluation and the predictions were fixed before the runs; one attempt.

| Run | Stalls | Median [ms] | p95 [ms] | Max [ms] | Not received | Received, no pose | ATE rmse / max [mm] |
|---|---|---|---|---|---|---|---|
| main 1 | 11 | 40.1 | 314.9 | 541.0 | 20 | 0 | 3.45 / 8.97 |
| cache 1 | 0 | 39.0 | 42.0 | 46.9 | 7 | 0 | 3.46 / 8.05 |
| main 2 | 13 | 39.9 | 334.7 | 541.9 | 5 | 0 | 3.48 / 8.85 |
| cache 2 | 0 | 40.7 | 44.7 | 56.6 | 21 | 0 | 3.48 / 8.80 |
| main 3 | 12 | 40.1 | 329.1 | 545.6 | 8 | 0 | 3.49 / 8.57 |
| cache 3 | 0 | 39.3 | 42.6 | 49.3 | 14 | 0 | 3.45 / 8.05 |

- The predictions on the change are met: at most 1 stall per run, maximum below 150 ms, median within 5 ms (39.3 against 40.1 ms, medians of the run medians), "received, no pose" not higher (0 in all runs). The prediction for main, 11 or 12 stalls, is **not met** in one run (13).
- "Not received" is 33 scans on main and 42 with the cache, over three runs each, with a large spread between runs. It was not predicted and its cause was not examined.
- The CPU time per scan was 134 to 139 ms on main and 124 ms with the cache (observed, not predicted).
- The load was still falling from the builds: 5-minute load 5.8 at the first run and 2.0 at the last, 1-minute load below 1.0 at every start. The map and the restamped bag are copies from the session of [#111](https://github.com/atinfinity/glim_localization/issues/111).
- The benchmark tables were not measured again in this session; the Gazebo bag table was later ([entry](2026-12-01-benchmark-with-cache.md)). Not run: the GPU odometry, other maps, a longer bag.

## Open

- A GTSAM build with TBB was not measured. A run in which poses are relinearized often was replayed once only (the `offsets` case).
