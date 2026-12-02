# Corridor world: the benchmark session ([#145](https://github.com/atinfinity/glim_localization/issues/145)), PR 3

- **Change**: documentation only. Results in [docs/benchmark.md](../benchmark.md#results-degenerate-corridor), the corridor limitation in [status.md](../status.md#limitations) and "Not covered yet" updated. No code, no world, no rule, no threshold changed. The rule v1, the phases and the predictions are those of the [corridor entry](2026-12-02-sim-corridor.md); the node's source of "silent", the run errors and the session validity are those of the [readings entry](2026-12-02-sim-corridor-readings.md), all fixed before any host data.
- **Session**: one session per world on the benchmark host (Intel i7-9800X, Docker, amd64, RTX 2080 Ti for the GPU row; the host of the other tables), `scripts/sim_benchmark.sh` on the shipped defaults (50 m tiles), main at `e205a5f` (clean tree), 4 methods (`glim`, `glim_gpu`, `lidarloc`, `lidarloc_noimu`), 3 runs each, one run at a time. `corr` 2026-12-03 04:34 to 05:14 JST, `corr_feat` 05:14 to 05:54 JST; both exit 0. The recordings are those of the first look, made on a Mac and copied to the host; the session driver checked their sha256 before each session, and the readings below reproduce the first look's numbers from the same `traj_gt.txt`.

## Validity

By the [rule fixed before the session](2026-12-02-sim-corridor-readings.md#session-validity-fixed-before-the-session) both sessions are **valid**. These are the reruns: the first attempt of each world stopped with exit 6 before any run ([issue comment](https://github.com/atinfinity/glim_localization/issues/145)) and was invalid. No rerun is left for either world.

| Condition | `corr` | `corr_feat` |
|---|---|---|
| The driver saw no foreign container before any run | yes (no `foreign_containers` in `host.json`; one container declared as expected, deviation 1) | the same |
| Every run started under the load limit (1 min load, limit 1.0) | yes, 12 of 12, highest 0.97 | yes, 12 of 12, highest 0.99 |
| Every method has 3 runs | yes, 4 x 3, no `error` run | yes, 4 x 3, no `error` run |

Two deviations, stated here because they are not in the plan:

1. **An idle container of another project was running** on the host for the whole session (about 6 to 7 h up at the start, GPU utilisation 0 % and no GPU process but the allowed desktop daemon before and after each session). The owner decided to proceed, so it was declared with `SIM_BENCH_EXPECTED_CONTAINERS` and is recorded in `host.json` (`expected_containers`). The rule says "the driver saw no foreign container"; the driver calls foreign any container not in that list, so by the driver's definition the condition holds. It is not the empty host that the first attempt waited for, and it was declared after the container had been seen. What the container did during the runs was not measured beyond the load: the 1 min load before every run is in the table above.
2. **The session images were rebuilt.** The images of the session had been deleted during a cleanup on 2026-12-02 and were rebuilt from `e205a5f` on 2026-12-03 (04:05 to 04:31 JST), so the image IDs differ from those of the first attempt (old and new IDs in the driver's image lists; `host.json` records the new ones). The build volumes were removed and filled again. The sim, baseline and CUDA images came from `docker compose build`; the CPU image failed twice there on DNS (`Could not resolve host: github.com` in the GLIM and glim_ros2 clones) and was built with `docker build --network host` from the same Dockerfile with the same argument (`JOBS=4`). The first runs of `corr` started right after this: the 1 min load was 0.97, the 5 and 15 min loads were still 8.00 and 7.31 from the build. The rule reads only the 1 min load.

## Readings

`sim/scripts/corridor_readings.py bench out/corr/bench out/corr_feat/bench --gt out/corr/traj_gt.txt` (host Python on the Mac, on copies of the run directories), and the same with `corr_feat` as the first argument for the control's own readings. `compare_methods.py` outcomes from each session's `benchmark.json`. Median over the 3 runs, range in brackets when they differ.

| World | Method | Outcomes | Tracked share | Rule v1 | max \|e_x\| B [m] | max \|e_x\| last 5 s [m] | Pose share of the B clouds | Recovers in C | Dip change [m] | Onset t [s], x [m] |
|---|---|---|---|---|---|---|---|---|---|---|
| corridor | glim_localization | 3 diverged | 0.266 (0.256 to 0.274) | 3 drifts | 32.7 (28.5 to 67.1) | 67.1 (59.8 to 94.7) | 0.980 (0.970 to 0.997) | 0 of 3 | 7.34 (6.30 to 8.05) | 37.0, 56.0 (55.8 to 56.2) |
| corridor | glim_localization (GPU) | 3 diverged | 0.273 (0.269 to 0.274) | 3 drifts | 22.3 (21.3 to 22.8) | 51.0 (41.2 to 52.0) | 0.993 (0.990 to 0.995) | 0 of 3 | 2.92 (1.45 to 4.07) | 37.1, 56.2 (55.6 to 56.2) |
| corridor | NDT (IMU) | 3 diverged | 0.518 (0.516 to 0.518) | 3 drifts | 14.7 (14.1 to 23.3) | no pose | 0.995 (0.993 to 0.997) | 0 of 3 | 13.84 (13.44 to 13.99) | 66.6, 114.5 |
| corridor | NDT, no IMU | 3 diverged | 0.263 (0.260 to 0.263) | 3 drifts | 129.7 | 155.9 | 0.995 (0.993 to 0.998) | 0 of 3 | 22.00 | 34.4, 50.8 |
| control | glim_localization | 3 diverged | 0.271 (0.269 to 0.274) | 3 drifts | 31.5 (9.7 to 31.7) | 30.2 (2.5 to 31.5) | 0.997 (0.988 to 0.998) | 0 of 3 | 16.96 (13.04 to 17.08) | 42.0, 66.0 (65.8 to 66.0) |
| control | glim_localization (GPU) | 3 diverged | 0.272 (0.268 to 0.275) | 3 drifts | 57.0 (31.8 to 75.8) | 63.4 (40.9 to 130.9) | 0.984 (0.970 to 0.993) | 0 of 3 | 19.03 (16.92 to 23.95) | 41.9, 65.8 (64.6 to 66.0) |
| control | NDT (IMU) | 3 inaccurate, ATE 31.6 mm | 0.993 (0.991 to 0.994) | 3 holds | 0.099 | 0.029 | 0.995 (0.992 to 0.997) | 3 of 3 | 0.01 | none |
| control | NDT, no IMU | 3 inaccurate, ATE 45.5 mm | 0.970 (0.958 to 0.975) | 3 holds | 0.448 (0.448 to 0.450) | 0.052 (0.044 to 0.052) | 0.985 (0.984 to 0.998) | 3 of 3 | 0.00 | none |

- In every drifting run the cross errors are within the drift limits (max \|e_y\| over B at most 0.005 m, yaw error at most 0.038 deg), so every glim_localization run and every corridor NDT run is "drifts", not a failure of another kind, and **silent**: at least 0.970 of the B clouds got a pose. **Limit, fixed before the session**: for the node this source sees LOST (no pose) but not DEGRADED, so a run called silent here may have reported DEGRADED; the benchmark records no state.
- **Attributed**: no. No method is `pass` 3 of 3 in the control (glim_localization rows `diverged`, NDT rows `inaccurate`), so by the rule none of the 12 drifting corridor runs is attributed to the corridor.
- NDT with the IMU in the corridor publishes no pose after 105.9, 112.2 and 109.9 s (true x 179.8 to 192.4 m, estimate 202.4 to 205.4 m), so it has no pose in the last 5 s; "recovers" is then `False`, as fixed. Without the IMU its estimate stays at x = 50.1 m from 36 s to the end of the run (the onset at x 50.8 m is the rig leaving that point).

## Where glim_localization diverges

These readings were added after the session and are not in the plan; they never change a verdict. They compare the node's trajectories with the offline replay of the first look (CPU, one thread, arm64; its trajectory, run again for [#170](2026-12-02-tiling-corridor-limit.md) and byte-identical, gives every number of the first-look table through the same script). e_x near a true x is the median of the poses within 0.6 m of it; "leaves the replay" is the first pose more than 0.5 m from the replay's e_x at the same stamp. Scratch script, not committed.

**Control** (e_x in m):

| true x [m] | 72.4 | 90 | 100 | 110 | 120 | 132 | 150 | 179.9 | 206 | leaves the replay at t, x |
|---|---|---|---|---|---|---|---|---|---|---|
| replay (first look) | 1.10 | -1.49 | -0.63 | 0.49 | 0.94 | 0.06 | -0.08 | -0.05 | -0.00 | |
| CPU run 1 | 1.08 | -1.70 | -4.03 | -6.22 | -12.33 | -23.18 | -29.51 | -31.48 | -30.16 | 55.2 s, 92.4 m |
| CPU run 2 | 1.06 | -1.57 | -2.90 | -3.36 | 2.10 | 9.68 | 6.71 | 4.64 | 2.50 | 56.3 s, 94.6 m |
| CPU run 3 | 1.08 | -1.71 | -3.84 | -6.02 | -12.38 | -23.10 | -29.50 | -31.72 | -31.31 | 55.3 s, 92.6 m |
| GPU run 1 | 1.09 | -1.70 | -4.02 | -6.19 | -12.36 | -23.11 | -29.64 | -31.77 | -39.61 | 55.2 s, 92.4 m |
| GPU run 2 | 1.45 | -2.04 | -7.29 | -12.60 | -21.35 | -31.62 | -43.24 | -76.07 | -121.53 | 46.0 s, 74.0 m |
| GPU run 3 | 1.53 | -1.99 | -7.44 | -13.35 | -26.74 | -37.30 | -45.07 | -57.02 | -60.44 | 46.0 s, 74.0 m |

- **Through phase A the node does what the replay does**: the onset is at 41.3 to 42.0 s, x 64.6 to 66.0 m in all 6 runs (replay 42.0 s, 66.0 m), and e_x at the A/B bound is 1.06 to 1.53 m (replay 1.10 m). So the drift that starts in A is the one the first look and the [diagnosis](2026-12-02-sim-corridor-diagnosis.md) saw, not initialisation: up to x = 50 m every run is within 0.005 m.
- **In B the node leaves the replay** where the replay turns back toward zero: at x 92 to 95 m (55 to 56 s) for the 3 CPU runs and GPU run 1, at x 74 m (46.0 s) for GPU runs 2 and 3. The replay is back within 0.14 m from x 132 m on and within 0.1 m from x 147 m on; the node runs are not: max \|e_x\| over B is 9.7 to 75.8 m, e_x at the end of B is -75.8 to 4.7 m (5 of 6 runs below -31 m, one at +4.7 m), and none comes back in C, where the end wall is within range. In 5 of 6 runs the largest growth is in the speed dip (x 110 to 132 m), 13.0 to 24.0 m of change there; in GPU run 2 it is in the last 22 m of B (x 157.9 to 179.9 m, -26.2 m, against -19.0 m in the dip).
- **Not at a tile edge in true x**: the tile edges along the corridor are at x 50, 100, 150 and 200 m; the departures are at 74 m and 92 to 95 m. The node records no `num_tiles` per frame, so whether the tiling takes part is neither shown nor excluded.
- **Not tied to a lost cloud in every run**: CPU run 3 and GPU run 1 have no cloud without a pose between 38 and 65 s, and leave the replay at 55 s like the others.
- The node and the replay differ in more than one way: 2 threads (the shipped default, which the benchmark keeps) against 1, real-time input with 9 to 31 clouds not received, amd64 against arm64, and the GPU odometry for that row. Which of these makes the difference is not examined.

**Corridor**: the node runs also follow the replay through A (onset 36.8 to 37.1 s, x 55.6 to 56.2 m; replay 37.1 s, 56.2 m; e_x at the A/B bound 6.28 to 6.86 m, replay 6.85 m) and leave it at x 71.6 m (the end of A, CPU run 2 at 44.8 s) to 115.1 m, the others in B. The max over B (21.3 to 67.1 m) is around the replay's 24.2 m or above it, and in the last 5 s all 6 runs are further behind than the replay (41.2 to 94.7 m against 32.0 m). NDT with the IMU holds within 0.06 m until x 114 m, just after the speed dip begins (x 110 m), and then gains 14 to 23 m.

## Against the predictions (fixed before the first recording)

5 of the 10 items held, 5 missed.

| Prediction | Result |
|---|---|
| 1. Control: all four methods `pass` | **Missed**: glim_localization 3 `diverged` (CPU and GPU), NDT 3 `inaccurate` (both rows; rule v1: holds, recovers in C) |
| 2. glim_localization, max \|e_x\| over B between 0.2 and 5 m | **Missed**: 28.5 to 67.1 m (CPU), 21.3 to 22.8 m (GPU) |
| 2. cross errors within the drift limits | Held |
| 2. silent if it drifts | Held (0.970 to 0.997 of the B clouds with a pose; sees LOST only) |
| 2. recovers in C | **Missed**: 0 of 6 |
| 2. speed dip changes e_x by less than 0.5 m | **Missed**: 6.30 to 8.05 m (CPU), 1.45 to 4.07 m (GPU) |
| 2. outcome `diverged` or `inaccurate` | Held (6 `diverged`) |
| 3. NDT with the IMU drifts more than glim_localization | **Missed**: max \|e_x\| over B 14.1 to 23.3 m against 28.5 to 67.1 m (CPU) and 21.3 to 22.8 m (GPU); one NDT run (23.3 m) is above the three GPU runs |
| 3. NDT without the IMU drifts more than 10 m | Held: 129.7 m |
| 3. neither NDT row recovers in C | Held (with the IMU no pose in the last 5 s) |

## Against the first look and the diagnosis

- The first look (offline replay) had the control within 1.75 m in B and recovered in C. On the node, on the same recording and the same 50 m map, the control is 9.7 to 31.7 m (CPU) and 31.8 to 75.8 m (GPU) in B and recovers in no run. The [#170 entry](2026-12-02-tiling-corridor-limit.md) says that the control world "stays accurate"; that holds for the one-thread replay, not for the node in this session.
- The [diagnosis](2026-12-02-sim-corridor-diagnosis.md) put the first look's control failure "largely" on the 50 m tiling (0.39 m with one tile). This session ran only the shipped 50 m tiles, so it says nothing about one tile; it shows that on the node the shipped control fails much further than the replay's 1.75 m, from a point (x 74 or 92 to 95 m) where the replay recovers.
- The NDT rows hold in the control (0.099 m and 0.45 m over B) where glim_localization does not, on the export of the same compiled map (`map_export.pcd`). Their failure of the control is the accuracy limit of `pass` (0.1 m and 1 deg), not drift.

## Open

- Why the node leaves the replay in the control (threads, input timing, the tiles): not examined. A replay with 2 threads, or a node run with `num_tiles` recorded, would separate some of it; neither is planned here.
- [#170](https://github.com/atinfinity/glim_localization/issues/170) stays open as recorded. The rotation session of [#145](https://github.com/atinfinity/glim_localization/issues/145) remains.
