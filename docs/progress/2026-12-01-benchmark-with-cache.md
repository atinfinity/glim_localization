# Gazebo bag benchmark with the map factor cache ([#80](https://github.com/atinfinity/glim_localization/issues/80))

- **Change**: results only, no code. The Gazebo bag table and the chart of [docs/benchmark.md](../benchmark.md) are measured again with [#142](https://github.com/atinfinity/glim_localization/pull/142), all four methods x 3 runs. The earlier table (2026-12-01, commit `19d0905`) is in [its entry](2026-12-01-gpu-benchmark.md#s1-the-table), and no number is blended. The changed maps were not run again.
- **Decisions** (fixed, with the evaluation script, its hash and the predictions below, before the runs):
  - One session, interleaved, 3 runs per method. A session that is void by the rules of [#135](https://github.com/atinfinity/glim_localization/pull/135) gets at most one repeat. No repeat was needed.
  - The plain compare has no validity gate. The evaluation script applies `session_check` of `compare_methods.py` to the plain runs as variant `same`, and the shifted control to the first passing glim_localization run.
  - The first run waits for a 5 minute load below 1.5 after the builds (at most 20 min), and every run for a 1 minute load below 1.0.
  - "Inside the earlier range": the median of the 3 runs, rounded as the table shows it, is inside the earlier minimum and maximum, rounded the same way. A stall is counted as in the [earlier entry](2026-12-01-gpu-benchmark.md).
- **Verification**: Docker, amd64, the host and the images of the earlier session, not rebuilt and not retagged (CPU `sha256:13eeec00...`, baseline `sha256:2910c151...`, CUDA `sha256:d52b25fb...`; driver 595.99.02, CUDA 13.1). Commit `72cffb4f37ffc74ca28fdfd6202aa0f8cfca283b`, `dirty` false. CPU and CUDA builds of that commit: 0 failed of 472 and of 491 (1 skipped) core tests. The libraries and the images had the same hashes and IDs before and after the runs.
  - **Recording:** the one of the earlier S1 session, with its compiled map (made at `19d0905`), not a new one; the bag restamped again in this session is byte-identical to the earlier one. This removes a difference between the sessions, and leaves one recording only.
  - **Script:** the session ran `sim_benchmark.sh` from a patched copy outside the repository: fixed repository path, `--pull never` and no image build, the preparation (restamp and builds) split from the runs, the load wait, and start and end lines. The runs and the compare are unchanged.
  - **Session valid:** 12 of 12 runs `pass`, no error, no run not started, no foreign container, the same clouds in all runs, shifted control as expected (0.5 m `inaccurate`, 2 m `diverged`). Runs 18:42:28 to 19:03:17 JST (session from 18:34:18, with the wait for the load). `schedutil` on all 16 CPUs, 0 remote clients, the GPU at 0 % with 559 MiB (562 after), the allowed desktop daemon (158 MiB). A docker events log has only the containers of the session and the harness's package query.

### Every run

Load: 1 and 5 minute load before the run. Missing: clouds of 601 without a pose. For glim_localization every missing cloud was not received by the node ("received, no pose" 0 in all six runs). Stalls: 0 in all twelve runs.

| Run | Outcome | Load | Missing | Tracked share | ATE t [mm] | ATE rot [deg] | RPE t [mm/m] | RPE rot [deg/m] | Lat. median [ms] | p95 | max | CPU/scan [ms] | RSS [MiB] | GPU [MiB] |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| glim 1 | pass | 0.05, 1.49 | 24 | 0.960 | 3.44 | 0.038 | 2.05 | 0.0267 | 40.5 | 44.6 | 51.1 | 123.1 | 805 | - |
| glim 2 | pass | 0.21, 0.91 | 18 | 0.971 | 3.49 | 0.038 | 1.99 | 0.0252 | 39.9 | 43.5 | 48.1 | 124.3 | 815 | - |
| glim 3 | pass | 0.96, 0.84 | 6 | 0.991 | 3.45 | 0.038 | 2.03 | 0.0274 | 40.3 | 44.2 | 49.0 | 126.6 | 804 | - |
| glim_gpu 1 | pass | 0.40, 1.14 | 3 | 0.997 | 3.48 | 0.038 | 2.16 | 0.0266 | 23.8 | 26.6 | 118.1 | 104.4 | 450 | 222 |
| glim_gpu 2 | pass | 0.31, 0.70 | 5 | 0.993 | 3.50 | 0.038 | 2.24 | 0.0259 | 23.6 | 26.5 | 117.3 | 103.6 | 450 | 222 |
| glim_gpu 3 | pass | 0.89, 1.31 | 3 | 0.997 | 3.49 | 0.038 | 2.17 | 0.0270 | 23.6 | 26.3 | 90.7 | 104.6 | 448 | 229 |
| NDT (IMU) 1 | pass | 0.96, 1.51 | 14 | 0.998 | 13.68 | 0.078 | 7.34 | 0.0744 | 19.6 | 22.1 | 30.7 | 143.9 | 97 | - |
| NDT (IMU) 2 | pass | 0.95, 1.03 | 6 | 0.991 | 13.47 | 0.078 | 7.33 | 0.0669 | 19.5 | 22.1 | 28.7 | 148.1 | 97 | - |
| NDT (IMU) 3 | pass | 0.88, 1.06 | 13 | 0.979 | 13.49 | 0.077 | 7.60 | 0.0883 | 19.5 | 22.6 | 28.9 | 143.9 | 97 | - |
| NDT, no IMU 1 | pass | 0.95, 1.45 | 13 | 0.991 | 13.04 | 0.067 | 7.08 | 0.0663 | 17.9 | 22.6 | 28.3 | 166.9 | 97 | - |
| NDT, no IMU 2 | pass | 0.50, 0.86 | 31 | 0.966 | 13.12 | 0.063 | 6.72 | 0.0873 | 22.1 | 26.5 | 30.8 | 162.4 | 96 | - |
| NDT, no IMU 3 | pass | 0.95, 1.19 | 8 | 0.988 | 12.93 | 0.064 | 7.02 | 0.0885 | 18.0 | 22.4 | 30.6 | 168.9 | 96 | - |

### Predictions

| Prediction | Result |
|---|---|
| CPU row: 0 or 1 stall per run | met (0, 0, 0; earlier 11, 11, 12) |
| CPU row: maximum below 150 ms | met (51.1, 48.1, 49.0) |
| CPU row: p95 below 60 ms | met (44.6, 43.5, 44.2) |
| CPU row: median within 5 ms of 40 ms | met (40.3) |
| CPU row: accuracy inside the earlier range | **not met** in one of four columns: RPE rotation 0.027 deg/m against 0.025 (the three earlier runs are 0.0252 to 0.0253; the new ones 0.0267, 0.0252, 0.0274). ATE (both) and RPE translation are inside |
| Every other row inside its earlier range | **not met** in 15 of 37 cells, below |

- **Cells outside (new median, earlier range):**
  - GPU: CPU per scan 104.4 ms (103.1 to 104.1), GPU memory 222 MiB (224 to 252).
  - NDT (IMU): ATE translation 13.5 mm (13.6 to 13.7), ATE rotation 0.078 deg (0.077), p95 22.1 ms (22.2 to 22.7), max 28.9 ms (24.9 to 27.3), CPU per scan 143.9 ms (145.9 to 148.3), CPU 144 % (146 to 148), scans with a pose 0.978 (0.985 to 0.995).
  - NDT, no IMU: tracked share 0.988 (0.993 to 0.995), median 18.0 ms (18.2 to 18.3), max 30.6 ms (29.3 to 29.6), CPU per scan 166.9 ms (168.3 to 172.6), CPU 167 % (168 to 173), scans with a pose 0.978 (0.982 to 0.993).
- **How to read that:** noted before the runs, for exchangeable samples the median of three new runs is outside the range of three old ones with probability 0.4, so cells outside are expected without any change; the prediction was too strict for 3 runs. The cells are not independent, so no test follows. NDT has no code change between the sessions, and its run 2 without the IMU (31 missing, median 22.1 ms) has no known cause. Whether the RPE rotation of the CPU row differs because of the cache, the threads, the scans that were lost or chance was not examined.

### Open

- Not run: the changed maps, another recording, a build without the cache beside this session (so the difference to the earlier session is not attributed by this session alone; the paired check is in the [cache entry](2026-12-01-cpu-factor-cache.md)).
- Not recorded: the CPU frequency, the package versions of the CUDA image, short jobs of others inside a run.
- The growth of the RSS, and the scans lost before the node's callback ([#129](https://github.com/atinfinity/glim_localization/issues/129)).
