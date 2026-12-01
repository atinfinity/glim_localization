# Benchmark on changed maps: the session and the prediction ([#111](https://github.com/atinfinity/glim_localization/issues/111))

- **Change**: results in [docs/benchmark.md](../benchmark.md#results-changed-maps) (a table of 4 maps x 4 methods), and two texts: the inner quotes of the `INVALID SESSION` message of `scripts/sim_benchmark.sh`, and "not complete" in the docstring of `scripts/compare_methods.py` and in the [validity entry](2026-12-01-bench-session-validity.md) ("Three results" was one short).
- **Decisions** (fixed before the session): the amended validity rule of the issue; one session; a start that stops before the first measured run (6, 8, 125, setup) may be fixed and started once more, anything after that is a new decision; no limit, setting or QoS is changed; the images of the GPU benchmark are reused. There was one start, and it finished.
- **Prediction against the result:** predicted was that every method passes on every map, with an ATE within about twice its value on `same`, so that this world does not separate the methods.
  - **Wrong on `walls_only_two` for the NDT baseline:** `inaccurate` in 3 of 3 runs, with and without the IMU, so both parts of the prediction fail there (2.76 and 4.35 times). The other 14 of the 16 cells are as predicted: 3 of 3 `pass` and at most 1.58 times (the four `same` cells are 1.00 by definition; the 10 changed cells that hold are 0.90 to 1.58).
  - The limit that broke is the translation, 0.1 m; the largest rotation error is 0.31 deg (limit 1 deg), and no pose is beyond 1.0 m. With the IMU 9, 10 and 10 of 575 to 579 poses are beyond 0.1 m (18.8 to 19.7 s, max 0.139, 0.140, 0.140 m); without it 18, 18 and 16 of 576 to 581 (18.4 to 19.9 s and 23.1 to 23.2 s, max 0.336, 0.335, 0.336 m). At the largest error it is -0.136 to -0.335 m in x, against at most 0.024 m in y and z. From the raw `poses.csv` and `traj_gt.txt` with a separate script; its ATE RMSE and maximum agree with `compare_methods.py` to 5e-7 mm in all 48 runs.
  - **Why is not established.** Nothing was run to explain it (no other setting, no iteration or fitness log analysis, no other map). `walls_only_two` removes the north and east walls and all objects ([variants](../sim_eval.md#map-changes-mapchange)); that the error is along x is recorded, not attributed.
  - The claim of the issue "this world does not separate the methods" is therefore not confirmed; nor is a ranking (see the limits below).
- **Verification**: Docker, amd64, Intel i7-9800X (8 cores, 16 threads, `nproc` 16), NVIDIA RTX 2080 Ti (11264 MiB, driver 595.99.02), CUDA 13.1, governor schedutil. Commit `573454f0b9f84200a1f119b1e0e0962fdd9a3478` (the merge of [#137](https://github.com/atinfinity/glim_localization/pull/137), fresh clone, `dirty` false).
  - Session: 2026-12-01 14:24:22 to 15:54:57 JST (5435 s), `SIM_BENCH_GPU=1 scripts/sim_benchmark.sh i111 3 same,added6,no_objects_added6,walls_only_two`, defaults (load limit 1.0, wait 300 s, no expected container), one desktop daemon allowed on the GPU (158 MiB, seen). Exit 0, `Session: valid`; shifted control `inaccurate` at 0.5 m and `diverged` at 2 m.
  - Images: CPU `sha256:13eeec003456efbfbc761d20c3668ba8c30fa9840a7c956607322d7ea4130a62`, CUDA `sha256:d52b25fbe82f0521769bf3ca5beff5bb5dc9325621f3490c025ec23beed1b8e1` (both built from `19d0905`, whose Docker inputs are unchanged at this commit; the CUDA inputs check passed), baseline `sha256:2af4f5df640233ca122b4d1aac6427a1118f5a573fb4b131fcca3de1901a494c` (from the cache, same layers as that of the GPU benchmark). The build in step 3: 0 failed of 461 tests in the CPU image, and of 480 (1 skipped) in the CUDA image. Package versions as in the [GPU benchmark](2026-12-01-gpu-benchmark.md); those of the CUDA image were not recorded.
  - **Recording, reused:** `bag_0.mcap` sha256 `f4ed0276d3e3aa9882494be63442b8809e072ed5690393620df645b2e01186b8` (601 clouds, 12001 IMU samples, every check of `check_data.json` ok), made with `sim_eval.sh` at `19d0905` for the second of the two earlier sessions, which is **invalid** (one run, `same`/glim_localization run 3, answered 0.9346 of the scans, limit 0.95 by the rule of that time). Map and ground truth: `map.pcd` `75f39db1...`, `traj_gt.txt` `af19a442...`. The variant PCDs were checked against `variants.json` by the script. Each map was compiled once, in this session: export `d1599635...` (same), `518303b5...` (added6), `37183f42...` (no_objects_added6), `3d500bc3...` (walls_only_two).
  - **What the rule rests on, read from the raw files:** 48 load records, all 48 runs measured at the first attempt (none not started, so no retry); the 1 min load before a run 0.21 to 0.99 (median 0.86), after it 0.21 to 3.48 (median 0.94); the run order is run, map, method as planned; `foreign_containers` is absent, that is none were recorded. The log of the container events of the host has 105 containers: 103 of the session's project, and 2 unnamed ones at 14:32:52 and 14:32:53 JST, before the first run, at the place where the script starts one `docker run` per image to read the package versions; no container other than these was seen in the session, and no existing image changed its ID.
  - The result files were copied with 865 sha256 values, all equal, and `compare_methods.py --maps` was run on a copy in the dev image on arm64 (no network): exit 0, the same Markdown byte for byte, and the same JSON (1885 numbers, largest relative difference 2e-13; every other value equal).
  - Not run: `scripts/ci.sh`; timing claims (none are made from the changed maps).
- **Limits**: one small room, one recording, 3 runs, the exact initial pose, defaults of both packages (the baseline's 1.0 m NDT resolution, 0.2 m scan voxel and limit of 35 iterations were not tuned). It is not a ranking. The node code differs from that of the two invalid sessions. The "Not received" counts of the CPU rows are 10 to 38 of 601 scans in a run, 1 to 13 in the GPU rows; "Received, no pose" is 0 in all 24. (The 20 to 47 in the session validity note is from [#129](https://github.com/atinfinity/glim_localization/issues/129) and not a bound.) No attribution to the odometry or the image.
- **Open** (not part of [#111](https://github.com/atinfinity/glim_localization/issues/111), not planned): why the NDT baseline is inaccurate on `walls_only_two`, whether a different setting of it passes, other rooms and other initial poses.

### Every run

ATE RMSE and max are over the window from 2 s; the load is the 1 min value.

| Map | Method | Run | Outcome | Tracked share | Poses | ATE RMSE [mm] | ATE max [mm] | Not received / received, no pose | Load before, after |
|---|---|---|---|---|---|---|---|---|---|
| same | glim_localization | 1 | pass | 0.959 | 563 | 3.48 | 8.6 | 38 / 0 | 0.84, 1.00 |
| same | glim_localization | 2 | pass | 0.971 | 583 | 3.47 | 8.1 | 18 / 0 | 0.54, 0.97 |
| same | glim_localization | 3 | pass | 0.947 | 567 | 3.50 | 9.0 | 34 / 0 | 0.29, 0.54 |
| same | glim_localization (GPU) | 1 | pass | 1.000 | 600 | 3.45 | 8.5 | 1 / 0 | 0.26, 1.56 |
| same | glim_localization (GPU) | 2 | pass | 0.998 | 599 | 3.45 | 8.5 | 2 / 0 | 0.51, 2.11 |
| same | glim_localization (GPU) | 3 | pass | 0.998 | 598 | 3.46 | 8.9 | 3 / 0 | 0.87, 0.62 |
| same | NDT (IMU, default) | 1 | pass | 0.995 | 597 | 13.22 | 30.1 | n/a | 0.99, 0.51 |
| same | NDT (IMU, default) | 2 | pass | 0.995 | 597 | 13.30 | 30.1 | n/a | 0.89, 1.09 |
| same | NDT (IMU, default) | 3 | pass | 0.993 | 594 | 13.27 | 30.3 | n/a | 0.54, 2.71 |
| same | NDT, no IMU | 1 | pass | 0.998 | 599 | 13.16 | 27.3 | n/a | 0.51, 0.26 |
| same | NDT, no IMU | 2 | pass | 0.995 | 587 | 13.15 | 31.1 | n/a | 0.99, 0.51 |
| same | NDT, no IMU | 3 | pass | 0.997 | 598 | 13.15 | 27.3 | n/a | 0.87, 2.01 |
| added6 | glim_localization | 1 | pass | 0.948 | 567 | 3.86 | 12.8 | 34 / 0 | 0.92, 0.41 |
| added6 | glim_localization | 2 | pass | 0.957 | 575 | 3.84 | 13.1 | 26 / 0 | 0.92, 2.02 |
| added6 | glim_localization | 3 | pass | 0.978 | 586 | 3.83 | 11.7 | 15 / 0 | 0.62, 1.98 |
| added6 | glim_localization (GPU) | 1 | pass | 0.991 | 595 | 3.83 | 13.0 | 6 / 0 | 0.99, 0.83 |
| added6 | glim_localization (GPU) | 2 | pass | 0.990 | 593 | 3.81 | 12.3 | 8 / 0 | 0.61, 0.31 |
| added6 | glim_localization (GPU) | 3 | pass | 0.979 | 588 | 3.83 | 13.1 | 13 / 0 | 0.88, 0.34 |
| added6 | NDT (IMU, default) | 1 | pass | 0.997 | 598 | 12.88 | 27.4 | n/a | 0.61, 2.20 |
| added6 | NDT (IMU, default) | 2 | pass | 0.998 | 592 | 12.93 | 29.9 | n/a | 0.88, 1.28 |
| added6 | NDT (IMU, default) | 3 | pass | 0.995 | 597 | 12.92 | 27.4 | n/a | 0.89, 2.84 |
| added6 | NDT, no IMU | 1 | pass | 0.998 | 592 | 12.60 | 29.1 | n/a | 0.91, 1.18 |
| added6 | NDT, no IMU | 2 | pass | 0.991 | 595 | 12.59 | 30.7 | n/a | 0.96, 0.49 |
| added6 | NDT, no IMU | 3 | pass | 0.998 | 599 | 12.51 | 30.7 | n/a | 0.93, 3.48 |
| no_objects_added6 | glim_localization | 1 | pass | 0.959 | 576 | 4.48 | 14.1 | 25 / 0 | 0.85, 1.58 |
| no_objects_added6 | glim_localization | 2 | pass | 0.960 | 577 | 4.34 | 13.3 | 24 / 0 | 0.36, 0.21 |
| no_objects_added6 | glim_localization | 3 | pass | 0.962 | 577 | 4.37 | 17.1 | 24 / 0 | 0.34, 0.46 |
| no_objects_added6 | glim_localization (GPU) | 1 | pass | 0.997 | 597 | 4.50 | 16.4 | 4 / 0 | 0.52, 0.26 |
| no_objects_added6 | glim_localization (GPU) | 2 | pass | 0.997 | 598 | 4.49 | 16.4 | 3 / 0 | 0.62, 0.35 |
| no_objects_added6 | glim_localization (GPU) | 3 | pass | 0.998 | 598 | 4.49 | 16.4 | 3 / 0 | 0.86, 1.78 |
| no_objects_added6 | NDT (IMU, default) | 1 | pass | 1.000 | 600 | 21.00 | 44.9 | n/a | 0.98, 0.83 |
| no_objects_added6 | NDT (IMU, default) | 2 | pass | 1.000 | 590 | 20.90 | 42.1 | n/a | 0.21, 0.27 |
| no_objects_added6 | NDT (IMU, default) | 3 | pass | 1.000 | 593 | 20.92 | 42.3 | n/a | 0.46, 2.16 |
| no_objects_added6 | NDT, no IMU | 1 | pass | 0.995 | 597 | 20.70 | 48.1 | n/a | 0.83, 0.52 |
| no_objects_added6 | NDT, no IMU | 2 | pass | 0.997 | 598 | 20.70 | 48.3 | n/a | 0.27, 0.62 |
| no_objects_added6 | NDT, no IMU | 3 | pass | 0.997 | 598 | 20.67 | 48.2 | n/a | 0.91, 1.35 |
| walls_only_two | glim_localization | 1 | pass | 0.985 | 590 | 3.14 | 11.2 | 11 / 0 | 0.26, 0.68 |
| walls_only_two | glim_localization | 2 | pass | 0.985 | 591 | 3.16 | 12.1 | 10 / 0 | 0.35, 1.22 |
| walls_only_two | glim_localization | 3 | pass | 0.985 | 591 | 3.14 | 12.2 | 10 / 0 | 0.93, 2.05 |
| walls_only_two | glim_localization (GPU) | 1 | pass | 0.995 | 597 | 3.19 | 11.7 | 4 / 0 | 0.90, 0.50 |
| walls_only_two | glim_localization (GPU) | 2 | pass | 0.995 | 596 | 3.18 | 12.2 | 5 / 0 | 0.46, 0.29 |
| walls_only_two | glim_localization (GPU) | 3 | pass | 0.991 | 595 | 3.18 | 11.4 | 6 / 0 | 0.78, 1.14 |
| walls_only_two | NDT (IMU, default) | 1 | inaccurate | 0.974 | 594 | 36.35 | 138.6 | n/a | 0.68, 0.91 |
| walls_only_two | NDT (IMU, default) | 2 | inaccurate | 0.979 | 598 | 36.74 | 140.1 | n/a | 0.92, 1.82 |
| walls_only_two | NDT (IMU, default) | 3 | inaccurate | 0.974 | 595 | 36.65 | 140.1 | n/a | 0.89, 2.42 |
| walls_only_two | NDT, no IMU | 1 | inaccurate | 0.969 | 600 | 57.16 | 336.0 | n/a | 0.91, 2.32 |
| walls_only_two | NDT, no IMU | 2 | inaccurate | 0.969 | 596 | 57.24 | 334.7 | n/a | 0.94, 0.33 |
| walls_only_two | NDT, no IMU | 3 | inaccurate | 0.964 | 595 | 54.23 | 336.0 | n/a | 0.88, 0.50 |
