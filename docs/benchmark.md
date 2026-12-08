# Benchmark against other localization packages

A manual comparison of glim_localization with other LiDAR localization packages on the same data and the same map ([#80](https://github.com/atinfinity/glim_localization/issues/80)). It does not run in CI. Step 1 covers one baseline, [rsasaki0109/lidar_localization_ros2](https://github.com/rsasaki0109/lidar_localization_ros2) (NDT scan-to-map registration on a PCD map), on the Gazebo bag of [`scripts/sim_eval.sh`](sim_eval.md).

> [!NOTE]
> The Gazebo bag is the easy case: the scans are instantaneous and almost noise-free, the motion is planar and slow (except in [Fast rotation](#results-fast-rotation)), the map matches the scene exactly (except in [Changed maps](#results-changed-maps) and [A map built by GLIM](#results-a-map-built-by-glim)), and the initial pose is the ground truth (except in [Wrong initial pose](#results-wrong-initial-pose)) (see [Simulation evaluation](sim_eval.md)). The conditions where the methods should differ most are absent, and the defaults of both methods are used without tuning. The results say little about real data ([#5](https://github.com/atinfinity/glim_localization/issues/5)).

## Results (Gazebo bag)

Three runs per method, `ros2 bag play` at 1x, one run at a time, all four methods in one session (2026-12-01, 18:34 to 19:03 JST, commit `72cffb4`, with the map factor cache of [#142](https://github.com/atinfinity/glim_localization/pull/142)). It replaces the table of an earlier session of the same day (commit `19d0905`, before [#142](https://github.com/atinfinity/glim_localization/pull/142)), which is in [its entry](progress/2026-12-01-gpu-benchmark.md#s1-the-table); the two are not blended. Median over the runs, with the range in brackets when the runs differ. A cell where some runs have no value says "[k of n runs]"; there is none here.

> [!NOTE]
> **The hardware differs between the rows.** Host: Intel i7-9800X (8 cores, 16 threads), Docker, amd64, and one NVIDIA RTX 2080 Ti for the `(GPU)` row only. NDT and the first row run on the CPU. The CPU rows use the CPU images and the GPU row uses the CUDA image, each as a user of that build would run it; the images were not equalised. A desktop daemon stayed on the GPU (allowed, 158 MiB), and one GPU model is not a statement about others. Session conditions, every run, and the recording (that of the earlier session, reused) are in the [progress entry](progress/2026-12-01-benchmark-with-cache.md).

![Top view of the room of the Gazebo bag with the path](media/benchmark_gazebo_layout.svg)

| Method | Runs | Outcomes | Tracked share | ATE trans RMSE [mm] | ATE rot RMSE [deg] | RPE trans RMSE [mm/m] | RPE rot RMSE [deg/m] | Latency median [ms] | Latency p95 [ms] | Latency max [ms] | CPU per scan [ms] | CPU [% of a core] | Peak RSS [MiB] | Scans with a pose | Not received | Received, no pose | Peak GPU memory [MiB] |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| glim_localization | 3 | 3 pass | 0.971 (0.960 to 0.991) | 3.5 (3.4 to 3.5) | 0.038 | 2.0 (2.0 to 2.1) | 0.027 (0.025 to 0.027) | 40.3 (39.9 to 40.5) | 44.2 (43.5 to 44.6) | 49.0 (48.1 to 51.1) | 124.3 (123.1 to 126.6) | 124 (123 to 127) | 805 (804 to 815) | 0.970 (0.960 to 0.990) | 18 (6 to 24) | 0 | n/a |
| glim_localization (GPU) | 3 | 3 pass | 0.997 (0.993 to 0.997) | 3.5 | 0.038 | 2.2 | 0.027 (0.026 to 0.027) | 23.6 (23.6 to 23.8) | 26.5 (26.3 to 26.6) | 117.3 (90.7 to 118.1) | 104.4 (103.6 to 104.6) | 104 (104 to 105) | 450 (448 to 450) | 0.995 (0.992 to 0.995) | 3 (3 to 5) | 0 | 222 (222 to 229) |
| lidar_localization_ros2 NDT (IMU, default) | 3 | 3 pass | 0.991 (0.979 to 0.998) | 13.5 (13.5 to 13.7) | 0.078 (0.077 to 0.078) | 7.3 (7.3 to 7.6) | 0.074 (0.067 to 0.088) | 19.5 (19.5 to 19.6) | 22.1 (22.1 to 22.6) | 28.9 (28.7 to 30.7) | 143.9 (143.9 to 148.1) | 144 (144 to 148) | 97 | 0.978 (0.977 to 0.990) | n/a | n/a | n/a |
| lidar_localization_ros2 NDT, no IMU | 3 | 3 pass | 0.988 (0.966 to 0.991) | 13.0 (12.9 to 13.1) | 0.064 (0.063 to 0.067) | 7.0 (6.7 to 7.1) | 0.087 (0.066 to 0.088) | 18.0 (17.9 to 22.1) | 22.6 (22.4 to 26.5) | 30.6 (28.3 to 30.8) | 166.9 (162.4 to 168.9) | 167 (162 to 169) | 96 (96 to 97) | 0.978 (0.948 to 0.987) | n/a | n/a | n/a |

![Latency and ATE per method on the Gazebo bag](media/benchmark_gazebo.svg)

In short, on this bag and in this session:
- **Accuracy:** glim_localization is 3 to 4 times more accurate (3.5 mm against 13 to 14 mm ATE, and 2.0 to 2.2 against 7 mm/m RPE), with either odometry: the CPU and GPU rows have the same ATE to the 0.1 mm shown, on this bag; that is not proof of equal accuracy elsewhere. All are in the millimeter range, far below what matters for most robots.
- **Latency, CPU odometry:** NDT answers in half the time at the median (18 to 20 ms against 40 ms; one NDT run without the IMU 22 ms), with twice the threads (NDT 4, glim_localization 2, each method's default). **No stall was measured** in the three runs (p95 44 ms, at most 45; max 48 to 51 ms). The earlier session, before [#142](https://github.com/atinfinity/glim_localization/pull/142), has 11, 11 and 12 stalls of 0.4 to 0.5 s (p95 203 ms, max 502 ms); a stall is defined in [its entry](progress/2026-12-01-gpu-benchmark.md). What was found about them is in [Not covered yet](#not-covered-yet). The latency covers only the scans with a pose.
- **Latency, GPU odometry:** 24 ms at the median and 26.5 ms at p95. **No periodic stall was measured:** the maximum (91 to 118 ms) is the first answered scan of each run, and after the first second no scan takes more than 45 ms. The median is above NDT's, which runs on the CPU.
- **CPU:** 124 ms of CPU time per scan for glim_localization on the CPU and 144 to 167 ms for NDT, that is 1.2 to 1.7 cores at 10 Hz, with each method's own thread defaults. With the GPU odometry it is 104 ms, and the GPU works on top of that (not measured as time).
- **Memory:** the peak on this 60 s bag is 805 MiB for glim_localization on the CPU against 97 MiB for NDT, but it is not a fixed footprint. glim_localization has about 90 MiB at activation, with the map loaded; its RSS is 741 to 758 MiB after 15 s and 775 to 787 MiB at the end, with drops of up to about 59 MiB from an earlier peak in between, without having settled. The growth is not the map, and what grows is not investigated. NDT stays at 82 to 98 MiB. With the GPU odometry the host RSS is 214 MiB at activation, 443 to 446 MiB after 15 s and 440 to 450 MiB at the end; the device memory (222 to 229 MiB) is not part of it.
- **Scans with a pose**, as measured: without a pose are 1.0 to 4.0 % of the scans for glim_localization on the CPU, 0.5 to 0.8 % on the GPU, and 1.0 to 5.2 % for NDT. Every method misses the first scan (stamp 0). NDT misses every scan from 0.1 s to 0.7 or 1.0 s in three of the six runs, a start-up burst: its log has one registration per pose, so it drops these scans before registration. Most other misses of all methods are spread over the run; a few NDT misses directly follow the burst.
- **The IMU** makes no difference to NDT's accuracy on this bag; it lowers its CPU time by 14 %.

> [!WARNING]
> **Do not read "Scans with a pose" or "Tracked share" as an advantage of the GPU odometry.** How many scans get no pose varies between runs. In an experiment with the CPU odometry on the same recording and host (the same day, 3 runs each) the node missed 9, 10 and 76 of 601 scans in the CPU image, and 30, 26 and 24 in the CUDA image, all of them lost before the node's callback with the default best effort subscription ([#129](https://github.com/atinfinity/glim_localization/issues/129)). In all six glim_localization runs of the session above, CPU and GPU, the node received exactly as many clouds as it answered. The GPU odometry was not an arm of that experiment, so there is no attribution either way: not to the GPU odometry, not to the image.

**On an NVIDIA Jetson** (Orin NX 16 GB, 40W, clocks fixed, fan at max, CPU image, commit `6ffb828`; not the host of the table above), `glim_localization_node` with the CPU odometry on the Gazebo room bag (the recording of the [arm64 stage entry](progress/2026-12-07-node-stage-breakdown-cpu-arm64.md), not the session of the table above, so the rows are not comparable) gave 3 of 3 `pass`. The latency median was 24.9 to 25.8 ms, p95 28.2 to 29.4 ms, CPU per scan 47.6 to 48.7 ms, peak RSS 805 to 818 MiB and ATE 2.5 mm. 20 more runs back to back did not change the time ([entry](progress/2026-12-08-jetson-cpu.md), [#231](https://github.com/atinfinity/glim_localization/issues/231)).

On the same board with the GPU odometry (Jetson image, `config/gpu`, commit `6812240`), the same bag gave 3 of 3 `pass`, each with the GPU seen working. The latency median was 16.6 to 16.7 ms, p95 18.4 ms, CPU per scan 25.6 to 25.7 ms, peak RSS 490 to 494 MiB and ATE 2.5 mm. The GPU allocations come from the shared system RAM and are not in the RSS; the system memory rose by 520 to 544 MiB, against 930 MiB for a CPU run in the same session. 20 more runs back to back did not change the time ([entry](progress/2026-12-08-jetson-gpu.md), [#319](https://github.com/atinfinity/glim_localization/issues/319)). A later session with the default fan profile instead of the fan at max (and a newer tree and remade inputs) kept the GPU means and medians within 1 % (latency median 16.5 to 16.7 ms); the hottest zone over the 20 runs was 61.8 C instead of 52.9 C ([entry](progress/2026-12-08-jetson-gpu-fan-default.md)).

## Results (changed maps)

The same four methods on maps that differ from the scene ([#111](https://github.com/atinfinity/glim_localization/issues/111)): one session (2026-12-01, commit `573454f`, the host of the table above), 4 maps x 4 methods x 3 runs, valid by the [rule fixed before it](#session-validity). The scans are those of one recording; only the map changes ([what each variant changes](sim_eval.md#map-changes-mapchange)). Median over the runs, with the range in brackets when the runs differ; "ATE max" is the largest error of a run, and "x `same`" is the median ATE RMSE divided by that of the same method on `same`. Every run is in the [progress entry](progress/2026-12-01-bench-changed-maps.md).

> [!NOTE]
> **Measured before [#142](https://github.com/atinfinity/glim_localization/pull/142)** (note of 2026-12-01). This table was not measured again. It is about outcomes and accuracy, and the trajectories of the offline replay with one thread are byte-identical with and without the cache ([entry](progress/2026-12-01-cpu-factor-cache.md)). The CPU rows ran with the shipped two threads, where the results can differ in the last bits.

![Top views of the four changed maps: same, added6, no_objects_added6, walls_only_two](media/benchmark_changed_maps_layout.svg)

| Map | Method | Outcomes | Tracked share | ATE trans RMSE [mm] | x `same` | ATE max [mm] | Not received | Received, no pose |
|---|---|---|---|---|---|---|---|---|
| same | glim_localization | 3 pass | 0.959 (0.947 to 0.971) | 3.5 | 1.00 | 8.6 (8.1 to 9.0) | 34 (18 to 38) | 0 |
| same | glim_localization (GPU) | 3 pass | 0.998 (0.998 to 1.000) | 3.4 (3.4 to 3.5) | 1.00 | 8.5 (8.5 to 8.9) | 2 (1 to 3) | 0 |
| same | NDT (IMU, default) | 3 pass | 0.995 (0.993 to 0.995) | 13.3 (13.2 to 13.3) | 1.00 | 30.1 (30.1 to 30.3) | n/a | n/a |
| same | NDT, no IMU | 3 pass | 0.997 (0.995 to 0.998) | 13.2 (13.1 to 13.2) | 1.00 | 27.3 (27.3 to 31.1) | n/a | n/a |
| added6 | glim_localization | 3 pass | 0.957 (0.948 to 0.978) | 3.8 (3.8 to 3.9) | 1.10 | 12.8 (11.7 to 13.1) | 26 (15 to 34) | 0 |
| added6 | glim_localization (GPU) | 3 pass | 0.990 (0.979 to 0.991) | 3.8 | 1.11 | 13.0 (12.3 to 13.1) | 8 (6 to 13) | 0 |
| added6 | NDT (IMU, default) | 3 pass | 0.997 (0.995 to 0.998) | 12.9 | 0.97 | 27.4 (27.4 to 29.9) | n/a | n/a |
| added6 | NDT, no IMU | 3 pass | 0.998 (0.991 to 0.998) | 12.6 (12.5 to 12.6) | 0.96 | 30.7 (29.1 to 30.7) | n/a | n/a |
| no_objects_added6 | glim_localization | 3 pass | 0.960 (0.959 to 0.962) | 4.4 (4.3 to 4.5) | 1.26 | 14.1 (13.3 to 17.1) | 24 (24 to 25) | 0 |
| no_objects_added6 | glim_localization (GPU) | 3 pass | 0.997 (0.997 to 0.998) | 4.5 | 1.30 | 16.4 | 3 (3 to 4) | 0 |
| no_objects_added6 | NDT (IMU, default) | 3 pass | 1.000 | 20.9 (20.9 to 21.0) | 1.58 | 42.3 (42.1 to 44.9) | n/a | n/a |
| no_objects_added6 | NDT, no IMU | 3 pass | 0.997 (0.995 to 0.997) | 20.7 | 1.57 | 48.2 (48.1 to 48.3) | n/a | n/a |
| walls_only_two | glim_localization | 3 pass | 0.985 | 3.1 (3.1 to 3.2) | 0.90 | 12.1 (11.2 to 12.2) | 10 (10 to 11) | 0 |
| walls_only_two | glim_localization (GPU) | 3 pass | 0.995 (0.991 to 0.995) | 3.2 | 0.92 | 11.7 (11.4 to 12.2) | 5 (4 to 6) | 0 |
| walls_only_two | NDT (IMU, default) | 3 inaccurate | 0.974 (0.974 to 0.979) | 36.6 (36.4 to 36.7) | 2.76 | 140.1 (138.6 to 140.1) | n/a | n/a |
| walls_only_two | NDT, no IMU | 3 inaccurate | 0.969 (0.964 to 0.969) | 57.2 (54.2 to 57.2) | 4.35 | 336.0 (334.7 to 336.0) | n/a | n/a |

![ATE per map and method on the changed maps, NDT inaccurate on walls_only_two](media/benchmark_changed_maps.svg)

What it shows:
- **glim_localization, with either odometry, passes on all four maps:** the largest error of any run is 17 mm, and the ATE RMSE is 0.9 to 1.3 times its value on `same`.
- **The NDT baseline passes on three maps, and is `inaccurate` on `walls_only_two` in 3 of 3 runs, with and without the IMU.** It breaks the 0.1 m limit, not the 1 deg one (at most 0.31 deg): 9 or 10 poses with the IMU (18.8 to 19.7 s, up to 0.140 m), and 16 to 18 without it (18.4 to 19.9 s and 23.1 to 23.2 s, up to 0.336 m), of about 580. It is not lost: the last bad pose is at 19.7 s (23.2 s without the IMU), and the rest are within the limits (the largest after it is 0.094 m).
- **The prediction was wrong there.** It was that every method passes on every map, with an ATE within about twice its value on `same`. It holds in 14 of the 16 cells (at most 1.6 times); on `walls_only_two` the NDT rows are `inaccurate`, at 2.8 and 4.4 times.

What it does not show:
- **Why** NDT is inaccurate there. The error is largest along one axis (-x) while the robot passes one part of the path; nothing was tried to explain it.
- **A ranking, or anything outside this case:** one small room, one recording, 3 runs, the exact initial pose, slow planar motion, almost noise-free scans. The baseline's settings (1.0 m NDT resolution, 0.2 m scan voxel, at most 35 iterations and the rest) are its defaults and were not tuned ([below](#fairness)); whether another setting passes is not known.
- **Timing:** no latency, CPU or memory is claimed from the changed maps.
- **Differences in "Tracked share" and "Not received"** say nothing about accuracy or the odometry: all scans that glim_localization received got a pose ("Received, no pose" is 0 in all 24 runs), so its missing scans were lost before its callback ([#129](https://github.com/atinfinity/glim_localization/issues/129)). The baseline has no such count. See the warning in the section above.

## Results (a map built by GLIM)

The same four methods in the Gazebo yard, on a map that GLIM itself built ([#147](https://github.com/atinfinity/glim_localization/issues/147)): one session (2026-12-02, 00:29 to 01:25 JST, commit `eeef24a`, the host of the table above), 3 maps, 3 runs per cell, valid by the [rule fixed before it](#session-validity). The scans are those of one 60 s lap; only the map changes. Each map is judged [in its own frame](#prepared-maps): the ground truth is moved, the map is not.

| Map | What | Submaps or tiles | Points | Tiles used per frame, sampled at about 1 Hz (min to max, median) |
|---|---|---|---|---|
| `sdf` (control) | sampled from the world file, compiled, frame `world` | 6 | 589532 | 1 to 3, 2 |
| `dump_pcd` | the cloud exported from `dump`, compiled, frame `map` | 6 | 158085 | 1 to 4, 2 |
| `dump` | the map directory as GLIM wrote it, frame `map` | 10 | 194691 | 5 to 5, 5 |

![Top-view point density of the sdf, dump_pcd and dump maps, ground left out](media/benchmark_glim_map_layout.svg)

The map's own error is reported apart: the mapper's trajectory against the ground truth of its recording, after the fit of the frame, is 23.4 mm RMSE and 69.6 mm at most (2019 of 2019 poses). It is the error of that trajectory, not of every map point, and it is not subtracted from the ATE below. The map of this table is the **third** mapping recording; the first two failed the same gate of the fit ([entry](progress/2026-12-01-sim-dump-map.md)). Every run and the predictions made before are in the [progress entry](progress/2026-12-02-bench-glim-map.md).

> [!NOTE]
> Read the rows only against each other. It is another world, recording and session than the tables above, so the numbers cannot be compared with them. Median over the runs, with the range in brackets when the runs differ. The GPU row uses the CUDA image and the GPU besides the CPU; the hardware note of the first table applies. The load before a run was 0.31 to 0.99 (1 min).

| Map | Method | Outcomes | Tracked share | ATE trans RMSE [mm] | ATE max [mm] | ATE rot RMSE [deg] | Latency median [ms] | Latency p95 [ms] | Latency max [ms] | CPU per scan [ms] | Peak RSS [MiB] | Peak GPU memory [MiB] | Not received | Received, no pose |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| sdf | glim_localization | 3 pass | 0.964 (0.960 to 0.972) | 3.8 | 8.3 (8.3 to 8.7) | 0.029 | 40.0 (39.6 to 40.1) | 45.4 (44.4 to 46.4) | 51.3 (47.8 to 51.6) | 122.9 (122.5 to 124.2) | 885 (835 to 887) | n/a | 23 (18 to 24) | 0 |
| sdf | glim_localization (GPU) | 3 pass | 0.995 (0.995 to 0.998) | 3.8 | 8.7 | 0.029 | 24.0 (24.0 to 24.1) | 29.0 (28.4 to 29.0) | 152.7 (150.5 to 154.1) | 104.2 (104.2 to 104.5) | 580 (578 to 587) | 254 (254 to 257) | 4 (2 to 4) | 0 |
| sdf | NDT (IMU, default) | 3 pass | 0.993 (0.955 to 0.995) | 14.4 (14.3 to 14.5) | 24.5 (24.5 to 25.0) | 0.050 (0.049 to 0.050) | 29.3 (29.1 to 30.3) | 33.8 (33.8 to 34.3) | 38.7 (36.2 to 42.0) | 164.3 (159.0 to 164.7) | 120 (120 to 121) | n/a | n/a | n/a |
| sdf | NDT, no IMU | 3 pass | 0.991 (0.990 to 0.995) | 13.8 (13.8 to 13.9) | 28.9 (28.9 to 29.0) | 0.054 (0.052 to 0.056) | 28.2 (27.9 to 28.3) | 34.4 (34.2 to 34.5) | 41.9 (41.3 to 42.3) | 201.4 (200.7 to 201.5) | 120 | n/a | n/a | n/a |
| dump_pcd | glim_localization | 3 pass | 0.967 (0.960 to 0.986) | 11.7 | 24.5 (24.3 to 24.5) | 0.101 (0.100 to 0.101) | 37.7 (37.5 to 37.8) | 43.7 (42.9 to 44.0) | 51.5 (48.0 to 51.6) | 121.0 (120.3 to 123.0) | 841 (826 to 850) | n/a | 21 (9 to 24) | 0 |
| dump_pcd | glim_localization (GPU) | 3 pass | 0.995 (0.985 to 0.998) | 11.8 (11.7 to 11.8) | 24.5 (24.3 to 24.5) | 0.101 (0.100 to 0.101) | 24.5 (24.5 to 24.7) | 29.3 (28.9 to 29.6) | 91.7 (62.3 to 93.8) | 104.7 (103.9 to 105.0) | 442 (441 to 443) | 222 (222 to 225) | 4 (3 to 10) | 0 |
| dump_pcd | NDT (IMU, default) | 3 pass | 0.997 (0.997 to 0.998) | 17.8 (17.7 to 17.8) | 37.6 (37.6 to 38.0) | 0.117 (0.116 to 0.118) | 27.6 (27.3 to 27.9) | 30.8 (30.5 to 31.4) | 34.9 (33.9 to 35.6) | 159.3 (158.8 to 160.8) | 96 (94 to 96) | n/a | n/a | n/a |
| dump_pcd | NDT, no IMU | 3 pass | 0.990 (0.988 to 0.993) | 17.6 | 37.3 (37.3 to 38.3) | 0.113 (0.113 to 0.118) | 25.8 (25.7 to 26.0) | 31.0 (30.7 to 31.0) | 38.3 (38.3 to 39.1) | 189.3 (188.5 to 192.1) | 95 (93 to 95) | n/a | n/a | n/a |
| dump | glim_localization | 1 pass, 2 incomplete: transport loss | 0.898 (0.874 to 0.912) | not given | not given | not given | 62.1 (60.6 to 63.2) | 77.0 (76.5 to 79.0) | 89.1 (89.0 to 93.6) | 149.0 (148.7 to 153.8) | 1164 (1156 to 1189) | n/a | 62 (53 to 74) | 0 |
| dump | glim_localization (GPU) | 3 pass | 0.995 (0.988 to 0.997) | 13.8 | 30.6 (30.4 to 30.6) | 0.125 | 25.8 (25.6 to 26.0) | 30.2 (30.0 to 30.9) | 102.3 (72.5 to 103.9) | 105.4 (105.4 to 105.8) | 508 (504 to 509) | 286 (254 to 286) | 4 (3 to 8) | 0 |
| dump | NDT (IMU, default) and no IMU | not run: NDT takes one point cloud, not a GLIM map directory; the dump_pcd rows are its cloud, exported and compiled | - | - | - | - | - | - | - | - | - | - | - | - |

![ATE and latency per map and method on the control and the maps built by GLIM; the outlined bar of glim_localization on dump is from another session; NDT was not run on dump](media/benchmark_glim_map.svg)

> [!WARNING]
> **glim_localization with the CPU odometry on `dump` is 1 `pass` and 2 `incomplete: transport loss`, so this cell has no accuracy number** (the accuracy of a cell is given only when every run of it tracked). The node got no cloud for 74, 53 and 62 of the 601 scans; every scan it received got a pose (0 without). The tracked share is 0.874, 0.912 and 0.898 (the limit of a complete run is 0.90 of the scans answered). A later session on the same host and maps (commit `485552e`, this one `eeef24a`), arm S of the [scan loss arms](#scan-loss-arms) (the shipped settings), had 3 `pass` on `dump` with 13.9 mm (13.8 to 13.9); the chart shows that value as an outlined bar, marked as another session.

What it shows:
- **glim_localization on a map built by GLIM** passes 9 of 9 runs of the GPU odometry and 7 of 9 of the CPU odometry over the three maps; the two that do not are the `dump` runs of the warning. No run of any method is `diverged`, `stopped` or `inaccurate`.
- **The error on a map of this origin is larger than on the map sampled from the world:** GPU odometry 3.8 mm on `sdf`, 11.8 mm on `dump_pcd`, 13.8 mm on `dump`; CPU odometry 3.8 and 11.7 mm; NDT 14.4 and 13.8 mm on `sdf`, 17.8 and 17.6 mm on `dump_pcd`. What in the map (its trajectory error, its points, its density) makes the difference is not separated.
- **The map as GLIM wrote it costs the CPU odometry more:** median latency 62 ms against 38 ms on `dump_pcd` and 40 ms on `sdf`, 149 ms of CPU per scan against 121 and 123 ms, peak RSS 1164 MiB against 841 and 885 MiB. The GPU odometry: 25.8 ms against 24.5 and 24.0 ms, 105 against 105 and 104 ms of CPU, 508 against 442 and 580 MiB host RSS. The largest latency of the CPU odometry on `dump` is 94 ms (p95 76.5 to 79.0 ms): **no answered scan took more than the 100 ms period**. The maximum of the GPU odometry is in the first answered scan of each run.
- **The tiles used** are 5 in every sample of `dump` (the shipped limit `map_max_submaps` 5), and 1 to 4 on the compiled maps. The [tile count warning](maps.md) was logged for the two compiled maps in every run, and for `dump` in none (it is for compiled maps only).

What it does not show:
- **Why the CPU cell of `dump` lost 53 to 74 scans.** (Followed up in [Scan loss arms](#scan-loss-arms), [#159](https://github.com/atinfinity/glim_localization/issues/159): undecided by its rule; reliable QoS received every cloud.) The scans did not reach the callback of the node; whether the mechanism is that of [#129](https://github.com/atinfinity/glim_localization/issues/129) was not tested. They come in single scans over the whole run (two pairs in run 1 and one in run 2, the rest single), with fewer in the last 10 s, and mostly not the same scans in the three runs (they share 5 to 10 scans pairwise, about what chance gives), and the median latency of the scan before a gap is no more than 3 ms above that of the others. The cell is also the slowest and uses the most CPU of all glim_localization cells; loss and cost were not separated, and no other QoS or setting was run. The GPU cell lost 3 to 8 and the CPU cells of the other maps 9 to 24.
- **A ranking, or real maps:** one yard, one recording, one map, the exact initial pose, 3 runs, almost noise-free scans, the defaults of both packages. Nothing is said about maps of real data ([#5](https://github.com/atinfinity/glim_localization/issues/5)), the quality of GLIM's mapping, or a map with a larger frame offset than this one (26.4 m, tilt 0.18 deg, yaw about 0: a wrong yaw is not exercised). NDT's IMU gravity is fixed in the map frame ([entry](progress/2026-12-01-bench-reference-per-map.md)), so the tilt can affect its IMU row; the effect was not measured.
- **"Not received" and "Tracked share"** as in [the warning above](#results-gazebo-bag): no advantage of an odometry is read from them, [#129](https://github.com/atinfinity/glim_localization/issues/129).

Which form of a map built by GLIM to load at run time, with these results and their limits, is in [What to load at run time](getting_started.md#what-to-load-at-run-time).

## Results (wrong initial pose)

The four methods of the first table, each started from a [wrong initial pose](#wrong-initial-poses) ([#145](https://github.com/atinfinity/glim_localization/issues/145)): one session (2026-12-02, 06:33 to 08:37 JST, commit `dfd0832`, the host of the first table), the room recording and map of the [first table](#results-gazebo-bag), 6 cases, 3 runs per cell, 72 runs, valid by the [rule fixed before it](#session-validity). Nothing was tuned: the yaw search of glim_localization is off, as shipped, and the defaults of the baseline have no search. The predictions made before the session and every run are in the [progress entry](progress/2026-12-02-bench-init-offset-results.md).

> [!WARNING]
> **With the initial pose 1 m off in y, glim_localization is `wrong` in all 6 runs (CPU and GPU), where both NDT rows recover in 3 of 3.** All 6 runs end 2.51 m off in y with the rotation right to 0.1 deg, and no pose of any of them is within 0.1 m. With 2 m off in x it is the other way round: glim_localization recovers in 6 of 6 runs and NDT is `wrong` in 6 of 6.

![The room with the path and the start pose of each wrong-initial-pose case](media/benchmark_wrong_init_layout.svg)

"Recovery" counts the runs by outcome ([definition](#wrong-initial-poses)): 0.1 m and 1 deg, at most 25 s to settle, to the end of the bag. Median over the runs, with the range in brackets when the runs differ; "Settled at" is of the recovered runs only. "Final error" is the error of the last published pose, whenever that was.

| Case | Method | Recovery | Settled at [s] | First pose at [s] | Final error [m] | Tracked share |
|---|---|---|---|---|---|---|
| `exact` | glim_localization | 3 recovered | 0.1 | 0.1 | 0.00 | 0.974 (0.966 to 0.990) |
| `exact` | glim_localization (GPU) | 3 recovered | 0.1 | 0.1 | 0.00 | 0.997 (0.986 to 0.998) |
| `exact` | NDT (IMU, default) | 3 recovered | 0.1 (0.1 to 0.8) | 0.1 (0.1 to 0.8) | 0.01 | 0.995 (0.995 to 0.997) |
| `exact` | NDT, no IMU | 3 recovered | 0.1 | 0.1 | 0.01 | 0.990 (0.990 to 1.000) |
| `x_0p5` | glim_localization | 3 recovered | 0.2 | 0.1 | 0.00 | 0.957 (0.936 to 0.997) |
| `x_0p5` | glim_localization (GPU) | 3 recovered | 0.2 | 0.1 | 0.00 | 0.998 (0.993 to 1.000) |
| `x_0p5` | NDT (IMU, default) | 3 recovered | 0.1 | 0.1 | 0.01 (0.01 to 0.02) | 0.993 (0.991 to 0.993) |
| `x_0p5` | NDT, no IMU | 3 recovered | 0.1 | 0.1 | 0.01 | 0.991 (0.990 to 1.000) |
| `x_2` | glim_localization | 3 recovered | 0.6 (0.6 to 0.9) | 0.1 | 0.00 | 0.976 (0.962 to 0.995) |
| `x_2` | glim_localization (GPU) | 3 recovered | 0.6 (0.6 to 0.9) | 0.1 | 0.00 | 0.988 (0.985 to 0.993) |
| `x_2` | NDT (IMU, default) | 3 wrong | n/a | 0.1 (0.1 to 0.8) | 2.54 (2.54 to 4.22) | 0.000 |
| `x_2` | NDT, no IMU | 3 wrong | n/a | 0.1 | 2.53 | 0.000 |
| `y_1` | glim_localization | 3 wrong | n/a | 0.1 | 2.51 | 0.000 |
| `y_1` | glim_localization (GPU) | 3 wrong | n/a | 0.1 | 2.51 | 0.000 |
| `y_1` | NDT (IMU, default) | 3 recovered | 0.1 | 0.1 | 0.01 | 0.993 (0.990 to 0.998) |
| `y_1` | NDT, no IMU | 3 recovered | 0.7 (0.1 to 0.8) | 0.7 (0.1 to 0.8) | 0.01 | 0.997 (0.997 to 1.000) |
| `yaw_30` | glim_localization | 2 recovered, 1 stopped | 8.8 (8.0 to 9.6) [2 of 3 runs] | 0.1 | 0.00 (0.00 to 17.60) | 0.831 (0.000 to 0.855) |
| `yaw_30` | glim_localization (GPU) | 3 recovered | 9.6 (9.4 to 9.6) | 0.1 | 0.00 | 0.867 (0.861 to 0.869) |
| `yaw_30` | NDT (IMU, default) | 1 recovered, 1 stopped, 1 wrong | 1.8 [1 of 3 runs] | 0.1 (0.1 to 0.8) | 6.33 (0.01 to 7.30) | 0.000 (0.000 to 0.991) |
| `yaw_30` | NDT, no IMU | 2 stopped, 1 wrong | n/a | 0.1 (0.1 to 0.8) | 6.30 (3.53 to 8.96) | 0.000 |
| `cross_x0p5_yaw10` | glim_localization | 3 recovered | 0.3 | 0.1 | 0.00 | 0.981 (0.962 to 0.991) |
| `cross_x0p5_yaw10` | glim_localization (GPU) | 3 recovered | 0.3 | 0.1 | 0.00 | 0.995 |
| `cross_x0p5_yaw10` | NDT (IMU, default) | 3 recovered | 0.1 | 0.1 | 0.01 (0.01 to 0.02) | 0.997 (0.993 to 0.998) |
| `cross_x0p5_yaw10` | NDT, no IMU | 3 recovered | 0.1 (0.1 to 0.6) | 0.1 (0.1 to 0.4) | 0.01 | 0.985 (0.981 to 1.000) |

![Recovered runs of 3 per wrong initial pose and method](media/benchmark_wrong_init.svg)

What it shows:
- **No method recovers in every case.** Over the five cases with an offset: glim_localization 11 of 15 runs, with the GPU 12 of 15, NDT with IMU 10 of 15, without 9 of 15 (counts of this set of cases, which was chosen; not a success rate).
- **Small offsets** (`x_0p5`, `cross_x0p5_yaw10`) and `exact`: 36 of 36 runs recover.
- **`x_2`:** glim_localization recovers in 6 of 6. Five of the 6 NDT runs end 2.53 m to 2.54 m off in x, further than the 2 m they started from, and one (with IMU, run 2) ends 4.22 m off on the other side, after one single pose within the limits 1.2 s into the bag.
- **`y_1`:** the warning above. The final error is 2.51 m in y, further than the 1 m start, and the same in 6 of 6 runs. The [offline evaluation](progress/2026-11-30-sim-offset-sweep.md) of glim_localization has 2.50 m for this case.
- **`yaw_30`:** glim_localization 2 recovered and **1 stopped** (run 1 published nothing after 16.6 s, 17.6 m from the ground truth, the node still up); with the GPU 3 recovered; NDT with IMU 1 recovered, 1 `wrong`, 1 stopped; without IMU 1 `wrong`, 2 stopped. With n = 3 this is no rate, and the 2 of 3 against 3 of 3 of the two odometries is not a CPU and GPU difference.
- The recovered runs of `yaw_30` of both odometries are still `diverged` in the existing classifier (from 2 s on, more than 1 m or 10 deg: they settle at 8.0 to 9.6 s), so the two labels do not contradict. NDT run 1 settles at 1.8 s and is `pass`.

What it does not show:
- **A speed comparison.** "Settled at" is the time of the first pose after the last bad one. glim_localization publishes the initial pose itself at 0.1 s, NDT's first pose is at 0.1 to 0.8 s and is not the given one (in `x_2` it is 2.48 m off after a start 2 m off in 5 of 6 runs), so the column is not like for like between the methods.
- **Why** a case fails, for any method: no cause was measured.
- **A ranking, a rate or the size of the basin:** one room, one trajectory, 3 runs, 5 offsets that were chosen with the offline results of glim_localization known and none of the NDT known, the defaults of both packages. Other rooms, offsets and settings (the yaw search, a larger search of the baseline) were not run.

## Results (degenerate corridor)

The four methods in the [corridor world and its control](sim_eval.md#corridor) ([#145](https://github.com/atinfinity/glim_localization/issues/145)): a 207.5 m corridor between plain walls, and the same corridor with a pillar every 10 m. One session per world (2026-12-03, 04:34 to 05:54 JST, commit `e205a5f`, the host of the first table), shipped defaults with 50 m tiles, 3 runs per method, both sessions valid by the [rule fixed before them](progress/2026-12-02-sim-corridor-readings.md#session-validity-fixed-before-the-session), with two deviations stated in the [progress entry](progress/2026-12-03-sim-corridor-results.md#validity) (an idle container of another project, declared as expected; images rebuilt from the same commit). The readings are rule v1 of the [corridor entry](progress/2026-12-02-sim-corridor.md#rule-fixed-before-the-first-recording) from `corridor_readings.py`; e_x is the error along the corridor, phase B is where only the two side walls are within the 50 m range of the LiDAR, C is where the end wall is.

> [!WARNING]
> **glim_localization diverges in the control too, where both NDT rows hold.** With pillars on the walls, all 6 glim_localization runs (CPU and GPU) are `diverged`, 9.7 to 75.8 m off along the corridor in phase B, and none recovers in C; NDT stays within 0.45 m (rule v1: holds, 3 of 3 each) and is `inaccurate` only by the 0.1 m limit of `pass`. Up to x = 92 to 95 m (74 m in 2 GPU runs) the node follows the offline replay of the first look, which recovers; then it does not. That recovery is one favourable draw of the random grid sampler: redrawn one-thread replays recover in 2 of 10 and leave the first look at x 73 to 75 m or 92 to 95 m, the same places as the node runs ([#181](https://github.com/atinfinity/glim_localization/issues/181), [#183](https://github.com/atinfinity/glim_localization/issues/183)).

![Top views of the plain corridor and its control with phases A, B, C and the 50 m LiDAR range](media/benchmark_corridor_layout.svg)

Median over the runs, range in brackets when they differ. "Pose share of B" is the share of the clouds of phase B with a pose; it is the node's "silent" reading, which sees LOST (no pose) but not DEGRADED.

| World | Method | Outcomes | Tracked share | max \|e_x\| in B [m] | max \|e_x\| last 5 s [m] | Pose share of B | Recovers in C |
|---|---|---|---|---|---|---|---|
| corridor | glim_localization | 3 diverged | 0.266 (0.256 to 0.274) | 32.7 (28.5 to 67.1) | 67.1 (59.8 to 94.7) | 0.980 (0.970 to 0.997) | 0 of 3 |
| corridor | glim_localization (GPU) | 3 diverged | 0.273 (0.269 to 0.274) | 22.3 (21.3 to 22.8) | 51.0 (41.2 to 52.0) | 0.993 (0.990 to 0.995) | 0 of 3 |
| corridor | NDT (IMU, default) | 3 diverged | 0.518 (0.516 to 0.518) | 14.7 (14.1 to 23.3) | no pose | 0.995 (0.993 to 0.997) | 0 of 3 |
| corridor | NDT, no IMU | 3 diverged | 0.263 (0.260 to 0.263) | 129.7 | 155.9 | 0.995 (0.993 to 0.998) | 0 of 3 |
| control | glim_localization | 3 diverged | 0.271 (0.269 to 0.274) | 31.5 (9.7 to 31.7) | 30.2 (2.5 to 31.5) | 0.997 (0.988 to 0.998) | 0 of 3 |
| control | glim_localization (GPU) | 3 diverged | 0.272 (0.268 to 0.275) | 57.0 (31.8 to 75.8) | 63.4 (40.9 to 130.9) | 0.984 (0.970 to 0.993) | 0 of 3 |
| control | NDT (IMU, default) | 3 inaccurate, ATE 31.6 mm | 0.993 (0.991 to 0.994) | 0.099 | 0.029 | 0.995 (0.992 to 0.997) | 3 of 3 |
| control | NDT, no IMU | 3 inaccurate, ATE 45.5 mm | 0.970 (0.958 to 0.975) | 0.448 (0.448 to 0.450) | 0.052 (0.044 to 0.052) | 0.985 (0.984 to 0.998) | 3 of 3 |

![Max |e_x| in phase B per world and method, log scale, with the 0.5 m line of rule v1](media/benchmark_corridor.svg)

What it shows:
- **Every method drifts silently in the plain corridor** (rule v1 "drifts" in 12 of 12 runs, cross errors at most 0.005 m and 0.04 deg, at least 0.970 of the B clouds with a pose), and none recovers in C. NDT with the IMU has the lowest median (14.7 m; range 14.1 to 23.3 m, which overlaps the GPU row's 21.3 to 22.8 m), and publishes no pose after 106 to 112 s; NDT without the IMU stops at x = 50.1 m and stays there.
- **Not attributed to the corridor**, by the rule: no method is `pass` 3 of 3 in the control.
- **glim_localization in both worlds** starts to drift in phase A at the place the offline replay did (x 56 m in the corridor, 66 m in the control), not at the start. The predictions for it (0.2 to 5 m over B, recovery in C, a speed dip effect below 0.5 m) are missed; 5 of the 10 predicted items are missed ([table](progress/2026-12-03-sim-corridor-results.md#against-the-predictions-fixed-before-the-first-recording)).

What it does not show:
- **Why** the node leaves the replay in the control. They differ in threads (2 against 1), real-time input, CPU architecture and, for one row, the odometry; the tiles per frame are not recorded on the node. Examined offline later: two preprocess threads and the clouds the node lost each change the draw of the random grid sampler, and most draws fail ([progress entry](progress/2026-12-03-node-vs-replay-control.md), [redraw entry](progress/2026-12-03-sampler-redraw.md)).
- Anything about one-tile maps or other tilings, real corridors, or other speeds: one world pair, one session per world, 50 m tiles, 3 runs per method.

### Map voxel resolutions option

The [option](maps.md#map-voxel-resolutions) `map_voxel_resolutions` [0.25, 0.5, 1.0] ("X2", nothing else changed) in both worlds ([#187](https://github.com/atinfinity/glim_localization/issues/187)): one session on the same host (2026-12-03 21:26 to 2026-12-04 01:30 JST, commit `2ccdc76`), with a plan, lines and predictions fixed before any run, every block that ran valid or complete. The driver marked a first P1 attempt void (no `host.json`): it stopped on a driver bug before any run, and is treated as a non-run, decided before any result was read; under the literal rule the P1 that ran is its single rerun, and it was valid. Either reading gives the same numbers. One idle container of the owner was declared as expected, as above; the other deviations are in the [progress entry](progress/2026-12-04-control-host-session.md#deviations). A run counts when it recovers in C and max |e_x| over B <= 0.5 m (rule v1). The lines of the issue apply to the control only; the plain corridor is reported, not judged.

> [!IMPORTANT]
> X2 rows are an **option**, not the shipped default. The shipped default rows stay as they are: the node rows in the table above (0 of 3 in the control on the CPU and on the GPU), and the replay rows below.

**Offline replay**, the 10 drop sets of [#183](https://github.com/atinfinity/glim_localization/issues/183) per world, one replay at a time. T1 has every thread count at 1; T2 has two preprocess threads. K counts the replays that recover in C, K_B those that also stay within 0.5 m over B. The time is the median preprocess plus odometry per frame, against one replay of the undropped control with the shipped levels on the same odometry and threads. The Mac rows come from the [step-1 entry](progress/2026-12-03-control-drift-step1.md); their times are not comparable with the host times.

| World | Levels | Odometry | Threads | K | K_B | Worst max \|e_x\| in B [m] | Spread of e_x at the end of A [m] | Time [ms] (ratio) |
|---|---|---|---|---|---|---|---|---|
| control | shipped | CPU (Mac, arm64, [#183](https://github.com/atinfinity/glim_localization/issues/183)) | T1 | 2 of 10 | 0 of 10 | 75.84 | 0.373 | 13.09 (Mac) |
| control | shipped | CPU (Mac, arm64, [#183](https://github.com/atinfinity/glim_localization/issues/183)) | T2 | 0 of 10 | 0 of 10 | 76.01 | 0.360 | 11.34 (Mac) |
| control | shipped | GPU | T1 | 0 of 10 | 0 of 10 | 77.97 | 0.373 | 11.45 |
| control | shipped | GPU | T2 | 1 of 10 | 0 of 10 | 71.98 | 0.365 | 9.03 |
| control | X2, option | CPU | T1 | 10 of 10 | 10 of 10 | 0.13 | 0.007 | 21.17 (1.03x) |
| control | X2, option | CPU | T2 | 10 of 10 | 10 of 10 | 0.13 | 0.004 | 18.93 (0.98x) |
| control | X2, option | GPU | T1 | 10 of 10 | 10 of 10 | 0.13 | 0.007 | 11.90 (1.06x) |
| control | X2, option | GPU | T2 | 10 of 10 | 10 of 10 | 0.13 | 0.005 | 9.58 (1.07x) |
| corridor | X2, option | CPU | T1 | 0 of 10 | 0 of 10 | 21.33 | 1.432 | 20.60 |
| corridor | X2, option | CPU | T2 | 0 of 10 | 0 of 10 | 18.48 | 1.152 | 18.41 |
| corridor | X2, option | GPU | T1 | 0 of 10 (one LOST) | 0 of 10 | 14.94 | 1.178 | 11.62 |
| corridor | X2, option | GPU | T2 | 1 of 10 | 0 of 10 | 9.58 | 0.825 | 9.40 |

**Node**, `scripts/sim_benchmark.sh` with 5 runs per method and the shipped threads; X2 is set in the CPU and the GPU odometry config. "Reliable" is the CPU odometry with `points_qos` reliable; it does not exist for the GPU odometry.

| World | Method | Runs that count | max \|e_x\| in B [m] | Outcomes | Peak GPU memory [MiB] |
|---|---|---|---|---|---|
| control | glim_localization, X2, option | 5 of 5 | 0.127 (0.109 to 0.139) | 5 inaccurate | n/a |
| control | glim_localization, X2, option, `points_qos` reliable | 5 of 5 (3 of 3 judged) | 0.115 (0.115 to 0.118) | 5 inaccurate | n/a |
| control | glim_localization (GPU), X2, option | 5 of 5 | 0.116 (0.109 to 0.119) | 5 inaccurate | 254 (251 to 257) |
| control | NDT (IMU, default) | 5 of 5 | 0.099 | 5 inaccurate | n/a |
| corridor | glim_localization, X2, option | 0 of 5 | 7.0 (5.4 to 10.1) | 5 diverged | n/a |
| corridor | glim_localization, X2, option, `points_qos` reliable | 0 of 5 (2 recover in C) | 5.5 (4.4 to 7.3) | 5 diverged | n/a |
| corridor | glim_localization (GPU), X2, option | 0 of 5 | 13.8 (7.4 to 14.6) | 5 diverged | 254 (250 to 330) |
| corridor | NDT (IMU, default) | 0 of 5 | 14.5 (10.9 to 28.4) | 5 diverged | n/a |

![K_B of 10 in replay with the shipped levels and X2, and max |e_x| in B of the node with X2](media/benchmark_voxel_option.svg)

What it shows:
- **In the control, X2 passes the lines of the issue on the CPU odometry in replay and in the node** (K_B 10 of 10 at both thread counts, spread at most 0.007 m, 0.98x to 1.03x the time; 5 of 5 shipped-QoS and 3 of 3 reliable node runs). On the GPU odometry it passes in replay (1.06x and 1.07x the time; the GPU map tiles peak at 1.20x the memory, the device at about the same) and meets the shipped-QoS half in the node.
- **The shipped levels fail the control on the GPU replay too** (K_B 0 of 10 at both thread counts), as on the CPU.
- **In the plain corridor no X2 replay or node run counts** (reported, not judged), and NDT drifts too. The X2 node runs start to drift at about x = 58 m, NDT at x = 114.5 m.

What it does not show:
- **A pass of the GPU node:** its reliable runs were not run, since the reliable arm exists for the CPU odometry only.
- **X2 as a default:** the default stays because of the [yaw search](progress/2026-12-03-yaw-search-map-levels.md), which this session did not test. The yard and room checks of X2 were CPU replays on a Mac.
- Anything beyond one world pair, one recording per world, 50 m tiles and one host.

A4 ([0.25, 0.5, 1.0, 2.0], which keeps the 2.0 m level) was checked as a default candidate in [#196](https://github.com/atinfinity/glim_localization/issues/196) and failed gate M4 (yaw search, which covers the full robustness suite) on the Mac, so the default stays and no host session was run ([progress entry](progress/2026-12-04-map-levels-a4-step1.md)).

## Results (fast rotation)

The four methods on the [fast rotation world](sim_eval.md#fast-rotation) ([#145](https://github.com/atinfinity/glim_localization/issues/145)): the yard with a ladder of yaw rates, 0.5, 1, 2 and 3 rad/s, each step a spin in place (one full turn) and a shake while driving (2 cycles in 2 s, the rate reversing every 0.5 s). One session (2026-12-04, 00:25 to 01:05 JST, commit `2ccdc76`, the host of the first table), shipped defaults, 3 runs per method, valid by the [rule fixed before it](progress/2026-12-02-sim-rotation-readings.md#session-validity-fixed-before-the-session). The recording was made again on the host with the first-look settings, since the first-look one was gone (`check_data.py` passes; deviation D3), and one idle container of the owner was declared as expected; both are in the [progress entry](progress/2026-12-04-sim-rotation-results.md#deviations). The readings are the [rule fixed before the first recording](progress/2026-12-02-sim-rotation.md#rule-fixed-before-the-first-recording), from `rotation_readings.py`: a step holds when the burst (spin and shake) stays below 0.3 m and 3 deg with at least 95 % of its scans posed, and the last 2 s of the hold and of the cruise are within 0.1 m and 1 deg, with a pose in each; the first break is the lowest rate that does not hold; a ladder is attributed to the rate only if step 1 holds in 3 of 3 runs.

> [!NOTE]
> **Not deskewing.** The scans are instantaneous, so there is no motion distortion: this case tests large rotations between scans (up to about 17 deg per scan at 3 rad/s), rate reversals and the initial guess of each method. The IMU has no bias, so the methods that use it get an almost perfect gyro.

![The yard of the fast rotation runs with the path, where each step happens, and the yaw rate over time](media/benchmark_fast_rotation_layout.svg)

Median over the runs, range in brackets when they differ. The step 4 burst max is the maximum over the runs.

| Method | Outcomes | First break per run [rad/s] | Step 1 holds | Attributed | Step 4 burst max [m / deg] | Steps that recover | Not received |
|---|---|---|---|---|---|---|---|
| glim_localization | 3 pass | none, 0.5, none | 2 of 3 | no | 0.0050 / 0.025 | every step, 3 of 3 runs | 28 (26 to 49) |
| glim_localization (GPU) | 3 pass | none, none, none | 3 of 3 | yes | 0.0055 / 0.023 | every step, 3 of 3 runs | 13 (8 to 24) |
| NDT (IMU, default) | 3 pass | none, none, none | 3 of 3 | yes | 0.0168 / 0.110 | every step, 3 of 3 runs | n/a |
| NDT, no IMU | 3 diverged | 2, 2, 2 (in the shake) | 3 of 3 | yes | after a break | steps 1 and 2 only, 3 of 3 runs | n/a |

![First break per run and the step 4 burst max per method on the fast rotation world](media/benchmark_fast_rotation.svg)

What it shows:
- **glim_localization (CPU and GPU) and NDT with the IMU keep the pose at every rate**: no burst error above 0.021 m and 0.13 deg in any step of any run.
- **NDT without the IMU loses the pose in the shake at 2 rad/s** in 3 of 3 runs (run 1 4.88 m / 13.7 deg, run 3 1.27 m / 14.7 deg; run 2, 0.23 m / 17.1 deg with 0.952 of the scans posed, 79 of 83 with 79 needed, is silent exactly at the bound), publishes no pose in the cruise after it, and ends `diverged`.
- **The CPU row is not attributed.** Its run 2 breaks at 0.5 rad/s by the posed share alone (0.941, 0.938 and 0.940 in steps 1 to 3, against 0.95), with errors below 0.01 m and 0.04 deg. That run lost 49 clouds before the callback under the shipped QoS ([#129](https://github.com/atinfinity/glim_localization/issues/129)), and no received cloud was left without a pose. By the rule the break stands and the ladder is reported, not attributed. GPU run 1 held step 2 exactly at the bound (138 of 145, 138 needed; one more lost cloud would have broken it at 1 rad/s), so the difference in attribution is a few lost clouds (transport loss), not a difference in error: the burst errors match within 0.0005 m per step.
- **Missed predictions**: two of the six items for glim_localization (no first break, the same first break on CPU and GPU) and one of the two for NDT without the IMU (recovery in the cruise) ([table](progress/2026-12-04-sim-rotation-results.md#against-the-predictions-fixed-before-the-first-recording)).

What it does not show:
- **Deskewing, a gyro bias or real sensors**: none is in this recording.
- Anything beyond one world, one recording, rates up to 3 rad/s and 3 runs per method.

## Run

```bash
scripts/sim_eval.sh            # once: bag, map, map_export.pcd and config in out/sim_eval
scripts/sim_benchmark.sh       # out/sim_eval/bench/benchmark.md, benchmark.json, benchmark.svg
scripts/sim_benchmark.sh my_run 5   # another sim_eval.sh output, 5 runs per method
scripts/sim_scenarios.sh my_run mapchange                         # once: the changed maps of this recording
scripts/sim_benchmark.sh my_run 3 added6,no_objects_added6        # the same methods on changed maps
SIM_BENCH_GPU=1 scripts/sim_benchmark.sh my_run 3                 # with the GPU odometry as one more method
```

| Step | Image | What |
| --- | --- | --- |
| 1. images | | Builds `glim_localization:baseline-lidarloc` ([`docker/baseline/Dockerfile`](https://github.com/atinfinity/glim_localization/blob/main/docker/baseline/Dockerfile), the `baseline` service of `docker/sim/compose.yaml`) and refreshes the sim image. |
| 2. restamp | sim | `sim/scripts/restamp_bag.py` copies the bag to `bench/bag` with the log time of each message set to its header stamp, once for all runs. |
| 3. build | dev | `scripts/build_core.sh` and `scripts/build_colcon.sh` in the `loc` build volume (`bench/build.log`). |
| 4. runs | dev, baseline | `sim/scripts/bench_run.sh` for `glim`, `lidarloc` and `lidarloc_noimu`, interleaved: run 1 of every method, then run 2, and so on. |
| 5. compare | dev | `scripts/compare_methods.py` writes the table, `benchmark.json` (every run) and the chart. |

`bench/host.json` records the CPU, `nproc`, the image IDs, the ROS and Fast DDS package versions of each image, the commit and whether the tree had uncommitted changes (`dirty`). One benchmark with 3 runs per method takes about 15 minutes once the images exist, and about 22 minutes with the GPU odometry (1349 s in the [session of `19d0905`](progress/2026-12-01-gpu-benchmark.md), with the cached image and build steps). The baseline image takes about 20 minutes to build the first time.

### Session checks

Before **every** run (with or without maps, [`scripts/bench_session.sh`](https://github.com/atinfinity/glim_localization/blob/main/scripts/bench_session.sh)), in this order. The settings are fixed for the session, before it starts, and recorded in `bench/host.json` (`load_limit`, `load_wait_s`, `expected_containers`); a malformed value exits 2.
1. **Only the expected containers.** `docker ps` must list exactly the names in `SIM_BENCH_EXPECTED_CONTAINERS` (a comma list, default none: the runs are `docker compose run --rm` containers and none is alive between two runs). Any other container, or an expected one that is missing, stops the session with exit 6 and no compare; the names are written to `host.json` (`foreign_containers`). The check only lists: it never stops, removes or touches a container. The list is read again after the load wait (up to 5 minutes), before the run starts. A `docker ps` that fails stops the session (exit 125). A session stopped with 6, 8 or 125 is restarted from the beginning, not resumed (the restart removes the old `bench` directory: copy it away first to keep it).
2. **A quiet host.** The script waits until the 1 minute load average of the host is below `SIM_BENCH_LOAD_LIMIT` (default 1.0, strictly below; choose it for the machine, 1.0 is the value planned for a 16 CPU host), polling every 10 s for at most `SIM_BENCH_LOAD_WAIT` seconds (default and maximum 300). A load that cannot be read (`/proc/loadavg` missing, empty, or not three decimal numbers) is never read as a quiet host: the session stops with exit 8. On timeout the run is **not started** and is recorded as `"not run: load"` in `loads` of `host.json`; the session goes on with the next run. After the last run the runs that were not started are tried once more, in their original order and with the same checks. One that is again not started is missing: the compare leaves it out (two `not run: load` records and no result), the cell shows its `n`, the script prints `NOT RUN` and exits 1, also when the session is valid. With one record and no result the second attempt failed, and the run is an `error`. A run that was measured is never discarded afterwards because of its load: the validity of a session is decided by these two checks, set before it.

`host.json` gets the 1, 5 and 15 minute load before and after **every** run (`loads`: method, run, variant or null, before, after); a run that failed has no entry, a run that was not started has `before` (the last reading) and `status`. The load is that of the whole host, read on the host; it says nothing about which process caused it, and a job that starts and ends inside one run is seen only through the `after` reading.

Nothing here changes the QoS of any method: the benchmark keeps the shipped settings (glim_localization reads `points_qos` of its `config_ros.json`, `sensor_data` in the shipped files, and the benchmark does not override it), against a reliable player. Only the methods `glim_r` and `glim_k` of the [scan loss arms](#scan-loss-arms) change it, each in its own row. Why a cloud can be lost with that, and a reliable row, are for [#129](https://github.com/atinfinity/glim_localization/issues/129).

### Changed maps

The third argument is a comma list of the variants of [`sim/scripts/world_variant.py`](https://github.com/atinfinity/glim_localization/blob/main/sim/scripts/world_variant.py) (see [Map changes](sim_eval.md#map-changes-mapchange)). It needs `scripts/sim_scenarios.sh <name> mapchange` on the same recording, and without it the script behaves as above. `same`, the map of the recording itself, is added as the control.
- **Before anything is built,** `sim/scripts/bench_maps.py check` exits 2 when a name is unknown, a variant PCD does not match its sha256 in `variants.json`, or the `same` PCD is not byte-identical to `out/<name>/map.pcd`.
- **Step 3** then compiles each variant once with `map_compiler --grid-size 50 --voxel-size 0.1 --num-threads 1 --export-pcd` into `bench/maps/<variant>/`: `map/` for glim_localization and `map_export.pcd` for the baselines, so every method gets the points of one compile. `map.json` records the variant, what it removed and added, and the sha256 of the source PCD, the export, the compiled map (`map_tree_sha256`), `map_compiler` and its arguments. A failed prepare removes `bench/maps`.
- **Step 4** runs, for run k, for each variant, for each method, so a session cut short loses whole rounds and not single variants. The output is `bench/maps/<variant>/<method>/run<k>`, with `map_ref.json` (variant, export sha256, tree sha256, read back from `launch.txt` or `params/overrides.json`, i.e. from the map the node was launched with) next to the recorder files. `bench/host.json` gets the load averages (1, 5, 15 min) before and after each run (`loads`; a run that failed has no entry).
- **Failures:** a failing run (the node not active, a lost cloud, a crash) is reported and the session goes on; the compare runs at the end and the script exits 1. A failed `prepare` stops the script and prints the tail of the `map_compiler` log.
- **Step 5** passes `--maps` to `compare_methods.py`, which then reads `bench/maps` and writes only `benchmark_maps.json` and `benchmark_maps.md`. Its exit code 3 (the session is invalid or cannot be judged, [below](#session-validity)) is printed as such and returned.

The rule below holds for every run, with or without maps, and is a change of the plain benchmark: a run exists (`resources.json`) only when the recorder got as many clouds as the bag has and the run finished; `"node_exited": true` is added when the node died during the playback. A run that fails or is stopped half-way leaves no `resources.json`. `bench/host.json` also lists `methods` and, with maps, `variants`.

### A reference in the frame of the map

`bench_run.sh ... [variant] --gt <tum>` (also `ros_config.py --gt` and `bench_params.py --gt`) starts the node from the first pose of that trajectory instead of `out/<name>/traj_gt.txt`, for a map that has its own frame. `map_ref.json` then has the sha256 of the file the node was given (`gt_sha256`), and a glim_localization run also has the tiles used per frame (sampled from `/diagnostics`, about once per second) and whether the [tile count warning](maps.md) was logged. `compare_methods.py --maps` judges a map with `bench/maps/<map>/traj_gt.txt` against that file; it must have the `gt_sha256` of `map.json` and of every run. A difference, or only one of the files, is an error; `--gt` is never used in its place. Without these files every output is as before.

### Prepared maps

A map made before the session, for example by GLIM itself, is judged in **its own frame**: the ground truth is moved into the frame of the map, the map is not changed. The names `sdf` (the map of the recording, frame `world`, the control in place of `same`), `dump` (the map directory as GLIM wrote it) and `dump_pcd` (the export of `dump`, compiled; both frame `map`) are taken from `out/<name>/prepared_maps/<map>/`, with `map/`, `map_export.pcd`, `traj_gt.txt` (the reference in the frame of the map) and, for the two dumps, `map_frame.json` (the fit). `bench_maps.py source` writes their sha256 to `source.json`:

```bash
sim/scripts/bench_maps.py source out/<name>/prepared_maps/sdf --source-pcd out/<name>/map.pcd
sim/scripts/bench_maps.py source out/<name>/prepared_maps/dump
sim/scripts/bench_maps.py source out/<name>/prepared_maps/dump_pcd --source-pcd out/<name>/prepared_maps/dump/map_export.pcd
scripts/sim_benchmark.sh <name> 3 sdf,dump,dump_pcd
```

- **Checks** (exit 2, before anything is built): every file matches `source.json`; the reference of `sdf` is `out/<name>/traj_gt.txt`, that of a dump is, pose by pose, `T_map_world` of its `map_frame.json` times the same trajectory (1e-5 m, 1e-5 rad; and not the same file); `sdf` was compiled from `out/<name>/map.pcd` and `dump_pcd` from the export of `dump`, and the two dumps have the same reference. `dump` needs `dump_pcd` in the list. **Not checked:** nothing ties `dump/map` to `map_frame.json` or to `map_export.pcd`; the operator must take all three from one mapping run.
- **Step 3** copies them to `bench/maps/<map>/`. Prepared maps and `world_variant.py` variants are not mixed in one session. Every map has `traj_gt.txt` there, and its `map.json` has `frame`, `gt_sha256`, `submaps` and `points`. **Step 4** passes it to each run (`bench_run.sh --gt`, `ros_config.py --gt`, `bench_params.py --gt`: the initial pose), and `map_ref.json` records the sha256 of the file the node was given.
- **No NDT run on `dump`:** its cloud is that of `dump_pcd`, and the table says so.
- **Step 5** judges each map against its own `traj_gt.txt`. A file, a `map.json` and a `map_ref.json` that do not agree are an error; `--gt` is never used in its place. The report (`maps` in `benchmark_maps.json`, lines under the table) has the frame, the map size, and for the glim_localization runs the tiles used per frame (sampled from `/diagnostics`, about once per second) and whether the [tile count warning](maps.md) was logged (it is for compiled maps only, never for `dump`). With `sdf` as the control the session is void when more than 4 runs were not started at the first attempt.

### Wrong initial poses

`SIM_BENCH_INIT_OFFSETS=all scripts/sim_benchmark.sh <name> 3` starts every method from a wrong initial pose: the ground truth at the first frame, moved along the world x and y axes and turned about z. The cases are a fixed part of the `offsets` suite of the simulator evaluation (`sim/scripts/bench_init.py`): `exact` (the control, always included), `x_0p5`, `x_2`, `y_1`, `yaw_30` and `cross_x0p5_yaw10`. A comma list selects some of them. Not combined with maps. Unset, nothing changes.

- **The same pose for every method:** `init_T_world_imu` for glim_localization, `initial_pose_*` for the baseline, from one function. No search is switched on: the yaw search of glim_localization is off as shipped, and the default parameters of the baseline have none. `init_ref.json` of each run is the pose read back from the file the node was launched with; a run with another pose is an error.
- **Runs** go to `bench/offsets/<case>/<method>/run<k>`. `bench_run.sh` refuses (exit 2) a run with an offset beside runs without one, the other way round, and a case that `host.json` does not list; `compare_methods.py` refuses such a directory too.
- **Recovery** of a run, first match, from the first scan to the end of the bag: `error`; `no_pose` (fewer than 2 poses); `stopped` (the node is gone or its last pose is more than 1.0 s before the last scan); `wrong` (no pose from which every later pose is within 0.1 m and 1 deg, or the first such pose, "settled at", is later than 25 s); `incomplete` (from there on fewer than 90 % of the scans have a pose); `recovered`. A run that recovers and is lost again is `wrong`. The table (`benchmark_offsets.md`) has the counts over the runs and the settle time of the recovered ones, never a majority. A first pose up to 25 s late shows only in the settle time, because the 90 % is counted from there; a later one makes the run `wrong`. For every `wrong` run it also has the time of the last bad pose (or `none`) and the number of bad poses after 25 s (`last_bad_s`, `bad_after_25s` in the JSON): report only, to tell a late single bad pose from a wrong convergence.
- **Session:** the rules below with `exact` as the control instead of `same`. The shifted control must also be `wrong` against a ground truth 0.5 m off; if it FAILED the session is not accepted, although the `Session:` line can say valid. 4 methods, 6 cases and 3 runs are 72 runs: 7430 s in the [session above](#results-wrong-initial-pose), with the build steps (54 runs without the GPU: about 1.5 hours, estimated, not measured).

### Scan loss arms

`SIM_BENCH_METHODS=glim,glim_m2,glim_r,glim_k scripts/sim_benchmark.sh <name> 3 sdf,dump,dump_pcd` runs glim_localization with the CPU odometry in four settings ([#159](https://github.com/atinfinity/glim_localization/issues/159)), each a method with its own row:

| Method | Arm | Change against the shipped config |
| --- | --- | --- |
| `glim` | S | none |
| `glim_m2` | M2 | `map_max_submaps` 2 (5 shipped): less work per scan, the transport as shipped |
| `glim_r` | R | `"points_qos": { "profile": "sensor_data", "reliability": "reliable", "depth": 5 }`: the transport, the work as shipped |
| `glim_k` | K | `"points_qos": { "profile": "sensor_data", "history": "keep_last", "depth": 20 }`: a longer queue only |

- **`SIM_BENCH_METHODS`** is a comma list of `glim`, `glim_m2`, `glim_r`, `glim_k`, `lidarloc` and `lidarloc_noimu`, in the order of every round; `glim` must be in it, each name once, anything else exits 2 before anything is built. It replaces the default `glim,lidarloc,lidarloc_noimu`, so a list without `lidarloc` has no NDT row; `host.json` lists the methods. `glim_gpu` is not in the list (`SIM_BENCH_GPU=1` adds it last). Unset or empty, nothing changes.
- **The settings** are one table (`ARMS` of [`sim/scripts/ros_config.py`](https://github.com/atinfinity/glim_localization/blob/main/sim/scripts/ros_config.py), `--arm S|M2|R|K`, CPU odometry only). `config/arm_ref.json` of each arm run holds the arm and the two values read back from the files the node was given; `compare_methods.py` makes a run of an arm without the values of its arm, or a run of another method with that file, an `error`. The player stays reliable, so `glim_r` gets a matching publisher.
- **What is reported** per run is that of every glim_localization row: not received (the node's own count), scans with a pose, latency median and p95, tiles used (with `--gt`, so on prepared maps), ATE, CPU per scan and as a percentage of one core, peak RSS. There is no busy share (callback time over run time) of the node; CPU per scan and the percentage of a core stand for it.
- **Session:** the rules [below](#session-validity), with every method on the control. Four arms on three maps with 3 runs are 36 runs. Without NDT, `dump_pcd` is a second map of the same points, not a control of NDT.

**Results** (one session, 2026-12-02, 10:52 to 11:56 JST, commit `485552e`, the host and the inputs of [Results (a map built by GLIM)](#results-a-map-built-by-glim), valid by the rule, every arm `pass` on `sdf`; the rule, the predictions and every run are in the [plan](progress/2026-12-02-bench-scan-loss-arms.md) and the [results entry](progress/2026-12-02-bench-scan-loss-results.md)). Median over 3 runs, with the range in brackets when the runs differ; "Not received" also gives the runs. Every received scan got a pose. Read the rows only against each other.

| Map | Arm | Not received (runs) | Not received | Outcomes | Tracked share | ATE trans RMSE [mm] | Latency median [ms] | Latency p95 [ms] | CPU per scan [ms] | CPU [% of one core] | Peak RSS [MiB] |
|---|---|---|---|---|---|---|---|---|---|---|---|
| dump | S (`glim`) | 47, 35, 54 | 47 (35 to 54) | 3 pass | 0.924 (0.914 to 0.941) | 13.9 (13.8 to 13.9) | 62.0 (61.4 to 65.0) | 77.6 (74.6 to 77.8) | 156.4 (151.6 to 158.8) | 156 (152 to 159) | 1197 (1173 to 1209) |
| dump | M2 (`glim_m2`) | 15, 22, 14 | 15 (14 to 22) | 3 pass | 0.978 (0.967 to 0.979) | 18.7 (18.7 to 18.8) | 43.0 (43.0 to 43.3) | 48.5 (48.2 to 49.3) | 129.0 (128.1 to 129.6) | 129 (128 to 130) | 692 (675 to 708) |
| dump | R (`glim_r`) | 0, 0, 0 | 0 | 3 pass | 1.000 | 13.8 | 63.7 (62.7 to 63.8) | 74.7 (73.2 to 77.8) | 167.4 (164.7 to 167.7) | 167 (165 to 168) | 1268 (1267 to 1269) |
| dump | K (`glim_k`) | 47, 41, 7 | 41 (7 to 47) | 3 pass | 0.938 (0.921 to 0.990) | 13.9 (13.9 to 14.2) | 62.0 (61.1 to 63.8) | 72.0 (69.7 to 75.7) | 156.0 (149.2 to 160.9) | 156 (149 to 161) | 1257 (1176 to 1258) |
| sdf | S (`glim`) | 10, 18, 14 | 14 (10 to 18) | 3 pass | 0.978 (0.971 to 0.986) | 3.8 | 39.6 (39.5 to 40.1) | 45.2 (44.9 to 46.1) | 125.0 (124.1 to 125.5) | 125 (124 to 125) | 898 (840 to 905) |
| sdf | M2 (`glim_m2`) | 7, 24, 14 | 14 (7 to 24) | 3 pass | 0.978 (0.962 to 0.990) | 3.7 (3.6 to 3.7) | 37.0 (36.8 to 37.2) | 41.2 (41.0 to 41.5) | 120.5 (118.4 to 121.4) | 121 (118 to 121) | 717 (697 to 727) |
| sdf | R (`glim_r`) | 0, 0, 0 | 0 | 3 pass | 1.000 | 3.9 | 39.9 (39.8 to 39.9) | 45.0 (44.9 to 45.2) | 127.3 (127.2 to 127.9) | 127 (127 to 128) | 908 (906 to 913) |
| sdf | K (`glim_k`) | 19, 14, 7 | 14 (7 to 19) | 3 pass | 0.979 (0.969 to 0.990) | 3.8 | 40.1 (39.7 to 40.3) | 45.9 (45.8 to 46.2) | 124.6 (124.3 to 125.6) | 125 (124 to 126) | 895 (877 to 906) |
| dump_pcd | S (`glim`) | 27, 19, 10 | 19 (10 to 27) | 3 pass | 0.971 (0.957 to 0.985) | 11.7 | 38.0 (38.0 to 38.1) | 43.4 (43.4 to 44.1) | 121.3 (119.1 to 123.3) | 121 (119 to 123) | 851 (844 to 862) |
| dump_pcd | M2 (`glim_m2`) | 8, 5, 3 | 5 (3 to 8) | 3 pass | 0.993 (0.988 to 0.997) | 12.5 | 35.1 (35.0 to 35.2) | 38.9 (38.8 to 39.1) | 119.1 (118.8 to 119.5) | 119 | 661 (648 to 661) |
| dump_pcd | R (`glim_r`) | 0, 0, 0 | 0 | 3 pass | 1.000 | 11.7 | 38.3 (38.1 to 38.3) | 44.1 (43.7 to 44.6) | 125.2 (124.7 to 125.4) | 125 | 863 (861 to 864) |
| dump_pcd | K (`glim_k`) | 1, 10, 13 | 10 (1 to 13) | 3 pass | 0.986 (0.979 to 1.000) | 11.7 (11.7 to 11.8) | 37.9 (37.8 to 38.0) | 43.8 (43.3 to 43.9) | 122.9 (122.5 to 124.1) | 123 (122 to 124) | 851 (848 to 862) |

By the rule fixed before the session:
- **Reading: undecided.** On `dump` M2 loses 15 of what S loses 47 (0.32): more than a quarter, less than half. The loss neither follows the processing time by the rule nor is transport alone. On `sdf` both lose 14.
- **Recommended for a CPU-only machine: R** (`points_qos` reliable, depth 5, with a reliable publisher): 3 of 3 runs `pass` with 0 clouds not received. Cost against S on `dump`: ATE 13.8 against 13.9 mm, CPU per scan 167.4 against 156.4 ms, latency median 63.7 against 62.0 ms and p95 74.7 against 77.6 ms. M2, K and S do not pass (runs above 6 lost). The default is not changed.
- **Not shown:** why R costs no latency here while [#129](https://github.com/atinfinity/glim_localization/issues/129) measured a p95 of 364 to 374 ms; S on `dump` was 3 `pass` here and 1 `pass`, 2 `incomplete` in [#147](https://github.com/atinfinity/glim_localization/issues/147) (tracked share near the 0.90 limit in both); one yard, one recording, 3 runs with a wide spread.

### Session validity

For a session on changed maps, `compare_methods.py --maps` reads the result files and says `valid`, `INVALID` or `CANNOT BE JUDGED` (the last two exit 3, and nothing is concluded). With an `error` run on a changed map and neither of the last two it says `NOT COMPLETE`: the cells without an error are read, the error stays in the table. (An `error` on `same` is neither `pass` nor `incomplete`, so it voids the session.) Any `error` run exits 1:
- **Conditions:** no foreign container before any run (`foreign_containers` of `host.json`), and every run started with the 1 minute load below the limit (`loads`, `load_limit`).
- **`same`:** every run of every method is `pass` or `incomplete`.
- **Enough runs:** a run not started for load is tried once more at the end. The session is void if a `same` cell has fewer than 3 runs, or if more than 6 runs were not started at the first attempt. Any other cell with fewer than 3 runs shows its n in the table (`n = 2`), so a session started with fewer than 3 runs is never valid.
- **Outcomes and tracked share stay over all scans.** Beside them the glim_localization rows have "Not received" and "Received, no pose" ([below](#metrics)); the baseline publishes no such count. An `incomplete` glim_localization run with at most 1 scan received without a pose is named `incomplete: transport loss`, not a tracking failure on that map; with more than 1 it is a failure, and with an unknown count it is not named. The outcome stays `incomplete` in the counts, and ATE stays only where every run kept tracking.
- **Not judged, never silently valid:** `host.json` without `expected_containers`, `load_limit` or a usable `loads` list (old result files), a measured run without its load record, `runs`, `methods` or `variants` not in `host.json`, or no passing glim_localization run on `same` for the shifted control (it uses the first one that passed).

> [!NOTE]
> This replaces an earlier rule (every method passes on `same` with at least 95 % of the scans answered). The shipped QoS alone loses 20 to 47 of 601 scans on a quiet host ([#129](https://github.com/atinfinity/glim_localization/issues/129)), so that rule would void a quiet session. It was changed after two sessions, which stay invalid, and before any further data.

### GPU odometry

`SIM_BENCH_GPU=1` adds the method `glim_gpu` (glim_localization with the [GPU odometry](https://github.com/atinfinity/glim_localization/blob/main/glim_localization/config/gpu/config.json)), with or without changed maps. Unset or `0`, nothing changes: the same docker calls and the same files. Any other value exits 2. It needs an amd64 host with an NVIDIA GPU, the NVIDIA Container Toolkit, and the CUDA image, which the script does not build:

```bash
docker compose -f docker/sim/compose.yaml build loc-cuda   # glim_localization:dev-cuda, or GLIM_LOC_CUDA_IMAGE
```

- **Service:** `loc-cuda` of `docker/sim/compose.yaml` (profile `cuda`) has its own build volume, `build_cuda`, so the CPU method keeps its CPU build. Step 3 also builds there, with the GPU tests required (`bench/build_cuda.log`). `glim_gpu` runs last in every round, so the CPU methods keep their order. It loads the map that the CPU image compiled.
- **Config:** `ros_config.py --gpu` writes the config of `glim` and adds the shipped `gpu/config.json`; the map path and the initial pose go to `config_odometry_localization_gpu.json`. A recording without that file must be made again with `scripts/sim_eval.sh`.
- **Evidence:** `sim/scripts/bench_gpu.py` samples the device memory and utilization (`nvidia-smi`, the sum over the GPUs) before the node starts, at 1 Hz, and after the node is gone (`gpu_samples.jsonl`). A run exists only when `node.log` says `odometry backend: gpu`, the memory rose by at least 64 MiB, there are at least 10 samples, the memory after the run is within 64 MiB of before, and the utilization before the run is a number of at most 5 %. `resources.json` then has `gpu` (`backend`, `before_mib`, `peak_mib`, `after_mib`, `peak_delta_mib`, `utilization_before`); `compare_methods.py` calls a `glim_gpu` run without it an `error`.
- **Evidence on a Jetson:** its `nvidia-smi` shows `[N/A]` for the memory, so `bench_gpu.py` switches to the source `tegra` (`source` in every sample and in `gpu`) when `memory.used` is not a number and a sysfs GPU load node (`/sys/devices/platform/*/*.gpu/load`, 0 to 1000) exists. The proof is `odometry backend: gpu` in `node.log` and a GPU load above 0 in at least one `run` sample, plus the minimum of 10 samples and a utilization before the run of at most 5 %. The memory is the system memory in use (`MemTotal - MemAvailable`; the GPU shares it), reported as `system_memory_before_mib`, `_peak_mib`, `_after_mib` and `_peak_delta_mib` and never a condition (it is not GPU memory, so `compare_methods.py` has no GPU memory column for it). The record also has the peak load, the GPU clock (`gpu_clock_min_hz`, `gpu_clock_max_hz` over the run samples) and the highest `gpu-thermal` temperature (`gpu_temp_max_c`); `bench/host.json` gets the clock range. Run the CPU method once in the same image as the reference.
- **Host:** `bench/host.json` gets `gpu`: name, driver, memory and utilization per GPU, the CUDA release, the tag and ID of the CUDA image, and the allowed processes (below; name, seen at the session start or not, memory).
- **Allowed processes:** `SIM_BENCH_GPU_ALLOW=<name,name>` lists process names (exact basenames, without a path) that may be on the GPU, for example a desktop daemon that cannot be stopped. Empty by default, ignored without `SIM_BENCH_GPU=1`; a malformed list exits 2. A name that `nvidia-smi` does not show, or that has a space or a comma, never matches. An allowed process can add memory and noise to the timings.

> [!WARNING]
> The GPU must be free. The script stops at the start ("the GPU is in use by ...") when `nvidia-smi` on the host lists a compute process that is not allowed, and a `glim_gpu` run fails when one appears before it. A job of somebody else that is still there at the end of a run changes the memory and fails the run if it uses more than 64 MiB. The utilization limit catches a GPU that is busy when a run starts. **A short foreign GPU job, or activity of an allowed process, that starts and ends inside one run is not detected.**

### One run

`bench_run.sh` runs the node, a recorder and the player in one container (`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`), so the node and the recorder share `/proc`:
1. It starts the node and waits until it is ready: `active: waiting for` in the log of glim_localization, `ros2 lifecycle get /lidar_localization` = `active` for the baseline.
2. It starts `sim/scripts/bench_recorder.py` (rclpy) and waits 2 s for discovery.
3. It plays the bag with `--clock`, at 1x, after a 2 s delay. The player publishes reliable with deep queues ([`sim/config/bench_play_qos.yaml`](https://github.com/atinfinity/glim_localization/blob/main/sim/config/bench_play_qos.yaml)). The nodes keep their own subscription QoS.
4. 3 s after the end it stops the recorder, then the node.

The output is in `bench/<method>/run<k>`: `launch.txt` (the exact command), `node.log`, the config or parameters, and the recorder files.

### Stage trace

The R2 node can write the time it takes at each step of one scan (`GLIM_LOCALIZATION_STAGE_TRACE=<csv>`, off by default, [progress entry](progress/2026-12-07-stage-trace.md)). `scripts/stage_breakdown.py` joins it to the recorder files and splits the latency above into stages. The rule (what is counted, the shares, when a run is void, what "accounted for" means) is [posted on the issue](https://github.com/atinfinity/glim_localization/issues/272#issuecomment-7474070114); the script mirrors its wording.

The GPU odometry module can write the time of its sections per frame (`GLIM_LOCALIZATION_GPU_FRAME_TRACE=<csv>`, read when the module is constructed, off by default, [progress entry](progress/2026-12-08-gpu-frame-trace.md)). Columns: `frame_id,t_total_ms,t_clone_ms,t_select_ms,t_acquire_ms,t_factors_ms,t_quality_ms,uploads,misses,prefetch_waits`; the last three are the change of the tile cache counters during the frame. The rows are kept in memory and written when the module is destroyed; a path that cannot be created gives a warning and no trace. The sections add no CUDA synchronization, so asynchronous GPU work is counted where it is synchronized (the tile upload in `t_acquire_ms`); what `t_total_ms` has beyond the named sections is computed offline. That residual holds GLIM's preprocessing in `insert_frame` (deskew and covariance, on the CPU), the prefetch selection and queueing, the smoother update, `update_frames` and the callbacks, and the rest of `update_status`. `uploads` also counts background prefetch commits that finish on the caller thread, so a frame can show `uploads > 0` with no synchronous upload; `misses` is the column for synchronous uploads. With `map_gpu_warmup` on (default) and a configured initial pose, the first row has `frame_id` -1: the tile upload of the constructor (`t_total_ms` is the warm-up time, `uploads` and `misses` its tiles), so the row of frame 0 shows `misses` 0 (unless the initial yaw search moved the position onto other tiles), while the destructor log still counts the warm-up tiles as `misses`. A frame the module drops gets no row. A new module truncates the file (in the node, a deactivate and activate cycle builds a new module, so the trace of the first activation is overwritten). The replay `summary.json` also has `odometry_setup_seconds`, the time to construct the odometry module. On one Jetson the trace put about three quarters of the extra time of the first frame in the synchronous upload of the first tiles, and the periodic slow frames in the residual ([progress entry](progress/2026-12-08-gpu-first-frame.md)).

```bash
# in the dev container, once per run, after sim_eval.sh and the build steps of sim_benchmark.sh;
# docker compose run does not pass the host environment: give it with -e
SIM_BENCH_STAGE_TRACE=1 sim/scripts/bench_run.sh out/sim_eval glim 1   # also writes bench/glim/run1/stages.csv
sim/scripts/bench_run.sh out/sim_eval glim 2                           # a run without the trace, for the check below
python3 -I scripts/stage_breakdown.py --trace out/sim_eval/bench/glim/run1 --no-trace out/sim_eval/bench/glim/run2 --out stages
```

For a whole session, `SIM_BENCH_STAGE_TRACE=alternate scripts/sim_benchmark.sh sim_eval 6` traces the even runs of every glim method (`glim_gpu` too) and leaves the odd ones untraced, so the runs alternate, untraced first, with the session checks of the script; `1` traces every glim run. `alternate` needs an even number of runs (the rule asks for 3 and 3, so 6). A run that is retried at the end for the load keeps its parity, but then the order no longer alternates. `host.json` records the setting as `stage_trace`; which runs were traced follows from the parity. Read the session with `stage_breakdown.py --trace <even runs> --no-trace <odd runs>`, one call per method; the session's own `bench/benchmark.md` mixes traced and untraced glim runs. The setting is refused with maps or offsets.

Stages (one monotonic clock; the sum is the latency of the scan): S1 delivery in (signed), S2 convert, S3 preprocess, S4 queue wait (S4a wait for IMU data, S4b pickup by the odometry thread), S5 odometry (`processing_time`), S6 publish up to the pose, S7 delivery out. Publishing after the pose is shown beside them. Since [#325](https://github.com/atinfinity/glim_localization/issues/325) the CSV also has `finish_time_s`, the time from the start of the frame to the status: with it, S5 starts at the real start of the frame and splits into S5a, the estimate (`processing_time`), and S5b, the status evaluation (map quality and covariance) that ran after `processing_time` was taken. Without the column (traces written before it), that evaluation is counted in S4b, as in the #272 results. Since the pose goes out on the state of the frame (`LocalizationCallbacks::on_frame_state`, before the rest of the status evaluation), the CSV also has `t7_state_ns`, when the state reached the publisher, and `state_time_s`, the time from the start of the frame to the state: with them, S5 ends at the state (S5a the estimate, S5b the inlier ratio that gives the state), S6 runs from the state to the pose, and the status evaluation after the pose (`finish_time_s - state_time_s`) is shown beside the stages, outside the latency. A row needs t1 ≤ t2 ≤ t3 ≤ t6 ≤ t7 ≤ t9 and `processing_time_s` ≤ `state_time_s` ≤ `finish_time_s`. The older kinds of trace are read as before, and a session whose traced runs mix kinds is void. Since [#324](https://github.com/atinfinity/glim_localization/issues/324) the CSV also has the steps of the preprocessing, from GLIM's `PreprocessCallbacks` on the thread that preprocesses: `t3a_begin_ns` (the points are copied in), `t3b_downsampled_ns` (after the random grid sampling) and `t3c_filtered_ns` (after the distance filter, the sort by time and the sampling). With them S3 splits into S3a copy-in (t3a - t2), S3b downsampling (t3b - t3a), S3c filter, sort and sample (t3c - t3b) and S3d copy-out into the frame and the kNN search (t3 - t3c), shown under S3 and not added twice. A row of such a trace needs every step and t2 ≤ t3a ≤ t3b ≤ t3c ≤ t3, or it is not counted. A trace without the columns is not split, and a session whose traced runs mix traces with and without them is void. S1, S4b and S7 are only bounded by the trace; the script checks that they are at most 25 % of the mean latency, and otherwise says "not accounted for" and names the next probe. **Which latency is used where** ([clarification of the rule](https://github.com/atinfinity/glim_localization/issues/272#issuecomment-7475560426)): the 2 s window governs. The breakdown, the shares and the trace side of the check "the trace does not disturb" use the counted scans (a pose, from 2 s after the first cloud, a complete trace row); the other side uses the scans of the window. Each run also shows the `latency_median_ms` of the table above (all answered scans, no window), labelled "not used in any check". With the trace, the output also has the per-cell table: per stage, the median of the per-run means and shares with min..max over the runs. One call is one cell (one method): runs of different methods are refused (exit 2). A traced run that cannot be evaluated (no `stages.csv`, no joined row) fails coverage and closure and leaves the check "the trace does not disturb" NOT CHECKED, and a void session never says "Accounted for: yes". It does not check what needs other files: the `compare_methods.py` outcome, the load, foreign containers, commits and images, GPU evidence.

### Metrics

- **Accuracy:** ATE and RPE (over 1 m) against `traj_gt.txt` with the functions of [`scripts/evaluate.py`](replay.md), without alignment. The window starts 2 s after the first cloud. They cover only the scans with a pose, so a scan without a pose does not lower them; the outcome and the tracked share below do count it, and ATE and RPE are shown for a cell only when every run of it kept tracking (`pass` or `inaccurate`), else the cell shows the outcome counts. All methods publish the pose of the IMU frame in the map frame, which is what the ground truth gives.
- **Outcome and tracked share:** per run, `scripts/compare_methods.py` gives one outcome, the first that applies: `error` (the harness failed: a run, file or recording is missing or unreadable, or the runs have different clouds; the compare exits 1), `no_pose` (fewer than 2 poses in the window), `diverged` (any pose in the window beyond 1.0 m or 10 deg; a pose that matches no cloud and has no ground truth is only counted), `stopped` (the last pose is more than 1.0 s before the last cloud, or the node was gone at the end), `incomplete` (fewer than 90 % of the clouds in the window have a pose), `pass` (every pose within 0.1 m and 1 deg) or `inaccurate`. The tracked share is the clouds in the window with a pose within 0.1 m and 1 deg, over all clouds in the window.
- **Latency:** the time the recorder receives the pose minus the time it receives the cloud with the same header stamp (within 1 ms), on its monotonic clock. All methods stamp the pose with the stamp of the cloud. It includes the transport to the recorder, the same for every method.
- **Scans with a pose:** the share of the clouds that the recorder received (all 601 in every run: its subscription is reliable) that got a pose.
- **Received by the node (glim_localization only):** a pose can be missing because the node never got the cloud or because it got it and produced none. `bench_recorder.py --node-input` subscribes to `/diagnostics` and keeps the last entry `glim_localization: input` ([DESIGN](DESIGN.md) section 6); `resources.json` then has `"input": {"received": n, "missing_by_stamp": m, "entries": e, "recv_ns": t}`, and "not received" is the recorder's clouds minus `received`, "received, no pose" is `received` minus the poses. Chosen over the `num_points_` of the stopping log because the CPU run is not stopped gracefully (its `node.log` has no stopping line), so that source would be empty. **Limits:** it is the last periodic entry (every `diagnostics_period`, 1 s by default), and the recorder stops before the node, so the entry at deactivate is never seen. The count is complete if an entry arrived after the last cloud: `input.recv_ns` (receive time of that entry, the clock of `clouds.csv`) is greater than the last `recv_ns` of `clouds.csv`; a table must test that and say unknown otherwise. It normally holds, because the recorder stops 3 s after the player and an entry comes every 1 s of wall time; it does not hold if the node stalled for about 2 s or more, exited, or `diagnostics_period` is about 3 s or more. It is the node's own count at its subscription callback, so a cloud that the node received and then dropped later still counts as received. It says nothing about why a cloud was lost. **Unknown is not 0:** the baseline methods publish no count, so their `resources.json` has no `input`; a glim run in which no entry arrived has `"input": null`; old result files have neither. The tables show `unknown` for a count that is missing, null or not after the last cloud, and for a negative difference (it is not clipped; "received, no pose" also when a pose answers no cloud of its own, which could hide a scan without one). "[k of n runs]" marks a cell where only some runs have a count; a baseline shows `n/a`. Both columns cover all scans of the bag, also those before the window.
- **CPU:** `utime + stime` of the node process (`/proc/<pid>/stat`) at the first and the last cloud, divided by the number of scan periods, and as a mean percentage of one core.
- **Memory:** `VmHWM` (peak RSS) of the node process at the end, which depends on the length of the bag (see the results). The recorder also samples `VmRSS` at 1 Hz (`rss_kb` in `resources.json`). For `glim_gpu` this is not the whole footprint, as the host RSS does not count the device memory.
- **Peak GPU memory** (a column only when `glim_gpu` ran, `n/a` for the other methods): the device memory, peak minus before the run, sampled at 1 Hz.

## Fairness

- **The same map.** `sim/scripts/localize.sh` exports the compiled map with `map_compiler --export-pcd` as `map_export.pcd` (235193 points, the 0.1 m voxel map of glim_localization). The baseline loads it as one PCD and builds its NDT target at its default 1.0 m resolution, with the scans downsampled at 0.2 m. glim_localization uses the same points in 50 m tiles, with its default VGICP voxel maps at 0.5, 1.0 and 2.0 m. The GPU odometry loads the same compiled map.
- **The same inputs:** the same topics (`/sim_eval/lidar/points`, `/sim_eval/imu`), the same LiDAR extrinsic (0.10, 0, 0.20 m from the IMU), and the initial pose at the first ground truth pose.
- **The IMU:** glim_localization always uses it. The baseline's documented default uses it (`use_imu_preintegration: true`), which is the headline row; the second row turns it off.
- **Defaults only.** Each method keeps its shipped defaults, with only the overrides that the data needs (below). Tuning is a follow-up.
- **Threads:** each method keeps its own default (NDT `ndt_num_threads` 4, glim_localization `num_threads` 2). The CPU column compares the CPU time per scan.

### Overrides of the baseline

`sim/scripts/bench_params.py` writes the parameters: the shipped `param/localization.yaml` of lidar_localization_ros2 with these overrides, recorded with their reasons in `params/overrides.json` of every run.

| Parameter | Value | Why |
| --- | --- | --- |
| `map_path` | `map_export.pcd`, converted to float32 | The same map. `map_compiler --export-pcd` writes float64 fields, which `pcl::loadPCDFile` into `PointXYZ` does not read ("Failed to find match for field 'x'"): every point ends up at the origin and no scan matches. The conversion rounds the coordinates (at most 35 m here) to float32. |
| `initial_pose_x` ... `initial_pose_qw` | the first ground truth pose | The same initial pose as glim_localization. |
| `base_frame_id` | `imu_link` | The pose of the IMU frame, as the ground truth and glim_localization. |
| `use_sim_time` | `true` | The bag is played with `--clock`. |
| `use_imu_preintegration` | `false` | Only for the "no IMU" row. |

The launch arguments of `lidar_localization.launch.py` set the topics, `lidar_frame_id` (the frame of the clouds, `rig/imu_link/lidar`) and the LiDAR extrinsic (`lidar_tf_x/y/z`). Nothing else was needed. For example, `use_continuous_time_deskew` stays on: it falls back to the raw scan because the clouds have no per-point time.

glim_localization runs `localization.launch.py` of glim_localization_ros2 with the config that `sim/scripts/ros_config.py` writes, the helper that [`scripts/sim_viz.sh`](sim_eval.md#rviz2-capture) also uses: the Gazebo topics, `global_shutter_lidar`, the initial pose, and every `*num_threads` value from the shipped config (outside the room `localize.sh` writes 1 for its reproducible replay; the recording's own config is not touched). Nothing else is changed (the benchmark leaves `map_cloud_voxel` at the shipped value, 3.0 m since [#310](https://github.com/atinfinity/glim_localization/issues/310) and 0.5 m before, and does not subscribe to `~/local_map`; sim_viz.sh sets its own voxel for the display).

## Baselines

| Package | Version | License | Built from |
| --- | --- | --- | --- |
| [rsasaki0109/lidar_localization_ros2](https://github.com/rsasaki0109/lidar_localization_ros2) | v1.12.0 (`6f6cf9a348db2f2a9cf37acffd5e90199ba46248`) | BSD-2-Clause | `docker/baseline/Dockerfile`, Release |
| [rsasaki0109/ndt_omp_ros2](https://github.com/rsasaki0109/ndt_omp_ros2) | `17ce1e19831447a1f5bc5a68a4522fa8087f8933` | BSD-2-Clause | the same |

Both are cloned at these commits when the image is built. They are not vendored, nothing of them is shipped, and the image is not part of CI. The image uses the same pinned `ros:jazzy-ros-base` as the other images.

## Memory of the node, one hour

[#146](https://github.com/atinfinity/glim_localization/issues/146): `glim_localization_node` played one simulated hour of the yard loop (36001 clouds, rate 1.0, one run on the benchmark host, one machine, one world). By the rule fixed before the run (six blocks of 10 min, the maximum of each) the RSS is **bounded**: the block maxima are 909 to 925 MiB, the last block is 0.4 % above the first, and the level between excursions is 905.6 to 905.7 MiB in every block after the first minutes. The run is valid: 97.5 % of the scans have a pose (896 clouds not received), ATE max 7.9 mm and 0.060 deg, p95 latency 44.7 to 45.2 ms. The fifth block (40 to 50 min) has 95.8 % of its scans with a pose against a gate of 95 %, so it was close to invalid. The images of the host were used as they are. Not covered: longer runs, what the memory consists of, other maps. The numbers and the per-prediction comparison are in the [entry](progress/2026-12-02-node-memory-host.md); the rule is in [Node memory](sim_eval.md#node-memory).

## Not covered yet

The rest of [#80](https://github.com/atinfinity/glim_localization/issues/80):
- other baselines (another NDT scan matcher, with a pose predictor, hdl_localization);
- a real bag ([#5](https://github.com/atinfinity/glim_localization/issues/5)) and hard cases beyond one simulated world each: a [degenerate corridor](#results-degenerate-corridor) (one world pair) and [fast rotation](#results-fast-rotation) are measured; fast rotation with motion distortion (per-point time in the recording, deskewing) and with an IMU bias is not;
- one tuned setting per method, and throughput (playback as fast as possible);
- the memory of glim_localization on runs longer than 1 h, what it is made of (map, smoother, allocator) and a creep of a few MiB per 10 min. One simulated hour is bounded by its rule for the [node](#memory-of-the-node-one-hour) and for an [offline replay](sim_eval.md#long-run-memory), one run each;
- a map built by GLIM: [one yard map](#results-a-map-built-by-glim) only. The accuracy of the CPU odometry on `dump` in the benchmark, why its scans are lost there and real maps ([#5](https://github.com/atinfinity/glim_localization/issues/5)) are not covered;
- the changed maps with the cache of [#142](https://github.com/atinfinity/glim_localization/pull/142) (only the Gazebo bag table was measured again);
- the scans that the node loses before its callback ([#129](https://github.com/atinfinity/glim_localization/issues/129)): a [second experiment](progress/2026-12-01-points-qos-experiment.md) found which settings the loss follows in this setup; the rows keep the shipped QoS.

**Periodic stalls:** in the offline replay of one other recording (Gazebo yard, 601 frames, one thread, arm64) the CPU odometry has the same kind of stall: 12 frames of 204 to 319 ms against a median of 9.9 ms, the first at 10 s. Their rows follow `smoother_lag` (shipped 5.0): with 3.0 there are 24 stalls, first at 6 s, of at most 198 ms; with 8.0 there are 6, first at 16 s, of at most 470 ms; the accuracy is the same. Not concluded: a recommended value (a smaller window gives more but shorter stalls, and other costs were not measured), and, from this replay alone, that the stalls of the benchmark are the same ones (the pattern is the same; the next paragraph has what was found later). `lru_thresh` does nothing with `use_keyframes` false, the shipped default, and `isam2_relinearize_skip` 10 moved nothing (its trajectory is byte-identical to the base, so it is not shown that the key had any effect in this run). The GPU odometry was not run. The numbers are in the [progress entry](progress/2026-12-01-stall-probe.md).

**With the cache of the map factor linearizations** ([#142](https://github.com/atinfinity/glim_localization/pull/142)): in the offline replay the stalls are the smoother's batch steps, which linearized every map factor again at unchanged poses ([entry](progress/2026-12-01-cpu-factor-cache.md)). Online the batch steps were not counted; the stalls were gone with the cache, the only difference in the code between the two builds. A separate session of six interleaved `same` CPU runs on 2026-12-01 measured 11, 13 and 12 stalls per run and a latency maximum of 541 to 546 ms on main (4d48255), and no stall and a maximum of 47 to 57 ms with the cache (ddc4c4c); the median was 40.1 and 39.3 ms. Six runs of one recording; the other maps were not run. The [table above](#results-gazebo-bag) is another session with another recording ([entry](progress/2026-12-01-benchmark-with-cache.md)): no stall in three CPU runs, with no run of main before the cache beside them.

**Changed maps:** [above](#results-changed-maps). Two earlier sessions were run and both are invalid by the rule fixed before them (every method must pass on `same` with at least 95 % of the scans answered); they stay invalid, also after the [rule was replaced](#session-validity); nothing is concluded from them, and their numbers are not mixed with the table. The table covers four maps of one room.

Measurements and decisions are in the progress entries: the [Gazebo bag session](progress/2026-12-01-benchmark-with-cache.md), the [one before it](progress/2026-12-01-gpu-benchmark.md) (commit `19d0905`), the [changed maps](progress/2026-12-01-bench-changed-maps.md), the [map built by GLIM](progress/2026-12-02-bench-glim-map.md), the [wrong initial poses](progress/2026-12-02-bench-init-offset-results.md), the [degenerate corridor](progress/2026-12-03-sim-corridor-results.md), the [fast rotation](progress/2026-12-04-sim-rotation-results.md), and the [first one](progress/2026-11-28-benchmark-lidarloc-gazebo.md) (2026-11-28, CPU only, another recording of the same world, commit `996a795`), whose numbers are not mixed with these.
