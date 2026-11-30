# Benchmark against other localization packages

A manual comparison of glim_localization with other LiDAR localization packages on the same data and the same map ([#80](https://github.com/atinfinity/glim_localization/issues/80)). It does not run in CI. Step 1 covers one baseline, [rsasaki0109/lidar_localization_ros2](https://github.com/rsasaki0109/lidar_localization_ros2) (NDT scan-to-map registration on a PCD map), on the Gazebo bag of [`scripts/sim_eval.sh`](sim_eval.md).

> [!NOTE]
> The Gazebo bag is the easy case: the scans are instantaneous and almost noise-free, the motion is planar and slow, the map matches the scene exactly, and the initial pose is the ground truth (see [Simulation evaluation](sim_eval.md)). The conditions where the methods should differ most are absent, and the defaults of both methods are used without tuning. The results say little about real data ([#5](https://github.com/atinfinity/glim_localization/issues/5)).

## Results (Gazebo bag)

Three runs per method, `ros2 bag play` at 1x, one run at a time. Median over the runs, with the range in brackets when the runs differ. A cell where some runs have no value says "[k of n runs]"; there is none here. Host: Intel i7-9800X (8 cores, 16 threads), Docker, amd64, CPU only.

| Method | Runs | ATE trans RMSE [mm] | ATE rot RMSE [deg] | RPE trans RMSE [mm/m] | RPE rot RMSE [deg/m] | Latency median [ms] | Latency p95 [ms] | Latency max [ms] | CPU per scan [ms] | CPU [% of a core] | Peak RSS [MiB] | Scans with a pose |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| glim_localization | 3 | 3.5 | 0.038 | 2.0 | 0.027 (0.027 to 0.028) | 40.4 (40.2 to 40.5) | 304.0 (292.5 to 314.0) | 563.8 (535.4 to 574.2) | 137.6 (136.8 to 137.8) | 138 (137 to 138) | 805 (805 to 809) | 0.972 (0.968 to 0.980) |
| lidar_localization_ros2 NDT (IMU, default) | 3 | 13.3 (13.2 to 13.3) | 0.069 (0.069 to 0.070) | 7.6 | 0.082 (0.076 to 0.086) | 19.3 (19.2 to 19.7) | 22.5 (22.0 to 22.8) | 25.4 (25.4 to 25.5) | 145.3 (145.2 to 146.2) | 145 (145 to 146) | 100 (99 to 100) | 0.995 (0.990 to 0.998) |
| lidar_localization_ros2 NDT, no IMU | 3 | 13.1 (13.0 to 13.1) | 0.065 (0.064 to 0.067) | 6.8 (6.7 to 7.4) | 0.079 (0.068 to 0.080) | 18.2 (18.1 to 18.5) | 22.9 (22.0 to 23.1) | 27.9 (27.5 to 29.3) | 169.8 (168.9 to 169.9) | 170 (169 to 170) | 99 (99 to 100) | 0.992 (0.987 to 0.995) |

![Latency and ATE per method on the Gazebo bag](media/benchmark_gazebo.svg)

In short, on this bag:
- **Accuracy:** glim_localization is about 4 times more accurate (3.5 mm against 13 mm ATE, and 2.0 against 7 mm/m RPE). Both are in the millimeter range, far below what matters for most robots.
- **Latency:** NDT answers in half the time at the median (19 ms against 40 ms), and has no tail, with twice the threads (NDT 4, glim_localization 2, each method's default). glim_localization stalls for about 0.5 s 12 times in the 60 s (p95 304 ms, max 564 ms), then catches up within about 6 scans. In every run the stalls come at 10, 15 and 20 s, then every 3.3 to 5 s, more often 3.3 s towards the end. They are likely the same as the CPU odometry's known spike (max 507 ms per frame in the [GPU profile](progress/2026-11-28-gpu-profile.md)); their cause is not investigated yet.
- **CPU:** about the same CPU time per scan (138 ms against 145 to 170 ms, that is 1.4 to 1.7 cores at 10 Hz), with each method's own thread defaults (glim_localization 2, NDT 4).
- **Memory:** the peak on this 60 s bag is 805 MiB for glim_localization against 100 MiB for NDT, but it is not a fixed footprint. glim_localization has about 90 MiB at activation, with the map loaded; its RSS grows to about 760 MiB in the first 15 s of the run and in steps to 775 to 800 MiB at the end, without having settled. The growth is not the map, and what grows is not investigated. NDT stays flat at 84 to 100 MiB.
- **Scans with a pose:** glim_localization gives no pose for 2 to 3 % of the scans, NDT for 0.2 to 1.3 %. Every method misses the first scan (stamp 0). NDT run 1 also misses the scans at 0.1 to 0.4 s and 0.9 s, a start-up burst. The node had loaded the map about 11 s before the playback started and logs no registration for these scans, so it drops them before registration. The other misses are spread over the run, sometimes several in a row, and not at the stalls. The cause is not established. Both nodes subscribe best effort (sensor data QoS), so a scan may be dropped before it reaches the method.
- **The IMU** makes no difference to NDT's accuracy on this bag; it lowers its CPU time by 15 %.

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

`bench/host.json` records the CPU, `nproc`, the image IDs, the ROS and Fast DDS package versions of each image, the commit and whether the tree had uncommitted changes (`dirty`). One benchmark with 3 runs per method takes about 15 minutes once the images exist. The baseline image takes about 20 minutes to build the first time.

### Changed maps

The third argument is a comma list of the variants of [`sim/scripts/world_variant.py`](https://github.com/atinfinity/glim_localization/blob/main/sim/scripts/world_variant.py) (see [Map changes](sim_eval.md#map-changes-mapchange)). It needs `scripts/sim_scenarios.sh <name> mapchange` on the same recording, and without it the script behaves as above. `same`, the map of the recording itself, is added as the control.
- **Before anything is built,** `sim/scripts/bench_maps.py check` exits 2 when a name is unknown, a variant PCD does not match its sha256 in `variants.json`, or the `same` PCD is not byte-identical to `out/<name>/map.pcd`.
- **Step 3** then compiles each variant once with `map_compiler --grid-size 50 --voxel-size 0.1 --num-threads 1 --export-pcd` into `bench/maps/<variant>/`: `map/` for glim_localization and `map_export.pcd` for the baselines, so every method gets the points of one compile. `map.json` records the variant, what it removed and added, and the sha256 of the source PCD, the export, the compiled map (`map_tree_sha256`), `map_compiler` and its arguments. A failed prepare removes `bench/maps`.
- **Step 4** runs, for run k, for each variant, for each method, so a session cut short loses whole rounds and not single variants. The output is `bench/maps/<variant>/<method>/run<k>`, with `map_ref.json` (variant, export sha256, tree sha256, read back from `launch.txt` or `params/overrides.json`, i.e. from the map the node was launched with) next to the recorder files. `bench/host.json` gets the load averages (1, 5, 15 min) before and after each run (`loads`; a run that failed has no entry).
- **Failures:** a failing run (the node not active, a lost cloud, a crash) is reported and the session goes on; the compare runs at the end and the script exits 1. A failed `prepare` stops the script and prints the tail of the `map_compiler` log.
- **Step 5** passes `--maps` to `compare_methods.py`, which then reads `bench/maps` and writes only `benchmark_maps.json` and `benchmark_maps.md`. Its exit code 3 (invalid session) is printed as such and returned.

The rule below holds for every run, with or without maps, and is a change of the plain benchmark: a run exists (`resources.json`) only when the recorder got as many clouds as the bag has and the run finished; `"node_exited": true` is added when the node died during the playback. A run that fails or is stopped half-way leaves no `resources.json`. `bench/host.json` also lists `methods` and, with maps, `variants`.

### GPU odometry

`SIM_BENCH_GPU=1` adds the method `glim_gpu` (glim_localization with the [GPU odometry](https://github.com/atinfinity/glim_localization/blob/main/glim_localization/config/gpu/config.json)), with or without changed maps. Unset or `0`, nothing changes: the same docker calls and the same files. Any other value exits 2. It needs an amd64 host with an NVIDIA GPU, the NVIDIA Container Toolkit, and the CUDA image, which the script does not build:

```bash
docker compose -f docker/sim/compose.yaml build loc-cuda   # glim_localization:dev-cuda, or GLIM_LOC_CUDA_IMAGE
```

- **Service:** `loc-cuda` of `docker/sim/compose.yaml` (profile `cuda`) has its own build volume, `build_cuda`, so the CPU method keeps its CPU build. Step 3 also builds there, with the GPU tests required (`bench/build_cuda.log`). `glim_gpu` runs last in every round, so the CPU methods keep their order. It loads the map that the CPU image compiled.
- **Config:** `ros_config.py --gpu` writes the config of `glim` and adds the shipped `gpu/config.json`; the map path and the initial pose go to `config_odometry_localization_gpu.json`. A recording without that file must be made again with `scripts/sim_eval.sh`.
- **Evidence:** `sim/scripts/bench_gpu.py` samples the device memory and utilization (`nvidia-smi`, the sum over the GPUs) before the node starts, at 1 Hz, and after the node is gone (`gpu_samples.jsonl`). A run exists only when `node.log` says `odometry backend: gpu`, the memory rose by at least 64 MiB, there are at least 10 samples, the memory after the run is within 64 MiB of before, and the utilization before the run is a number of at most 5 %. `resources.json` then has `gpu` (`backend`, `before_mib`, `peak_mib`, `after_mib`, `peak_delta_mib`, `utilization_before`); `compare_methods.py` calls a `glim_gpu` run without it an `error`.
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

### Metrics

- **Accuracy:** ATE and RPE (over 1 m) against `traj_gt.txt` with the functions of [`scripts/evaluate.py`](replay.md), without alignment. The window starts 2 s after the first cloud. They cover only the scans with a pose, so a scan without a pose does not lower them; the outcome and the tracked share below do count it, and ATE and RPE are shown for a cell only when every run of it kept tracking (`pass` or `inaccurate`), else the cell shows the outcome counts. Both methods publish the pose of the IMU frame in the map frame, which is what the ground truth gives.
- **Outcome and tracked share:** per run, `scripts/compare_methods.py` gives one outcome, the first that applies: `error` (the harness failed: a run, file or recording is missing or unreadable, or the runs have different clouds; the compare exits 1), `no_pose` (fewer than 2 poses in the window), `diverged` (any pose in the window beyond 1.0 m or 10 deg; a pose that matches no cloud and has no ground truth is only counted), `stopped` (the last pose is more than 1.0 s before the last cloud, or the node was gone at the end), `incomplete` (fewer than 90 % of the clouds in the window have a pose), `pass` (every pose within 0.1 m and 1 deg) or `inaccurate`. The tracked share is the clouds in the window with a pose within 0.1 m and 1 deg, over all clouds in the window.
- **Latency:** the time the recorder receives the pose minus the time it receives the cloud with the same header stamp (within 1 ms), on its monotonic clock. Both methods stamp the pose with the stamp of the cloud. It includes the transport to the recorder, the same for both.
- **Scans with a pose:** the share of the clouds that the recorder received (all 601 in every run: its subscription is reliable) that got a pose.
- **CPU:** `utime + stime` of the node process (`/proc/<pid>/stat`) at the first and the last cloud, divided by the number of scan periods, and as a mean percentage of one core.
- **Memory:** `VmHWM` (peak RSS) of the node process at the end, which depends on the length of the bag (see the results). The recorder also samples `VmRSS` at 1 Hz (`rss_kb` in `resources.json`). For `glim_gpu` this is not the whole footprint, as the host RSS does not count the device memory.
- **Peak GPU memory** (a column only when `glim_gpu` ran, `n/a` for the other methods): the device memory, peak minus before the run, sampled at 1 Hz.

## Fairness

- **The same map.** `sim/scripts/localize.sh` exports the compiled map with `map_compiler --export-pcd` as `map_export.pcd` (235193 points, the 0.1 m voxel map of glim_localization). The baseline loads it as one PCD and builds its NDT target at its default 1.0 m resolution, with the scans downsampled at 0.2 m. glim_localization uses the same points in 50 m tiles, with its default VGICP voxel maps at 0.5, 1.0 and 2.0 m.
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

glim_localization runs `localization.launch.py` of glim_localization_ros2 with the config that `sim/scripts/ros_config.py` writes, the helper that [`scripts/sim_viz.sh`](sim_eval.md#rviz2-capture) also uses: the Gazebo topics, `global_shutter_lidar`, and the initial pose. Nothing else is changed (the benchmark leaves `map_cloud_voxel` at its default; sim_viz.sh coarsens it for the display).

## Baselines

| Package | Version | License | Built from |
| --- | --- | --- | --- |
| [rsasaki0109/lidar_localization_ros2](https://github.com/rsasaki0109/lidar_localization_ros2) | v1.12.0 (`6f6cf9a348db2f2a9cf37acffd5e90199ba46248`) | BSD-2-Clause | `docker/baseline/Dockerfile`, Release |
| [rsasaki0109/ndt_omp_ros2](https://github.com/rsasaki0109/ndt_omp_ros2) | `17ce1e19831447a1f5bc5a68a4522fa8087f8933` | BSD-2-Clause | the same |

Both are cloned at these commits when the image is built. They are not vendored, nothing of them is shipped, and the image is not part of CI. The image uses the same pinned `ros:jazzy-ros-base` as the other images.

## Not covered yet

The rest of [#80](https://github.com/atinfinity/glim_localization/issues/80):
- other baselines (another NDT scan matcher, with a pose predictor, hdl_localization);
- a real bag ([#5](https://github.com/atinfinity/glim_localization/issues/5)) and hard cases: fast rotation, a degenerate corridor, a map that differs from the scene, a wrong initial pose;
- one tuned setting per method, throughput (playback as fast as possible) and the GPU mode;
- whether the RSS of glim_localization is bounded on long runs, and what grows;
- the cause of glim_localization's periodic stalls.

Measurements and decisions are in the [progress entry](progress/2026-11-28-benchmark-lidarloc-gazebo.md).
