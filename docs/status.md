# Status and limitations

> **Status: under development. CPU by default; the GPU module (CUDA image) is tested on synthetic data only.** The core, the offline tools and both ROS 2 integrations work on synthetic data and pass CI. Real-data evaluation is limited (see [Limitations](#limitations)). The interfaces may still change.

Measurements and the history behind these items are in [PROGRESS.md](PROGRESS.md) and the [progress entries](progress/README.md); the plan is in [IMPLEMENTATION_PLAN.md](IMPLEMENTATION_PLAN.md).

## Progress

| Phase | Content | State |
| --- | --- | --- |
| 0 to 2 | Docker environment, repository skeleton, MapManager and map I/O | Done |
| 3 | CPU localization odometry, quality monitoring (INITIALIZING / TRACKING / DEGRADED / LOST) | Done |
| 4 | Offline replay, bag conversion, evaluation, evaluation mapper | Done |
| 5 | ROS 2: glim_ros2 layer, msgs, IMU gap policy, publisher and TF, R1 extension, R2 lifecycle node | Done |
| 5 | Launch files, YAML parameter files, RViz config, `~/map` | Done |
| 6 | `map_compiler` PCD and PLY input, 2D occupancy grid export, covariance recomputation for GLIM dumps | Done |
| 6 | README and user docs | Done |
| 6 | Optional wheel odometry fusion: wheel factor, IMU gap reset extrapolation ([#14](https://github.com/atinfinity/glim_localization/issues/14)) | Done; no covariance weighting, no change to the state rules ([decision](progress/2026-11-28-wheel-state-decisions.md)) |
| 6 | GPU (CUDA) odometry module, selected by the odometry config (CUDA image) | Done; tiles streamed within a byte budget with prefetch; real-data GPU timing open ([#23](https://github.com/atinfinity/glim_localization/issues/23)) |

## Open work

Not done yet (open issues):

- GPU follow-ups ([#23](https://github.com/atinfinity/glim_localization/issues/23)): real-data timing on the GPU and streaming tiles from disk. Tile prefetch and a GPU memory budget are done (synthetic data, [progress entry](progress/2026-11-25-gpu-tile-streaming.md)). The GPU module itself is in place ([CUDA variant](build.md#cuda-variant)).
- Relocalizer ([#3](https://github.com/atinfinity/glim_localization/issues/3)): global relocalization (no pose given), and a better use of the yaw search (accumulated scans, roll and pitch from gravity, height from the map). The yaw search around a given pose is in place ([Initial pose yaw search](ros2.md#initial-pose-yaw-search)).
- `map_compiler` follow-ups ([#12](https://github.com/atinfinity/glim_localization/issues/12)): streaming large clouds, per-tile covariance estimation, and tile selection by bounding box.
- Evaluation on real data against an independent reference beyond one route ([#5](https://github.com/atinfinity/glim_localization/issues/5)) and in simulation ([#9](https://github.com/atinfinity/glim_localization/issues/9)).
- Follow-ups for robustness, the IMU gap policy, the publisher and the R2 node ([#6](https://github.com/atinfinity/glim_localization/issues/6), [#8](https://github.com/atinfinity/glim_localization/issues/8), [#10](https://github.com/atinfinity/glim_localization/issues/10), [#13](https://github.com/atinfinity/glim_localization/issues/13)).

## Limitations

- **GPU module tested on synthetic data only.** The GPU module (CUDA image) is verified on one Turing GPU with synthetic data ([PROGRESS](PROGRESS.md)); it streams map tiles within a byte budget and prefetches them along the predicted path ([progress entry](progress/2026-11-25-gpu-tile-streaming.md), [#23](https://github.com/atinfinity/glim_localization/issues/23)). With the CPU module, on one 10 Hz OS1-128 sequence (Docker, arm64) the mean was about 93 ms per frame for a 100 ms period, with p99 spikes over 1 s, and the ratio of processing time to data length varied between runs (1.06 and 0.64); real-time capability is not established.
- **Not yet verified:** accuracy on real data beyond one Odyssey route (OS1-128, two runs 69 minutes apart, map from one, localization on the other, start pose from the ground truth): ATE translation RMSE 0.33 m, most of it the error of the GLIM map itself ([progress entry](progress/2026-11-30-odyssey-evaluation.md)), besides an earlier OS1-128 sequence compared with GLIM's own trajectory (ATE translation RMSE about 0.023 to 0.025 m, a consistency figure, not accuracy); real robots and real-time sensor input (the R2 component in a multithreaded container, `component_container_mt`, is tested on synthetic bags only); most measurements so far ran in the Docker image on arm64 (CI runs the tests on both amd64 and arm64, but measured timings are mostly from arm64); PCD maps from a real mapping pipeline (for example sdf2map, [#9](https://github.com/atinfinity/glim_localization/issues/9)); integration with Nav2 or an external EKF.
- An IMU-rate odometry is not published.
- The [initial pose yaw search](ros2.md#initial-pose-yaw-search) is off by default and needs a position close to the true one; it is verified on synthetic data only, and its timing on real scans is not measured. No global relocalization ([#3](https://github.com/atinfinity/glim_localization/issues/3)).
- Right after the node becomes active, the first messages can be missed (cause not confirmed; DDS discovery is suspected). In R2 set the first pose with `~/initialize`, which replies; otherwise publish `/initialpose` after the node is matched, or resend it.
- IMU gaps in ROS (`on_imu_gap: reset` in the shipped config): a gap up to `imu_gap_reset_max` (0.5 s) resets the estimate from its own prediction; a longer gap, or one that neither the wheels nor the gyro bridge, goes LOST until an external initialization. The replay tool defaults to `--on-imu-gap abort` (exit code 3).
- Degenerate directions are not detected, and pose covariance is not estimated. Objects thinner than a voxel can bias the estimate.
- **Long plain corridors:** once the walls within lidar range carry no structure along the corridor, the map no longer fixes the position along it, and the estimate drifts while it stays TRACKING. The drift then depends on how the map is cut into tiles, because each tile's voxel grid pulls the estimate by a few mm per frame with its own sign. In the simulated corridor, the largest error along it while driving through (phase B) was 24 m with the shipped 50 m tiles and 22 m with one tile; with features on the walls the error was 1.75 m with 50 m tiles and 0.39 m with one tile. These are offline replays with one thread. On the ROS node in the [benchmark](benchmark.md#results-degenerate-corridor) (50 m tiles, 3 runs per odometry, CPU and GPU) the error in phase B was 21 to 67 m in the corridor and 9.7 to 76 m with features on the walls, with no recovery once the end wall was in range, while NDT stayed within 0.45 m with the features; offline replays on arm64 reproduce this failure ([#181](https://github.com/atinfinity/glim_localization/issues/181), [progress entry](progress/2026-12-03-node-vs-replay-control.md)), and the one-thread replay's recovery with features is one favourable draw of the random grid sampler: a one-thread replay is byte-reproducible, but over 10 new draws (forced by dropping clouds while the robot stands still) it recovers in C in 2 with one preprocess thread and in 0 with the shipped two ([#183](https://github.com/atinfinity/glim_localization/issues/183), [progress entry](progress/2026-12-03-sampler-redraw.md)). Two threads and dropped clouds each act as such a redraw, so the 1.75 and 0.39 m above are single draws, and the control world is marginal for glim_localization. A fix that drops weak directions from the map factors was evaluated (a probe, no code) and stopped: the corridor and the feature world were almost equally weak by that measure ([#170](https://github.com/atinfinity/glim_localization/issues/170)).
- Map input: `map_compiler` holds the whole cloud in memory (roughly 300 bytes per point) and rejects more than 2^31 - 1 points after downsampling ([#12](https://github.com/atinfinity/glim_localization/issues/12)). The 2D occupancy grid uses one height band for the whole map, so it suits roughly flat sites; it is checked against map_server's loading rules in a test, but not with a running Nav2 stack.
