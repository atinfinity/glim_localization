# glim_localization

LiDAR-IMU localization on a prebuilt 3D map, built on top of [GLIM](https://github.com/koide3/glim) and [gtsam_points](https://github.com/koide3/gtsam_points). Instead of forking GLIM, it uses GLIM as a library: GLIM itself is not modified, and a localization module replaces GLIM's odometry module, adding scan-to-map VGICP factors against a fixed, prebuilt map to GLIM's tightly coupled LiDAR-IMU fixed-lag smoother. The core library is ROS-independent and drives an offline replay tool as well as two ROS 2 integrations: a GLIM extension module (R1, for evaluation) and a dedicated lifecycle node (R2, for deployment).

<img src="docs/media/replay_os1_128.gif" width="720" alt="Localization on a real Ouster OS1-128 sequence in an oblique 3D view: the prebuilt map colored by height, the current scan in magenta, the current pose in orange and the estimated path in blue, with the tracking state and the inlier ratio above">

*Offline replay on a real sequence, oblique 3D view: the last 30 s of a run, localized on a map built from its first 80 s (scans not used for the map). Each scan (magenta) is placed on the prebuilt map (colored by height) by the estimated pose (orange dot), the estimated path is blue, and the tracking state and inlier ratio are above. Regenerate with [`scripts/render_demo.py`](docs/replay.md#real-data-clip). The [synthetic-data version](docs/replay.md#demo-animation) has a ground truth.*

> [!NOTE]
> Demo data: "LiDAR-IMU Mapping Test Dataset (OS1-128)", sequence `os1_128_01_downsampled`, by Kenji Koide (AIST), <https://doi.org/10.5281/zenodo.7233945>, licensed under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). The animation is rendered from glim_localization replay outputs on this data. Changes: the data was mapped, localized, subsampled, cropped and rendered as an animation; the animation is not the original data, and the data is not redistributed here.

<img src="docs/media/sim_viz.webp" width="640" alt="RViz2 view from above a Gazebo room: the prebuilt map in gray, the current scan in orange on the walls, the pose axes, and the estimated path in cyan over the white ground truth">

*The ROS 2 node (R2) on a Gazebo bag in RViz2, three times as fast as real time: the map (`~/map`, gray), the scan placed by the estimate (`~/aligned_points`, orange), the pose, and the estimated path (cyan) over the ground truth (white). Regenerate with [`scripts/sim_viz.sh`](docs/sim_eval.md#rviz2-capture).*

> **Status: under development. CPU by default; the GPU module (CUDA image) is tested on synthetic data only.** The core, the offline tools and both ROS 2 integrations work on synthetic data and pass CI. Real-data evaluation is limited (see [Limitations](#limitations)). The interfaces may still change. Details: [Status and limitations](docs/status.md), [progress](docs/progress/README.md), [open issues](https://github.com/atinfinity/glim_localization/issues).

## Features

- Replaces GLIM's odometry module with a localization module that adds scan-to-map VGICP factors (unary factors against fixed map submaps) to GLIM's tightly coupled LiDAR-IMU fixed-lag smoother.
- Loads maps directly from GLIM dump directories, or from maps compiled by `map_compiler` (from a GLIM dump, a PCD file or a PLY file). `map_compiler` can also export a 2D occupancy grid (map_server PGM + YAML) for Nav2, and the map as a PCD file.
- ROS 2 integration via a GLIM extension module (R1, for evaluation) and a dedicated lifecycle node (R2, for deployment).
- GLIM itself is not modified; this repository links against it.
- Quality monitoring with the states INITIALIZING, TRACKING, DEGRADED and LOST, published on `~/status` and `/diagnostics`.
- Offline replay without ROS, bag conversion and evaluation (ATE, RPE, timing) for reproducible tests.
- Headless Docker build (Ubuntu 24.04 + ROS 2 Jazzy), CPU by default, with an optional CUDA image for the GPU odometry module.

```mermaid
flowchart LR
  dump["GLIM dump"] --> compiler["map_compiler"]
  pcd["PCD / PLY file"] --> compiler
  compiler --> map["compiled map"]
  compiler -.->|"--occupancy-grid"| grid2d["2D grid<br/>(PGM + YAML)"]
  dump --> core
  map --> core["localization core<br/>(libglim_localization)"]
  bag["rosbag2"] -->|bag_to_replay.py| dataset["replay dataset"]
  dataset --> replay["glim_localization_replay"] --> eval["evaluate.py"]
  core --> replay
  core -->|libodometry_localization_cpu.so / _gpu.so| r1["R1: glim_rosnode / glim_rosbag<br/>+ extension"]
  core --> r2["R2: glim_localization_node<br/>(lifecycle)"]
```

## Getting started

You need Docker with Compose. From the repository root on the host:

```bash
docker compose -f docker/compose.yaml build      # build the image
scripts/docker_run.sh scripts/ci.sh              # dependency check, build, all tests
scripts/docker_run.sh scripts/test_replay_e2e.sh # synthetic replay and evaluation, results in out/phase4_e2e/
```

Then, with your own PCD map in `out/` and inside the container (`scripts/docker_run.sh` opens a shell), compile the map and start the ROS 2 node. The guide covers the initial pose and the sensor config:

```bash
/ws/build/core/tools/map_compiler /ws/out/map.pcd /ws/out/map --grid-size 50 --voxel-size 0.1
source /ws/build/colcon/install/setup.bash
ros2 launch glim_localization_ros2 localization.launch.py map_path:=/ws/out/map
```

The step-by-step guide, including real bags and setting the initial pose, is [docs/getting_started.md](docs/getting_started.md).

Whether to load a GLIM dump or a point cloud (PCD or PLY) map, and which one to keep, is in [Which map to keep](docs/getting_started.md#which-map-to-keep).

## Benchmark example

One example from the [Benchmark](docs/benchmark.md) page: the ROS 2 node (R2) against [lidar_localization_ros2](https://github.com/rsasaki0109/lidar_localization_ros2) (NDT) on the Gazebo bag of [Simulation evaluation](docs/sim_eval.md), with the same map and initial pose, `ros2 bag play` at 1x, and the median of three runs per method.

<img src="docs/media/benchmark_gazebo.svg" width="760" alt="Bar charts per method on the Gazebo bag. Latency median: glim_localization 40.3 ms (p95 44.2), with the GPU odometry 23.6 ms (p95 26.5), NDT with IMU 19.5 ms (p95 22.1), NDT without IMU 18.0 ms (p95 22.6). ATE translation RMSE: 3.5, 3.5, 13.5 and 13.0 mm">

| Method | ATE trans RMSE [mm] | Latency median / p95 [ms] | CPU per scan [ms] | Peak RSS [MiB] |
|---|---:|---:|---:|---:|
| glim_localization | 3.5 | 40.3 / 44.2 | 124.3 | 805 |
| glim_localization (GPU) | 3.5 | 23.6 / 26.5 | 104.4 | 450 |
| lidar_localization_ros2 NDT (IMU, default) | 13.5 | 19.5 / 22.1 | 143.9 | 97 |

> [!NOTE]
> This is the easy case: a simulated bag with almost noise-free scans, slow planar motion, a map that matches the scene exactly, and the ground truth as the initial pose. It says little about real data. Each method runs with its own defaults. The rows were measured on one host (Intel i7-9800X, Docker, amd64); only the GPU row used the GPU (an RTX 2080 Ti). With the CPU odometry, glim_localization's memory still grows during the 60 s bag and had not settled; with the GPU odometry its host memory is 443 to 446 MiB after 15 s and 440 to 450 MiB at the end (the 222 MiB on the GPU not included), and the CPU time per scan does not include the work on the GPU. The other conditions (changed maps, a map built by GLIM, fast rotation, a wrong initial pose), every column and every caveat are on the [Benchmark](docs/benchmark.md) page.

## Documentation

The pages below are also published as a project site: <https://atinfinity.github.io/glim_localization/>.

| Page | Content |
| --- | --- |
| [Getting started](docs/getting_started.md) | Step-by-step first run: build, tests, synthetic replay, your own map and bag, live ROS 2 |
| [Build and test](docs/build.md) | Requirements, Docker image, CI scripts, ccache, CUDA variant and GPU configs |
| [Map preparation](docs/maps.md) | GLIM dumps, `map_compiler` and its PCD and PLY options, 2D occupancy grid export for Nav2 |
| [Offline replay and evaluation](docs/replay.md) | Replay datasets, bag conversion, `glim_localization_replay`, `evaluate.py` |
| [Simulation evaluation](docs/sim_eval.md) | Gazebo world with exact ground truth, `scripts/sim_eval.sh` (manual, not in CI) |
| [Benchmark](docs/benchmark.md) | Comparison with lidar_localization_ros2 (NDT) on the Gazebo bag: accuracy, latency, CPU, memory (manual, not in CI) |
| [ROS 2](docs/ros2.md) | Launch files, R1 extension, R2 lifecycle node, parameters, topics, services, TF |
| [Status and limitations](docs/status.md) | Progress, open work and known limitations |
| [Design](docs/DESIGN.md) | Architecture and design decisions |
| [Dependencies](docs/DEPENDENCIES.md) | Pinned dependencies, provenance and licenses |
| [Implementation plan](docs/IMPLEMENTATION_PLAN.md) | Phases and their state |
| [Progress](docs/progress/README.md) | Verification results, measurements and decisions, one file per entry; the earlier history is in [PROGRESS.md](docs/PROGRESS.md) |
| [Contributing](CONTRIBUTING.md) | Issues, pull requests and the development workflow |

## Limitations

- Real-time capability is not established. Accuracy on real data is measured on one route only, and there the error of the GLIM map dominates ([entry](docs/progress/2026-11-30-odyssey-evaluation.md)); the GPU module is tested on synthetic data only.
- No global relocalization ([#3](https://github.com/atinfinity/glim_localization/issues/3)). The [initial pose yaw search](docs/ros2.md#initial-pose-yaw-search) is off by default, needs a position close to the true one and is verified on synthetic data only.
- An IMU-rate odometry is not published; pose covariance is not published (the replay can record it, off by default).
- Map input: `map_compiler` holds the whole cloud in memory and rejects more than 2^31 - 1 points after downsampling ([#12](https://github.com/atinfinity/glim_localization/issues/12)). The 2D occupancy grid uses one height band for the whole map, so it suits roughly flat sites; it is checked against map_server's loading rules in a test, but not with a running Nav2 stack.
- A LiDAR with an IMU is required; LiDAR-only input is not supported.

The full list is in [Status and limitations](docs/status.md#limitations).

## License

MIT. Portions are derived from GLIM / glim_ros2 (MIT, Copyright (c) 2024 koide3). See `LICENSE`.

Provenance and licenses of the pinned C++ dependencies (GTSAM, BSD-3-Clause; gtsam_points, GLIM, and glim_ros2, MIT) are in [docs/DEPENDENCIES.md](docs/DEPENDENCIES.md). It records the digest the ROS base image is pinned to, but does not cover the contents of that image, the Ubuntu packages, or the Python tooling.

## Acknowledgements

This package builds on [GLIM](https://github.com/koide3/glim), [glim_ros2](https://github.com/koide3/glim_ros2) and [gtsam_points](https://github.com/koide3/gtsam_points) by koide3, and on [GTSAM](https://github.com/borglab/gtsam). If you use it, please cite it as described in [CITATION.cff](CITATION.cff), and cite GLIM.
