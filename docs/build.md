# Build and test

How to build the Docker image, build the packages and run the tests, including the optional CUDA image. For a guided first run, see [Getting started](getting_started.md).

## Requirements

- Docker with Compose. Builds and tests run in an Ubuntu 24.04 + ROS 2 Jazzy image (`docker/Dockerfile`). Builds outside this image are not supported.
- The image pins GLIM (commit `1a197c9`), glim_ros2 (commit `4d4ec52`, with a build-only patch that drops the cv_bridge dependency), GTSAM 4.3.0 and gtsam_points 1.2.2, all built for CPU (`BUILD_WITH_CUDA=OFF`). The base image `ros:jazzy-ros-base` is pinned by digest, and the GTSAM and gtsam_points debs by their SHA256 per architecture: if the PPA replaces a deb under the same version, the build stops with a `SHA256 mismatch` message that names the build argument to update after the re-check. See [DEPENDENCIES.md](DEPENDENCIES.md), including [Updating the pins](DEPENDENCIES.md#updating-the-pins). An optional CUDA image for amd64 NVIDIA hosts is described in [CUDA variant](#cuda-variant), and one for Jetson Orin boards in [Jetson variant](#jetson-variant).
- A LiDAR with an IMU. LiDAR-only input is not supported.

> [!NOTE]
> **Headless.** The image has no GUI: no GLIM viewer, no Iridescence, no OpenCV and no RViz. The build and tests check that the GLIM libraries and ours do not link GUI libraries. Visualize from another machine on the same ROS 2 network if needed; see [Networking](getting_started.md#networking) for what that takes.

## Build and test

From the repository root on the host:

```bash
docker compose -f docker/compose.yaml build      # build the image
scripts/docker_run.sh scripts/ci.sh              # dependency check, build, all tests
```

`scripts/docker_run.sh <command>` runs a command in the container. The repository is mounted at `/ws/src/glim_localization`, build outputs go to a Docker volume at `/ws/build`, and the host directory `out/` is mounted at `/ws/out` (use it to exchange data, maps and results). Without a command it opens a shell.

`scripts/ci.sh` runs, in order: `check_deps.sh`, `build_core.sh` (core with plain CMake and its tests, into `/ws/build/core`), `build_colcon.sh` (all packages, into `/ws/build/colcon/install`), `test_colcon.sh`, `test_interfaces.sh`, `test_python.sh` and `test_replay_e2e.sh`. Each script can also be run alone. `build_colcon.sh` reuses the core build directory of `build_core.sh`, so run that first, with the same `CCACHE_DIR` setting (a different compiler launcher recompiles the shared core). `build_core.sh` and `test_colcon.sh` run the tests in parallel with `CTEST_JOBS` jobs (default: the CPU count).

`scripts/ci.sh --part <part>` runs one part of these checks; CI runs the parts as parallel jobs. The default part `all` is the full sequence above. `core-K/N` builds the core and runs the K-th of N shards of its tests (`build_core.sh` with `GLIM_LOC_CTEST_SHARD=K/N`, which runs every N-th test from the K-th, `ctest -I K,,N`); `core-1/N` also runs `check_deps.sh`. `rest` and `tools` build the core without running its tests (`GLIM_LOC_CORE_TESTS=skip`). `rest` then runs the slot check (`check_forbidden_slots.sh`), the colcon build and tests and the interface tests; `tools` runs the Python tests and the replay (`test_python.sh`, `test_replay_e2e.sh`). `core-1/N` to `core-N/N` plus `rest` and `tools` run every check of `all` once. Each part ends with `PASS: part <part>`; only `all` prints `PASS: all checks`.

> [!NOTE]
> `test_colcon.sh` unsets `ROS_DOMAIN_ID`. Each ROS test reserves a free domain ID for its run, so parallel tests do not see each other's topics.

`scripts/ci_local.sh [--force]` is an optional host-side wrapper of the same checks that reuses a recorded pass for the same tree and image, and skips docs-only changes. It is not required: GitHub Actions is the CI.

GitHub Actions (`.github/workflows/ci.yml`) runs `scripts/ci.sh` on amd64 and on arm64 (an `ubuntu-24.04-arm` runner), each in an image tagged with `scripts/image_inputs_hash.sh`, the hash of the repository files the image bakes in. A `changes` job computes that hash and detects a docs-only pull request once per run. The checks run as the matrix jobs `checks` (amd64) and `checks-arm64`, one job per part, four per architecture: `core-1/2`, `core-2/2`, `rest` and `tools` (`fail-fast` off, so one run shows every failing part). The required checks `build-and-test` and `build-and-test-arm64` keep their names and sum up the parts of their architecture: each passes only when every part passed, or when the parts were skipped for a docs-only change, and fails on a failed or cancelled part. `scripts/tests/test_ci_parts.py` checks that the matrix lists every core shard, `rest` and `tools`, so a dropped part cannot silently drop tests. Each part pulls `ghcr.io/<owner>/glim_localization:<hash>` (amd64) or `<hash>-arm64` (arm64) when it exists and builds it otherwise (every part builds a missing image; only `rest` writes the layer cache and saves the ccache). Pushes to `main` publish a missing image after the checks of that architecture pass: the publish job looks the tag up on GHCR and pushes only when it is absent. The published image is rebuilt from the layer cache, not copied from the tested run. The tag identifies the image inputs, not the image content, so Ubuntu and ROS apt updates reach it only when an input changes (or after the tag is deleted on GHCR); the base image digest and the PPA deb hashes are themselves inputs (pins in the Dockerfile). The C++ builds use a ccache saved from `main` (at most 500 MB, one per architecture); every part restores it, and only `rest`, which compiles everything (the core with its tests and the colcon packages), saves it. The repository's 10 GB Actions cache holds the two buildx layer caches (scopes `image-amd64` and `image-arm64`) and the two ccaches. Draft pull requests are skipped until they are marked ready for review.

A docs-only change skips the image, build and tests (the `changes` job skips both check jobs). `scripts/is_docs_only.sh` decides it: every changed path (both paths of a rename) is a Markdown file, a file under `docs/`, `LICENSE`, or a docs site input (`zensical.toml`, `requirements-docs.txt`, `scripts/docs_site_index.py`, `.github/workflows/docs.yml`). A pull request still reports `build-and-test` and `build-and-test-arm64`, which the ruleset requires; a push to `main` with only such paths does not run the workflow (`paths-ignore` in `ci.yml`, the same list). The Docs workflow (`docs.yml`) runs on a change to `docs/`, `README.md` or a site input: it runs the tests of the home page generator and of the docs-only detector, and builds the site with `--strict`. A change to only another Markdown file or `LICENSE` runs neither workflow's checks.

To use ccache locally, set `GLIM_LOC_CCACHE_DIR` to a host directory when calling `scripts/docker_run.sh`. It is mounted as given, so its files are owned by the container user (root), and the path must not contain `:`.

Unless prefixed with `scripts/docker_run.sh`, the commands in these docs run inside the container (`scripts/docker_run.sh` with no arguments opens a shell there) after `scripts/ci.sh` or the build scripts have run.

## Parallel containers

Two containers of `scripts/test_colcon.sh` on one Docker network (two worktrees do this: `docker/compose.yaml` fixes the project name, so both join `glim_localization_default`) must not see each other's ROS 2 nodes. `scripts/test_colcon.sh` sets `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, and each container has its own network namespace, so discovery stays inside it whatever the domain. This holds for `test_colcon.sh`; other ROS runs in two containers on the same network, with the default range, do see each other (step 1 of the check below shows it with `SUBNET`). The domain IDs that `run_test_isolated.py` reserves are unique only inside one network namespace (it reserves by binding a TCP port): two containers can pick the same one, so a concurrent run that passes proves nothing by itself. `scripts/check_ros_isolation.sh` (host side, needs the Docker socket, so not a step of `ci.sh`) checks the claim with a probe on the same fixed domain on both sides, and with `--colcon-volume <build volume>` also runs `scripts/test_colcon.sh` in two containers at once. Its first step is a control with `SUBNET` that must meet; without it the script exits 2 (inconclusive) instead of passing.

> [!WARNING]
> The isolation comes from the separate network namespaces. Containers that share one (`--network container:<name>`, or `--network host`, which is not covered by the check) are one host for `LOCALHOST`. In the recorded run, two containers sharing only the network namespace did not meet (probably the shared-memory transport of Fast DDS, which then has no `/dev/shm` in common; not isolated further), and with a shared IPC namespace too (`--ipc container:<name>`) they did. Do not rely on either. For other ROS runs that must share a namespace, give them distinct `ROS_DOMAIN_ID` values by hand; this does not apply to `test_colcon.sh`, which unsets the variable.

## CUDA variant

`docker/Dockerfile.cuda` is a second image for a Linux amd64 host with an NVIDIA GPU, a driver that supports CUDA 13.1 or later, and the NVIDIA Container Toolkit. It is the CPU image plus the CUDA 13.1 toolkit from NVIDIA's apt repository, the CUDA 13.1 build of gtsam_points 1.2.2 from the same PPA, and GLIM and glim_ros2 built with `BUILD_WITH_CUDA=ON`. The CPU image stays the default and is the only one built on arm64 and in GitHub Actions.

```bash
docker compose -f docker/compose.yaml build dev-cuda   # glim_localization:dev-cuda
scripts/docker_run.sh --cuda scripts/ci.sh             # the same checks in CUDA mode
```

`--cuda` selects the compose service `dev-cuda`: the image `glim_localization:dev-cuda` (or `GLIM_LOC_CUDA_IMAGE`), all GPUs, and its own build volume, so CPU and CUDA builds do not share `/ws/build`. In this image `scripts/ci.sh` runs in CUDA mode (`GLIM_LOC_BUILD_WITH_CUDA=ON`): our packages are configured with `BUILD_WITH_CUDA=ON`, `check_deps.sh` checks the CUDA packages and GLIM's GPU odometry module, and the GPU tests (`test_gpu_smoke`, `test_localization_odometry_gpu`) and a GPU replay in `test_replay_e2e.sh` run on the GPU. When `nvidia-smi` lists a GPU, `ci.sh` sets `GLIM_LOC_REQUIRE_GPU=1`: the GPU tests then fail instead of skipping, and the GPU replay runs and must agree with the CPU replay. Without it, ctest reports the GPU tests as skipped and `test_replay_e2e.sh` prints `SKIPPED: GPU replay`.

The GPUs come from a device reservation in compose (`deploy.resources.reservations.devices`, which any Compose v2 accepts). The image does not set `NVIDIA_VISIBLE_DEVICES`, so a container started without a device request (`docker run` without `--gpus`) sees no GPU, even on a host whose default Docker runtime is `nvidia`. On such a host, passing `-e NVIDIA_VISIBLE_DEVICES=...` exposes GPUs anyway.

> [!IMPORTANT]
> `docker compose run` does not rebuild an existing image. After you change `docker/Dockerfile.cuda`, `docker/entrypoint.sh`, `scripts/requirements.txt` or a patch under `third_party/patches/`, rebuild with `docker compose -f docker/compose.yaml build dev-cuda`. In CUDA mode `ci.sh` first runs `scripts/check_cuda_image_inputs.sh`, which fails when the image was built from other versions of these files. `GLIM_LOC_ALLOW_STALE_IMAGE=1` turns that failure into a warning.

The CUDA build adds the GPU odometry module `libodometry_localization_gpu.so`. A config selects it through `so_name` in its odometry config; the shipped GPU configs share every other file with the CPU ones:

| Use | CPU config | GPU config |
| --- | --- | --- |
| Replay (`--config`) | `glim_localization/config` | `glim_localization/config/gpu` |
| R1 (`config_path`) | `config/r1` | `config/r1_gpu` |
| R2 (`config_path`) | `config/r2` | `config/r2_gpu` |

The GPU odometry config (`config_odometry_localization_gpu.json`) has the same common keys as the CPU one, plus GLIM's GPU keyframe keys for `use_keyframes` and these map tile keys:

| Key | Default | Range | Meaning |
| --- | --- | --- | --- |
| `map_gpu_max_tiles` | 32 | >= `map_max_submaps` | Map tiles kept on the GPU; the least recently used are evicted |
| `map_gpu_memory_budget_mb` | 1024 | 1 to 1048576 | GPU memory for map tiles in MiB (estimated from each tile's points and voxels); the least recently used are evicted to stay under it. The tiles of the current frame are always kept, even above the budget, and a warning is logged at startup if the budget exceeds the device's memory |
| `map_gpu_prefetch` | true | | Upload the tiles along the predicted path ahead of use, on a background thread and CUDA stream |
| `map_gpu_prefetch_lookahead` | 1.0 | 0 to 10 s | How far ahead the path is predicted from the current velocity |
| `map_gpu_prefetch_max_tiles` | 10 | 1 to `map_gpu_max_tiles` | Tiles prefetched per frame, nearest to the path first |
| `map_gpu_warmup` | true | | Upload the tiles around the configured initial pose at the end of the module constructor, so the first frame finds them on the GPU. The time moves into the constructor (`odometry_setup_seconds`), and an upload failure is thrown there. Nothing happens if the module waits for a pose; a pose given later by `reset()` or `relocalize()` is not warmed. |

Both limits apply: a tile is evicted when either is exceeded. Prefetching never evicts a tile of the current frame and stops when the budget is full, so with a small budget it uploads less. In a CPU build, the replay tool exits with code 2 and the R2 node fails to configure when the config names the GPU module. The GPU module also fails closed when CUDA is unusable: with no visible device it does not start (replay exits with code 1, the R2 node fails to activate), and a failed upload of a tile a frame needs throws (a failed prefetch is only logged and dropped, and the tile is uploaded again when a frame needs it). The replay tool turns that into exit code 1. In R1 and R2 the exception escapes GLIM's background odometry thread and aborts the whole node process.

> [!WARNING]
> Behavior change in this release: the replay tool and the R2 node now read `so_name` in `config_odometry` and need exactly `libodometry_localization_cpu.so` or `libodometry_localization_gpu.so` (a file name, not a path). An empty or missing `so_name`, a full path, or another module is an error (replay exit 2, R2 configure fails). Before, both ignored `so_name`. R1 loads the module through GLIM and is unchanged.

For R1, copy the whole `config` directory, because `r1_gpu` refers to `../r1`.

The build argument `CUDA_ARCHITECTURES` (default `75`, Turing; for example `"75;86;89"`) sets `CMAKE_CUDA_ARCHITECTURES` for any CUDA code compiled in the image. It is never `native`, because no GPU is visible during `docker build`. The prebuilt gtsam_points package already contains code for sm_75 and newer. Set it with `CUDA_ARCHITECTURES=86 docker compose -f docker/compose.yaml build dev-cuda`.

## Jetson variant

`docker/Dockerfile.jetson` is the CUDA image for an arm64 Jetson Orin board (JetPack/L4T with CUDA 13.2). It has the same base as the other images, the CUDA 13.2 toolkit from NVIDIA's Jetson apt repository, the PPA's arm64 GTSAM, gtsam_points 1.2.2 built from source for GPU architecture 87 only (Orin), and GLIM and glim_ros2 with `BUILD_WITH_CUDA=ON`. Build and run it on the board:

```bash
docker compose -f docker/compose.yaml --profile jetson build dev-jetson   # glim_localization:dev-jetson
scripts/docker_run.sh --jetson scripts/ci.sh                              # the same checks in CUDA mode
```

`--jetson` selects the compose service `dev-jetson`: the image `glim_localization:dev-jetson` (or `GLIM_LOC_JETSON_IMAGE`), the `nvidia` runtime, and its own build volume `build-jetson`. In this image `check_deps.sh` expects the source build of gtsam_points (no deb package, `/usr/local/lib/libgtsam_points*.so`) and CUDA 13.2, and `check_cuda_image_inputs.sh` compares the baked-in `docker/Dockerfile.jetson` and the other inputs with the tree; after a change, rebuild with the command above.

> [!NOTE]
> The Jetson image is not built in GitHub Actions and not published. CI only lints the Dockerfile and checks its pins with a Python test. The source build of gtsam_points takes a while; use `JOBS=2` if the board runs out of memory.

> [!NOTE]
> The service uses the `nvidia` runtime with `NVIDIA_VISIBLE_DEVICES=all` and `NVIDIA_DRIVER_CAPABILITIES=compute,utility`, not CDI (`--device nvidia.com/gpu=all`). A CDI spec is a generated file; on the test board it was stale and every start failed with `failed to stat CDI host device "/dev/dri/card0"`, and regenerating it needs root. The runtime mounts only the driver side (libcuda, device nodes); cudart and nvcc come from the image.
