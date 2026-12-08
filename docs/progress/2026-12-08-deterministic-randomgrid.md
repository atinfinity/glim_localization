# Deterministic random grid sampling at any thread count ([#349](https://github.com/atinfinity/glim_localization/issues/349))

- **Change**: GLIM's `CloudPreprocessor` now calls `glim::deterministic_randomgrid_sampling` instead of `gtsam_points::randomgrid_sampling`. The new header comes from a GLIM patch, `third_party/patches/glim/0001-deterministic-randomgrid-sampling.patch`, which every image applies (CPU, CUDA, Jetson). The patch adds `include/glim/preprocess/deterministic_randomgrid_sampling.hpp` and changes the one call in `src/glim/preprocess/cloud_preprocessor.cpp`. For the same scan, parameters and RNG state, the frame and the RNG state after the call are now the same at any `preprocess.num_threads`. Upstream picks the points of each voxel with per-thread RNGs, so its output depends on the OpenMP scheduling ([#348](https://github.com/atinfinity/glim_localization/issues/348)).
- **Algorithm** (derived from `randomgrid_sampling` in `src/gtsam_points/types/point_cloud_cpu_funcs.cpp` at `9d32e7d`, OpenMP only):
  1. Sort the (voxel, index) pairs by the full pair. This is a total order, so the parallel quick sort gives one result.
  2. Draw `seed = mt()` once.
  3. Split the sorted points into fixed blocks of 1024. A block samples its voxels with its own `std::mt19937`, seeded by `std::seed_seq{seed, block}` and built only when one of its voxels needs sampling.
  4. Each block writes its own buffer, and the buffers are joined in block order.
  5. Sort the indices. When more than 1.2x the target is left, `std::sample(..., mt)` caps them; on a forward range it keeps their order. The result is `gtsam_points::sample(frame, indices)`.

  The `sampling_rate >= 0.99` clone shortcut is kept. The number of points per voxel and per frame is upstream's (the blocks, the voxel counts and the cap are the same), so only which points are kept changes. A zero voxel count (one voxel or an empty cloud) now divides by 1 instead of by 0.
- **Decisions**:
  - A GLIM patch, not a patch to gtsam_points: gtsam_points comes prebuilt from the PPA (checked by SHA256) in the CPU and CUDA images, so a patch would mean building it from source. A sampler in this repository could not reach GLIM's preprocessor, which R1 and R2 both use.
  - The header carries the gtsam_points derived-from line of `CLAUDE.md`. It does not carry GLIM's line: it is added to GLIM, not derived from it, and the GLIM patches (`glim_cuda/`, as here) do not add headers to the GLIM files they change.
  - The TBB branch of upstream is not reproduced. Every image builds gtsam_points with TBB off, and GLIM runs the preprocessing in `preprocess_impl`; with TBB on, the header would still use OpenMP.
  - It uses `quick_sort_omp`, `fast_floor` and `sample` from the installed gtsam_points headers, which the image has (the GLIM build compiled the patched file against them).
- **Behavior change**: the frames differ from before at every thread count, also at 1 thread, because the points of a voxel are drawn from other RNG streams. Every shipped config sets `use_random_grid_downsampling: true` (the core config, `mapping_cpu` for the mapper, R1 and R2), so the replay, the mapper and both nodes are affected. A test that builds `CloudPreprocessorParams` without a loaded config gets GLIM's default, the voxel grid, and is not. No test pinned a sampled frame: the full CI below passed unchanged.
- **Tests**:
  - `glim_localization/test/test_deterministic_sampling.cpp` (core, 5 cases), on a synthetic spinning-LiDAR scan of 32 x 1024 points (`test/synthetic/spinning_scan.hpp`): the same cloud and seed at 1, 2 and 4 threads, 5 times each, give equal points, times and intensities and an equal RNG state after the call. It covers the R2 settings, where the cap is not hit, and 5 cm voxels at a rate of 0.3, where it is. The size equals that of `gtsam_points::randomgrid_sampling`. Two consecutive calls differ, and a full rate returns the cloud without drawing. The frames of `CloudPreprocessor` (two per preprocessor, so the second uses the RNG state the first left) are equal at 1, 2 and 4 threads, neighbors included.
  - `glim_localization_ros2/test/test_preprocess_probe.cpp` compares its two frames with the R2 config's 2 threads again; [#347](https://github.com/atinfinity/glim_localization/pull/347) had made them single-threaded.
- **Micro-benchmark**: `glim_localization/test/randomgrid_sampling_bench.cpp` (a tool, not a ctest) times both samplers on the scan above with the R2 settings (1.0 m voxels, target 10000, so the rate is 10000/32768), with a warm-up of 50 calls and 500 timed calls per row.
  - Host: i7-9800X (8 cores, 16 CPUs), idle, no other container. Image `glim_localization:i349` (`sha256:e8ed9406…`), built from this branch. Command: `scripts/docker_run.sh /ws/build/core/test/randomgrid_sampling_bench --calls 500 --warmup 50 --threads 1,2,4,8`, run 3 times. The table is the first run; the other two are within 0.03 ms on every cell.
  - Both give 11184 points.

  | Threads | upstream median [ms] | upstream p90 [ms] | deterministic median [ms] | deterministic p90 [ms] | median ratio |
  |---|---|---|---|---|---|
  | 1 | 2.547 | 2.684 | 3.525 | 3.651 | 1.38 |
  | 2 | 1.697 | 1.724 | 2.191 | 2.225 | 1.29 |
  | 4 | 1.191 | 1.205 | 1.467 | 1.483 | 1.23 |
  | 8 | 1.001 | 1.021 | 0.774 | 0.820 | 0.77 |

  - At R2's 2 threads the sampler costs about 0.5 ms more per frame on this scan. Not tuned, and not analyzed further. The before/after measurement of S3b, the latency and the ATE/RPE under the rule of [#349](https://github.com/atinfinity/glim_localization/issues/349) is still to be done.
- **Verification** (Docker, amd64, image `glim_localization:i349`):
  - The patch applies with `git apply --check` to a clean GLIM clone at `1a197c9`, and so does `third_party/patches/glim_cuda/`, which changes another file (the CUDA image applies both; it was not built locally).
  - `test_deterministic_sampling` passed 3 times in a row.
  - The full `scripts/ci.sh` passed on this branch (based on `681ddbd`): the dependency check; the core ctest, 610 passed of 617 (the 7 disabled sweeps of `test_bias_observability` not run); the colcon tests, 52 of 52 ctest entries (603 test results, 0 failures, `test_preprocess_probe` among them); the interfaces check; the Python tests, 2279 passed and 3 skipped; the replay robustness check and the replay e2e.
- **Open**: the before/after measurement of [#349](https://github.com/atinfinity/glim_localization/issues/349). A report to upstream ([#350](https://github.com/atinfinity/glim_localization/issues/350)).
