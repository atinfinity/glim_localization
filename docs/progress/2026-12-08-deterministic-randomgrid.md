# Deterministic random grid sampling at any thread count ([#349](https://github.com/atinfinity/glim_localization/issues/349))

- **Change**: GLIM's `CloudPreprocessor` now calls `glim::deterministic_randomgrid_sampling` instead of `gtsam_points::randomgrid_sampling`. The new header comes from a GLIM patch, `third_party/patches/glim/0001-deterministic-randomgrid-sampling.patch`, which every image applies (CPU, CUDA, Jetson). The patch adds `include/glim/preprocess/deterministic_randomgrid_sampling.hpp` and changes the one call in `src/glim/preprocess/cloud_preprocessor.cpp`. For the same scan, parameters and RNG state, the frame and the RNG state after the call are now the same at any `preprocess.num_threads`. Upstream picks the points of each voxel with per-thread RNGs, so its output depends on the OpenMP scheduling ([#348](https://github.com/atinfinity/glim_localization/issues/348)).
- **Algorithm** (derived from `randomgrid_sampling` in `src/gtsam_points/types/point_cloud_cpu_funcs.cpp` at `9d32e7d`, OpenMP only):
  1. Sort the points by the pair (voxel, index). This is a total order, so the parallel quick sort gives one result. When the voxel range of the frame and the index fit in 64 bits with a flag bit for invalid points, the pair is packed into one integer: the voxel coords minus their minimum, in upstream's order (z, y, x), then the index. The packed order is the pair order. Otherwise (a range of more than about 2^(63 - index bits) voxels) the pairs are sorted as pairs.
  2. Draw `seed = mt()` once.
  3. Split the sorted points into fixed blocks of 1024. A block samples its voxels with its own SplitMix64, whose state is the SplitMix64 mix of `(seed << 32) | block`.
  4. Each block writes its own buffer, and the buffers are joined in block order.
  5. Sort the indices. When more than 1.2x the target is left, `std::sample(..., mt)` caps them; on a forward range it keeps their order. The result is `gtsam_points::sample(frame, indices)`, in index order as upstream's.

  The `sampling_rate >= 0.99` clone shortcut is kept. The number of points per voxel and per frame is upstream's (the blocks, the voxel counts and the cap are the same), so only which points are kept changes. A zero voxel count (one voxel or an empty cloud) now divides by 1 instead of by 0.
- **Decisions**:
  - A GLIM patch, not a patch to gtsam_points: gtsam_points comes prebuilt from the PPA (checked by SHA256) in the CPU and CUDA images, so a patch would mean building it from source. A sampler in this repository could not reach GLIM's preprocessor, which R1 and R2 both use.
  - The header carries the gtsam_points derived-from line of `CLAUDE.md`. It does not carry GLIM's line: it is added to GLIM, not derived from it, and the GLIM patches (`glim_cuda/`, as here) do not add headers to the GLIM files they change.
  - The TBB branch of upstream is not reproduced. Every image builds gtsam_points with TBB off, and GLIM runs the preprocessing in `preprocess_impl`; with TBB on, the header would still use OpenMP.
  - It uses `quick_sort_omp`, `fast_floor` and `sample` from the installed gtsam_points headers, which the image has (the GLIM build compiled the patched file against them).
- **Behavior change**: the frames differ from before at every thread count, also at 1 thread, because the points of a voxel are drawn from other RNG streams. Every shipped config sets `use_random_grid_downsampling: true` (the core config, `mapping_cpu` for the mapper, R1 and R2), so the replay, the mapper and both nodes are affected. A test that builds `CloudPreprocessorParams` without a loaded config gets GLIM's default, the voxel grid, and is not. No test pinned a sampled frame: the full CI below passed unchanged.
- **Tests**:
  - `glim_localization/test/test_deterministic_sampling.cpp` (core, 7 cases), on a synthetic spinning-LiDAR scan of 32 x 1024 points (`test/synthetic/spinning_scan.hpp`): the same cloud and seed at 1, 2 and 4 threads, 5 times each, give equal points, times and intensities and an equal RNG state after the call. It covers the R2 settings, where the cap is not hit, 5 cm voxels at a rate of 0.3, where it is, the R2 settings with every 97th point NaN, and 0.2 mm voxels, whose keys do not fit in 64 bits (the test checks that from the extent). In each case the pair path (`deterministic_randomgrid_detail::randomgrid_sampling(..., false)`) gives the same points and RNG state as the packed one. The size equals that of `gtsam_points::randomgrid_sampling`. Two consecutive calls differ, and a full rate returns the cloud without drawing. The frames of `CloudPreprocessor` (two per preprocessor, so the second uses the RNG state the first left) are equal at 1, 2 and 4 threads, neighbors included.
  - `glim_localization_ros2/test/test_preprocess_probe.cpp` compares its two frames with the R2 config's 2 threads again; [#347](https://github.com/atinfinity/glim_localization/pull/347) had made them single-threaded.
- **Micro-benchmark**: `glim_localization/test/randomgrid_sampling_bench.cpp` (a tool, not a ctest) times both samplers on the scan above with the R2 settings (1.0 m voxels, target 10000, so the rate is 10000/32768), with a warm-up of 50 calls and 500 timed calls per row.
  - Host: i7-9800X (8 cores, 16 CPUs), idle, no other container. Command: `scripts/docker_run.sh /ws/build/core/test/randomgrid_sampling_bench --calls 500 --warmup 50 --threads 1,2,4,8`, run 3 times for each version. Both samplers give 11184 points.
  - Before tuning: image `glim_localization:i349` `sha256:e8ed9406…`; the other two runs were within 0.03 ms on every cell. After tuning: image `glim_localization:i349` `sha256:c888d7e3…`, rebuilt from this branch (its apt layer picked up newer Ubuntu packages too, so upstream is timed again in the same runs); the other two runs were within 0.01 ms on every deterministic cell and within 0.05 ms on the upstream ones (8 threads: 1.003 and 0.998).

  | Threads | upstream median / p90 [ms] | before tuning median / p90 [ms] | ratio | upstream median / p90 [ms] | after tuning median / p90 [ms] | ratio |
  |---|---|---|---|---|---|---|
  | 1 | 2.547 / 2.684 | 3.525 / 3.651 | 1.38 | 2.536 / 2.663 | 2.470 / 2.609 | 0.97 |
  | 2 | 1.697 / 1.724 | 2.191 / 2.225 | 1.29 | 1.692 / 1.717 | 1.475 / 1.498 | 0.87 |
  | 4 | 1.191 / 1.205 | 1.467 / 1.483 | 1.23 | 1.190 / 1.205 | 0.887 / 0.905 | 0.75 |
  | 8 | 1.001 / 1.021 | 0.774 / 0.820 | 0.77 | 1.040 / 1.057 | 0.623 / 0.633 | 0.60 |

  - Step split. Measured with copies of upstream's OpenMP branch and of both versions of the sampler with a `steady_clock` mark between the steps (a scratch program compiled in the image with `-O3 -fopenmp`, not committed), median of 500 calls after 50, in ms. "pairs" builds the voxel coords (and, after tuning, their range), "pack" builds the 64-bit keys, "count" counts the voxels, "setup" is upstream's per-thread `std::mt19937`s and its index buffer, "sampling" is the block loop, "concat" joins the block buffers (upstream writes in place), "idx sort" sorts the kept indices, "cap" is never hit here, "sample" is `gtsam_points::sample`. "RNG" is the CPU time of building the per-block RNGs, summed over the blocks (inside "sampling").

  | Threads | Version | pairs | pack | sort | count | setup | sampling | concat | idx sort | sample | total | RNG |
  |---|---|---|---|---|---|---|---|---|---|---|---|---|
  | 1 | upstream | 0.474 | - | 1.077 | 0.016 | 0.052 | 0.389 | - | 0.323 | 0.212 | 2.544 | - |
  | 1 | before | 0.477 | - | 1.795 | 0.015 | - | 0.546 | 0.018 | 0.314 | 0.243 | 3.412 | 0.150 |
  | 1 | after | 0.391 | 0.031 | 1.237 | 0.015 | - | 0.348 | 0.005 | 0.313 | 0.065 | 2.414 | 0.000 |
  | 2 | upstream | 0.332 | - | 0.652 | 0.013 | 0.057 | 0.228 | - | 0.196 | 0.222 | 1.702 | - |
  | 2 | before | 0.336 | - | 1.063 | 0.013 | - | 0.298 | 0.006 | 0.190 | 0.255 | 2.166 | 0.160 |
  | 2 | after | 0.221 | 0.024 | 0.737 | 0.011 | - | 0.197 | 0.005 | 0.190 | 0.056 | 1.443 | 0.000 |
  | 4 | upstream | 0.248 | - | 0.399 | 0.012 | 0.061 | 0.134 | - | 0.122 | 0.262 | 1.243 | - |
  | 4 | before | 0.254 | - | 0.619 | 0.012 | - | 0.176 | 0.007 | 0.119 | 0.261 | 1.454 | 0.164 |
  | 4 | after | 0.125 | 0.015 | 0.424 | 0.009 | - | 0.117 | 0.007 | 0.119 | 0.054 | 0.873 | 0.000 |
  | 8 | upstream | 0.207 | - | 0.318 | 0.015 | 0.068 | 0.071 | - | 0.089 | 0.264 | 1.034 | - |
  | 8 | before | 0.215 | - | 0.428 | 0.016 | - | 0.083 | 0.010 | 0.088 | 0.264 | 1.110 | 0.165 |
  | 8 | after | 0.079 | 0.015 | 0.303 | 0.012 | - | 0.057 | 0.009 | 0.088 | 0.054 | 0.622 | 0.000 |

  - What the split showed before tuning: the sort of the 16-byte pairs by the full pair cost 0.72 ms more than upstream's sort by voxel at 1 thread (0.41 at 2, 0.22 at 4, 0.11 at 8), and building `std::mt19937` from `std::seed_seq` in each block about 0.15 ms of CPU (0.16 ms more in "sampling" at 1 thread). The index sort cost the same as upstream's. What changed: the packed 64-bit key (sort 1.24 instead of 1.80 ms at 1 thread; still above upstream's 1.08, but "pairs" also got cheaper) and SplitMix64 (RNG cost gone, "sampling" at or below upstream's). "sample" also dropped from about 0.25 to 0.06 ms with the same indices; not analyzed (probably the allocator after the 512 KiB pair array is gone).
  - Kept: the final index sort. Without it the output would be in (voxel, index) order, still deterministic, but GLIM's later `std::sort` by time is not stable, so points with equal times (a firing column of a spinning LiDAR) would come out in another order than with index-sorted input, and `on_downsampling_finished` would see a voxel-ordered frame. It costs the same as upstream's.
  - The step-timed copy of the old sampler did not reproduce its 8-thread advantage of the first table (1.110 against upstream's 1.034 ms); the copy of the tuned one is within 0.04 ms of the header in the same run.
  - Jetson (not run here; the image must be built from this branch so that its GLIM has the patch, `docker compose -f docker/compose.yaml --profile jetson build dev-jetson`): the Orin NX of [2026-12-08-jetson-gpu](2026-12-08-jetson-gpu.md) has 8 cores. One line builds the core (tests not run) and runs the benchmark:
    `scripts/docker_run.sh --jetson bash -c 'GLIM_LOC_CORE_TESTS=skip scripts/build_core.sh >/dev/null && /ws/build/core/test/randomgrid_sampling_bench --calls 500 --warmup 50 --threads 1,2,4,6,8'`
  - The before/after measurement of S3b, the latency and the ATE/RPE under the rule of [#349](https://github.com/atinfinity/glim_localization/issues/349) is still to be done.
- **Verification** (Docker, amd64, image `glim_localization:i349`):
  - The patch applies with `git apply --check` to a clean GLIM clone at `1a197c9`, and so does `third_party/patches/glim_cuda/`, which changes another file (the CUDA image applies both; it was not built locally).
  - `test_deterministic_sampling` passed 3 times in a row, before and after tuning (7 cases after).
  - After tuning (image `sha256:c888d7e3…`): the core build and the colcon build passed, and `test_preprocess_probe` passed (4 tests). The full `scripts/ci.sh` was not run again.
  - Before tuning, the full `scripts/ci.sh` passed on this branch (based on `681ddbd`): the dependency check; the core ctest, 610 passed of 617 (the 7 disabled sweeps of `test_bias_observability` not run); the colcon tests, 52 of 52 ctest entries (603 test results, 0 failures, `test_preprocess_probe` among them); the interfaces check; the Python tests, 2279 passed and 3 skipped; the replay robustness check and the replay e2e.
- **Open**: the before/after measurement of [#349](https://github.com/atinfinity/glim_localization/issues/349). A report to upstream ([#350](https://github.com/atinfinity/glim_localization/issues/350)).
