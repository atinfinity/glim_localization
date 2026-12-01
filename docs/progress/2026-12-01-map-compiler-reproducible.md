# map_compiler writes the same files at every thread count ([#106](https://github.com/atinfinity/glim_localization/issues/106))

- **Change**: `build_pcd_submaps` runs the voxel grid with one thread (`kVoxelGridThreads`). `--num-threads` sets the threads of the covariance estimation only; the default is still the number of hardware threads. The log says `voxel grid: 1 thread, covariances: N thread(s)`. `scripts/make_synthetic_cloud.py` writes the large cloud of the timing. The simulation scripts keep their `--num-threads 1`. The workaround and its measurements are in [the earlier entry](2026-11-30-map-compiler-threads.md).
- **Cause, as read in gtsam_points 1.2.2**:
  - `voxelgrid_sampling` sorts the points by voxel and averages blocks of 1024 sorted points in an `omp parallel for`. Each block takes its place in the output from an atomic counter, so the order of the blocks is the order in which the threads reach it. With one thread it is the order of the blocks.
  - The sort (`quick_sort_omp`) has no random pivot and its tasks work on disjoint ranges, so it gives the same result at any thread count. A voxel that lies across the edge of two blocks is split in two at any thread count.
  - The last bits differ because the tile centroids are sums over the rows in that order.
  - Checked on the room and the yard (0.1 m): with 8 threads 0 of 20 outputs had the rows of one thread in order, and 20 of 20 had the same rows after a bytewise sort; `estimate_covariances` gave the same bytes with 1 and 8 threads in 5 of 5. One thread repeated itself in 5 of 5.
  - The voxel grid has no other caller in this repository.
- **Decisions**:
  - One thread for the grid instead of reordering the output of several threads: the one-thread order is the one that maps made with `--num-threads 1` already have. Since the blocks hold the same rows at any thread count, reordering them is possible in principle, but the two halves of a split voxel cannot be told apart by their voxel; not done.
  - gtsam_points is not changed. Whether to report the order upstream is open.
- **Verification** (Docker, arm64, 8 CPUs, 8 GB; main `e803104`: `map_compiler` `5401f963...`, `libglim_localization.so` `3f477564...`; branch: `b4e55f1c...`, `dad9a295...`). Every file of the compiled trees and the file list compared, `--grid-size 50 --voxel-size 0.1` unless noted:
  - Room (664083 points), yard (1622366 points) and 6 edited rooms of the `mapchange` suite: main with one thread, the branch with 1, 2, 8, 13 and the default threads, and the stored maps made earlier with `--num-threads 1` are the same trees. The room tree is the published `77d45385...` of [this entry](2026-12-01-mapchange-one-thread.md). `--export-pcd` of the yard equals the stored file.
  - Other options (no `--voxel-size`; `--grid-size 20`; `--voxel-size 0.5 --k-neighbors 20`; room and yard), the stored `--grid-size 20` yard map of the map sensitivity suite, and `--recompute-covariances` with 1 and 8 threads: branch equals main with one thread, or the stored map.
  - 20 compiles each of room and yard with the default threads: branch 1 tree each, main 20 trees each. The 20 million point cloud: main with one thread, branch with 2 and with the default are the same tree.
  - Negative control: main with the default threads differs from the one-thread tree for all 9 inputs (the 8 above and the 20 million points).
  - Test `TheFilesDoNotDependOnTheThreadCount` (200000 seeded points, default, 1, 2 and 8 threads, every byte, 0.14 s). With the grid on `num_threads` it fails 10 of 10 on 8 CPUs, 20 of 20 on 4 and on 2 CPUs, and 0 of 20 on one CPU: the CPU count of the runner decides what it can show. On 2 or 4 CPUs the default is 2 or 4 threads and 8 threads share the CPUs.
  - Mutants, 10 runs each: grid with `num_threads`, with 2 threads, with 8 threads while the log says 1; `num_threads` forced to 1; the option ignored; the log values swapped; the test reading only the index file: all killed. Comparing the sizes only, with the first mutant, still failed 9 of 10, so the bytes are what make it reliable. Survived: the covariance call fixed to 1 thread, which changes the time only.
- **Time**: wall time and peak RSS, `--grid-size 50 --voxel-size 0.1`, default threads (8), main and branch interleaved, one uncounted compile of each, then 3 each. Docker on a Mac, rough; 1-minute load in the VM 1.2 to 5.3 (the host was at 2.8 to 4.1), no other container, no swap. Clouds: 400 x 400 m ground and walls from `make_synthetic_cloud.py` (seed 106), and the room.

  | Cloud | main, s | branch, s | Ratio of the medians | Peak RSS main / branch, MiB |
  | --- | --- | --- | --- | --- |
  | room, 0.66 M | 0.08, 0.08, 0.08 | 0.10, 0.10, 0.10 | 1.25 (0.01 s resolution) | 155 / 156 |
  | 15 M | 3.64, 3.61, 3.69 | 4.55, 4.61, 4.60 | 1.26 | 4293 / 4297 |
  | 20 M | 4.75, 4.58, 4.53 | 5.90, 5.84, 6.01 | 1.29 | 5385 / 5376 |

  The limit fixed beforehand was 1.5 on the large cloud; the prediction was below 1.3. The plan was 20 M if it fits, otherwise the largest size that stays under about 5 GB. 20 M peaked at 5.3 GiB without swapping, so both 20 M and 15 M were measured. With `--num-threads 1` on 15 M one compile of each, after a warm-up, took 13.7 s (main) and 13.6 s (branch).
- **Open**: not measured on amd64 or with other libraries; the maps of one build are compared, not of two machines. The simulation scripts still pass `--num-threads 1`, which they no longer need for the bytes by these measurements.
