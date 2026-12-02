# map_compiler runs the voxel grid with `--num-threads` again ([#148](https://github.com/atinfinity/glim_localization/issues/148))

- **Change**: `build_pcd_submaps` calls `voxel_grid_downsample(points, voxel_size, params.num_threads)` (the derived copy of [#178](https://github.com/atinfinity/glim_localization/pull/178)) instead of `gtsam_points::voxelgrid_sampling` with one thread; `kVoxelGridThreads` is gone. The log says `voxel grid: N thread(s), covariances: N thread(s)`, and the copy logs `voxel grid: A points to B with N thread(s)` with the count it got. `--num-threads` sets both again. The simulation scripts keep their `--num-threads 1`. Two follow-ups of the review of [#178](https://github.com/atinfinity/glim_localization/pull/178): a test with `w` other than 1 (random in -3..3, and some beyond 2^20 voxels) against upstream with `memcmp`, and a note in `voxel_grid.hpp` that the copy always runs on OpenMP (upstream's TBB path is not copied; the bytes are the one-thread upstream output either way).
- **Decisions**:
  - The copy logs the thread count it received. Without it a call site that passes 1 (mutant 7) has the same files and the same log line in `pcd_map.cpp`, and no test can tell.
  - The extra copy of the input into a `PointCloudCPU` before the grid is gone (the copy takes `PcdPoints`), so peak memory does not grow.
- **Verification** (Docker on a Mac, arm64, 8 CPUs, 8 GB, image `glim_localization:main-4f81643`; amd64 not measured). Three builds: main `fb21b97` (one-thread grid; `map_compiler` `b4e55f1c...`, `libglim_localization.so` `8dd2b8f9...`), the old all-threads grid (main with `params.num_threads` passed to `voxelgrid_sampling`, a local build only, `0938072b...`), and the branch (`26c03d03...`, `230f476a...`). Every file of the compiled trees and the file list compared, `--grid-size 50 --voxel-size 0.1`, inputs from [the #106 entry](2026-12-01-map-compiler-reproducible.md) (room 664083 points, yard 1622366 points, `make_synthetic_cloud.py` seed 106 at 15 M and 20 M):

  | Input | Files | Branch 1, 2, 8, default vs main with 1 thread | Main with 1 thread vs stored one-thread map | Old all-threads vs main with 1 thread |
  | --- | --- | --- | --- | --- |
  | room | 13 | equal (4 of 4) | equal | differs |
  | yard | 19 | equal (4 of 4) | equal | differs |
  | 15 M | 289 | equal (4 of 4) | (none stored) | differs |
  | 20 M | 289 | equal (4 of 4) | (none stored) | differs |

  The branch with the default threads also equals the stored room and yard maps directly. `ctest -R "VoxelGrid|MapCompiler"` 46 of 46 passed; the full core `ctest` of the final source (`libglim_localization.so` `6ef8fd87...`) 482 of 482 passed, the disabled sweeps excepted.
- **Time**: wall time and peak RSS, default threads (8), the three builds interleaved, one uncounted compile of each, then 3 each; 1-minute load in the VM 1.5 to 4.6 (another project's containers may have run on the host). Medians:

  | Cloud | Branch, s | Main (one-thread grid), s | Old all-threads, s | Branch / old | Branch / main | Peak RSS branch / main / old, MiB |
  | --- | --- | --- | --- | --- | --- | --- |
  | room | 0.09 (0.10, 0.09, 0.08) | 0.10 (0.10, 0.10, 0.10) | 0.08 (0.08, 0.08, 0.08) | 0.01 s resolution | | 145 / 156 / 157 |
  | 15 M | 3.51 (3.51, 3.51, 3.66) | 4.63 (4.63, 4.67, 4.58) | 3.67 (3.71, 3.67, 3.67) | 0.96 | 0.76 | 4296 / 4297 / 4292 |
  | 20 M | 4.53 (4.51, 4.57, 4.53) | 5.94 (5.93, 5.97, 5.94) | 4.75 (4.75, 4.79, 4.71) | 0.95 | 0.76 | 5384 / 5376 / 5386 |

  `--num-threads 1` on 15 M, interleaved, 3 each after one uncounted: branch 13.49 s (13.45, 13.65, 13.49), main 13.57 s (13.57, 13.57, 13.74), ratio 0.99; peak RSS 4296 / 4299 MiB. The targets fixed beforehand (at most 1.10 of the old all-threads time on 15 M and 20 M and below main; RSS within 5 percent; one thread within 5 percent of main) are met. The timed branch build is the one before the log line of the copy was added; the line is printed once per compile.
- **Mutants** (`pcd_map.cpp`, rebuilt, `test_map_compiler` filtered to the thread tests, 3 runs each, 8 CPUs):
  | # | Mutant | Result | Failing tests |
  | --- | --- | --- | --- |
  | 7 | The call passes 1 instead of `params.num_threads` | killed 3 of 3 | `NumThreadsIsUsedForPcdAndRecomputedCovariances` (the count logged by the copy) |
  | 8 | The call is `gtsam_points::voxelgrid_sampling` with `params.num_threads` | killed 3 of 3 | the same, and `TheFilesDoNotDependOnTheThreadCount` |
  | 8b | As 8, with the log line of the copy faked | killed 3 of 3 | `TheFilesDoNotDependOnTheThreadCount` |

  8b shows that the file test alone catches the upstream grid with several threads; it needs 2 or more CPUs ([the #106 entry](2026-12-01-map-compiler-reproducible.md)). 7 and 8 are caught by the log on any CPU count.
- **Open**: timing on amd64 and on larger or real clouds; the maps of one build are compared, not of two machines. [#63](https://github.com/atinfinity/glim_localization/issues/63) (coordinate range of the key) is unchanged.
