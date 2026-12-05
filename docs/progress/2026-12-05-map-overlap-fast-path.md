# Exact CPU fast path for the map overlap ([#271](https://github.com/atinfinity/glim_localization/issues/271))

- **Change**: [#275](https://github.com/atinfinity/glim_localization/pull/275). `MapTile::voxel_bounds` holds, per level, the min and max voxel coordinate of the occupied voxels. `select_map_tiles` and `map_inlier_ratio` test each point against these bounds before the hash lookup, and the multi-tile ratio stops at the first tile that holds a point. Nothing moves to the GPU. Tile selection stays on the CPU by design ([#23](https://github.com/atinfinity/glim_localization/issues/23)).
- **Decisions**:
  - The GPU overlap of the issue title was rejected before any code. Selecting tiles on the GPU needs every queried tile uploaded first, and a mixed path would make the selection depend on the prefetch thread. The GPU inlier ratio would save at most about 0.2 ms and give up exact CPU/GPU parity of a value the states gate on. It stays deferred: it opens only if a real-data profile shows the CPU inlier ratio at 10 % or more of the GPU-mode odometry time.
  - The rule was posted on the issue before any run ([rule](https://github.com/atinfinity/glim_localization/issues/271#issuecomment-7438285144)).
- **Verification**:
  - **Exactness (Docker, arm64 locally; the tests pass on both CI architectures):** `gtsam_points::overlap` is bit-identical to `lookup_voxel_index(voxel_coord(T * p)) >= 0`, and the fast path gives the same doubles (`EXPECT_EQ`) over 200 poses, single-tile and multi-tile, with rotated tiles and with empty bounds. 8 of 8 mutants are killed. Over 10 e2e replays each on main and the branch, `traj_localization.txt` and every non-timing column of `frames.csv` are byte-identical.
  - **Session 1 on the GPU host was stopped at P1.** The GPU backend is not deterministic run to run: five runs of the same build gave five different trajectories, up to 6.2e-5 m apart, so the byte-identity that P1 required could not pass on the GPU ([session 1](https://github.com/atinfinity/glim_localization/issues/271#issuecomment-7438896686)). The CPU backend was byte-identical. With the owner's agreement, only P1 was amended, before session 2. On the GPU it now requires the state, result, inlier ratio, factor count and tile count columns to be identical, and positions within the 1e-3 m e2e repeat-run tolerance. The session 1 timings were never read.
  - **Session 2 under the amended rule (the GPU host, RTX 2080 Ti, CUDA 13.1):** A = `21ff245` (merge base), B = `86dc101`, synthetic replay of 12 s, shipped configs, 5 interleaved pairs per backend.
    - **P1' passed before any timing was read.** The CPU outputs are byte-identical in 5 of 5 pairs. On the GPU the five columns are identical in 5 of 5 pairs, and the largest position difference is 6.2e-5 m against the 1e-3 m limit.
    - **Validity held.** The load was below 2 at every start, and A's GPU spread was 0.045 ms (limit 0.15 ms).
    - **Timing.** The metric is the median over runs of the per-run median of `t_odometry_ms`, first frame left out. Per-run numbers: [session 2](https://github.com/atinfinity/glim_localization/issues/271#issuecomment-7438924405).

    | Backend | A | B | B − A | Line | Verdict |
    | --- | ---: | ---: | ---: | --- | --- |
    | GPU | 3.417 ms | 3.296 ms | −0.121 ms | B ≤ A − 0.30 ms | **P2 fails** |
    | CPU | 16.790 ms | 16.462 ms | −0.327 ms | B ≤ A + 0.20 ms | P3 passes (no regression) |

    The CPU difference is smaller than the spread of A's own CPU runs (0.521 ms), so it is read as no regression, not as a gain.

> [!IMPORTANT]
> P2 failed. The estimate of 0.4 to 0.5 ms did not hold on the GPU module: the gain is 0.121 ms. With the owner's agreement, the change is kept as a refactor that leaves every result unchanged, with the measured gain stated here. The line was not moved, and no extra run was made.

- **Open**: the cause of the GPU nondeterminism (for example, floating-point atomics in the reductions) is not investigated and has no issue.
