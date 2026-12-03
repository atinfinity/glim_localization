# Why A4 fails the robustness suite ([#197](https://github.com/atinfinity/glim_localization/issues/197))

- **Change**: none to the code or the configs. This entry records the investigation of the two cases that made A4 (`map_voxel_resolutions` [0.25, 0.5, 1.0, 2.0]) fail gate M4 in [#196](https://github.com/atinfinity/glim_localization/issues/196) ([step 1 entry](2026-12-04-map-levels-a4-step1.md)): `map_drop90` and `pose_t3_yaw45_nosearch`. D is today's default [0.5, 1.0, 2.0]. One scratch patch was built and run, and is not committed.
- **Result**:
  - **R0**: both violations reproduce, every cell is stable, and T1 is deterministic.
  - **R1 holds**: the 0.3 threshold of the quality monitor alone decides `map_drop90`, and the pose is accurate in every run. With Q1 and E3, the ratio it reads is the one `map_inlier_ratio()` takes at `front()`, the 0.25 m level under A4.
  - **R2 is rejected**: D passes 12 of 15 and A4 10 of 15, so `pose_t3_yaw45_nosearch` is a boundary cell.
  - **R3**: every failing A4 run shows the x runaway, while the monitor reports TRACKING.
  - **R4 is not supported**: three of its lines broke (the `pose_t6_yaw10_search` score, the `pose_t2_yaw10_search` runner-up score, and the literal frames.csv identity).
  - Predictions: P1, P2 and P4 held; P3 and P5 broke.
- **Decision**: none. No default changes in this issue. The next steps below are proposals.

> [!IMPORTANT]
> The readings, lines and predictions were fixed before any run and posted as [the frozen rule comment](https://github.com/atinfinity/glim_localization/issues/197#issuecomment-7390506856) in two steps: the heading at 04:57:53 JST, and the body 9 s later at 04:58:02 JST, before the first run at 05:00:13. They were not edited after that (sha1 `f8bae1ff6d0e0d259a365421c05b868f9d8ecd04`, checked at the start and at the end). Nothing was rerun after a result was read.

## Frozen rule

Quoted from [the comment](https://github.com/atinfinity/glim_localization/issues/197#issuecomment-7390506856):

```text
Frozen before any run of #197. Not edited afterwards. Nothing is rerun after a result is read; a setup failure before any replay output may be relaunched and is logged.

Setup: Mac arm64 Docker, offline CPU replay, image and binary of #196 step 1 (volume glim_i196_build) for E0 to E2b. Scratch configs only. T2 = shipped threads, T1 = all thread counts 1. D = [0.5, 1.0, 2.0], A4 = [0.25, 0.5, 1.0, 2.0]. One lock, one replay at a time, arms interleaved. Each case is run by calling the replay with the argv recorded in #196, with only --config and --out changed.

Readings
R0 (repeatability). Each violating case, D and A4: T2 x5, T1 x2. A cell is "stable" if all 5 T2 runs share one outcome. T1 is "deterministic" if the two runs have byte-identical trajectories. A violation is "reproduced" if D passes 5 of 5 and A4 passes 0 of 5.
R1 (H1, map_drop90). (a) A4 with degraded_inlier_ratio 0.1, (b) D with degraded_inlier_ratio 0.6, T2 x5 each. H1 holds if (a) passes 5 of 5 and (b) ends LOST 5 of 5 with ATE max under 0.1 m. H1 is rejected if (a) ends LOST in 3 or more runs. Anything else is "open".
R2 (H2, no search). 15 cells (t 2.5, 2.75, 3.0, 3.25, 3.5 m; yaw 40, 45, 50 deg; each initial pose is generated exactly as replay_robustness.py generates pose_t<t>_yaw<y>), T1, one run per cell and arm. H2 (a systematically narrower basin) holds if D passes >= 12 and A4 passes <= 7. H2 is rejected if D passes < 12 or the counts differ by <= 2: the case is then a boundary cell. Anything else is "open".
R3 (mechanism, descriptive). For every failing run of pose_t3_yaw45_nosearch: the first frame where |yaw error| < 2 deg and |y error| < 0.1 m, and the x error at frames 20, 30 and 40. "x runaway" = yaw and y within those bounds before frame 25 and |x error| growing at each of the three frames.
R4 (fix prototype, scratch patch, own binary). The inlier ratio is read at the finest level of 0.5 m or coarser. With A4 at T2 x5: map_drop90 passes 5 of 5; mean inlier ratio within 0.02 of D on map_none, map_drop70 and map_drop90; yaw search scores within 0.02 of D on the three named search cases. With D at T1: trajectory and frames.csv byte-identical to the unpatched binary on map_drop90. The prototype is "supported" only if all hold.

Predictions
P1: both violations reproduce (R0), and T1 is deterministic.
P2: R1 holds.
P3: R2 is rejected (boundary cell); D passes 8 to 11 of 15, A4 within 2 of D.
P4: R3 shows x runaway in every failing A4 run.
P5: R4 is supported, and pose_t3_yaw45_nosearch still fails with the patch.

No default changes in this issue. Any candidate default goes through a new rule that re-runs the #196 gates.
```

## Setup

- Offline CPU replay on the Mac (Docker, arm64), 2026-12-04 05:00 to 05:17 JST. Image `glim_localization:main-4f81643`.
- E0 to E2b: the binary of [#196](https://github.com/atinfinity/glim_localization/issues/196) step 1 (origin/main `f99e880`). E3: its own binary, built from origin/main `1731c45` (docs-only changes after `f99e880`) plus the scratch patch below, uncommitted.
- Each replay uses the argv recorded in [#196](https://github.com/atinfinity/glim_localization/issues/196), with only `--config` and `--out` changed; evaluation and outcome come from `replay_robustness.py` with the suite defaults.
- Configs are scratch copies of the shipped configs with exact line edits. T2 = shipped threads; T1 = every thread count 1 (including `init_yaw_search_num_threads`). A4 changes `map_voxel_resolutions` in the CPU and GPU json.
- Both arms read one map directory: the D map directory of [#196](https://github.com/atinfinity/glim_localization/issues/196), whose compiled files are byte-identical to the A4 one (only the compiler logs differ).
- 120 replays under the rule (E0 28, E1 10, E2 30, E2b 3, E3 49), one lock per batch, one replay at a time.

## Readings

### R0: repeatability (E0, 28 replays)

| Case | Arm | T2 x5 | T2 trajectory md5 | T1 x2 | T1 trajectory md5 |
|---|---|---|---|---|---|
| `map_drop90` | D | pass x5 (ATE max 0.0186 m, mean ratio 0.495) | `a369ce61` x5 | pass x2 | `a369ce61` x2 |
| `map_drop90` | A4 | lost x5 (ATE max 0.0097 m, mean ratio 0.165) | `d5b79992` x5 | lost x2 | `d5b79992` x2 |
| `pose_t3_yaw45_nosearch` | D | pass x5 (ATE max 0.0106 m) | `a6d1afad` x5 | pass x2 | `a6d1afad` x2 |
| `pose_t3_yaw45_nosearch` | A4 | lost x5 (ATE max 132.79 m) | `68d13f60` x3, `88d29497` x2 | lost x2 | `88d29497` x2 |

**R0: both violations reproduced (D 5 of 5, A4 0 of 5), all four cells stable, T1 deterministic** (byte-identical trajectories in all four T1 pairs). At T2 the A4 `pose_t3_yaw45_nosearch` trajectory has two byte variants with the same outcome and the same errors at frames 10 to 40.

### R1: H1 on `map_drop90` (E1, 10 replays)

| Arm | Config | Outcomes | ATE max [m] | Mean ratio |
|---|---|---|---|---|
| (a) A4 | `degraded_inlier_ratio` 0.1 | pass x5 | 0.0174 | 0.163 |
| (b) D | `degraded_inlier_ratio` 0.6 | lost x5 | 0.0110 | 0.497 |

**R1: H1 holds.** (a) passes 5 of 5; (b) ends LOST 5 of 5 with ATE max 0.011 m, under 0.1 m. The threshold alone moves the outcome in both directions, and the pose is accurate in every run. The shipped threshold is 0.3. Which level the ratio is read at is not part of R1; that comes from Q1 and E3.

### R2: H2, no search (E2, 30 replays at T1)

Initial pose: `replay_robustness.perturbed_pose(data, t, yaw)`, imported from the script and printed with `.17g` as `run_case_into` does: position = first GT position + t * (1, -1, 0) / sqrt(2), rotation = Rz(yaw) * R_gt(first). The first GT pose is (5, 0, 1) with identity rotation, so the `--init-pose` is

```text
x y z qx qy qz qw = 5 + t/sqrt(2), -t/sqrt(2), 1, 0, 0, sin(yaw/2), cos(yaw/2)
```

The driver asserted that this reproduces the recorded argv of `pose_t3_yaw45_nosearch` before any run.

P = pass, L = lost, i = inaccurate (ATE max in metres).

| t [m] \ yaw | 40 D | 40 A4 | 45 D | 45 A4 | 50 D | 50 A4 |
|---|---|---|---|---|---|---|
| 2.5 | P | P | P | L | i (3.06) | i (10.66) |
| 2.75 | P | P | P | P | i (3.08) | i (10.64) |
| 3.0 | P | P | P | L | i (0.25) | i (10.64) |
| 3.25 | P | P | P | P | P | P |
| 3.5 | P | P | P | P | P | P |

D passes 12 of 15, A4 10 of 15. H2 needs A4 <= 7, which is not met; the rejection clause "counts differ by <= 2" is met. **R2: H2 rejected, `pose_t3_yaw45_nosearch` is a boundary cell.** A4's extra failures are t 2.5 and t 3.0 at yaw 45 only, which is not monotone in t (t 2.75 passes).

### R3: mechanism (descriptive)

Errors are estimate minus GT in the world frame; frame k = stamp x 10. "First" is the first frame with |yaw error| < 2 deg and |y error| < 0.1 m.

| Run | Outcome | Trajectory | First | x err f10 [m] | f20 | f30 | f40 | x runaway |
|---|---|---|---|---|---|---|---|---|
| E0 A4 T2 r1 to r5 (both md5 variants) | lost | `68d13f60` / `88d29497` | 16 | +1.81 | +2.82 | +6.71 | +22.05 | yes |
| E0 A4 T1 r1, r2 | lost | `88d29497` | 16 | +1.81 | +2.82 | +6.71 | +22.05 | yes |
| E2 t 3.0 yaw 45 A4 T1 | lost | `88d29497` | 16 | +1.81 | +2.82 | +6.71 | +22.05 | yes |
| E3 A4 patched T2 r1 to r5 | lost | `68d13f60` / `88d29497` | 16 | same | same | same | same | yes |
| Other cell: E2 t 2.5 yaw 45 A4 T1 | lost | `ce7bc4f1` | 20 | +1.86 | +2.72 | +7.51 | +22.09 | yes |
| Reference: D T2 | pass | `a6d1afad` | 11 | +1.76 | -0.00 | -0.01 | +0.00 | n/a |

**R3: x runaway in every failing A4 run.** In the `pose_t3_yaw45_nosearch` runs, yaw and y converge at frame 16; then x runs away at about 1.8 m per frame (x error 49.6 m at frame 56, 129 m at frame 100), with y within 0.025 m and yaw within 0.21 deg from frame 17 to 76 (y drifts to -0.5 m by frame 100). D snaps x between frames 12 and 16 (+1.47 m to +0.01 m).

> [!WARNING]
> During the runaway the quality monitor reports TRACKING (ratio 0.77 at frames 20 and 40 of the A4 run) while x is 2.8 to 22 m off. The map weight is reduced only in DEGRADED or LOST, so nothing reacts until the tiles run out: in the E0 A4 runs the tiles drop to 0 at frame 55, the state turns DEGRADED at frame 57 and LOST at frame 102.

E2b (descriptive, `pose_t3_yaw45_nosearch`, one T1 run per list):
- [0.25, 1.0, 2.0] passes; [0.35, 0.5, 1.0, 2.0] passes;
- [0.25, 0.5, 1.0] fails, but in yaw first, not by x runaway (`c463c35c`, no frame meets the yaw and y bounds; yaw 44.8 deg at frame 0 and 28 to 34 deg at frames 60 to 116). Without the 2.0 m level, tiles are selected at 1.0 m (`back()`, `map_factor_builder.cpp:30`), which may remove the coarse pull-in (not tested).

### R4: fix prototype (E3, 49 replays, patched binary)

The scratch patch changes only `map_inlier_ratio()` in `map_factor_builder.cpp`: instead of `tile->voxelmaps.front()` it reads the first level of 0.5 m or coarser (the list ascends), falling back to the coarsest. The D reference is D on the patched binary, which matches [#196](https://github.com/atinfinity/glim_localization/issues/196) D in every case outcome (search scores identical, `pose_t3_yaw45_nosearch` trajectory `a6d1afad`).

| Line | A4 patched (T2 x5) | D reference | Verdict |
|---|---|---|---|
| `map_drop90` passes 5 of 5 | pass x5 (ATE max 0.0174 m) | pass | holds |
| mean ratio `map_none` | 0.9265 | 0.9265 | holds (difference 0.00003) |
| mean ratio `map_drop70` | 0.822 | 0.822 | holds |
| mean ratio `map_drop90` | 0.495 | 0.495 | holds |
| score `pose_t3_yaw0_search` | 0.997, rejected ambiguous (0.959 at 179.9 deg) x5 | 0.997, rejected ambiguous (0.959) | holds |
| score `pose_t6_yaw10_search` | 0.567 at -109.1 deg, rejected low score x5 | 0.596 at -108.4 deg | **broken** (0.029 > 0.02) |
| score `pose_t2_yaw10_search` | 0.997 at -10.0 deg, runner-up 0.889 at 170.0 deg: accepted, pass x5 | 0.997, runner-up 0.952 at 169.9 deg: rejected ambiguous | **broken** (runner-up 0.063 > 0.02; best score within 0.02; outcome differs) |
| D T1 `map_drop90` trajectory vs unpatched | byte-identical (md5 `a369ce61`, the same as E0 r1 and r2) | | holds |
| D T1 `map_drop90` frames.csv vs unpatched | md5 differs; identical once `t_load_ms`, `t_preprocess_ms` and `t_odometry_ms` are dropped | | **broken** |

The line reads "yaw search scores", and a runner-up score is a score, so the runner-ups are judged too (they hold for `pose_t3_yaw0_search`, 0.959 against 0.959).

**R4: not supported.** Three table rows broke, under two sentences of the frozen rule (the search-score sentence and the frames.csv sentence): the `pose_t6_yaw10_search` score (0.567 against 0.596), the `pose_t2_yaw10_search` runner-up score (0.889 against 0.952), and the literal frames.csv identity.

> [!NOTE]
> **The frames.csv line could not be met by any patch.** Two identical unpatched D T1 runs on `map_drop90` (E0) already differ in the three wall-clock columns `t_load_ms`, `t_preprocess_ms` and `t_odometry_ms`, and in nothing else. This is a finding about the rule: the line asked for byte identity of a file that carries timings. The line is not moved; it is read as written and fails. The comparison without the timing columns is reported beside it, labelled.

Likely cause of the score gaps, from reading the code at `1731c45` (not tested; no run isolated the refinement levels): the yaw search refines every candidate with `create_map_factors()` over all levels (`candidate_search.cpp:56`, Levenberg-Marquardt at `:85-88`) before scoring with `map_inlier_ratio()` (`:109`). The patch changes the scoring level but not the refinement, which still includes the 0.25 m level, so the refined pose and its score would differ. This would also explain the `pose_t2_yaw10_search` runner-up (0.889 against 0.952).

`pose_t3_yaw45_nosearch` with the patch: lost x5, the same x runaway as in R3. The patch does not touch it.

## Predictions

| # | Prediction (short) | Verdict | Observed |
|---|---|---|---|
| P1 | both violations reproduce; T1 deterministic | **held** | D 5 of 5, A4 0 of 5 in both cases; T1 pairs byte-identical |
| P2 | R1 holds | **held** | A4 at 0.1 passes 5 of 5; D at 0.6 lost 5 of 5, ATE max 0.011 m |
| P3 | R2 rejected; D passes 8 to 11 of 15; A4 within 2 of D | **broken** | rejected, and A4 within 2 of D, but D passed 12 |
| P4 | x runaway in every failing A4 run | **held** | every failing A4 run, including the patched ones |
| P5 | R4 supported, and `pose_t3_yaw45_nosearch` still fails with the patch | **broken** | R4 not supported (three lines broke: the `pose_t6_yaw10_search` score is 0.029 off, the `pose_t2_yaw10_search` runner-up 0.063 off, and frames.csv differs in the timing columns); the second half held |

## Code answers

Answered before E3, from the code at `1731c45`, GLIM at `1a197c9` (in the image) and gtsam_points v1.2.2 (the image's version; its `.cpp` sources were read from the public tag, since the image ships headers only).

**Q1. What `overlap` measures.** gtsam_points v1.2.2 `gaussian_voxelmap_cpu_funcs.cpp:145-173` (multi-map form): the fraction of source points whose voxel coordinate exists in any target voxel map (`lookup_voxel_index >= 0`, each point counted once). There is no distance or Mahalanobis test, so it is a voxel occupancy test whose value depends on the voxel size. Callers:
- `map_inlier_ratio()`, `map_factor_builder.cpp:66-82`, reads `voxelmaps.front()` (`:74`), the finest level; tile selection uses `back()` (`:30`);
- the quality monitor, `odometry_estimation_localization_cpu.cpp:64` and `odometry_estimation_localization_gpu.cpp:385`;
- the yaw search score, `candidate_search.cpp:109`.

`map_manager.cpp:71` enforces strictly ascending levels, so under A4 `front()` is the 0.25 m level.

**Q2. How the levels weigh in the cost.** `IntegratedVGICPFactor` (gtsam_points `integrated_vgicp_factor_impl.hpp:99-172` correspondences, `:175-257` error): one correspondence per point (the voxel containing it, `:115-134`); the error r^T (Sigma_voxel + R Sigma_src R^T)^-1 r is summed over matched points (`:187-226`, `:252-255`), and unmatched points add nothing. There is no normalization per level or per match count. `create_map_factors()` adds every level at weight 1 (`map_factor_builder.cpp:50-60`), so the 0.25 m level, with smaller covariances, carries more information per matched point.

**Q3. When factors are built and how long they live.** Once per new frame, at the IMU-predicted pose: GLIM `odometry_estimation_imu.cpp:264-265`, `:317`, `:356` call into `odometry_estimation_localization_cpu.cpp:87`, `create_map_factors(..., frames[current]->T_world_imu, ...)`. Tiles and levels are fixed at creation; correspondences are recomputed at each linearization (gtsam_points `integrated_matching_cost_factor.cpp:37-40`). A factor stays until it is marginalized: `smoother_lag` 5.0 s (`config_odometry_localization_cpu.json:45`, 50 frames), iSAM2 `relinearizeSkip` 1 and threshold 0.1 (`odometry_estimation_localization.cpp:1047-1049`), one update per frame (GLIM `:360`). Velocity carries through the IMU factors (GLIM `:251-281`), so a wrong x velocity persists across frames. The map weight is scaled only in DEGRADED or LOST (`odometry_estimation_localization.cpp:1153-1157`), and during the x runaway the monitor reports TRACKING.

## Deviations

None changes a result.
- Both arms read the D map directory of [#196](https://github.com/atinfinity/glim_localization/issues/196); every compiled map file is byte-identical to the A4 one.
- E3 builds from origin/main `1731c45`, not `f99e880`; the commits between them change only docs.
- The plan asked for a load under 3 at the start of each batch; that is not a frozen line. The load at the lock was 1.33 for E0, 3.85 for E1 and 3.58 for E2, noted only (every repeat in E1 has a byte-identical trajectory).
- The plan's extra "3 cells nearest to t3_yaw45 at T2 x5" after E2 is not a frozen reading and would repeat cells already read; it was not run.
- The first E3 launch failed before any replay: the spec file was built under zsh, which does not word-split, so it had one malformed line and the driver raised a `TypeError`. No replay ran and no output existed; the spec was rebuilt with bash and launched again (a setup fix, allowed by the rule).
- Runner-up scores were judged as "yaw search scores" only after the E3 results were read. It is the stricter reading of the frozen text, and it does not change the R4 verdict (the `pose_t6_yaw10_search` best score already breaks the line). The rule was not edited.
- Before E3, E0 had already shown that two unpatched D T1 runs differ in the frames.csv timing columns. R4 is read literally (that line fails) and, separately and labelled, with those three columns dropped. The rule was not edited.
- The search scores of rejected runs were parsed from the `init_search_rejected` log lines, since the raw records store only accepted scores.
- gtsam_points `.cpp` sources are not in the image; they were read from the public v1.2.2 tag, which matches the image's version.

**Cost**: about 17 minutes of Docker time on the Mac. No host was used.

## Preview: the full suite with the patched binary

> [!CAUTION]
> Descriptive only, outside the frozen rule. One run per arm (T2, `--jobs 3`), read once. It decides nothing.

Pass counts without search / with search / map cases:

| Arm | Without search | With search | Map |
|---|---|---|---|
| D (unpatched, [#196](https://github.com/atinfinity/glim_localization/issues/196)) | 39 | 54 | 8 |
| D patched | 39 | 54 | 8 |
| A4 unpatched ([#196](https://github.com/atinfinity/glim_localization/issues/196)) | 38 | 55 | 7 |
| A4 patched | 38 | 55 | 8 |

- D patched has every outcome identical to D.
- The patch turns A4 `map_drop90` from lost to pass, and `map_drop95` from lost to low_tracking (the same as D).
- Six A4 cases without the search change from lost to low_tracking or inaccurate (t1.5 yaw 60, t1.5 yaw 90, t2 yaw 60, t2 yaw 90, t3 yaw 90, t4 yaw 90), and 5 of them match D's class (not t2 yaw 60: A4 patched low_tracking, D inaccurate). Three more (t0 and t0.5 yaw 45, t6 yaw 90) change from low_tracking to inaccurate; the first two now match D, t6 yaw 90 no longer does.
- Still differing from D:
  - `pose_t3_yaw45_nosearch` (D pass, A4 patched lost);
  - `pose_t3_yaw60_nosearch` and `pose_t4_yaw30_nosearch` (D inaccurate, A4 patched lost);
  - t1.5 yaw 45, t2 yaw 60, t6 yaw 90 and t8 yaw 135 without the search (failure class only);
  - `pose_t2_yaw10_search` (A4 patched passes, D rejects as ambiguous).

> [!NOTE]
> The evaluation notes of this investigation (`eval.md`, not in the repository) had the change count (seven) and the "still differing" list wrong (they listed t0 and t0.5 yaw 45 and left out t2 yaw 60, t3 yaw 60 and t4 yaw 30). The values above were recomputed from the suite results of the four arms; the pass counts were right.

## What this does and does not show

**Shows**
- `map_drop90` under A4 is a monitor failure, not a pose failure: the 0.3 threshold applied to the 0.25 m inlier ratio decides it, and reading the ratio at 0.5 m or coarser makes it pass 5 of 5 with the ratios of D.
- `pose_t3_yaw45_nosearch` is a boundary cell (D 12 of 15, A4 10 of 15 around it). Every failing A4 run there is an x runaway after yaw and y converge, with the monitor at TRACKING, and the patch does not change it.

**Does not show**
- That the patch is a complete fix: A4 best search scores stay up to 0.029 off D and runner-ups up to 0.063. The yaw search still refines with all levels, which likely causes this (not tested).
- Anything on amd64, on the GPU, or in the node.

## Next steps (proposals, not decisions)

1. A fix PR that reads the inlier ratio at a fixed level, in the shape of the scratch patch (the finest level of 0.5 m or coarser) or with a named level. Any change of default still goes through a new rule that re-runs the [#196](https://github.com/atinfinity/glim_localization/issues/196) gates.
2. A separate decision on which levels the yaw-search refinement uses (`candidate_search.cpp:56`, `:85-109`): the same levels as D, or revisited acceptance margins. R4 does not cover it.
3. A new issue for the boundary cell `pose_t3_yaw45_nosearch` and for the monitor's blindness to an x runaway while it reports TRACKING (for example a check for an implausible velocity or a frame-to-frame jump while the ratio is high).
