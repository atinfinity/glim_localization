# Inlier ratio at a fixed map level ([#200](https://github.com/atinfinity/glim_localization/issues/200))

- **Change**: `map_inlier_ratio()` (`map_factor_builder.cpp`) reads, per tile, the finest level of 0.5 m or coarser, or the coarsest level if every level is finer, instead of the finest level. The bound is a constant, not a parameter. The quality monitor (CPU and GPU) and the yaw search score both call this function, so the GPU source is unchanged. The map factors, the tile selection, the yaw search refinement and the residual still use the levels as before. Found in [#197](https://github.com/atinfinity/glim_localization/issues/197) ([entry](2026-12-04-a4-failure-cause.md)); the shape is that entry's scratch patch.
- **Why**: the ratio is a voxel occupancy test, so its value depends on the voxel size, and its thresholds (`degraded_inlier_ratio` 0.3, `init_yaw_search_min_inlier_ratio` 0.7 and the gap 0.05) were set at 0.5 m. With a 0.25 m level they meant something else: under [0.25, 0.5, 1.0, 2.0] the map with 90 % of its points dropped ended LOST with an accurate pose (ratio 0.165).
- **Result**: L1 to L4 of the frozen rule hold, so the change is accepted. The default [0.5, 1.0, 2.0] gives byte-identical trajectories and identical yaw search lines.
- **Test**: `MapFactorTest.InlierRatioReadsAFixedLevel` (`test_map_factor.cpp`): on the same points and pose, [0.5, 1.0, 2.0], [0.25, 0.5] and [0.3, 0.5] give the ratio of [0.5], and [0.25, 0.5, 1.0, 2.0] that of [0.5, 1.0, 2.0], while [0.25] alone is lower and [1.0] alone differs; with every level finer than 0.5 m, [0.2, 0.3] gives the ratio of [0.3]. The default-list, [0.3, 0.5] and [1.0] checks were added after review: each of the level-selection mutants "always the coarsest level", "bound 1.0 m", "`>` instead of `>=`" and "bound 0.3 m" fails the test (one failed check each), and the unmutated source passes it.

> [!IMPORTANT]
> The lines were fixed before any run and posted as [the frozen rule comment](https://github.com/atinfinity/glim_localization/issues/200#issuecomment-7391408347) at 05:32:53 JST, before the first replay at 05:38:57 JST. They were not edited after that (sha1 `8a130e6e3c52fa0ae1d8a2db311fd874f0b30afa`, checked at the start and at the end). Nothing was rerun after a result was read.

## Frozen rule

Quoted from [the comment](https://github.com/atinfinity/glim_localization/issues/200#issuecomment-7391408347):

```text
Frozen before any run. Not edited afterwards. Nothing is rerun after a result is read; a setup failure before any replay output may be relaunched and is logged.

Setup: Mac arm64 Docker, offline CPU replay. REF = the PR's base commit, NEW = the PR head, same image, own build volumes. Cases, argv and scratch configs as in #197 (T1 = every thread count 1, T2 = shipped threads, D = [0.5, 1.0, 2.0], A4 = [0.25, 0.5, 1.0, 2.0]). One replay at a time.

L1. D, T1, map_drop90 and pose_t3_yaw45_nosearch, one run each for REF and NEW: traj_localization.txt is byte-identical, and frames.csv is identical after the columns t_load_ms, t_preprocess_ms and t_odometry_ms are removed.
L2. D, T1, pose_t3_yaw0_search, pose_t6_yaw10_search, pose_t2_yaw10_search, one run each for REF and NEW: the same outcome, and the same best and runner-up scores as printed in the log (3 decimals).
L3. A4, NEW, T2 x5, map_drop90: passes 5 of 5.
L4. A4, NEW, T2 x5: the mean inlier ratio is within 0.02 of D (REF) on map_none, map_drop70 and map_drop90.
The change is accepted only if L1 to L4 all hold.

Descriptive, no line: A4 search scores on the three search cases; A4 pose_t3_yaw45_nosearch (predicted: still lost); [0.25, 0.5, 1.0] on map_drop90 and on pose_t4_yaw0_search_mt2.5, REF and NEW; the full suite once for D and A4 with NEW.
```

## Setup

- Offline CPU replay on the Mac (Docker, arm64), 2026-12-04 05:36 to 05:54 JST. Image `glim_localization:main-4f81643`.
- REF: origin/main `e9273b2`. NEW: `e9273b2` plus the fix and the test commits of this PR (`ef20c26`, `f165826`); the later commits of the PR change only docs and the unit test (`4a20f34`, `test_map_factor.cpp` only), so the replay binary is the same. Each was built with `scripts/build_core.sh` in its own new volume.
- Each replay uses the argv recorded in [#196](https://github.com/atinfinity/glim_localization/issues/196), with only `--config` and `--out` changed, and the driver of [#197](https://github.com/atinfinity/glim_localization/issues/197) (evaluation and outcome from `replay_robustness.py` with the suite defaults). The map directory is the D one of [#196](https://github.com/atinfinity/glim_localization/issues/196).
- Configs are the scratch configs of [#197](https://github.com/atinfinity/glim_localization/issues/197) (copies of the shipped configs, which are the same at `e9273b2`, with exact line edits). The three configs that [#197](https://github.com/atinfinity/glim_localization/issues/197) did not have are made the same way (see Deviations).
- 48 replays (REF 22, NEW 26) in one lock, one at a time, then the full suite once per arm with `--jobs 1`.

## Lines

### L1: the default list, T1, REF against NEW

| Case | Outcome REF / NEW | Trajectory sha1 REF / NEW (`results.jsonl` stores md5) | frames.csv without the three timing columns | Verdict |
|---|---|---|---|---|
| `map_drop90` | pass / pass | `50baf68b` / `50baf68b` | identical (121 rows) | holds |
| `pose_t3_yaw45_nosearch` | pass / pass | `1efb3daa` / `1efb3daa` | identical (121 rows) | holds |

The literal frames.csv files differ (md5 `1d0bc666` / `9976decf` and `e1f745c8` / `8baddef6`), in the timing columns only, as in [#197](https://github.com/atinfinity/glim_localization/issues/197). **L1 holds.**

### L2: the default list, yaw search, T1, REF against NEW

| Case | Outcome REF / NEW | Scores in the log REF / NEW | Verdict |
|---|---|---|---|
| `pose_t3_yaw0_search` | rejected ambiguous / rejected ambiguous | 0.997 at 0.0 deg, 0.959 at 179.9 deg / the same | holds |
| `pose_t6_yaw10_search` | rejected low score / rejected low score | best 0.596 at -108.4 deg / the same (the log prints no runner-up for this rejection) | holds |
| `pose_t2_yaw10_search` | rejected ambiguous / rejected ambiguous | 0.997 at -10.0 deg, 0.952 at 169.9 deg / the same | holds |

The whole search log line is identical in each pair once the timestamp and the duration are removed. **L2 holds.**

### L3: A4, NEW, `map_drop90`, T2 x5

pass x5, ATE max 0.0174 m, one trajectory (md5 `6c516ccb`) in all five. **L3 holds.**

### L4: A4 NEW against D REF, mean inlier ratio, T2 x5 each

| Map | A4 NEW | D REF | Difference | Outcomes |
|---|---|---|---|---|
| `map_none` | 0.92651 | 0.92648 | +0.00003 | pass x5 in both |
| `map_drop70` | 0.82196 | 0.82154 | +0.00042 | pass x5 in both |
| `map_drop90` | 0.49478 | 0.49471 | +0.00007 | pass x5 in both |

Each value is the mean of the five run means, and each difference is taken from the unrounded means; the five runs of each cell gave the same mean. **L4 holds.**

**L1 to L4 hold: the change is accepted.**

## Descriptive results

No line; one run each, read once.

**A4 with NEW, T2:**

| Case | Outcome | Search log |
|---|---|---|
| `pose_t3_yaw0_search` | rejected ambiguous | 0.997 at 0.0 deg, 0.959 at 179.9 deg (D: the same) |
| `pose_t6_yaw10_search` | rejected low score | best 0.567 at -109.1 deg (D: 0.596 at -108.4 deg) |
| `pose_t2_yaw10_search` | pass | accepted -10.0 deg at 0.997, runner-up 0.889 at 170.0 deg (D: rejected ambiguous, 0.952 at 169.9 deg) |
| `pose_t3_yaw45_nosearch` | lost (as predicted) | no search; ATE max 132.79 m, trajectory md5 `88d29497`, the same as in [#197](https://github.com/atinfinity/glim_localization/issues/197) |

The search scores are those of the [#197](https://github.com/atinfinity/glim_localization/issues/197) scratch patch: the search still registers each candidate with every level, which is out of scope here.

**[0.25, 0.5, 1.0], T2, REF and NEW:**

| Case | REF | NEW |
|---|---|---|
| `map_drop90` | lost, ATE max 0.0095 m, mean ratio 0.165 | pass, ATE max 0.0214 m, mean ratio 0.486 |
| `pose_t4_yaw0_search_mt2.5` | rejected low score: best 0.458 at -107.1 deg | rejected low score: best 0.575 at -107.1 deg |

The search case keeps its outcome and the yaw of its best candidate, and its best score rises from 0.46 to 0.58, still below 0.7. The note in [maps.md](../maps.md#map-voxel-resolutions) is corrected to 0.58, and its sentence on the finest level is rewritten.

**Full suite once per arm with NEW** (T2, `--jobs 1`; pass counts without search / with search / map cases):

| Arm | Without search | With search | Map |
|---|---|---|---|
| D, NEW | 39 | 54 | 8 |
| D, [#196](https://github.com/atinfinity/glim_localization/issues/196) (before the fix) | 39 | 54 | 8 |
| A4, NEW | 38 | 55 | 8 |
| A4, [#196](https://github.com/atinfinity/glim_localization/issues/196) (before the fix) | 38 | 55 | 7 |

- D with NEW has every outcome identical to D of [#196](https://github.com/atinfinity/glim_localization/issues/196).
- A4 with NEW has every outcome identical to the [#197](https://github.com/atinfinity/glim_localization/issues/197) preview with the scratch patch (`--jobs 3` there), so the cases that still differ from D are the ones listed in [that entry](2026-12-04-a4-failure-cause.md#preview-the-full-suite-with-the-patched-binary): `pose_t3_yaw45_nosearch` (D passes, A4 is lost), six cases without the search that differ in their failure class only (`pose_t3_yaw60_nosearch` and `pose_t4_yaw30_nosearch`, lost in A4, and t1.5 yaw 45, t2 yaw 60, t6 yaw 90 and t8 yaw 135), and `pose_t2_yaw10_search` (A4 passes, D rejects as ambiguous).
- Against A4 before the fix, `map_drop90` goes from lost to pass and `map_drop95` from lost to low_tracking (as D).

## Deviations

None changes a result. The timed log is kept with the scratch files, outside the repository.
- The posted rule reads L2 at T1. The draft in the planning notes said T2; the posted text was followed.
- [#197](https://github.com/atinfinity/glim_localization/issues/197) had no T1 search config, so L2's config (D, T1, search on) is new, made with the [#197](https://github.com/atinfinity/glim_localization/issues/197) script's exact line edits. So are the two [0.25, 0.5, 1.0] configs of the descriptive items, at the shipped threads, since the rule names no thread count (the maps.md note was measured at the shipped threads).
- `pose_t4_yaw0_search_mt2.5` is a case of the quick suite, with no recorded argv in [#196](https://github.com/atinfinity/glim_localization/issues/196) M4. It was run with the argv of `pose_t3_yaw0_search` (same data and map) and the initial pose from `perturbed_pose(data, 4, 0)`, with `init_yaw_search_max_translation` 2.5 as in the suite's config.
- L4's D (REF) value is D on the REF binary at T2 x5 per map, the mean of the run means.
- L2 scores were read from the first `initial pose search` log line, with the timestamp and the duration set aside.
- The unit test step printed only the last 15 lines of ctest (45 of 45 passed), which did not name the new test. The test binary was run once more on its own, with its full output; it is a unit test, not a replay, and its first output had not been read.
- The full suite ran with `--jobs 1` (the rule's "one replay at a time"); [#197](https://github.com/atinfinity/glim_localization/issues/197)'s preview used `--jobs 3`.
- The load at the replay lock was 3.66; noted only.

**Cost**: about 18 minutes of Docker time on the Mac. No host was used.
