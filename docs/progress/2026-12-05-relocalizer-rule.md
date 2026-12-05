# Relocalizer: narrowed scope and the rule frozen before any run ([#3](https://github.com/atinfinity/glim_localization/issues/3))

> [!IMPORTANT]
> This rule was written and fixed in PR 0, before any run: no scene, generator or replay run exists yet. No line below moves after a result. One run per case; nothing is rerun or moved. The same rule is posted on [#3](https://github.com/atinfinity/glim_localization/issues/3) before the first run.

- **Change**: docs only. The remaining relocalization item of [#3](https://github.com/atinfinity/glim_localization/issues/3) is narrowed to a **hint-bounded FPFH + RANSAC candidate generator**: opt-in, off by default, CPU only, initial pose only. [DESIGN 5.3](../DESIGN.md#53-initialization-and-relocalization) item 3 and the Phase 6 line of [IMPLEMENTATION_PLAN](../IMPLEMENTATION_PLAN.md) say so. No code, config or default changes.
- **Decisions**:
  - **The replaceable candidate interface is delivered.** `PoseCandidateGenerator` and `CandidateQuery` are in `glim_localization/include/glim_localization/relocalization/pose_candidates.hpp`; `OdometryEstimationLocalization::set_candidate_generator` is in `glim_localization/include/glim_localization/odometry/odometry_estimation_localization.hpp` (used by `glim_localization/test/test_replay_runner.cpp`). That half of the item counts as done.
  - **Not planned under [#3](https://github.com/atinfinity/glim_localization/issues/3)**: whole-map relocalization without a hint (it would need a feature sidecar in the map and place recognition, which nothing measured asks for); GNC; accumulated scans; any automatic trigger on LOST (LOST stays final until an external initialization, [DESIGN 5.4](../DESIGN.md#54-quality-monitoring); an automatic retry is where a wrong but confident match costs most).
  - **Generator** (planned): `FpfhCandidateGenerator : PoseCandidateGenerator` in `glim_localization/relocalization/` (core, no ROS). Key `init_search_generator`: `"yaw"` (default, today's behaviour) or `"yaw+fpfh"` (the yaw candidates first, in today's order, then up to K = 8 FPFH candidates). Target: the voxel means of the tiles within `init_search_fpfh_radius` (30 m) of the hint, at the 0.5 m inlier level (no map format change), capped at 200k points (above it: a log line and no FPFH candidates). Source: the first frame downsampled to 0.5 m. 4-DoF RANSAC (roll and pitch from the hint) with K fixed seeds; duplicates within 1 m and 15 deg are merged. Plain `PoseCandidate`s with `yaw_offset` relative to the hint; no hint gives no FPFH candidates. Triggered at the same poses as the yaw search, never on LOST, `relocalize()` or the IMU gap self-reset.
  - **Acceptance** (planned): `search_candidates` and `decide_candidates` keep their order, thresholds and reasons. Two changes only: `distinct_translation` (0 = off = today; a registered pose further than this in xy from the best is also a distinct hypothesis, so a same-yaw match elsewhere can give AMBIGUOUS), and generation time counts against `init_yaw_search_time_budget` (TRUNCATED, not a hang). `"yaw+fpfh"` requires `0 < init_yaw_search_max_translation <= init_search_fpfh_radius` (config error otherwise). No new status field or message constant.
  - **Real-data risk ([#210](https://github.com/atinfinity/glim_localization/issues/210))**: FPFH candidates pass the same 0.7 score, so a true pose that scores low on an undeskewed first scan is still rejected, and sparse single real scans may give weak features. A synthetic pass does not transfer. The threshold is not touched here, and `yaw+fpfh` is not recommended on real data before item 4 of [#210](https://github.com/atinfinity/glim_localization/issues/210) and the later real-data rule below.
- **Verification**: the header check, the first step of this work. On the arm64 CI image, `libgtsam-points-dev` 1.2.2 installs these under `/usr/local/include/gtsam_points/` (the prefix is `/usr/local/include`, not `/usr/include`):
  - `features/normal_estimation.hpp`, `features/fpfh_estimation.hpp`, `features/covariance_estimation.hpp`;
  - `registration/ransac.hpp` (with `impl/ransac_impl.hpp`), `registration/graduated_non_convexity.hpp`, `registration/alignment.hpp`.

  The stop condition (headers missing: record the item as not planned, do not hand-write FPFH, do not add PCL or TEASER) does not apply. small_gicp is not a dependency of this repository and is not added.

## Frozen rule

**Definitions used by every stage.**

- **Truth** of a frame: its row in `traj_gt.txt` (`T_world_imu`).
- **Distance** between two poses: the 3D Euclidean distance of the translations. **Angle**: the rotation angle of `R_a^T R_b` (full rotation, not yaw only). "Within a m and b deg" means distance <= a and angle <= b; "more than a m or b deg" is its negation.
- **Dataset**: `synthetic_replay_dataset` with the default 12 s (frames at 10 Hz, index 0 at t = 0), no rolling shutter. Frames are named by index.
- **Hint offset**: as `perturbed_pose()` of `scripts/replay_robustness.py`: the truth moved by `t * OFFSET_DIRECTION` (`(1, -1, 0) / sqrt(2)`, in the map xy plane) and rotated by the yaw about the world z axis. A hint outside the walls is used as it is.
- **Clean map**: the `map.pcd` of the scene, unchanged, through `map_compiler` (`change_map(..., "none")`). **`drop50`**: `change_map(points, "drop50")` with its default seed 7 (50 % of the map points removed at random), through `map_compiler`. The scans are the same for both.
- One run per case. Nothing is rerun, dropped or moved; a case that times out or errors counts as it ended.

**Scene.** A new `SyntheticMapParams::asymmetric` (default false): side walls at y = +5 and -8, boxes of non-repeating size at irregular x, one side branch. The trajectory is unchanged. "Symmetric scene" below is `replay_map_params()` as today.

- **Scene gate** (not a generator result; run before any generator run), on the asymmetric scene with its dump map:
  - Frames: indices 0, 6, 12, ..., 114 (20 frames).
  - Hints: for each frame, the truth moved in xy by (dx, dy), with dx and dy each in {-10, -8, ..., 8, 10} m (a square grid, 121 hints, the truth included); z and rotation are the truth. The 24 yaws are not hints: they are the 24 yaw candidates that the shipped search makes from each hint (range 180 deg, step 15 deg).
  - Search settings: the shipped `glim_localization/config/config_odometry_localization_cpu.json` values (minimum inlier ratio 0.7, 10 iterations, 100 minimum points, `init_yaw_search_max_translation` 0 = unbounded, `distinct_translation` 0), except that no deadline is passed, so all 24 candidates are registered. 4 threads.
  - Score: `CandidateScore::score` as returned by `score_candidate` (`candidate_search.hpp`), the function `search_candidates` scores each candidate with, called for each of the 24 candidates with the scorer settings above and no deadline. A candidate with no overlapping tile scores 0, as in the search.
  - A frame passes when, over all 121 x 24 registered poses, every pose more than 1 m or 30 deg from the truth scores below 0.7. The gate passes when at least 19 of the 20 frames pass.
  - A redesign is any change to the asymmetric scene after a gate run. At most 2 redesigns, so at most 3 gate runs, each recorded with its result. If the 3rd run fails: stop, open no generator PR, write the entry and record the item as not planned.

**Stage 1, generator only** (an offline recall tool, not wired; asymmetric scene only).

- Cases: hint offsets {0, 2, 4, 8, 12, 20} m x yaw {0, 90, 180} deg x frames {0, 25, 50, 75, 100} = 90 cases, on the clean map and again on `drop50` (180 runs). Radius 30 m; 4 threads; cases run one after another in one process.
- A case is a hit when at least one of the candidates returned by `FpfhCandidateGenerator::generate()` alone (at most 8, as returned, before any registration) is within 1.0 m and 10 deg of the truth. The yaw candidates of the composite list are not counted. recall@8 = hits / 90, per map.
- Generation time of a case = the wall time (`steady_clock`) of its one `generate()` call, on a generator constructed for that case: it covers the target extraction from the tiles, the target normals and FPFH, the source downsampling, normals and FPFH, the RANSAC over all seeds and the merge. Nothing is cached between cases. Loading the map and reading the frame are outside it.
- Generation time (the go line) = the largest generation time over the 90 clean cases, measured by the recall tool with 4 threads; in the 8 GB arm64 Docker. The `drop50` times are reported only.
- Added peak RSS = the peak RSS (`getrusage` `ru_maxrss` at exit) of the recall tool over the 90 clean cases minus the peak RSS of the same tool on the same inputs with generation disabled.
- These definitions were fixed before any run and apply to the predictions and to the go line alike.
- Predictions: recall@8 of 0.90 on the clean map and 0.70 with `drop50`; generation time 2 s on x86 and 4 s on arm64; added peak RSS under 300 MB.
- **Go** only if all three hold: recall@8 >= 0.80 on the clean map (at least 72 of 90); generation time <= 5 s on arm64 (8 GB Docker); added peak RSS <= 500 MB. The `drop50` recall is reported and gates nothing. Otherwise stop after PR 2, write the entry and record the item as not planned.

**Stage 2, end to end** (`scripts/replay_robustness.py`, in the 8 GB arm64 Docker, `--jobs 1`, default `--timeout`, `--settle`, `--max-trans` and `--max-rot-deg`).

- Grid: translations {0, 0.5, 1, 1.5, 2, 3, 4, 6, 8, 12, 20} m (`FULL_TRANSLATIONS` plus 12 and 20) x yaws `FULL_YAWS` (11 values) x scene {symmetric, asymmetric} x arm {`yaw`, `yaw+fpfh`} = 484 replays, all starting at frame 0 with the unchanged dump map. No map-change case and no search-off case belongs to stage 2.
- Both arms use the same config: yaw search on, `init_yaw_search_max_translation` 25 m, `distinct_translation` 2 m, `init_search_fpfh_radius` 30 m; only `init_search_generator` differs.
- Outcomes are those of `classify()` in `scripts/replay_robustness.py`. **Pass** = `pass`: the replay exits 0 and `evaluate.py` exits 0 (0.1 m and 1 deg after 3 s). **Inaccurate** = `inaccurate`: the replay exits 0 and `evaluate.py` exits 1. **Fail** = any outcome other than `pass` (`inaccurate`, `lost`, `rejected_*`, `low_tracking`, `timeout`, `error`, `evaluate_error`, `exit<N>`).
- **Wrong acceptance**: a case whose initial pose search accepted a pose that is more than 1 m or 10 deg from the truth of frame 0, whatever its final outcome (so an acceptance that later goes LOST counts). The accepted pose is the registered pose the search handed to the estimator, read from the replay log. A case that is neither `rejected_*`, `timeout` nor `error` and has no accepted pose in its log counts as a wrong acceptance.
- **Hard line**, all three required, over the 242 `yaw+fpfh` cases of both scenes: zero `inaccurate`; zero wrong acceptances; and no case with a translation of 0 to 2 m (5 x 11 per scene, 110 in all) that passes with `yaw` and fails with `yaw+fpfh` on the same scene. Missed: the wiring PR is not merged.
- **Benefit line**: on the asymmetric scene with `yaw+fpfh`, at least 80 % of the cases with a translation of 4, 6, 8, 12 or 20 m pass: at least 44 of 55. The 3 m row belongs to neither line and is reported only. Missed (alone): stop; merging as experimental is not allowed either.
- Predictions: with `yaw`, none of those 55 cases passes; on the symmetric scene `yaw+fpfh` passes no case that `yaw` fails, and its 4 to 20 m cases end as `rejected_ambiguous` or `rejected_out_of_range`. The wrong acceptances of the `yaw` arm are reported and gate nothing.

**Real data, later.** A separate rule, frozen in its own comment on [#3](https://github.com/atinfinity/glim_localization/issues/3), after the Tunnel runs of [#5](https://github.com/atinfinity/glim_localization/issues/5) are finished and read. Another Odyssey route, or stamps that [#5](https://github.com/atinfinity/glim_localization/issues/5) did not use; generator recall only, against the reference trajectory. It reads none of [#5](https://github.com/atinfinity/glim_localization/issues/5)'s run outputs, reruns none, and changes no default. This plan needs nothing from [#5](https://github.com/atinfinity/glim_localization/issues/5) or from the [#210](https://github.com/atinfinity/glim_localization/issues/210) threshold.

**Pull requests, in order** (1 and 3 may be open together; they share no file):

| # | PR | Depends on |
|---|---|---|
| 0 | `docs:` this entry, the header check, DESIGN 5.3 and IMPLEMENTATION_PLAN reworded | — |
| 1 | `test(synthetic):` asymmetric scene, scene-gate tool, `replay_robustness.py --scene` | 0 |
| 2 | `feat(relocalization):` `FpfhCandidateGenerator` (not wired), unit tests, recall tool; then the stage 1 runs and go/no-go | 1 |
| 3 | `feat(relocalization):` `distinct_translation` in `decide_candidates`, tests with fabricated scores; the default 0 keeps every existing result | 0 |
| 4 | `feat(odometry):` config keys and validation, composite generator, budget covering generation, replay tests, DESIGN and config docs; then the stage 2 sweep | 2 (go) and 3 |

**Tool additions** the rule needs (each PR adds its part):

- **PR 1** (`test(synthetic):`):
  - `synthetic_replay_dataset` and `replay_robustness.py --scene {symmetric,asymmetric}`; the script's `HALF_WIDTH` and cross-wall constants (used by `object_mask`) follow the scene.
  - A scene-gate tool (not a ctest; about 58,000 registrations) that scores the 24 yaw candidates of each of the 20 x 121 hints without a deadline and prints, per frame, the highest score among the poses more than 1 m or 30 deg from the truth, and the pass count. A ctest may cover one frame as a smoke test.
  - `CandidateSearchResult` (`candidate_search.hpp`) exposes only `best`, `runner_up` and `out_of_range`, not every candidate's score, so the tool scores each candidate itself with `score_candidate` (the gate needs every pose more than 1 m or 30 deg from the truth, not only the best). The alternative, making the search expose all scores, is a core change and is not needed for the gate.
  - `FULL_TRANSLATIONS` stays as it is (the measured baseline of 2026-11-25 keeps its names); a new suite `relocalizer` carries the stage 2 grid.
- **PR 2** (`feat(relocalization):`): the recall tool takes the frame indices, the offset and yaw lists, the map (clean or `drop50`, compiled by `replay_robustness.py`'s `change_map` + `map_compiler`), the thread count and a switch that disables generation; it constructs a new generator per case, times the single `generate()` call, and writes per case the candidates, the hit flag and the time, and per run the recall, the largest time and `ru_maxrss`.
- **PR 4** (`feat(odometry):`):
  - A log line when the initial pose search accepts, with the registered pose (`x y z qx qy qz qw`, 17 significant digits), for both generators. It must be in the log because `summary.json` is not written when a run ends LOST (`glim_localization_replay.cpp` throws before `write_summary`). This is a log line, not a status field or message constant.
  - `replay_robustness.py`: the `relocalizer` suite (two arms; `make_search_config` also sets `init_search_generator`, `distinct_translation` and the 25 m bound); per record `accepted_pose`, `accepted_error_m`, `accepted_error_deg` and `wrong_acceptance`, computed against `first_gt_pose()`; the report prints the three hard-line counts and the benefit count (x of 55), and exits 1 when a line is missed.

- **Open**: PRs 1 to 4 and the two run entries (stage 1, stage 2) on [#3](https://github.com/atinfinity/glim_localization/issues/3); the real-data rule after [#5](https://github.com/atinfinity/glim_localization/issues/5); item 4 of [#210](https://github.com/atinfinity/glim_localization/issues/210).
