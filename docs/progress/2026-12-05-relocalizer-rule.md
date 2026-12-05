# Relocalizer: narrowed scope and the rule frozen before any run ([#3](https://github.com/atinfinity/glim_localization/issues/3))

> [!IMPORTANT]
> This rule was written before any run: no scene, generator or replay run exists yet. No line below moves after a result. One run per case; nothing is rerun or moved. The same rule is posted on [#3](https://github.com/atinfinity/glim_localization/issues/3) before the first run.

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

**Scene.** A new `SyntheticMapParams::asymmetric` (default false): side walls at y = +5 and -8, boxes of non-repeating size at irregular x, one side branch.

- **Scene gate** (not a generator result; checked before any generator run; at most 2 redesigns of the scene): at the truth, with the shipped yaw search, 24 yaws on a 2 m grid out to 10 m. Pass: the best registered pose more than 1 m or 30 deg from the truth scores below 0.7 on at least 95 % of 20 frames.

**Stage 1, generator only** (an offline tool, not wired).

- Cases: hint offsets {0, 2, 4, 8, 12, 20} m x yaw {0, 90, 180} deg x 5 frames = 90 cases; radius 30 m; 4 threads.
- recall@8 = the share of cases with a candidate within 1.0 m and 10 deg of the truth.
- Generation time = the largest generation time over the 90 cases, measured by the recall tool with 4 threads; on arm64 in the 8 GB arm64 Docker.
- Added peak RSS = the peak RSS of the recall tool with the generator minus the peak RSS of the same tool on the same inputs with generation disabled.
- These two definitions were fixed in PR 0, before any run, and apply to the predictions and to the go line alike.
- Predictions: recall@8 of 0.90 on the clean scene and 0.70 with `drop50`; generation time 2 s on x86 and 4 s on arm64; added peak RSS under 300 MB.
- **Go** only if all three hold: recall@8 >= 0.80 on the clean scene; generation time <= 5 s on arm64 (8 GB Docker); added peak RSS <= 500 MB. Otherwise stop after PR 2, write the entry and record the item as not planned.

**Stage 2, end to end** (`replay_robustness.py`; both scenes; translation bound 25 m; `distinct_translation` 2 m).

- **Hard line**, both required: zero `inaccurate` results among the `yaw+fpfh` cases on either scene; no 0 to 2 m case that passes with `yaw` fails with `yaw+fpfh`. Missed: the wiring PR is not merged.
- **Benefit line**: on the asymmetric scene, at least 80 % of the 4 to 20 m cases pass. Missed (alone): stop; merging as experimental is not allowed either.
- Predictions: with `yaw`, none of the 4 to 20 m cases on the asymmetric scene passes; on the symmetric corridor `yaw+fpfh` brings no gain, and those cases end as AMBIGUOUS or OUT_OF_RANGE.

**Real data, later.** A separate rule, frozen in its own comment on [#3](https://github.com/atinfinity/glim_localization/issues/3), after the Tunnel runs of [#5](https://github.com/atinfinity/glim_localization/issues/5) are finished and read. Another Odyssey route, or stamps that [#5](https://github.com/atinfinity/glim_localization/issues/5) did not use; generator recall only, against the reference trajectory. It reads none of [#5](https://github.com/atinfinity/glim_localization/issues/5)'s run outputs, reruns none, and changes no default. This plan needs nothing from [#5](https://github.com/atinfinity/glim_localization/issues/5) or from the [#210](https://github.com/atinfinity/glim_localization/issues/210) threshold.

**Pull requests, in order** (1 and 3 may be open together; they share no file):

| # | PR | Depends on |
|---|---|---|
| 0 | `docs:` this entry, the header check, DESIGN 5.3 and IMPLEMENTATION_PLAN reworded | — |
| 1 | `test(synthetic):` asymmetric scene, scene-gate test, `replay_robustness.py --scene` | 0 |
| 2 | `feat(relocalization):` `FpfhCandidateGenerator` (not wired), unit tests, recall tool; then the stage 1 runs and go/no-go | 1 |
| 3 | `feat(relocalization):` `distinct_translation` in `decide_candidates`, tests with fabricated scores; the default 0 keeps every existing result | 0 |
| 4 | `feat(odometry):` config keys and validation, composite generator, budget covering generation, replay tests, DESIGN and config docs; then the stage 2 sweep | 2 (go) and 3 |

- **Open**: PRs 1 to 4 and the two run entries (stage 1, stage 2) on [#3](https://github.com/atinfinity/glim_localization/issues/3); the real-data rule after [#5](https://github.com/atinfinity/glim_localization/issues/5); item 4 of [#210](https://github.com/atinfinity/glim_localization/issues/210).
