# Second GPU error pass and `finest_residual`: no change ([#302](https://github.com/atinfinity/glim_localization/issues/302), item 2)

- **Rule**: the decision for `finest_residual` and the measurement rule for the GPU module were [posted before any run](https://github.com/atinfinity/glim_localization/issues/302#issuecomment-7506277475). The pass lines (G <= 0.95, faster in 4 of 5 pairs, p95 ratio <= 1.05) are those of [#270](https://github.com/atinfinity/glim_localization/issues/270) ([entry](2026-12-07-map-quality-residual.md)).
- **`finest_residual`** (`candidate_search.cpp`): decided from the code, no measurement, no change.
  - It is the loop that [#270](https://github.com/atinfinity/glim_localization/issues/270) replaced on the CPU, and `map_residual_sums` gives the same sums.
  - Its only caller is the init yaw search, which is off by default and runs once at start. The saving is at most about 3 % of that one-off search (estimate).
  - The value is reported only (`CandidateScore::residual`).
  - Calling `map_residual_sums` from it is allowed later as a refactor that removes the duplicate loop, with the existing tests.
- **GPU module**: the [#270](https://github.com/atinfinity/glim_localization/issues/270) change does not apply. At the pinned gtsam_points, `IntegratedVGICPFactorGPU` builds its inliers only inside the linearization, so the Jacobians cannot be skipped. The redundant call is the other one: `factor_set.error(values)` after `factor_set.linearize(values)` in `OdometryEstimationLocalizationGPU::evaluate_map_quality`. The candidate deleted that line and nothing else.
- **Result**: **identity FAIL on the room data, and the gain line missed on both data sets. No change; the line stays.**

## Session

- **Host**: i7-9800X (16 CPUs), RTX 2080 Ti (driver 595.99.02), native Docker. 2026-12-08, 13:56 to 14:02 JST.
- **Binaries**:
  - Base: main `8e8e1c2`, main when the runs started. The rule named `c8184c0` "or the main of the run day, if only non-code files changed". Read literally, that condition does not hold: between the two, `scripts/compare_methods.py`, `scripts/smoke_os1_128.sh`, `sim/scripts/bench_gpu.py`, `sim/scripts/bench_run.sh` and four test files changed, besides two docs. None of them is in the run: `glim_localization/`, `glim_localization_ros2/`, `third_party/`, `scripts/evaluate.py` and `scripts/bench_session.sh` are unchanged, so the replay binary and the evaluation are those of `c8184c0`.
  - Candidate: `8e8e1c2` with the one line deleted (a local commit, not pushed).
  - One CUDA image (`sha256:2952a351c3e8…`) with a separate build volume per tree. The rule said two images; the toolchain is the same either way, and only the build differs.
- **Data and config**:
  - The shipped `gpu/config.json` in both runs.
  - Synthetic: the replay of `test_replay_e2e.sh` (120 frames + 1), with its offset init pose and evaluation (`--settle 3 --max-trans 0.1 --max-rot-deg 1`). This is the input of the [#273 sweep](2026-12-08-thread-sweep-amd64.md).
  - Room: the `out/host272` recording (601 frames), with the first GT row as init pose and `--max-trans 0.05 --max-rot-deg 1.0`. The shipped `gpu/config.json` was copied into its config tree.
- **Runs**:
  - Per data set: base twice (control), then 5 pairs, base first. 24 runs, one container each.
  - Every run started with a 1-minute load of 0.85 to 0.99. The loads after the runs were 0.85 to 1.14; the rule records them and sets no limit after a run.
  - `bench_foreign` found no other container before or after any run.
  - Every replay and every evaluation exited 0. No run was void.
  - No candidate log has `computing error in sync mode`.

## Identity

The two control runs differ on both data sets: their trajectories are not byte-identical. So, as the rule says, `state` is compared, and `inlier_ratio` and the trajectory are reported, not judged.

| | Synthetic | Room |
|---|---|---|
| `state` equal in every pair | yes | yes |
| Other non-time columns, apart from `residual` and `inlier_ratio` | equal | equal |
| Control: `inlier_ratio` max abs / trajectory max | 0 / 0.0087 mm | 0.00322 / 0.97 mm |
| Pairs: `inlier_ratio` max abs / trajectory max | 0 / 0.0003 to 0.0087 mm | 0.0022 to 0.0060 / 0.82 to 1.30 mm |
| `residual` tolerance: max(1e-4, control) | 3.07e-4 | 5.93e-3 |
| `residual`, largest relative difference per pair | 6.7e-6, 2.9e-6, 7.0e-5, 3.07e-4, 4.2e-6: pass | 9.6e-3, 3.3e-3, 4.3e-3, 1.33e-2, 1.59e-2: **3 of 5 over** |

- On the room data, the identity check fails under the rule as posted.
- **Not judged:** the same spread is in base alone. Over the 21 pairs of the 7 base runs of the room data, the largest relative `residual` difference is 1.59e-2, and the median is 9.6e-3. The control pair, 5.93e-3, was one draw of that run-to-run spread. The pair 4 difference on the synthetic data equals the control one, 3.07e-4. The tolerance taken from one control pair was too tight for the room data. No line moves after the runs.

## Gain

`t_odometry_ms` of the `estimated` rows, first frame left out. G is the median of the candidate run medians over the median of the base run medians.

| | Synthetic | Room |
|---|---|---|
| Control medians [ms] | 3.029, 2.987 | 4.371, 4.361 |
| Base medians [ms] | 2.979 to 3.018 | 4.351 to 4.422 |
| Candidate medians [ms] | 2.899 to 2.922 | 4.260 to 4.307 |
| G (line <= 0.95) | 0.971, missed | 0.981, missed |
| Candidate faster (line >= 4 of 5) | 5 of 5 | 5 of 5 |
| p95 ratio (line <= 1.05) | 0.961 | 0.978 |

So the second error pass costs about 3 % of the GPU odometry time on the synthetic data and about 2 % on the room data. That is under the 5 % line.

## Predictions

- **Identity holds**: refuted on the room data, under the rule's tolerance. It holds on the synthetic data.
- **"The residual differs by under 1e-5 relative, or not at all"**: refuted. 2 of 5 synthetic pairs and all room pairs are above 1e-5, and so is the largest spread between two base runs (on the synthetic data the median one, 6.7e-6, is under).
- **G is 0.96 to 0.98**: synthetic 0.971 hit. Room 0.981 (0.9810) is just outside; graded a miss.
- **Faster in 5 of 5 pairs anyway**: confirmed on both data sets.

## Open

- Dense real data: the GPU module has no OS1-128 run yet. That is its own task, and the error pass may take another share there.
- arm64 and the Jetson.
- The numbers are [posted on #302](https://github.com/atinfinity/glim_localization/issues/302#issuecomment-7506640088), as the rule asks for a fail.
- Item 1 of [#302](https://github.com/atinfinity/glim_localization/issues/302) is not part of this entry.
