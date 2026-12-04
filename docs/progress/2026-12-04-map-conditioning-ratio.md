# Map conditioning ratio per frame ([#205](https://github.com/atinfinity/glim_localization/issues/205))

- **Change**: a new CPU config key `record_map_conditioning` (default `false`). When it is on, every estimated frame records `lambda_min / lambda_max` of the translation block of the summed map Hessian, taken over the map factors of every tile and level. The value is in the core `LocalizationStatus::map_conditioning` (the ROS nodes do not publish it), and the offline replay writes it as the last `frames.csv` column, `map_conditioning`; the column exists only when the key is on. This is a record only. No threshold, no state change and no change to the optimisation follow from it. Docs: [replay](../replay.md) and [DESIGN](../DESIGN.md) section 5.4.
- **Decisions**:
  - **At the estimate, not at the IMU prediction.** The probe of [#170](https://github.com/atinfinity/glim_localization/issues/170) linearized at the IMU prediction, where the map factors of the frame are built. The production code computes the ratio in `evaluate_map_quality`, at the optimised `T_world_imu`. That is the same pose as the inlier ratio and the residual, so the three values of a row describe one pose. The probe and this code agree on the numbers that matter: the corridor band reads 0.0045 here and about 0.0045 in the probe.
  - **Fresh factors.** The ratio comes from a new `IntegratedVGICPFactor` per tile and level, linearized once. The smoother's factors keep the correspondences of their last linearization, and touching them could change the trajectory. The map weight scales every factor alike, so the ratio leaves it out.
  - **Translation block only** (`H.block<3,3>(3,3)`, Pose3 tangent order rotation then translation). Its eigenvalues do not depend on the frame the pose is expressed in.
  - **CPU only.** The key is a CPU parameter, so the GPU module and its config are untouched. `NaN` means not recorded: the key is off, the frame was not estimated, or there was no map factor.
  - **Cost.** Each frame linearizes every map factor once more, which is why the key is off by default.
- **Acceptance rule**: frozen in the issue body when the issue was created, and run as written. REF = `2ced3ef` (base origin/main), NEW = the PR head. Mac arm64 Docker (image `glim_localization:main-4f81643`), offline CPU replay, one thread. Each run was made once, and nothing was rerun after a result was read.

| Line | Room e2e | Control ([#168](https://github.com/atinfinity/glim_localization/issues/168)) | Corridor ([#168](https://github.com/atinfinity/glim_localization/issues/168)) |
|---|---|---|---|
| L1 key off, REF = NEW (traj; frames.csv minus `t_*_ms`) | PASS (121 frames) | PASS (1241 frames) | PASS (1241 frames) |
| L2 key on traj = key off traj | PASS | PASS | PASS |
| L3 median at GT x 50-75 m at least 3x below x < 40 m | - | PASS: 0.00528 vs 0.320 (60.6x) | PASS: 0.00453 vs 0.305 (67.2x) |

The L3 numbers come from 125 frames in the band and 289 frames at x < 40 m. Frames are matched to the ground truth by stamp, and the largest stamp difference was 1.4e-14 s. No estimated frame had `nan`.

- **Data**: room e2e is the synthetic dataset of `scripts/test_replay_e2e.sh` (12 s, the same init offset). Control is the `corr_feat` recording of #168. Corridor is the plain corridor recording of #168, copied from the GPU host with the owner's approval. It was converted with `scripts/bag_to_replay.py` exactly as `sim/scripts/localize.sh` step 1 does, and replayed with its own 12-tile map. Its config is the one-thread config, identical to the control's. Both ground truths have sha256 `7085e629...`, so the two runs share the trajectory and differ only in the world.
- **Descriptive (no line)**:
  - Cost per frame, median `t_odometry_ms` key off against key on: room 9.7 against 15.6 (+5.9), control 7.6 against 11.1 (+3.5), corridor 7.1 against 10.4 (+3.3).
  - Ratio, room: median 0.083, P5 to P95 0.062 to 0.113. Yard: not run (no yard dataset on this host).
  - Ratio along the corridor (median per 10 m of GT x): 0.50 at 0-10 m, falling through 0.17 (20 m) and 0.035 (40 m) to 0.0045-0.0048 from 50 m to the end. The control follows the same curve (0.0051-0.0057 from 50 m) until its features come into range: 0.034 at 190 m and 0.055 at 200 m. So the ratio sees the plain stretch, but it does not separate the two worlds over most of it.
  - The 72 runs of [#203](https://github.com/atinfinity/glim_localization/issues/203): not run here (predicted: not low).
- **Verification**: the unit tests `MapConditioningTest.*`: a plane and a corridor (two walls and a floor) below 0.01, a box above 0.8 in one tile and split over two tiles, a corridor closed at one end at about 0.45 with the same value (within 2 %) at a pose turned by 30 deg and shifted, and `NaN` with no tiles, no points or no overlap. The corridor and the two-tile box were added after review: they separate the translation block from the rotation block and catch a dropped tile. Also `ReplayToolTest.MapConditioningColumnOnlyWhenEnabled` (column only when the key is on, values in (0, 1], same trajectory). The ctest subset `MapConditioning|MapFactorTest|WeightedFactorTest|ConfigTest|ReplayToolTest` passed 43 of 43 (Docker, arm64). The test changes do not touch the code that the acceptance runs used.
- **Open**: the yard world and the #203 runs, both descriptive.
