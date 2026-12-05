# Configurable pose and twist covariance ([#232](https://github.com/atinfinity/glim_localization/issues/232), stage 1)

- **Change**: three keys in `localization_ros` (R1 and R2): `pose_covariance_diagonal` and `twist_covariance_diagonal` (6 values each) and `degraded_covariance_scale` (>= 1). The pose diagonal goes to `~/pose` and to the pose of `~/odometry`, the twist diagonal to the twist of `~/odometry`; only indices 0, 7, 14, 21, 28, 35 are set. INITIALIZING and DEGRADED are multiplied by the scale, TRACKING is not, and LOST still publishes no pose. Defaults are all zero and scale 1, so the output is the same as before. One warning at start when `tf_mode` is `none` and the pose diagonal is all zero. ROS package only; nothing under `glim_localization/` changed. `docs/ros2.md`, the "State gate" sentence in `docs/DESIGN.md` and the limitation line in `docs/status.md` are updated.
- **Decisions**: the values are tuning values the operator chooses, not an estimate, and the package ships zeros: no number is measured. A wrong count of values is rejected when the config is read (`read_publisher_params`), a negative or non-finite value or a scale below 1 in the `LocalizationPublisher` constructor, so a direct user of the class gets the same check. Both diagonals use the same scale. The rotation part of the pose covariance is about the map axes (the ROS convention for a pose in a fixed frame), the twist is in the child frame.
- **Verification**: see the table below.
- **Open**: a covariance estimated from the smoother (consistency check on synthetic data) and degenerate directions are stage 2 and have no date. How an EKF treats an all-zero covariance was not checked against its sources.

## Verification
Docker (Ubuntu 24.04, ROS 2 Jazzy, amd64 on the development Mac), `scripts/build_core.sh` with the core tests skipped, `scripts/build_colcon.sh`, then `ctest -R "test_localization_publisher|test_estimate_bridge|test_message_constants|test_map_publisher|cpplint|uncrustify|copyright|cppcheck"` in the colcon build of `glim_localization_ros2`: 9 of 9 passed. New tests in `test_localization_publisher.cpp`: `CovarianceIsZeroByDefault` (36 zeros in the three matrices), `ConfiguredDiagonalsAreWrittenToPoseAndTwist` (indices 0, 7, 14, 21, 28, 35 only), `DegradedAndInitializingAreScaledTrackingIsNot` (LOST gives no pose), `InvalidCovarianceParamsAreRejected`, `CovarianceKeysAreReadFromTheConfig` (defaults, values, wrong size). The remaining tests of the package, the launch tests and the arm64 run were not run locally; CI covers them.

Mutants (applied by hand, each reverted):

| # | Mutant | Killed by |
| --- | --- | --- |
| 1 | diagonal at index `i * 6` instead of `i * 7` | `ConfiguredDiagonalsAreWrittenToPoseAndTwist`, `DegradedAndInitializingAreScaledTrackingIsNot` |
| 2 | scale applied in TRACKING too | the same two |
| 3 | scale check `< 0` instead of `< 1` | `InvalidCovarianceParamsAreRejected` |
| 4 | twist covariance not written | the same two as 1 |
| 5 | default pose diagonal 0.1 instead of 0 | `CovarianceKeysAreReadFromTheConfig` |
| 6 | twist built from the pose diagonal | the same two as 1 |
| 7 | size check `< 6` instead of `!= 6` | `CovarianceKeysAreReadFromTheConfig` |
