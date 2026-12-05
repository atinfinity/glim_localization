# ImuRateOdometry class, stage 2 PR 1 ([#234](https://github.com/atinfinity/glim_localization/issues/234))

- **Change**: `ImuRateOdometry` in `glim_localization_ros2` (`imu_rate_odometry.hpp/.cpp`), built into the `localization_publisher` library and tested alone in `test_imu_rate_odometry`. It owns an `ImuPropagator`, its own mutex, a `~/odometry_imu` publisher and a TF broadcaster, and publishes under the mutex at each accepted IMU sample. It is not reachable from config and `LocalizationPublisher`, the bridge and both front ends are unchanged; the integration is the next PR.
  - Inputs are plain arguments: `on_imu(stamp, acc, gyro)`, `on_correction(stamp, T_map_imu, v_map_imu, bias, state, reanchor) -> A`, `suspend()`. Nothing is published at `on_correction`.
  - `odom->base = A * T_map_base`. `A` is the identity at the first correction and changes only when `reanchor` is set: `A = last_published_odom_base * inverse(T_map_base_ref)`, with the reference the new state propagated to the newest sample (the frame pose without one).
  - Gate: LOST gives TF only, the other three states both, `degraded_covariance_scale` on INITIALIZING and DEGRADED. `suspend()` is a flag (the buffer is kept). A sample more than 2 s older than the newest clears the propagator and is accepted.
  - `publish_odom_base` (false for `none` and `external_odom`) switches the TF off; `map->odom` is never sent.
- **Decisions**: the `~/odometry_imu` QoS is a reliable queue of 100 (IMU rate, so bursts do not overrun the default 10). Bias is passed as the 6-vector (acc, gyro) given to `gtsam::imuBias::ConstantBias(Vector6)`; the gyro part is also what the twist subtracts from the newest raw rate. Checking that GLIM's `imu_bias` has the same order is left to the integration PR (GLIM was not read here).
- **Verification**: Docker (amd64), colcon build of the ros2 package on the stage 1 core. `test_imu_rate_odometry` (design tests 1 to 8 and 11 and two more: a configured `max_propagation`, invalid parameters) passes, closed forms at 1e-9. ament cpplint (100 columns) and uncrustify pass on the three new files. 14 hand mutants were run, each reverted; all killed:
  - `A` not applied: ComposesToOdometryAlsoAfterExternalReset, ExternalResetStepIsOneSampleOfMotion
  - re-anchor on the frame pose instead of `latest()`: ExternalResetStepIsOneSampleOfMotion
  - LOST gate removed, degraded scale inverted: StateGateAndCovariance
  - suspend a no-op, suspension never ends: ExternalResetStepIsOneSampleOfMotion (the second also ComposesTo...)
  - bias zeroed, lever arm dropped, gyro bias not subtracted in the twist: YawRateTwistWithLeverArmAndBias
  - max propagation not passed: MaxPropagationIsConfigurable (the default equals the propagator's, so test 7 alone does not kill it)
  - IMU_GAP also re-anchors: ImuGapResetKeepsAnchor, CorrectionOffsetShowsAtNextSampleNotSmoothed
  - clock time instead of the sample stamp: RestPublishesPerSampleAtSampleStamps and two more
  - sample at the anchor stamp published: RestPublishesPerSampleAtSampleStamps
  - `odom->base` sent when off: NoOdomBaseWhenNotRequested (crash)
- **Open**: `scripts/test_colcon.sh` has a list of expected gtests; `test_imu_rate_odometry` must be added there in the integration PR (not touched here). Publisher integration, config keys, front ends, launch tests and docs: PRs 2 and 3 of [#234](https://github.com/atinfinity/glim_localization/issues/234).
