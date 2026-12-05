# `~/odometry_imu` in R1 and R2 ([#234](https://github.com/atinfinity/glim_localization/issues/234), stage 2 part 3)

- **Change**: `localization_ros.publish_odometry_imu` (default `false`) and `odometry_imu_max_propagation` (default 0.5 s, accepted in (0, 2] when the key is on) in R1 and R2. With the key on, the node and the R1 extension feed every raw IMU sample to `LocalizationPublisher::imu_rate()->on_imu`, and `~/odometry_imu` plus the `odom->base_link` TF come from the IMU-rate path (the LiDAR-rate odom->base is not sent then). `imu_scale.hpp` is the one acc-scale detection (norm in (7, 12): 1.0; in (0.8, 1.2): 9.80665; else 1.0), equal to GlimROS's. The R1 extension applies `acc_scale` and `ang_scale` itself, since it reads raw messages. Default config: no topic, existing tests unchanged.
- **Decisions**:
  - The node calls `suspend()` after the odometry thread is joined and before the bridge detaches; `imu_rate_` is released after the detach.
  - The R1 extension subscribes to `/imu` best effort, depth 10. A miss becomes an IMU gap for this output only; GLIM's own subscription is not affected.
  - The R1 test sends the IMU in [g] with both time offsets at 100 s, so the unit detection and the offset are both exercised.
  - Bounds of the launch tests are 3 x the worst of 3 runs; count and stamp rules were fixed before the first run and not loosened.
- **Verification** (Docker, arm64 on a Mac, sim time for R2; amd64 is checked by CI):
  - R2, 3 identical runs: 701 `~/odometry_imu` and 701 `odom->base_link` against 71 `~/odometry` in 5.00..12.00; worst 0.00401 m, 0.0861 deg. Bound 0.0121 m, 0.259 deg.
  - R1 live, 3 runs: 881 each against 89 `~/odometry` in 3.00..11.80; worst 0.00379 / 0.00398 / 0.00379 m, 0.0692 / 0.0673 / 0.0673 deg; `acc_scale=9.80665` detected. With the bound set and the 100 s offsets: 0.00379 m, 0.0673 deg.
  - Lint (cpplint, uncrustify, cppcheck, flake8, pep257, copyright, lint_cmake, xmllint) and the gtests `test_imu_scale`, `test_localization_publisher`, `test_imu_rate_odometry`, `test_estimate_bridge` and the launch tests `test_r2_node`, `test_r1_extension`, `test_r2_tf_consumer` pass.
  - Mutants (all reverted):

    | Mutant | Result |
    | --- | --- |
    | R1 acc scale not applied | killed (R1 live: 0.10023 m > 0.0121 m) |
    | R1 time offset not added | killed (R1 live: 0 messages) |
    | R2 not feeding | killed (R2: 0 messages) |
    | R2 acc scale not applied | **not killed** (the R2 bag is already in m/s^2, scale 1.0) |
    | `suspend()` not called in `stop()` | **not killed** at node level: the IMU subscription is reset first, so no sample arrives after stop |
    | key off still creates the topic (publisher) | killed (`test_localization_publisher`) |
    | key read as always on | killed (`test_localization_publisher`, `test_r2_node`) |

- **Open**: synthetic data only; no real-bag run. The two surviving mutants are covered by `test_imu_scale` (the bounds) and by the ordering in `stop()`, not by a behavioural test. On a slow runner the R1 best-effort depth-10 subscription may drop samples and fail the count rule; if so, report it rather than loosen the rule.
