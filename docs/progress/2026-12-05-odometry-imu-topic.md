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
  - Step at a correction (R2, 3 runs on arm64 Docker, `ODOMETRY_IMU_STEP` in the test log, not asserted): the sample-to-sample translation of `~/odometry_imu` has a median of 21.67 mm (100 Hz at about 2.2 m/s) and a largest of 25.85 to 26.01 mm. The largest step against the median of its 5 neighbours on each side is 24.94 mm against 22.30 mm (x1.12), 20 ms after the newest `~/odometry` stamp, with a rotation step of 0.26 deg (identical in the three runs; the medians differ by 0.02 mm). So a correction shows as about 2.6 mm (and 0.26 deg) on top of one sample of motion, in one sample, not smoothed.
  - Cost of `on_imu` with publishing (the topic and `odom->base_link`), `PerSampleCostIsPrinted` in `test_imu_rate_odometry`, 4000 calls per run, arm64 Docker (Apple silicon host), printed and not asserted: 3 runs, median 2.7, 3.0, 2.5 us; mean 3.3, 7.2, 2.6 us; p95 3.7, 13.2, 2.8 us; p99 11.7, 97.5, 7.0 us; max 169, 468, 51 us. The tail varies between runs (not examined); the cost is far below the 10 ms sample interval at 100 Hz, and the largest single call was 0.5 ms.
  - Mutants (all reverted):

    | Mutant | Result |
    | --- | --- |
    | R1 acc scale not applied | killed (R1 live: 0.10023 m > 0.0121 m) |
    | R1 time offset not added | killed (R1 live: 0 messages) |
    | R2 not feeding | killed (R2: 0 messages) |
    | R2 acc scale removed (`linear_acc = acc`, now one value for `insert_imu` and `on_imu`) | **not killed, equivalent here**: the R2 bag is in m/s^2, so the detected scale is 1.0 and the value does not change. The old mutant that dropped the scale only from `on_imu` can no longer be written. A [g] bag is not used in R2; the unit detection is tested by `test_imu_scale` and, end to end, by the R1 [g] test |
    | `suspend()` not called in `stop()` | **not killed, equivalent**: the IMU subscription is reset first, so no sample can arrive after the stop. The call stays as a defensive measure ([DESIGN](../DESIGN.md)) |
    | key off still creates the topic (publisher) | killed (`test_localization_publisher`) |
    | key read as always on | killed (`test_localization_publisher`, `test_r2_node`) |

- **Open**: synthetic data only; no real-bag run. The R1 live test uses a best-effort depth-10 subscription for the extension: at 100 Hz depth 10 loses samples only after an executor stall of about 0.15 s, and one missed sample (0.02 s) is below the 0.05 s gap limit, so a flake of the count rule is unlikely (the margin is about 10x against the rule of 3x). The more likely failure under load (`ctest -j`) is the `odometry_imu_max_propagation` expiry (0.5 s) when the odometry latency grows; if the count rule fails, report it rather than loosen it.
