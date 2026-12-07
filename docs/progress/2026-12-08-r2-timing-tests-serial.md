# Two R2 timing tests run alone ([#311](https://github.com/atinfinity/glim_localization/issues/311))

- **Change**: `test_r2_odometry_imu` and `test_r2_tf_consumer` are registered with the ctest property `RUN_SERIAL`, as `test_r1_odometry_imu_live` has been since [#250](https://github.com/atinfinity/glim_localization/issues/250) ([entry](2026-12-05-odometry-imu-live-serial.md)). `scripts/test_colcon.sh` fails when the property is missing on any of the three. No bound or rule of either test changed.
- **Failures** (amd64, `checks (rest)`; neither change touched the node or these tests):

  | Run, attempt | Ref | `test_r2_odometry_imu` worst (bound 0.0121 m) | `test_r2_tf_consumer` T2, tolerance 1.0 (lag 0 in every sample) |
  |---|---|---|---|
  | [47856801006](https://github.com/atinfinity/glim_localization/actions/runs/47856801006), 1 | main, a scripts-only merge | 0.00967 m, pass | max 0.30 s in 14 of 140, **fail** |
  | [47857356845](https://github.com/atinfinity/glim_localization/actions/runs/47857356845), 1 | release PR (versions and CHANGELOG) | **0.01277 m, fail** | pass |
  | [47857356845](https://github.com/atinfinity/glim_localization/actions/runs/47857356845), 2 | the same commit | **0.01528 m, fail** | max 0.39 s, lag > 0 in 26 %, **fail**; T3 filter ratio 0.915 < 0.95, **fail** |

  In each failing attempt the failing test overlapped 8 or 9 other R2 and launch tests under `ctest -j`. The node of `test_r2_tf_consumer` logged an `input backlog` warning in both attempts where T2 failed; it logged none in the passing runs checked. The node of `test_r2_odometry_imu` logged none, failing or not. (`test_r2_input_report` logs one in every run by design, so it is not evidence.)
- **History** (attempt 1 of the 23 CI runs on 2026-12-07 before these failures that have a `rest` job, `ODOMETRY_IMU` worst translation):

  | Runner | Runs | Min | Median | Max | Above 8 mm |
  |---|---:|---:|---:|---:|---:|
  | arm64 | 23 | 3.79 mm | 4.01 mm | 4.23 mm | 0 |
  | amd64 | 23 | 4.01 mm | 4.36 mm | 11.55 mm | 2 |

  arm64 repeats the same value; amd64 spreads upward from it. T2 had a lag of 0 in all 46 of those jobs.
- **Cause**: both tests run on sim time, but the bag player sets `/clock` at the wall-clock rate. A frame that is processed late still makes the newest correction older at a given `/clock`.
  - The `~/odometry_imu` horizon grows, and so does the error. The R1 entry measured this relation under CPU load.
  - In `test_r2_tf_consumer` (`tf_mode` external_odom), the probe broadcasts `odom->base` at every `/imu` stamp, and the node post-dates `map->odom` by the tolerance (frame stamp + 1.0 s). The lag is above 0 only when the newest `map->odom` is older than the newest `odom->base`, that is when the node is more than 1 s of `/clock` behind its input; the observed 0.30 s and 0.39 s mean about 1.3 to 1.4 s. T3 (message filter) depends on the same `map->odom`.
  - That the amd64 spread comes from load, and not from the code, follows from the same commit passing and failing, and from arm64 not spreading. No load run was made for R2.
- **Decisions**:
  - Fix the schedule, not the criteria, for the reasons in the R1 entry. `RUN_SERIAL` rather than `RESOURCE_LOCK`, since every other test adds load.
  - Only these two tests. No other R2 test failed in these runs. The closest candidate is `test_r2_costmap`: its C3 (message filter drops at tolerance 1.0) depends on the same `map->odom`, but it ran next to `test_r2_tf_consumer` in both attempts where T2 failed and passed, with its only drop before the node settled. The other R2 tests check counts or states, or have bounds with a wide margin (0.1 to 0.15 m, 1 to 1.5 deg, 5 s). A new failure of another one is a new finding.
  - Cost: about 21 s and 40 s run alone in the `rest` part.
- **Verification**: the CI runs of this change, where `scripts/test_colcon.sh` checks the property, and the release PR after it.
- **Open**: `RUN_SERIAL` does not protect against load from outside ctest. If either test fails again in CI, that is a new finding for #311, and the bounds stay.
