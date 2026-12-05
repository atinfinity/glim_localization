# Post-dating map->odom by a configurable tolerance ([#233](https://github.com/atinfinity/glim_localization/issues/233))

- **Change**: one key in `localization_ros` (R1 and R2), `map_odom_transform_tolerance` [s], default 0. It is added to the stamp of the `map->odom` transform only, in `LocalizationPublisher::publish_tf`, which is the only place a transform is broadcast. That covers `internal_odom` and `external_odom`; with `tf_mode` `none` the key does nothing. `odom->base_link`, `~/pose`, `~/odometry`, `~/status` and every other message keep the frame stamp. No mode publishes `map->base_link`. The default 0 returns the stamp unchanged, so the output is the same as before. ROS package only; the core is not touched.
- **Decisions**: the sum is made in integer nanoseconds (exact; the seconds field saturates at its maximum). The value must be finite and not negative; it is checked in `read_publisher_params` (R2 fails at configure) and in the `LocalizationPublisher` constructor, as the covariance keys are. No default is changed and no value is recommended: the docs say only that it must exceed the processing delay plus one LiDAR period and point to `processing_time` of `~/status`. The reasoning (Nav2 looks the pose up at time 0, a lookup at a stamp extrapolates) is in [the research comment on #233](https://github.com/atinfinity/glim_localization/issues/233#issuecomment-7429342274), not re-measured here.
- **Cost, stated in the docs**: each correction is attributed that much late, and after the localizer stops (LOST publishes no `map->odom`) `map->base` keeps following `odom` for up to that long. TF does not report the stop at first: a lookup at time 0 then stays at the last stamp plus the tolerance without an error until the consumer's TF cache time (10 s by default) has passed, and a lookup at a later stamp fails; `~/status` shows it at once.
- **Open**: no run with Nav2 or on real data; the effect on a consumer is from its sources only.

## Verification
Docker (Ubuntu 24.04, ROS 2 Jazzy, arm64 container on the development Mac), `scripts/build_core.sh` with the core tests skipped, `scripts/build_colcon.sh`, then `ctest -R "test_localization_publisher|test_estimate_bridge|test_message_constants|test_map_publisher|cpplint|uncrustify|copyright|cppcheck"` in the colcon build of `glim_localization_ros2`: 9 of 9 passed. New tests in `test_localization_publisher.cpp`: `MapOdomIsPostDatedInInternalOdomAndNothingElse` (map->odom at frame stamp + 0.75 s and not at the frame stamp, odom->base, `~/pose`, `~/odometry`, `~/status` at the frame stamp), `MapOdomIsPostDatedInExternalOdom` (the same with an odom->base from another publisher), `MapOdomHasTheFrameStampByDefault`, `InvalidMapOdomToleranceIsRejected` (negative, NaN, +-inf in the constructor; 0 and 1e-9 accepted), `MapOdomToleranceIsReadFromTheConfig` (default, value, negative rejected by the reader).

Mutants (applied by hand, each reverted):

| # | Mutant | Killed by |
| --- | --- | --- |
| 1 | tolerance also added to the odom->base stamp | `MapOdomIsPostDatedInInternalOdomAndNothingElse` |
| 2 | not added in `external_odom` | `MapOdomIsPostDatedInExternalOdom` |
| 3 | subtracted instead of added | both post-dating tests |
| 4 | constructor check `< -1e9` instead of `< 0` | `InvalidMapOdomToleranceIsRejected` |
| 5 | default 0.5 instead of 0 | `MapOdomHasTheFrameStampByDefault` and nine older tests that look map->odom up at the frame stamp |
| 6 | tolerance added to the `~/pose` stamp | both post-dating tests |
| 7 | reader check `< -1e9` instead of `< 0` | `MapOdomToleranceIsReadFromTheConfig` |
| 8 | reader does not read the key | `MapOdomToleranceIsReadFromTheConfig` |
| 9 | tolerance added to the `~/status` stamp | both post-dating tests |

A first mutant run loaded the installed library instead of the rebuilt one and reported nothing killed; it was repeated with the build directory first in `LD_LIBRARY_PATH`, which gave the table above.
