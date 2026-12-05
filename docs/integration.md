# Integration with navigation stacks and EKFs

What has been checked about using `~/pose`, `~/odometry` and the TF of the R2 node in the modes named below (and the R1 extension, which shares the publisher) in a navigation or filtering stack, and what has not.

> [!WARNING]
> **Verified on synthetic data only, with three narrow checks.** The EKF is robot_localization 3.8.4 `ekf_node`. The navigation side is the tf2 lookup patterns of Nav2 Jazzy (c704655), run through the real `tf2_ros` classes in a test executable. The only Nav2 component run is a standalone `nav2_costmap_2d` (1.3.14) global costmap; **AMCL, a planner, a controller and a navigation run were not.** Nothing here says that a robot navigates with this package.

All tests are launch tests of the R2 node on the synthetic 12 s bag of the repository, run in CI on amd64 and arm64. The numbers below come from the progress entries linked in each section.

## Tested: robot_localization `ekf_node`

[Progress entry](progress/2026-12-05-ekf-robot-localization.md); test `glim_localization_ros2/test/test_r2_ekf.py`. The node runs in `tf_mode: none` with the covariance example of [ROS 2](ros2.md#pose-and-twist-covariance). Two filters run next to it, each on one input:

| | `ekf_pose` ([`ekf_pose.yaml`](../glim_localization_ros2/test/ekf_pose.yaml)) | `ekf_odometry` ([`ekf_odometry.yaml`](../glim_localization_ros2/test/ekf_odometry.yaml)) |
| --- | --- | --- |
| Input | `pose0`: `~/pose` | `odom0`: `~/odometry` (pose and twist) |
| Config vector | x, y, z, roll, pitch, yaw | the same six, plus vx, vy, vz and the three angular rates; accelerations off |
| `world_frame` | `map` | `map` |
| `publish_tf` | `false` | `false` |
| `two_d_mode` | `false` | `false` |
| Rate, timeout | 20 Hz, `sensor_timeout` 0.5 | 20 Hz, `sensor_timeout` 0.5 |
| Differential, queue | `pose0_differential: false`, queue 20 | `odom0_differential: false`, queue 20 |

Both set `map_frame: map`, `odom_frame: odom`, `base_link_frame: base_link`, `print_diagnostics: true` and `use_sim_time: true`.

Measured (Docker arm64, 12 s bag at rate 1.0, window 5.00 to 12.00 s, three identical runs):

| Quantity | `ekf_pose` | `ekf_odometry` |
| --- | --- | --- |
| Outputs in the window | 71 | 71 |
| Worst error against the ground truth | 0.0320 m, 0.095 deg | 0.0109 m, 0.064 deg |
| Output variance of yaw | 9.847e-5 | 9.839e-5 |
| Diagnostics statuses refusing an input (`was zero`, `will be ignored`) | 0 | 0 |

The filters accept the covariances of the example: with a zero covariance, `ekf_node` clamps the variance and reports it in `/diagnostics`, which the test checks. The estimate follows the ground truth with a margin, but this is a check that the interface works, not a statement about EKF accuracy or tuning.

> [!IMPORTANT]
> **A twist with an unknown frame is dropped.** robot_localization ignores the twist of `~/odometry`, with no `/diagnostics` status saying so (the log of `ekf_node` was not checked), when its `child_frame_id` differs from the filter's `base_link_frame` and no TF connects the two frames. The filter then fuses the pose only. In a mutant run of the test (not committed) with a wrong child frame, the output of `ekf_odometry` became number for number the same as that of `ekf_pose`; the test now checks the output twist variance (E6), which catches it. The `child_frame_id` of `~/odometry` is set by `localization_ros.base_frame_id`: keep it equal to the `base_link_frame` of the filter, or provide the TF.

> [!NOTE]
> `~/pose` and the pose and twist of `~/odometry` come from one estimator, so they are **not independent measurements**. Each tested filter reads one input (`ekf_odometry` fuses the pose and twist of one message); fusing both topics in one filter was **not tested**. It would count the same information twice, so its output covariance is expected to be optimistic (not measured).

## Tested: tf2 lookups of a navigation stack

[Progress entry](progress/2026-12-05-tf-consumer-probe.md); test `glim_localization_ros2/test/test_r2_tf_consumer.py` with the executable `test/tf_consumer_probe.cpp`. The node runs in `tf_mode: external_odom` with `map_odom_transform_tolerance` 0 and 1.0, and a probe broadcasts `odom->base` at every IMU stamp. The probe uses the real tf2 primitives, written fresh, with the patterns Nav2 Jazzy uses:

- `tf2_ros::Buffer::transform` of an identity pose in the base frame to `map` at time 0, as `getCurrentPose` does (0.3 s timeout, 20 Hz);
- `tf2_ros::MessageFilter<PointStamped>` with target frame `map`, `setTolerance(0.05)` and a 0.3 s timeout, one message per `/points` stamp, as a costmap sensor source does.

Measured (Docker amd64, F = 0.1 s frame period; CI on both architectures gave close numbers; for example the median wait at tolerance 0 was 0.1204 s on amd64 and 0.1135 s on arm64, see the entry):

| Quantity | Tolerance 0 | Tolerance 1.0 |
| --- | --- | --- |
| Failed time-0 lookups | 0 | 0 |
| Median lag of the time-0 result behind the newest `odom->base` | 0.0700 s | 0.0000 s |
| Message filter passed | 70/71 | 71/71 |
| Median wait of passed messages | 0.1205 s | 0.0496 s |
| `map->base` against `~/pose` | worst 2.4e-9 m | worst 2.4e-9 m |

With the tolerance, a lookup at time 0 returns the pose at the newest `odom->base`, and without it the result stays at the last correction. The reason and the cost are in [Post-dating map->odom](ros2.md#post-dating-map-odom).

> [!NOTE]
> With the IMU-rate output on (`publish_odometry_imu`), set `map_odom_transform_tolerance` above the latency of a frame plus one LiDAR period. The recommendation is in [ROS 2](ros2.md#imu-rate-odometry); it is not repeated here.

## Tested: a standalone Nav2 costmap

[Progress entry](progress/2026-12-05-costmap-smoke.md); test `glim_localization_ros2/test/test_r2_costmap.py` with `test/costmap.yaml`. The node runs in `tf_mode: external_odom` with `map_odom_transform_tolerance` 1.0 only, next to the real `nav2_costmap_2d` node from `ros-jazzy-nav2-costmap-2d` 1.3.14, on the synthetic bag at rate 1.0. The costmap:

| Parameter | Value |
| --- | --- |
| `global_frame` / `robot_base_frame` | `map` / `base_link` |
| `transform_tolerance` | 0.3 s (the Nav2 default, written out) |
| Window | rolling, 20 m x 20 m, 0.1 m |
| `update_frequency` / `publish_frequency` | 5 Hz / 2 Hz |
| Layers | one `ObstacleLayer` marking `/points` (PointCloud2), no clearing, no inflation |
| Clock | `use_sim_time: true` |

The pass criteria were posted on [#235](https://github.com/atinfinity/glim_localization/issues/235#issuecomment-7433077211) before the test was written. Results:

| Criterion | Limit | Local arm64 (3 runs) | CI amd64 | CI arm64 |
| --- | --- | --- | --- | --- |
| C1 lifecycle activation | 60 s | 6.20 s, 5.75 s, 6.20 s | 8.70 s | 6.20 s |
| C2 lethal cells in a published costmap | at least 1 | min 1025 to 1231 | min 1365 | min 1025 |
| C3 `Message Filter dropping` or `Could not get robot pose` after settle | none | none | none | none |

This shows that a real Nav2 consumer activates on, and marks scans through, the transforms of the node. It does not show where the cells are: a `map->odom` published inverted still passes (see the entry). On this data it also cannot tell tolerance 0 from 1.0, which the probe above measures.

> [!WARNING]
> `nav2_costmap_2d` 1.3.14 exits with SIGSEGV (-11) on SIGINT after any configure, also when it runs alone. The test accepts -11 for the costmap at shutdown only; this is the Nav2 package, not this node.

## Not tested

- Nav2 beyond one costmap: no AMCL, planner, controller, behavior tree or lifecycle manager was started, and no navigation run was made. The costmap ran with tolerance 1.0 only, and the position of its cells was not checked.
- Real data and real robots; the tests use the synthetic bag only.
- UKF, `navsat_transform`, IMU or wheel inputs to the EKF, `smooth_lagged_data`, `two_d_mode`, and EKF tuning or accuracy.
- The EKF publishing TF (`publish_tf` is `false` in both filters).
- `tf_mode: internal_odom`: the tf2 probe ran only `external_odom` and the EKF test only `none`; `publish_odometry_imu` under the probe is a follow-up.
- R1 (the extension): the publisher is shared, but the EKF and tf2 tests ran with R2 only.
- Other distributions than Jazzy, and other robot_localization versions.
