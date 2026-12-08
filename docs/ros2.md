# ROS 2

Two integrations share the localization core: R1, a GLIM extension module loaded by glim_ros2's nodes (for evaluation), and R2, a dedicated lifecycle node (for deployment). Design details are in [DESIGN 6](DESIGN.md#6-ros-2-support). [Core and ROS 2 boundary](DESIGN.md#core-and-ros-2-boundary) lists what the ROS-independent core does and what the ROS 2 packages add. What was checked with Nav2's tf2 lookups and robot_localization is in [Integration](integration.md).

The commands run inside the container after the build (see [Build and test](build.md#build-and-test)). Source the colcon install first: `source /ws/build/colcon/install/setup.bash`. Run one localization (R1 or R2) per process: a second one in the same process (for example a second `LocalizationNode` loaded into a component container) is refused with `one localization per process: already held by <owner>`. An R2 component can be unloaded and loaded again; R1 holds the claim until its process exits ([DESIGN](DESIGN.md#r2-node-differences-from-the-plan)).

## Launch files

```bash
# R2 (deployment): the lifecycle node, configured and activated on start (autostart)
ros2 launch glim_localization_ros2 localization.launch.py map_path:=/ws/out/map
ros2 launch glim_localization_ros2 localization.launch.py map_path:=/ws/out/map use_composition:=true   # as a component
ros2 launch glim_localization_ros2 localization.launch.py map_path:=/ws/out/map use_composition:=true container_executable:=component_container_mt   # multithreaded executor
# R1 (evaluation): glim_rosnode, or glim_rosbag with bag:=
ros2 launch glim_localization_ros2 localization_r1.launch.py map_path:=/ws/out/map bag:=/ws/out/my_bag
```

| Argument | R2 `localization.launch.py` | R1 `localization_r1.launch.py` |
| --- | --- | --- |
| `params_file` | `config/localization.param.yaml` (every node parameter, with comments); `config/localization_live.param.yaml` for a live sensor ([Bounded latency](#bounded-latency)) | `config/localization_r1.param.yaml` (the GLIM node's parameters, with comments) |
| `config_path` | empty: the value in `params_file` (`config/r2`; relative: from the package share) | `share/glim_localization_ros2/config/r1` (relative: from the current directory) |
| `map_path` | empty: the value in `params_file`, then the JSON config | empty: the JSON config; otherwise a temporary copy of the config with this map in the odometry config that `config.json` names (removed when the launch ends normally) |
| `use_sim_time` | `false` | `false` |
| `rviz` | `false` | `false` (the RViz topics are remapped to `/glim_ros/...`) |
| others | `autostart` (`true`), `use_composition` (`false`), `container_name`, `container_executable` (`component_container`) | `bag` (empty: `glim_rosnode`) |

With `container_executable:=component_container_mt` the container runs a MultiThreadedExecutor. The node creates no callback group of its own, so its subscriptions, timers and services stay in the node's default mutually exclusive group and run one at a time, as in the single-threaded container; only GLIM's odometry thread runs next to them, as it does there. Other components in the same container can run in parallel with the node. `test_launch_r2_component_mt` covers this on the synthetic bag ([entry](progress/2026-12-02-ros2-mt-container.md)).

R1 passes the `params_file` entries (under `/**`, then `glim_ros`) to GLIM's node as typed `-p name:=value`, because `glim_rosbag` would read a `--params-file` path as a bag: strings stay strings, integers of the double parameters become doubles, nested mappings are rejected. In the R2 `params_file`, write doubles with a decimal point (`1.0`, not `1`).

`rviz:=true` starts `rviz2` with `rviz/localization.rviz` (map frame, `~/map`, `~/local_map`, `~/aligned_points`, `~/pose`, `~/odometry`, TF, and the 2D Pose Estimate tool on `/initialpose`). `rviz2` is not a dependency of this package: when it is not installed, the launch file prints a warning and starts without it.

[sim_eval.md](sim_eval.md#rviz2-capture) shows the R2 node in RViz2 on the Gazebo bag, and `scripts/sim_viz.sh` records it.

For the GPU module (CUDA image), use the `config/r1_gpu` and `config/r2_gpu` configs; see [CUDA variant](build.md#cuda-variant).

## R1: GLIM extension (evaluation)

`libglim_localization_extension.so` is loaded by glim_ros2's `glim_rosnode` / `glim_rosbag`, using the config in `share/glim_localization_ros2/config/r1`. Copy it and set `odometry_estimation.map_path` in `config_odometry_localization_cpu.json` (and `T_lidar_imu` in `config_sensors.json`):

```bash
cp -r "$(ros2 pkg prefix glim_localization_ros2)/share/glim_localization_ros2/config/r1" /ws/out/r1_config
# edit /ws/out/r1_config/config_odometry_localization_cpu.json: "map_path": "/ws/out/map"
ros2 run glim_ros glim_rosnode --ros-args -p config_path:=/ws/out/r1_config
ros2 run glim_ros glim_rosbag <bag_dir> --ros-args -p config_path:=/ws/out/r1_config   # offline
```

Topics are on the GLIM node (`/glim_ros/pose`, ...). The initial pose comes from `/initialpose` (base pose in the map frame), or from `init_T_world_imu` (IMU pose in the map frame, `[x, y, z, qx, qy, qz, qw]`) added under `odometry_estimation` in `config_odometry_localization_cpu.json`; the shipped config does not set it. R1 has no services. R1 clamps an `/initialpose` stamped more than `localization_ros.max_init_pose_lead` (default 60 s, in `config_ros.json`) ahead of the newest IMU sample the extension has received (for example a wall-clock stamp from RViz while a bag is played without `--clock`): it is applied at the next frame, with a warning. The extension subscribes to `glim_ros.imu_topic` for this (a second subscription besides GLIM's own, best effort, depth 10). The lead is in data time, so at playback rate r the wall-time margin is the lead divided by r under `glim_rosnode`. A stamp that is wrong by less than the lead is not caught, and one IMU sample with a wrong stamp just before a pose can clamp a correct pose. See [DESIGN](DESIGN.md) for why R2 (10 s, rejects) differs.

> [!WARNING]
> Do not add GLIM's `librviz_viewer.so` or `libstandard_viewer.so` to `extension_modules`: they publish a conflicting TF.

## R2: lifecycle node (deployment)

`glim_localization_node` (node name `glim_localization`, also a component `glim_localization_ros2::LocalizationNode`):

```bash
ros2 run glim_localization_ros2 glim_localization_node --ros-args -p map_path:=/ws/out/map   # or the launch file
ros2 lifecycle set /glim_localization configure   # reads the config, loads the map, creates the services
ros2 lifecycle set /glim_localization activate    # starts the odometry and the subscriptions
ros2 service call /glim_localization/initialize glim_localization_msgs/srv/Initialize \
  "{pose: {header: {frame_id: map}, pose: {pose: {position: {x: 0.0, y: 0.0, z: 0.0}, orientation: {w: 1.0}}}}}"
```

ROS parameters:

| Parameter | Default | Meaning |
| --- | --- | --- |
| `config_path` | `config/r2` | GLIM-style config directory; a relative path is taken from the package share |
| `map_path` | (empty) | GLIM dump or compiled map; overrides `odometry_estimation.map_path` |
| `max_init_pose_delay` | 0.2 | Largest accepted delay [s] of a stamped initial pose behind the last input frame. Both are frame time (cloud header + `glim_ros.points_time_offset`) |
| `max_init_pose_lead` | 10.0 | A stamped initial pose more than this [s] ahead of the newest point cloud is rejected: the clocks differ, or no point cloud was accepted for that long (also after a LiDAR outage). Stamp 0 applies at the next frame and is always accepted. After a backward step of the sensor clock the node rejects the rewound data until it is deactivated and activated again |
| `max_queued_frames` | 0 (no bound) | Frames waiting for the odometry (its input queue plus the frame in progress) at which a new frame is dropped; IMU samples are never dropped. With 0 the node warns at 10 queued frames. When saturated, the latency is about the bound times the processing time of a frame; frames waiting for IMU data count too. `config/localization_live.param.yaml` sets 5 for live use ([Bounded latency](#bounded-latency)); slow CI runners and faster-than-real-time playback would drop frames at a low bound |
| `autostart` | false (`true` in the launch file) | Configure and activate once the node spins; a failed step is logged and leaves the node in the state it reached |

Everything else comes from the JSON files: input topics, QoS and time offsets from `glim_ros` in `config_ros.json` (default `/points` and `/imu`), the publisher settings from `localization_ros`, and the odometry settings from `config/r1/config_odometry_localization_cpu.json`. `config/r2/config.json` refers to the `r1` files, so copy the whole `config` directory to customize it.

`points_qos` is best effort with depth 5 by default. With it the node lost some of the about 1 MB clouds in the simulated benchmark. The `glim_localization: input` entry of `/diagnostics` (R2, [below](#topics-services-and-tf-r1-and-r2)) counts the missing scans by their stamps, between the first and the last cloud received. In that benchmark (R2 only, one host, one container, `ros2 bag play`, 3 runs per setting; [entry](progress/2026-12-01-points-qos-experiment.md)) two changes received every cloud, where the default setting lost 20, 47 and 34 of 601:
- **`"points_qos": { "profile": "sensor_data", "reliability": "reliable" }`, with a reliable publisher.** With a best effort publisher it receives nothing (the QoS do not match). The p95 latency was 364 to 374 ms, and 195 to 330 ms with the default; it covers only the received scans, so p95 is not comparable across loss levels. In the benchmark of [#159](https://github.com/atinfinity/glim_localization/issues/159) (CPU odometry, a map built by GLIM, 3 runs; [results](benchmark.md#scan-loss-arms)) reliable with depth 5 received every cloud, where the default lost 35 to 54 of 601, with the median latency within 2 ms (63.7 against 62.0 ms) and 7 % more CPU per scan: it is the setting recommended for a CPU-only machine with a reliable publisher. The default stays best effort.
- **A Fast DDS profile with a larger shared memory segment** (`segment_size` 16777216 and `useBuiltinTransports` false; the XML is in the [entry](progress/2026-12-01-points-qos-experiment.md)), an option with conditions. The profile is ignored under `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, so it needs another range; its control without a profile lost 2, 15 and 13. Fast DDS 2.14.7 (the tested image) reads it from `FASTRTPS_DEFAULT_PROFILES_FILE`. Each participant needs its segment in `/dev/shm`: three took about 50 of Docker's 64 MiB, and with a fourth participant the player went without a segment. A larger `--shm-size` was not tested. Whether the cause is one cloud larger than the segment or too few clouds in flight is not separated, and the profile also replaces the built-in transports.

Until the first cloud arrives, the R2 node looks at the publishers on the points topic once a second and warns once per activation (R1 subscribes in GLIM and has no such check):
- **QoS mismatch**: the subscription is reliable and a publisher is best effort, so that publisher delivers nothing. Set `glim_ros.points_qos.reliability` to `best_effort` or make the publisher reliable.
- **No cloud**: a publisher has been on the topic for 5 s and no cloud came, for example because it does not send or another QoS policy does not match. Not raised after a QoS mismatch warning.

Both name the topic, the reliability and durability of the subscription (with its depth) and of each publisher, and the key `glim_ros.points_qos` in `config_ros.json`.

After the first cloud, the R2 node warns when it loses clouds ([#184](https://github.com/atinfinity/glim_localization/issues/184)): when the scans missing by stamp (the count of `glim_localization: input`) are more than 2 % of the received and missing ones over the last 30 s, and at least 5. The warning names the topic, the missing and received counts, the subscription QoS, and the two remedies above (reliable with a reliable publisher; the Fast DDS profile with its conditions). It repeats at most every 60 s while the loss goes on, and a new activation starts afresh. In arm A of the benchmark above ([#129](https://github.com/atinfinity/glim_localization/issues/129)) the default lost 3.3 to 7.8 %, about 10 to 23 scans in 30 s at 10 Hz if spread evenly, and the two remedies lost none; 2 % is under the lowest loss of that arm by a factor of 1.6. A full window spans about 31 s, about 310 scans at 10 Hz, so 7 missing are needed for a full window; fewer are enough early in a run (at least 5). Lighter default losses of about 2 % or less, such as the 0.5 to 1.7 % of other sessions in the [benchmark](benchmark.md), stay silent by design: the warning is for a large loss, and `/diagnostics` has every count. Losses between 2 and 3.3 % (for example 14 and 18 of 601 in the `sdf` S cell there) sit near the threshold and may or may not warn. The minimum of 5 keeps one or a few dropped scans silent, also in the first seconds of a run where their share would be large.

The count is by stamp, so it cannot tell the transport from the source, and these also warn: a publisher that pauses or a driver that restarts (a gap counts as round(gap / period) - 1 missing scans), a sensor clock that jumps forward, and a source whose rate varies. Check the publisher before changing the QoS. R1 has no such warning (it subscribes in GLIM).

Lifecycle: configure fails and leaves the node unconfigured on a missing config or an unreadable map. Input before activate is ignored. Deactivate stops processing; the next activate starts a new run. The services exist only while the node is configured and answer `success=false` while inactive.

## Topics, services and TF (R1 and R2)

| Name | Type | Notes |
| --- | --- | --- |
| points, imu (in) | `sensor_msgs/PointCloud2`, `sensor_msgs/Imu` | Topic names from `config_ros.json` |
| `/initialpose` (in) | `geometry_msgs/PoseWithCovarianceStamped` | Base pose in the map frame. Applied as given, or refined by the [yaw search](#initial-pose-yaw-search) when it is enabled. The stamp is frame time (cloud header + `glim_ros.points_time_offset`), the time base of `~/pose`, TF and RViz `now()`; it is not shifted, so a client with a raw cloud header stamp adds the offset itself |
| `~/pose` | `geometry_msgs/PoseWithCovarianceStamped` | Base pose in the map frame, LiDAR rate. Covariance: zero (not estimated) unless [configured](#pose-and-twist-covariance) |
| `~/odometry` | `nav_msgs/Odometry` | Pose and twist of the base. Covariances as for `~/pose` (twist: `twist_covariance_diagonal`) |
| `~/odometry_imu` | `nav_msgs/Odometry` | Only with `publish_odometry_imu` (off by default; [IMU-rate odometry](#imu-rate-odometry)): the pose and twist of the base at IMU rate, predicted from the newest estimate. Same frames, covariances and twist definition as `~/odometry` |
| `~/map` | `sensor_msgs/PointCloud2` | The loaded map in the map frame, published once, latched (reliable, transient local). One centroid per `map_cloud_voxel` voxel: 3.0 m in the shipped config, a coarse overview next to `~/local_map` ([#310](https://github.com/atinfinity/glim_localization/issues/310); 0.5 m without the key); `publish_map: false` turns it off. Built once (R1: at node start, R2: at configure) at 12 bytes per point; with `map_cloud_voxel: 0` a map above 10 million points gets a warning, and a cloud above 1 GiB is not published |
| `~/local_map` | `sensor_msgs/PointCloud2` | With `publish_local_map: true`, on in the shipped config since [#310](https://github.com/atinfinity/glim_localization/issues/310) (off without the key): the tiles within `local_map_radius` (50 m) of the pose, in the map frame, one centroid per `local_map_voxel` (0.2 m) voxel, at most `local_map_max_tiles` (32) tiles, whole tiles with no per-point crop. QoS reliable, volatile, depth 1. Built and published only while the topic has a subscriber, on a worker thread (the odometry only hands over the pose); again when the pose has moved `local_map_update_distance` (5 m) since the last query, at most once per `local_map_min_period` (1 s), when the set of tiles changes, after a reset or relocalization, and once when a subscriber joins. Not published before the first frame. R2: running only while the node is active. The shipped config makes this the detail and `~/map` a 3 m overview, by the [measured rule](progress/2026-12-08-local-map-retry-rule.md) ([result](progress/2026-12-08-local-map-retry-result.md)); see [the map clouds](#map-clouds) for its limits and the dense `~/map` before it |
| `~/aligned_points` | `sensor_msgs/PointCloud2` | The current scan (deskewed) in the map frame, stamped with the frame, for each published `~/pose`; nothing in LOST. Sensor data QoS. Built only while the topic has a subscriber. `aligned_points_voxel` (0: every point) keeps one centroid per voxel; `publish_aligned_points: false` turns it off |
| `~/status` | `glim_localization_msgs/LocalizationStatus` | State, inlier ratio, tiles, map factors, residual, processing time, reset count and reason, result of the initial pose search, and `pose_age`: the node clock (sim time under `use_sim_time`) when the paired frame was handed to the publisher, whatever is sent in that state (in LOST at most `odom->base_link`), minus the node clock when the node received the frame's point cloud, so it includes the wait in the input queue as well as `processing_time`; NaN in a status without a paired frame, without a receipt of the frame, while a sim clock reads 0, and when the clock stepped back; always NaN in R1, which has no receipt record. It does not depend on the header stamps, so a bag whose stamps differ from its log times, or a driver clock that is not synchronized, gives the same age ([entry](progress/2026-12-07-pose-age-receipt.md)). The cost: the transport and driver latency before the receipt is not included (it is what `header.stamp` would add on a synchronized live system), and under `use_sim_time` the age is in clock seconds, not wall seconds (a bag played at 4x with `--clock` shows four times the wall time). While frames are dropped because the IMU data has a gap in their scan before the first pose, one message per dropped frame with `first_pose_wait_drops` above 0; its stamp is that of the dropped frame, not of a pose. `input_backlog_drops` is the number of frames the input queue dropped since activate (`max_queued_frames`; 0 without a bound and in R1). A dropped frame has no status of its own, so the count shows in the next one: it tells at run time how thin the poses are, which is the price of the bound ([Bounded latency](#bounded-latency)). `frames_without_gyro` is the number of frames not published since the node was activated (R1: since the extension was attached) because the IMU data had no gyro sample near their stamp: an IMU gap, or a frame handled more than 30 s behind the newest IMU sample. Such a frame gets no pose and no status of its own, so the count shows in the next status of any kind; 0 means every frame that reached the publisher had its gyro ([entry](progress/2026-12-07-status-frames-without-gyro.md)) |
| `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | OK, WARN for DEGRADED, ERROR for LOST (the message says why the yaw search rejected the given pose). The values include `pose_age` and `pose_age_max`, the largest pose age since the previous message (NaN if none), so a spike between two throttled messages stays visible; neither changes the level unless `localization_ros.pose_age_warn` is set (seconds, default 0 = no level): then the level is at least WARN while `pose_age_max` is above it, and never lower than the state's level (WARN does not hide ERROR). `pose_age_warn` has no effect in R1, whose age is always NaN. The message then names the age. The age at that time is the largest since the previous message, so a spike gives one WARN message at once and the next frame returns to OK; `input_backlog_drops` and `frames_without_gyro` are also values (neither has a level). No value for `pose_age_warn` is recommended: take it from the latency you can accept, read from `pose_age_max` on your hardware. R2 publishes a second entry, `glim_localization: relocalize`, with `requested` and `ignored`. It is periodic (every `diagnostics_period`, and at once when it changes): OK from activate, WARN for 30 s after the odometry dropped a request at the next frame (the reason is in the log), then OK again with the counts kept. It says nothing about localization (it is OK before any sensor data arrives), so a monitor must also require the first entry (`expected` of an aggregator group). With `diagnostics_period` at or above the aggregator's timeout (5 s by default) the entries go stale. A third entry of R2, `glim_localization: input`, is always OK and counts the received point clouds (`received`, `first_stamp`) and the scans missing between them by their header stamps (`stamp_gaps`, `missing_by_stamp`, `period`; fixed-rate LiDAR only; it cannot tell the transport from the driver and sees nothing before the first or after the last cloud). The R2 node also warns in the log when `missing_by_stamp` grows fast ([above](#r2-lifecycle-node-deployment)). An aggregator with a fixed list of entries needs these names |
| `~/initialize` (R2) | `glim_localization_msgs/srv/Initialize` | Sets the pose. `success` means accepted, applied at the first frame at or after its stamp (0: the next frame; the stamp is frame time, as for `/initialpose`); the yaw search result comes later on `~/status`. `global_search=true` returns `success=false`: whole-map relocalization without a given pose is not planned ([#3](https://github.com/atinfinity/glim_localization/issues/3), [DESIGN 5.3](DESIGN.md#53-initialization-and-relocalization)) |
| `~/relocalize` (R2) | `std_srvs/srv/Trigger` | Restarts from the newest estimate; refused unless TRACKING or DEGRADED with an estimate no older than `max_init_pose_delay` and no reset pending. It answers when the request is queued; if the odometry drops it at the next frame (for example LOST, or a frame more than `max_init_pose_delay` after the estimate), `reset_count` does not change and the `/diagnostics` entry `glim_localization: relocalize` turns WARN for 30 s. A second request while one is pending is refused; a later `~/initialize` or `/initialpose` replaces an accepted request and is not counted as ignored |

States: `INITIALIZING` (started or reset) -> `TRACKING` -> `DEGRADED` (low inlier ratio, map weight lowered) -> `LOST` (left only by an external initialization). In LOST, no pose, odometry or `map->odom` is published; `odom->base_link` continues in `internal_odom`. Wheel odometry does not change these states. To tolerate poor matching for longer, raise `lost_frames` (default 50): the number of consecutive frames below `degraded_inlier_ratio` before LOST. One good frame resets the count, and until it is reached the state stays DEGRADED. The states look only at the map inlier ratio, so drift along a degenerate corridor in TRACKING is not detected; `wheel_odom_enabled` is what bounds it ([DESIGN 5.4](DESIGN.md#54-quality-monitoring)).

> [!WARNING]
> `state` TRACKING on `~/status` means that the scan overlaps the map, not that the pose is right. In the synthetic robustness suite with the default config (one run each), 72 of 208 runs had at least 10 TRACKING frames more than 2 m off, all from a wrong initial pose ([DESIGN 5.4](DESIGN.md#54-quality-monitoring), [#203](https://github.com/atinfinity/glim_localization/issues/203), [decision](progress/2026-12-04-close-tiling-wrong-pose.md)). If the pose must be right, check it independently, for example against GNSS or a second localization source.

`tf_mode` in `localization_ros`: `internal_odom` (default; publishes `map->odom` and `odom->base_link`), `external_odom` (publishes only `map->odom`, using `odom->base_link` from another source), `none` (no TF). Also set `base_frame_id` and `T_base_imu` there. Details are in [DESIGN 6](DESIGN.md#6-ros-2-support).

### Map clouds

Since [#310](https://github.com/atinfinity/glim_localization/issues/310) the shipped `config_ros.json` (R1 and R2) has `map_cloud_voxel: 3.0` and `publish_local_map: true`: `~/map` is a coarse overview of the whole map, and `~/local_map` (0.2 m, 50 m around the pose) is the detail. The rule and its result are in [the retry entry](progress/2026-12-08-local-map-retry-result.md): on a 10 million point map a viewer held 0.06 of the points of the dense `~/map`, the node's peak memory was 642 376 kB (about 0.66 GB) lower, and the per-frame odometry time on the Gazebo yard stayed within the allowed margin (+0.15 ms at the median, with `~/local_map` rebuilt every 0.5 m and at most every 0.1 s, harsher than the shipped 5 m and 1 s). The node defaults without the keys are unchanged (0.5 m, no `~/local_map`).

Limits:
- The overview is sparse: one point per occupied 3 m cell, about two per cell on a floor that straddles a voxel boundary (232 points for the 5 tiles of the test fixture, 720 for the Gazebo yard map). The detail is on `~/local_map` only around the pose, and only once the node has a pose: before the first frame RViz shows the overview alone.
- `~/local_map` is a reliable message (at most 1.81 MB in the measurement; it depends on the map density), again every 5 m of motion and at most once a second, while it has a subscriber; on a slow link it competes with the other topics. A catch-all subscriber, such as `ros2 bag record -a`, counts: it makes the node build and send the topic. A build took 51.9 ms at the p95 on the measured amd64 host (on a worker thread, not the odometry).
- The overview grows with the map area: at 12 bytes per point it reaches 5 MB (the pass line of the #310 rule, not a ROS limit) at about 417 000 points; the measured map gave 232 268.
- Measured on one amd64 CPU host with the R2 node and the harness. Not measured: R1, the GPU odometry, Jetson, the time RViz takes to draw the clouds.

To get the dense `~/map` back, set `map_cloud_voxel: 0.5` and `publish_local_map: false` in `localization_ros` (or remove both keys). A tool that reads `~/map` as the full map at 0.5 m needs that change.

## Pose and twist covariance

By default the covariance of `~/pose` and `~/odometry` is all zero, which means "not estimated". A consumer that fuses the pose (for example an EKF) cannot weight such a message, so `localization_ros` can set it:

| Key | Default | Meaning |
| --- | --- | --- |
| `pose_covariance_diagonal` | `[0, 0, 0, 0, 0, 0]` | x, y, z [m^2], then roll, pitch, yaw [rad^2] about the axes of the map frame. Written to `~/pose` and to the pose of `~/odometry` |
| `twist_covariance_diagonal` | `[0, 0, 0, 0, 0, 0]` | vx, vy, vz [m^2/s^2], then wx, wy, wz [rad^2/s^2] in the base frame. Written to the twist of `~/odometry` |
| `degraded_covariance_scale` | `1.0` | Factor (>= 1) on both diagonals while the state is INITIALIZING or DEGRADED. TRACKING is not scaled |

Only the diagonal is set (indices 0, 7, 14, 21, 28, 35 of the row-major 6x6 matrix); the rest stays zero. Exactly 6 values each, finite and not negative, and a scale of at least 1, otherwise the start fails with an error (R2: at configure). In LOST no pose is published, so no covariance either. With `tf_mode` `none` and an all-zero `pose_covariance_diagonal` the start logs one warning. Example (standard deviations of 10 cm in x and y, 20 cm in z and about 0.6 deg in roll, pitch and yaw; the variances four times larger, so the standard deviations twice, while INITIALIZING or DEGRADED):

```json
"localization_ros": {
  "pose_covariance_diagonal": [0.01, 0.01, 0.04, 0.0001, 0.0001, 0.0001],
  "twist_covariance_diagonal": [0.01, 0.01, 0.01, 0.001, 0.001, 0.001],
  "degraded_covariance_scale": 4.0
}
```

> [!WARNING]
> These are tuning values you choose, not an estimate: they do not depend on the scene, the map, the inlier ratio or the geometry of the scan, and none is measured. The package ships zeros. A covariance estimated from the smoother, and degenerate directions, are not published: the diagonals stay operator values ([#262](https://github.com/atinfinity/glim_localization/issues/262), [decision](progress/2026-12-05-covariance-closed.md)).

## IMU-rate odometry

`publish_odometry_imu` in `localization_ros` (default `false`) adds `~/odometry_imu` in every `tf_mode`: one `nav_msgs/Odometry` per accepted IMU sample, from the newest estimate integrated forward with the raw IMU samples (the same propagation as the core's IMU gap handling), in the map frame, with the frame and twist definitions of `~/odometry`. In `internal_odom` it also sends `odom->base_link` at that rate. Stamps are the IMU sample stamps (header + `glim_ros.imu_time_offset`), strictly increasing. With the key off, the topic does not exist and nothing else changes.

| Key | Default | Meaning |
| --- | --- | --- |
| `publish_odometry_imu` | `false` | The output above |
| `odometry_imu_max_propagation` | `0.5` | [s] The output stops when the newest sample is further than this after the newest estimate. Finite, above 0 and at most 2 (the buffer length), otherwise the start fails (R2: at configure); read only while the key is on |

Gravity (9.81), the largest gap between samples (0.05 s) and the buffer (2 s) are fixed. The unit of the acceleration follows `glim_ros.acc_scale` (0: detected from the first sample, as GLIM does) and `glim_ros.ang_scale`.

- **Replace, not both.** With the key on in `internal_odom`, the LiDAR-rate `odom->base_link` is not sent at all; the IMU-rate one is the only writer. A transform stamped at a frame would be older than the IMU-rate ones already sent, and inserting a corrected pose into a history of predictions makes a spike. There is no fallback to the LiDAR-rate transform when the IMU stream is silent. `map->odom` stays at its own rate and `map_odom_transform_tolerance` applies to it only.
- **What it equals.** `map->odom * odom->base_link` equals the pose of `~/odometry_imu` at every sample. It equals `~/pose` at a frame stamp only up to the prediction error, because a stream that went out in real time is not rewritten when the correction arrives later.
- **The step.** Each correction moves the output by the prediction error of the last latency plus one period. It is not smoothed. An external reset does not step `odom->base_link` (more than one sample of motion).
- **When it is silent.** Not before the first frame; not across an IMU gap above 0.05 s or when the newest sample is more than `odometry_imu_max_propagation` after the estimate (it resumes at the next frame); not after a status whose `reset_count` changed, until the next frame; not in LOST for `~/odometry_imu` (`odom->base_link` continues). The covariance is that of `~/odometry` (scaled in INITIALIZING and DEGRADED) and does not grow with the horizon.
- **R1.** The extension feeds the samples from its own IMU subscription (best effort, depth 10): a missed sample is an IMU gap for this output only when the interval between the samples it did receive is above 0.05 s (at 100 Hz, one missed sample is 0.02 s). Under load the more likely cause of silence is the `odometry_imu_max_propagation` expiry, when the estimate arrives more than that late. Under `glim_rosbag` the IMU stream runs ahead of the estimate, so the output appears only while the estimate is within `odometry_imu_max_propagation`; it is meant for the live node. R2 feeds it from the IMU subscription of the node.
- **Tolerance.** With the key on, set `map_odom_transform_tolerance` above the latency of a frame plus one LiDAR period; otherwise a lookup of `map->base` at time 0 stays at the stamp of the last frame, not at the newest IMU-rate `odom->base_link` ([the research on #233](https://github.com/atinfinity/glim_localization/issues/233#issuecomment-7429342274)).

> [!NOTE]
> Tested on synthetic data only ([progress entry](progress/2026-12-05-odometry-imu-topic.md)).

## Bounded latency

By default (`max_queued_frames: 0`) the R2 node queues every frame. When a frame takes longer than the LiDAR period, the frames behind it wait, and every pose after it comes out that much late until the odometry catches up. `config/localization_live.param.yaml` is `config/localization.param.yaml` with `max_queued_frames: 5`; a test keeps the two files identical otherwise. Use it for a live sensor:

```bash
ros2 launch glim_localization_ros2 localization.launch.py map_path:=/ws/out/map \
  params_file:=$(ros2 pkg prefix glim_localization_ros2)/share/glim_localization_ros2/config/localization_live.param.yaml
```

With the bound, a saturated node runs about the bound times the processing time of a frame behind, instead of a delay that grows for as long as the odometry is slower than the sensor. The cost is dropped frames:
- The incoming frame is dropped, not the oldest one (GLIM's queue cannot be popped from outside). IMU samples are kept, so a drop is not an IMU gap.
- Poses are further apart while frames are dropped.
- Frames waiting for IMU data count toward the bound.
- `~/status` `input_backlog_drops` and the `input_backlog_drops` value of `/diagnostics` count them since activate, and the stopping summary in the log gives the final number.
- A frame the odometry handles more than 30 s behind the newest IMU sample has no gyro and is not published. `~/status` `frames_without_gyro` counts these frames at run time; it stays 0 with a bound that keeps the queue short.
- Drops over a span longer than `max_init_pose_delay` can make an accepted `~/relocalize` be ignored at the next frame: the estimate it restarts from is then too old (the `glim_localization: relocalize` entry turns WARN).

Keep 0 (the default file) for faster-than-real-time playback, offline evaluation and the tests: there the odometry falls behind on purpose, and a bound would change the result with the speed of the host.

5 is a starting point, not a tuned value: about 0.5 s of frames at 10 Hz (a bound of 1 already drops a frame that arrives while one is in progress). Two runs on real data exist ([first](progress/2026-12-06-queue-bound-real-run.md), [second](progress/2026-12-07-queue-bound-second-run.md)): GLIM's 10 Hz OS1-128 sample (about 30 s), played in Docker on a shared Mac. At 1x the bound of 5 dropped no frame and cost nothing (within 0.003 m and 0.016 deg of the run without a bound, over both runs). At 4x, an overload emulated by the playback rate, it dropped 25 to 28 % of the scans, never went LOST and stayed within 0.041 m of the 1x reference. The first run could not judge the latency, because its ages were on the stamps' time base. The second run, with the receipt-based age, judged it: at 4x the largest `pose_age` with the bound was 0.78 to 0.82 s (the limit set before the run was 2.0 s), and without a bound it was 7.1 to 8.2 s, and still growing when the player ended. Without a bound at 4x, the first run published a pose for only a third of the frames: the node did not publish a frame whose stamp was more than about 1 s behind the newest IMU sample when it was handled. Since [#286](https://github.com/atinfinity/glim_localization/issues/286) the gyro buffer keeps 30 s behind the newest IMU sample, so such frames are published (consistent with this, the second run had 0 frames without a gyro in every run, with and without the bound); a frame more than 30 s behind is still not published, and is counted (`without gyro` in the stopping summary) and logged. With no bound, a sustained overload past 30 s of backlog still loses poses. The numbers behind 5: the node at 1x on a 10 Hz OS1-128 sample spent 77 to 81 ms of CPU per scan with a latency median of 42 to 44 ms and a maximum of 95 to 125 ms ([entry](progress/2026-12-04-os1-128-real-signals.md)), so the queue stays far below 5 there; three replays of the same sample at `87efbdd` had a mean of 32.2 to 33.1 ms, a p99 of 44.2 to 47.7 ms and a maximum of 55.1 to 58.9 ms per frame ([entry](progress/2026-12-07-os1-128-replay-remeasured.md)), with no stall. An earlier replay of a recording with the same frame and IMU counts had a p99 of 1600 ms and a maximum of 2525 ms, before [#141](https://github.com/atinfinity/glim_localization/issues/141) ([PROGRESS](PROGRESS.md)). As an illustration from that earlier run, not a current figure: a stall of 2.5 s would queue about 25 frames without a bound. The bound does not shorten such a spike: the slow frame and the frames queued behind it are still published about 2.5 s late. It shortens what follows. In that illustration, at a mean of 93 ms against a 100 ms period, the lag shrinks by only about 7 ms per frame while new frames keep arriving: with the bound it falls to about 0.4 s (the four frames ahead of each new one) within about 0.4 s and is gone after about 6 s; without it, it starts at about 2.5 s and takes about 35 s to clear. Tune it on your hardware from `pose_age` of `~/status`, `pose_age_max` of `/diagnostics` and the `input backlog: dropped` warning in the log (the count of dropped frames is also in the summary at deactivate).

R2 only: in R1, `glim_rosnode` owns the subscription and the queue, GLIM is not modified, and the extension cannot drop input; `config/localization_r1.param.yaml` has no such key.

## Post-dating map->odom

`map_odom_transform_tolerance` in `localization_ros` (seconds, default `0`) is added to the stamp of the `map->odom` transform, and to nothing else: not to `odom->base_link`, `~/pose`, `~/odometry`, `~/status` or any other message. It applies in `internal_odom` and `external_odom`, the two modes that publish `map->odom`; with `tf_mode` `none` it does nothing. No mode publishes `map->base_link` itself. The value must be finite and not negative, otherwise the start fails with an error (R2: at configure). At `0` the output is the same as before the key existed.

Why: `map->odom` carries the stamp of its frame but reaches TF only after the processing delay, so the newest `map->odom` is always older than now, while `odom->base_link` is current. Nav2 asks for the robot pose at time 0, which means the latest common time of the chain, so it silently gets the pose as of the last correction and loses the motion since. A lookup at a recent stamp or at now must extrapolate and fails (for example, scans in a map-frame costmap are dropped once the delay exceeds about 0.25 s). Post-dating declares each correction valid until its stamp plus the tolerance, as AMCL does with `transform_tolerance`; the lookups then interpolate and use the current `odom->base_link`. The sources are in [the research comment on #233](https://github.com/atinfinity/glim_localization/issues/233#issuecomment-7429342274).

The cost: every correction is attributed to a time later by the tolerance, so a jump of the correction shows up that much late in a lookup at a past stamp. TF does not report a localizer that stops, with or without the tolerance (in LOST, `map->odom` is no longer published, so this is the case there too). A lookup at time 0 (the latest common time, as Nav2's `getCurrentPose` does) does not fail on age at first: `map->base` follows `odom->base` until the last stamp plus the tolerance, then stays at that time without an error. It fails only once the consumer's TF buffer has dropped `odom->base` at that time, after its cache time (10 s by default), with the tolerance or without it. A lookup at a given stamp (a message filter, for example) succeeds up to the last stamp plus the tolerance and fails after it. A stopped localizer is seen in `~/status`.

The tolerance must exceed the delay of a pose plus one LiDAR period. No value is measured or recommended here; read the delay from `pose_age` of `~/status` and `pose_age_max` of `/diagnostics` on your hardware (the largest age plus one LiDAR period) and choose from it. `processing_time` alone misses the wait in the input queue. The age starts at the receipt of the point cloud, so it does not include the transport and driver latency before it: add that latency (the difference between the receipt and `header.stamp`, if the driver clock is synchronized to the host) when it matters. A bag played without `--clock` has no meaningful age under `use_sim_time`, because the node clock then reads 0, which gives a NaN `pose_age`. R1 has no age to read: its `pose_age` is always NaN.

Example (syntax only, not a recommendation):

```json
"localization_ros": {
  "map_odom_transform_tolerance": 1.0
}
```

## Initial pose yaw search

A pose given from outside can have a large yaw error, for example from a 2D Pose Estimate click, and scan-to-map registration alone does not recover from one: on the synthetic map a 75 deg error ends 69 deg off while the state still says TRACKING. With `init_yaw_search: true`, the first scan after the pose is registered to the map from several yaw candidates around it, and the estimation starts from the registered pose with the highest inlier ratio.

The search runs for the configured `init_T_world_imu`, `/initialpose`, `~/initialize` and the replay tool's `--init-pose`. It does not run for `~/relocalize` or for the self-reset after an IMU gap, which start from the estimate. Keys under `odometry_estimation` in `config_odometry_localization_cpu.json` (and the GPU config):

| Key | Default | Meaning |
| --- | --- | --- |
| `init_yaw_search` | `false` | Turn the search on |
| `init_yaw_search_range_deg` | `180.0` | Candidates from -range to +range around the given yaw (180 covers the full turn) |
| `init_yaw_search_step_deg` | `15.0` | Spacing of the candidates; 180 / 15 gives 24 candidates |
| `init_yaw_search_min_inlier_ratio` | `0.7` | The best candidate must reach this inlier ratio (the status inlier ratio, after registration; [DESIGN 5.4](DESIGN.md#54-quality-monitoring)) |
| `init_yaw_search_min_score_gap` | `0.05` | The best must beat the runner-up (the best candidate more than two steps, at most 90 deg, away in yaw) by more than this |
| `init_yaw_search_time_budget` | `10.0` | Seconds for the whole search; a search cut short by it is rejected |
| `init_yaw_search_max_iterations` | `10` | Levenberg-Marquardt iterations of each registration |
| `init_yaw_search_min_points` | `100` | Frames with fewer points are dropped while the search is pending |
| `init_yaw_search_max_translation` | `0.0` | Position uncertainty of the given pose [m] in xy; 0 is unbounded. Only registered poses within it are accepted, and a better match beyond it rejects the pose (OUT_OF_RANGE) |
| `init_yaw_search_num_threads` | `0` | Threads of the search only, in both modules; 0 uses the odometry `num_threads`. On the synthetic data the 24 candidates took 1.86 s at 2 threads, 1.20 s at 4 and 0.77 s at 8 (8-core x86); do not use every logical core by default (on a loaded host 16 threads was slower than 2) |

The given pose is accepted only when all three hold (four with `init_yaw_search_max_translation`, below): every candidate was scored within the time budget, the best reaches the minimum inlier ratio, and the runner-up is more than the minimum score gap below it. Otherwise it is rejected: the state goes to LOST, frames are dropped and nothing is published until a new pose is given. A truncated search is rejected because the candidates not scored could have been better or equally good; a close runner-up means the scene looks alike from two yaws (for example a symmetric room), so the search cannot choose. With the search range set to 0 only the given yaw is scored, which turns the search into a check of the given pose. The gap check needs candidates more than two steps (at most 90 deg) apart, so with range 0 or a small range only the minimum inlier ratio applies: a pose that registers well at a wrong yaw is then not caught by it.

> [!WARNING]
> The search scores the first scan after the pose, and that scan is not deskewed. On one real sequence (GLIM's public OS1-128 sample) the shipped settings rejected the right pose with LOW_SCORE at 2 of 6 start stamps (best inlier ratio 0.686 and 0.485 against 0.7) and accepted it at the other 4 (0.727 to 0.993), while tracking read up to 0.288 higher than the first scan at the same stamp ([progress entry](progress/2026-12-05-yaw-search-start-stamps.md), [#210](https://github.com/atinfinity/glim_localization/issues/210)). So:
>
> - A LOW_SCORE rejection is not proof that the given pose is wrong. It never leads to a wrong pose being accepted: the state goes to LOST.
> - The recourse is to send the robot's current pose again (`/initialpose` or `~/initialize`), not the earlier one: frames are dropped while LOST, so a moving robot is no longer where it was, and a stale position far from the true one can register into a wrong pose. The search then scores a later scan. On that sequence the pose at a later stamp was accepted at four of the five later starts.
> - Do not lower `init_yaw_search_min_inlier_ratio` on this evidence: one sequence cannot choose a threshold, and 0.7 was set from the synthetic margins in [DESIGN 5.3](DESIGN.md#53-initialization-and-relocalization).
>
> Whether a slower start avoids the rejection is not measured. The search stays opt-in, and whether it should score a deskewed scan waits for other real data ([parked](progress/2026-12-05-yaw-search-parked.md)).

`init_yaw_search_max_translation` states how far off the given position may be. All candidates start at the given position, so a position several metres off can register into a wrong pose elsewhere that passes the checks above. With the bound, the best and the runner-up are taken only among registered poses within it, and the pose is rejected (OUT_OF_RANGE) when one beyond it reaches the minimum inlier ratio and scores at least as high. Choose it as the real uncertainty of the given pose: a pose further off than the bound is rejected even if the search would have found it, and a bound as large as the distance a wrong pose moves lets that pose back in (on the synthetic corridor 2.5 m works and 3.0 m does not).

`~/status` reports the result (`init_search`: NONE, ACCEPTED or REJECTED), the reason for a rejection (`init_search_reason`: NONE, TRUNCATED, LOW_SCORE, AMBIGUOUS, NO_CANDIDATE or OUT_OF_RANGE), the candidates scored and generated (`init_search_candidates`, `init_search_candidates_total`), the best inlier ratio, the yaw correction applied [rad], the runner-up's inlier ratio and yaw (for OUT_OF_RANGE, the match beyond the bound and the best within it), and the search time; `/diagnostics` (whose message gives the reason with the numbers that matter for it) and the replay `summary.json` (with `reason` and `truncated`) carry the same values.

> [!NOTE]
> The search runs on the first scan with enough points, in the estimation thread, so the first pose is published later by the search time. Scans that arrive meanwhile are queued. Measured on the synthetic data with 2 threads: about 30 ms per candidate on arm64 (24 candidates in about 0.8 s) and 70 to 80 ms per candidate on x86 (1.7 to 1.9 s), with the CPU module and with the GPU module on an RTX 2080 Ti (the search uses CPU factors in both). Real scans are larger and their timing is not measured; the 10 s default leaves room for that and for a loaded machine. If `init_search_candidates` is below `init_search_candidates_total`, raise the budget or narrow the range. Only the yaw is searched; position, roll and pitch come from the given pose and are refined by the registration.
