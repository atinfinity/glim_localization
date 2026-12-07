# Local map publisher: tests and mutants ([#229](https://github.com/atinfinity/glim_localization/issues/229))

- **Change**: `LocalMapPublisher` and `LocalMapTrigger` (`glim_localization_ros2`, `local_map_publisher.hpp/.cpp`), not wired into either front end, with no config, launch or core change and no default change. The plan, the rule and the predictions are in [the plan entry](2026-12-07-local-map-plan.md). The voxel build is `make_map_cloud` of `~/map`, unchanged; its error text for a too large cloud still names `map_cloud_voxel`, so the worker log adds `(local_map_voxel)`.
- **Decisions**: the pose hand-over is `set_pose(T_map_imu, force)`: lock, copy one `Isometry3d`, notify. Both front ends can call it where they hand a frame to `LocalizationPublisher`; `force` is for the first pose after a reset or relocalization, and `start()`/`stop()` give R2 its activate/deactivate. The constructor takes a query function (a lambda over `MapManager::query`), so the tests need no map directory.
- **Verification** (Docker, arm64, `test_local_map_publisher` and the lint tests of the package):
  - Trigger without ROS: first pose, distance gate (4.9 m no, 5.0 m yes, measured from the last query), tile-set change, period cap (also for a far pose), force, new subscriber (same set republished once; a subscriber that left and came back is new), no subscriber (nothing queried).
  - Worker with a fake query and sink: no query and no cloud without a subscriber; a late subscriber gets one cloud with the pose unchanged; standing still publishes nothing; the same tile set in another order publishes nothing; a restart forgets the old pose and forces a publish. 1000 `set_pose()` calls take under 100 ms while the worker is stuck in `publish()`.
  - rclcpp: publisher reliable and volatile (depth 1 from `local_map_qos()`; the graph info does not report the depth), a subscriber that joins after the first pose gets one cloud.
  - Mutants of `local_map_publisher.cpp` (change, rebuild, run the test, revert): killed 12 of 12 after two tests were added for the first two survivors.

| Mutant | Result |
|---|---|
| distance gate `>=` to `>` | killed |
| period cap removed | killed |
| tile-set comparison ignored | killed |
| no-subscriber gate removed | killed |
| subscriber rejoin not tracked | killed |
| new subscriber `>` to `>=` | killed |
| force ignored | killed |
| republish flag not cleared | killed |
| `publish()` called under the hand-over lock | killed (the blocked-publish test fails) |
| `start()` keeps the old pose | survived, then killed by the restart test (no cloud before the first pose of an activation) |
| tile ids not sorted | survived, then killed by the same-set-in-another-order test |
| `catch (...)` removed | killed (a non-std exception from the subscriber count ends the test process) |
- **Known limit**: the worker polls the subscriber count every 50 ms, so a subscriber that leaves and one that joins within one poll get no republish. An exception in the worker (including the subscriber count) is caught and reported once until the next successful publish.
- **Open**: wiring, config, RViz, docs and the launch test (PR 3); the measurement on map M (PR 4).
