# R1 `/initialpose` lead clamp against received IMU data

- **Change**: R1 clamps an `/initialpose` stamped more than `localization_ros.max_init_pose_lead` (default 60 s) ahead of the newest IMU sample the extension has received, applying it at the next frame with a warning. `InitPoseLeadGuard` (ROS-free, `init_pose_lead.hpp`) holds the logic; `handle_initial_pose` only wires it. The extension adds a second subscription on `glim_ros.imu_topic` as a `glim::TopicSubscription` subclass (best effort, depth 10). `estimate_bridge` and `gyro_buffer` are unchanged.
- **Decisions**:
  - The reference is the IMU stream as received, not what the odometry consumed. A reference taken from the odometry lags under a backlog and would clamp a correctly stamped pose.
  - GLIM check (pinned commit): the base `create_subscriber` uses depth 100, reliable; the subclass overrides it. GlimROS creates the extension subscriptions under `glim_rosbag` too (no publisher feeds them there); the bag message is read once and handed to GLIM's `imu_callback` and then to the extension subscriptions of that topic through `insert_message_instance`. Under `glim_rosnode` each subscription has its own copy.
  - Depth 10, not 1000. Only the newest stamp matters, and a deep queue lets the single-threaded executor serve old samples while a newer `/initialpose` waits (measured below). The cap of the lag at depth 1000 fits queue depth / IMU rate (about 10 s for 1000 samples at 100 Hz; inferred, not tested with other depths).
  - Locking: the guard has one mutex shared by `on_pose` and `on_imu`. It keeps the guard's own state consistent if the two run on different threads, but it is not what makes the extension correct: `request_reset` is called after the mutex is released, so a concurrent `on_pose` could be overtaken by an older re-issue. The extension relies on its callbacks sharing the node's default mutually exclusive callback group, so they never run concurrently (not tested with a multi-threaded executor).
  - No reference, or none within 1 s of steady time: the pose is passed unchanged and held; the next sample re-issues it as `request_reset(T, 0, 0)` only if it is too far ahead (the core keeps the latest request, so this replaces the stamped one). Any later pose drops a held one.
  - Default 60 s in R1, 10 s in R2: the references differ (see DESIGN, "Initial pose lead"). 60 s is far above the lag measured at depth 10 (at most 0.09 s); it is not derived from the size of real clock mix-ups.
- **Verification** (Docker, arm64 (aarch64), Docker project `glim_t2b`):
  - Lag of the reference behind a correctly stamped pose. A 40 s synthetic bag (100 Hz IMU) with `/initialpose` at 0, 5, 20 and 35 s, played with `ros2 bag play -r R` into `glim_rosnode` (`taskset -c 0` unless noted) with `max_init_pose_lead` 0, so that every pose ahead of the reference logs "stamp is X s ahead". Runs in which the node logged no `/initialpose` at all are not counted. The loaded extension library was checked to be the one built after the last mutation was restored (library time 03:30:52, in `/proc/<pid>/maps`).

    | setup | depth 1000 | depth 10 |
    |---|---|---|
    | 1 CPU, -r 40 | 4.68 and 9.97; 4.66, 9.93 and 0.009; 4.69 and 9.97; 4.68 and 9.97; 4.68 and 9.92 (5 runs) | 0.089 and 0.049; 0.009, 0.079 and 0.009; 0.009; 0.029 and 0.049; 0.059 (5 runs, largest 0.089) |
    | 1 CPU, -r 200 | 4.97 and 10.09 (1 run) | 0.009 (1 run) |
    | 1 CPU, -r 5 | 0.009 (1 run) | 0.009 three times (1 run) |
    | unpinned, -r 40 | no pose ahead (1 run, 2 of 4 poses received) | 0.089 (1 run, 3 of 4 poses received) |

    Several runs received no pose at all or fewer than four (a pose lost before the node had matched the player; not investigated), so the table is thin outside the 1 CPU -r 40 rows.
  - `test_init_pose_lead` unit tests (18). Each new check was shown to fail by a mutation of the guard: freshness check removed (`ReferenceIsFreshForExactlyOneSecond`, `StaleReferenceDefersEveryPose`), reset of the held pose removed (`AnUnstampedPoseDropsAnOlderDeferredOne`), lead check removed (`ClampsAPoseFarAheadOfAFreshReference`, `TheReferenceFollowsTheNewestSampleAlsoWhenItIsEarlier`), re-issue always (`DeferredPoseThatIsNotAheadIsNotReissued`, `StaleReferenceDefersEveryPose`), age kept only for the first sample (`EachSampleRefreshesTheReference`), no 1 us tolerance in `on_pose` (`TheLimitHasAMicrosecondOfTolerance`, `ConstructorSanitizesTheLead`) and in `on_imu` (`TheLimitHasAMicrosecondOfTolerance`), constructor without sanitizing (`ConstructorSanitizesTheLead`). `ADecidedPoseLeavesNothingDeferred` documents behaviour; none of the mutations fails it.
  - `test_r1_extension` (glim_rosbag) runs with `max_init_pose_lead` 0.5, asserts the log has no "ahead of the newest received IMU sample" line, and keeps `EXPECTED_RESETS == 2`.
  - `test_r1_initialpose_lead` (new, live `glim_rosnode`, `imu_time_offset` = `points_time_offset` = 100 s, loss-free GLIM input queues): a wall-clock-stamped pose before any IMU sample (held, re-issued at the first sample), a correctly stamped pose at 3 s of data (no warning), and a wall-clock-stamped pose at 6 s (clamped at once). It asserts exactly two warnings, poses from the first frame, 80 % coverage, accuracy against the ground truth after 3 s (0.2 m, 2 deg), and `reset_count` 3 with reason external and state TRACKING. The `/initialpose` is sent only after the extension's subscription has matched the test's publisher; the bag is played after that. Each mutation of the extension makes it fail:

    | mutation | result |
    |---|---|
    | `request_reset` given `min_stamp` instead of `decision.stamp` | fails: no pose after the third message ("got 52 poses, the newest at 106.00") |
    | `request_reset` in `handle_imu` removed | fails: 0 poses |
    | sign of `imu_time_offset` flipped | fails: 3 warnings instead of 2 (the correct pose is clamped) |
    | lead check removed in the guard | fails: 0 poses |

    (A first version without the third message did not catch the `min_stamp` mutation: the deferred pose is replaced by the re-issue anyway. The third message is what covers it.)
  - Load: 5 of 5 passes with 2 cores and 2 busy loops, 3 of 3 with 1 core and 2 busy loops (`taskset`, same CPU set as the loops).
  - `scripts/test_colcon.sh` in full (3 jobs), with origin/main (9015dbb) merged: 29 of 29 ctest tests passed in the final run, linters included. An earlier run failed flake8 on line length in the new test, fixed before it.
- **Limits**:
  - The lag table above is a few runs on one host; a higher rate, a slower host or another IMU rate could change it.
  - The lead is data time: the wall-time margin is lead / rate under `glim_rosnode`.
  - A clock mix-up smaller than the lead is not caught.
  - One IMU sample with a wrong stamp (for example 0) just before a pose clamps or re-issues a correct pose. After a bag restart GLIM drops the rewound IMU samples, while the guard follows them.
  - A held pose has no age limit, and the re-issue can reset again after the core already took the pose (`reset_count` +2); not tested.
  - If no IMU data ever arrives, a held pose is never checked.
  - The check depends on the extension's IMU subscription QoS (best effort, depth 10).
  - The IMU count of the odometry with and without the second subscription was not compared directly; the pose count and accuracy of `test_r1_extension` are unchanged.
  - arm64 (aarch64) only; no local amd64 or CUDA run.
