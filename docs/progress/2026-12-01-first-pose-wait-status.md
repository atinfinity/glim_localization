# A status for each frame dropped while waiting for the first pose ([#8](https://github.com/atinfinity/glim_localization/issues/8))

- **Change**:
  - Each frame that the IMU check before the first pose drops emits one status: the state as it is (INITIALIZING, or LOST after a rejected yaw search), the stamp of the dropped frame, `frame_id` -1, the per-frame numbers 0 and the new `first_pose_wait_drops` = the frames dropped so far in this wait. The field is 0 in every other status and starts again at a reset, at the first pose and at an IMU clock restart.
  - New last field `int32 first_pose_wait_drops` in `LocalizationStatus.msg` and in the core struct. The publisher copies it and stamps such a message with the dropped frame.
- **Decisions**:
  - Only the counter is kept in `status()`. Its stamp, frame id and state stay those of the last estimate or reset, which is what `relocalize()` and the replay read.
  - The publisher stamps a status that is not for a frame with the last frame or the current time. A wait status is the exception (`first_pose_wait_drops` above 0). It does not move the last frame stamp, so a later frame is not compared with it.
  - A status rejected by the initial pose search after a wait (LOST) is not for a dropped frame, so it has 0.
  - No new state, limit or parameter, and no new key in `/diagnostics`. The diagnostics level follows the state only, so it is OK during the wait in INITIALIZING.
- **Verification** (arm64, Docker, image `glim_localization:main-4f81643`, CPU; base `ceb69c5`, library `75bf3b7f...` built at `aac0cf9`, after which only documents changed; new library `c4a09ca6...`; the replay binary is `046d4758...` in both):
  - Unit tests 449 of 449 (7 disabled tests not run). ROS package: 18 of 18 (9 gtest executables and 9 linters), and `scripts/test_interfaces.sh`.
  - Scenario suite `drops` on one simulated recording (not real data): 40 of 40 cases have the same trajectory bytes, the same `frames.csv` without the timing columns and the same summary without the run times. This shows that nothing else changed. It does not exercise the new status: the replay skips the frames that it is for, so only the unit tests do.
  - Mutations of the changed code, 9 of 9 fail a new test (library hash changed each time, sources restored, the same hash and passing again): status not emitted, counter not cleared at the first pose and at a reset, counter not cleared in LOST, stamp stored in `status()`, state changed to LOST in the status, cumulative counter in place of the one of the wait, stamp of the dropped frame not set, field not copied by the publisher, header stamp not that of the dropped frame. A first run was not valid and is not counted: the seven core mutants passed because the sourced workspace made the tests load the installed library, and the hash taken for the two publisher mutants was that of the test executable, which did not change. The rerun checks with `ldd` which library is loaded. That the counter is also cleared at an IMU clock restart is only read: no new test covers it.
- **Open**:
  - Not run: the launch tests. That their scripts and `sim/scripts/viz_probe.py` do not assume one status per estimate or reset is only read.
  - The message type hash changes, so a bag of `~/status` recorded before needs the old definition.
  - [#8](https://github.com/atinfinity/glim_localization/issues/8) stays open.
