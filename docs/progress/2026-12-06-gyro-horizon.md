# The gyro horizon of the node: 1 s to 30 s ([#286](https://github.com/atinfinity/glim_localization/issues/286))

- **Change**: `GyroBuffer::WINDOW` goes from 1.0 s to 30.0 s, still counted back from the newest IMU sample (`glim_localization_ros2/include/glim_localization_ros2/gyro_buffer.hpp`). `MAX_GAP` (0.02 s) and the clear on a backward time step are unchanged. The warning of `EstimateBridge` names the horizon and the comment says why a frame can lack a gyro. [ROS 2](../ros2.md#bounded-latency) and [DESIGN](../DESIGN.md) say what the node does with a late frame.
- **Cause**: found in the [queue-bound real run](2026-12-06-queue-bound-real-run.md) (see "Not predicted: UL loses two thirds of its poses"). With no bound on the input queue at 4x, the odometry thread served frames seconds after their IMU data had arrived. The buffer was trimmed to 1 s behind the newest sample, so those frames found no sample within 0.02 s, were counted as `without gyro` (200 to 205 of about 300) and were not published.
- **Decisions** (design posted on the issue before the fix, test values not changed afterwards):
  - 30 s is 300 frames at 10 Hz, 30 times the backlog warning (10 frames). Memory is about 1 MB at 1 kHz and 0.1 MB at 100 Hz; `nearest` is a binary search.
  - Rejected: trimming behind the last served frame (same behaviour as the cap, more state); a window tied to `max_queued_frames` (the failing case is 0); the gyro from `EstimationFrame` (GLIM does not carry it); publishing without a gyro (the twist needs `w_imu`).
  - A frame more than 30 s behind the newest IMU sample is still not published, by design. It is counted and logged.
- **Not done**: a count in `~/status` or `/diagnostics`. It needs the publisher and the message, which the `pose_age` fix ([#285](https://github.com/atinfinity/glim_localization/issues/285)) changes; it follows as a small change. Until then the count is in the log and in the stopping summary. No real-data rerun is an acceptance test here; the next real-data session on [#260](https://github.com/atinfinity/glim_localization/issues/260) gets its own rule.

## Verification

Docker, arm64, `test_gyro_buffer` and `test_estimate_bridge` (gtest, synthetic data).

| Test | Values | On main (1 s) | With the fix |
|---|---|---|---|
| `EstimateBridgeTest.FramesHandledSecondsLateStillGetTheirGyro` | 100 Hz IMU 0.0 to 3.0 s, frames at 0.5, 1.5, 1.99, 2.5 s | 2 counted without gyro (fails) | 0 counted; all 4 reach the publisher (3 unpaired, as no status is given) |
| `EstimateBridgeTest.AFrameBeyondTheGyroHorizonIsCountedAndNotPublished` | IMU 0.0 to 35.0 s, frames at 1.0 s and 5.5 s | 2 counted (fails) | 1.0 s counted and never reaches the publisher; 5.5 s reaches it (a repeat of its stamp is a stale frame) |
| `GyroBuffer.KeepsThirtySecondsBehindTheNewestSample` | 35 s at 100 Hz | size 101 (fails) | size 3001 |
| `GyroBuffer.ASampleAtExactlyTheWindowEdgeIsKept` | samples at 0.0, 30.0, 30.5 s | size 1 (fails) | 2, 2 |

The four tests were added in a first commit and failed on main for these reasons, with the other tests passing. `RejectsAFrameFarFromEverySample` was rewritten: it asserted the 1 s trim (a sample 0.8 s behind the newest was refused), which is no longer the behaviour.

## Mutants

Each was applied alone to the fixed code and the two test binaries were run. The review of the pull request found that the first version could not tell whether the 5.5 s frame reached the publisher (mutant 7 survived the new bridge tests); the tests now count the unpaired frames of the reproduction (3) and repeat the 5.5 s stamp (`stale_frames` 1).

| # | Mutant | Killed by |
|---|---|---|
| 1 | `WINDOW` back to 1.0 | `FramesHandledSecondsLateStillGetTheirGyro`, `AFrameBeyondTheGyroHorizon...`, `KeepsThirtySeconds...`, `ASampleAtExactlyTheWindowEdgeIsKept`, `RejectsAFrameFarFromEverySample` |
| 2 | `WINDOW` 300 | `AFrameBeyondTheGyroHorizon...` (1.0 s frame is served), `KeepsThirtySeconds...`, `ASampleAtExactlyTheWindowEdgeIsKept` |
| 3 | trim removed | the same three as mutant 2 |
| 4 | `<` to `<=` in the trim | `KeepsThirtySeconds...` (3000 samples), `ASampleAtExactlyTheWindowEdgeIsKept` |
| 5 | counter not incremented | `AFrameBeyondTheGyroHorizon...`, `SecondConnectThrowsAndNamesTheFirst`, `DisconnectRemovesTheCallbacksAndAllowsANewConnect` (each alone; in a full run the failed assertion in `DisconnectRemoves...` leaves the process claim held and the later bridge tests fail after it, so the full-run list is longer) |
| 6 | `on_frame` called on a rejected frame | `AFrameBeyondTheGyroHorizon...` (the second frame finds one pending: unpaired 1) |
| 7 | gyro found, but `on_frame` not called | `FramesHandledSecondsLate` (unpaired 0, not 3), `AFrameBeyondTheGyroHorizon` (no stale frame on the repeated 5.5 s stamp), and the older `FrameCarriesItsId` and `FrameBiasReachesTheImuRateOutput` |

## Open

- The count of frames without a gyro in `~/status` and `/diagnostics` (see above).
- A sustained overload with no bound still loses poses past 30 s of backlog. Set `max_queued_frames` ([ROS 2](../ros2.md#bounded-latency)).
