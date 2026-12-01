# A frame whose scan ends before its stamp: no change ([#8](https://github.com/atinfinity/glim_localization/issues/8))

- **Change**: none in behavior. The window of `check_imu_coverage` ends at `scan_end`, but upstream integrates up to the frame stamp. Three tests pin what happens for `scan_end < frame_stamp`, as current behavior for malformed input and not as a wish; DESIGN 6.5 has one sentence.
- **Can it happen?** Read at the pinned GLIM commit (`time_keeper.cpp`, `cloud_preprocessor.cpp`, `ros_cloud_converter.hpp`, `glim_ros.cpp`), and run with a throwaway program through `TimeKeeper` and `CloudPreprocessor` (4000 points, 0.1 s scan, the first 10 % filtered as too near):
  - Not with finite per-point times and a non-negative scale. `TimeKeeper` subtracts the minimum when it is negative (and moves the stamp by it, unless `autoconf_prefer_frame_time`), and absolute times become relative to their minimum. A driver that stamps the scan at its end with negative times gave scan end - stamp = +0.1 s in every setting tried with the default scale.
  - Only for malformed input, after an error log of `TimeKeeper` ("Here must not be reached") that does not stop the frame: a cloud after the first one whose first per-point time is NaN and whose other times are all negative (-0.15 s to -0.05 s: scan end - stamp = -0.05 s), and `autoconf_perpoint_times: false` with a negative `perpoint_time_scale` (-0.01 s with relative times).
  - Replay: no (read). `bag_to_replay.py` always writes `first_point` and times from 0; the dataset reader rejects anything else.
- **What it does** (`on_imu_gap: reset`): it fails closed.
  - After a pose, the gap check does not see a hole between the scan end and the stamp. The hold check on the upstream queue goes LOST when more than `max_imu_gap` of it lies before the stamp. A hole that straddles the stamp with less before it gets a pose, and the next frame is dropped for the gap (read).
  - Before the first pose, a frame with a hole at its stamp gets a pose, the next frame is dropped, and a self-reset follows when the IMU data reaches past the stamps. With the online release order below it went LOST instead.
- **Decisions**:
  - Not taken: ending the window at `max(frame_stamp, scan_end)`. It was tried (6e24fb6, not merged) and replaces LOST by dropped frames without a status to the end of the run. The async wrapper releases a frame when the IMU reaches its scan end, so the newest sample is before the stamp and the frame is `INCOMPLETE`. Inside a gap episode these drops are not logged, and the IMU queue grows when only the tail is missing (read). A reviewer's probe on 6e24fb6 (not in the repository; no LiDAR constraint, 100 Hz IMU, 31 frames from 4.0 s to 7.0 s, each inserted as soon as the IMU reaches its scan end, every scan ends `d` before its stamp; P = pose, d = dropped, L = LOST):

    | Case | a2c4683 | `max(...)` |
    |---|---|---|
    | d = 0.01 s or 0.03 s, no hole | 31 P | 31 P |
    | d = 0.01 s or 0.03 s, hole 5.02-5.12 s | 11 P, 1 d, 19 L | 11 P, 20 d |
    | d = 0.01 s or 0.03 s, hole 5.25-5.55 s | 13 P, 3 d, 15 L | 13 P, 18 d |
    | d = 0.03 s, hole 5.25-5.55 s, normal scans from 6.5 s | 13 P, 3 d, 15 L | 13 P, 12 d, 6 P |
    | d = 0.06 s, no hole | 1 P, 30 L | 1 P, 30 d |
    | d = 0.07 s, no hole, normal scans from 6.5 s | 1 P, 30 L | 1 P, 24 d, 6 P |
    | d = 0.07 s, hole 3.98-4.06 s at the first frame | 1 P, 1 d, 29 L | 1 P, 30 d |

    On a2c4683 the LOST without a hole comes from the hold check, and the LOST after a hole from the gyro bridge, which does not reach the stamp. The two rows in which the scans become normal again are what the change would gain (it recovers by itself).
  - Not taken: the narrow variant (`INCOMPLETE` judged at the scan end, the hole loop widened to the samples that exist). It gave the same P/d/L as a2c4683 in every row of that probe, so no benefit was shown, beyond the replay feed order (a drop and a reset instead of LOST after a pose, a drop instead of a pose and a self-reset at the first frame), and only for malformed input.
- **Verification** (Docker, arm64, `glim_localization:main-4f81643`; `imu_gap.hpp` identical to a2c4683; the verdicts were written down before the run):
  - 452 of 452 core tests pass, three of them new; the core library has the hash of a2c4683.
  - Mutants, each with a changed library hash, restored and passing again: 3 of 3 caught (the `max(...)` window fails all three pins, the 2-sample count up to the scan end fails the unit pin, the hold check switched off fails the pin after a pose).
  - The colcon and launch tests were not run (no code outside the core tests changed).
- **Open**:
  - Deskewing a cloud with unshifted negative times, and NaN times in the sort of the preprocessor, are upstream matters and were not looked at.
  - Such input is not rejected at the input; only the upstream error log names it.
