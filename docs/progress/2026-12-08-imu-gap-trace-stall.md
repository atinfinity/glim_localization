# IMU gap: the integrations outside H and a stall in the async wrapper ([#8](https://github.com/atinfinity/glim_localization/issues/8))

The rule was posted before any run: [frozen rule "outside-H trace and wrapper stall"](https://github.com/atinfinity/glim_localization/issues/8#issuecomment-7497057692). Lines do not move after a run.

- **Change**: test-only, in `glim_localization/test/test_replay_runner.cpp`. No source change, no GLIM change.

## Method

- **Part 1, trace**: `ReplayRunnerRandomStreamsTest.EveryFrameTheStreamModelFlagsFallsInExactlyOneClass` (seeds 1 to 100, `on_imu_gap: off`). `ProbeOdometry` records, for every frame the oracle flags and the stream model does not, the module's reference (`frames.back()->stamp` before the call), the model's last pose stamp, the real and the model hold, `covered`, the oracle's largest interval (a, b) (the first one if two are equal), and whether a fed stamp lies in (a + 1e-9, b - 1e-9). First match: T1 (references differ by more than 1e-9; a module with a pose and a model without one counts as different), T2 (same reference and a fed stamp inside (a, b)), T3 (anything else). The test asserts that each frame is in exactly one class and that T3 = 0, and prints one line per frame with seed, stamp, class, both references, both holds, covered, (a, b) and whether the reference stepped back. "Stepped back" is read from the published pose stamps of the run: the pose before the last pose with the reference's stamp has a later stamp. It is printed only. C1 to C6a and their asserts are unchanged.
- **Part 2, stall**: two new tests through `AsyncOdometryEstimation` with `ProbeOdometry`, `perturbed_start_params()` (policy `reset`, `max_imu_gap` 0.05 s, `imu_gap_reset_max` 0.5 s), the synthetic dataset (IMU 100 Hz, scans without duration). IMU samples with a stamp in (4.035, 4.025 + D) are never inserted. S1: D = 0.3 s, k = 3 frames (4.1 to 4.3 s). S2: D = 0.8 s, k = 8 frames (4.1 to 4.8 s). The frames up to 4.0 s and the IMU up to 4.03 s are inserted and the test waits for `workload() == 0`; then the k frames are inserted without IMU and the test waits for `workload() == k` (30 s deadline, a deadline fails the test, no sleep as a check); then the rest is fed and the test calls `join()`. Pass lines are those of the rule.

## Predictions (written before the run)

- Part 1: 8 frames as before (7 covered, 1 uncovered). T1 = 0, T2 = 8. In every T2 frame the reference stepped back. The last two are predictions only.
- Part 2: all lines hold on current main. S1 has 4 or 5 frames without a pose. `incomplete_drops()` is 0 in both cases (reported, not a pass line).
