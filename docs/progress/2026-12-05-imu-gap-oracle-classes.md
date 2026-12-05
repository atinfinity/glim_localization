# IMU gap oracle: classes of the frames a stream model flags ([#8](https://github.com/atinfinity/glim_localization/issues/8))

- **Change**: test-only, in `glim_localization/test/test_replay_runner.cpp`. No source change.
  - A test that sends one IMU sample stamped +1000 s at 4.0 s through `AsyncOdometryEstimation`, then the normal stream (item 4 of the plan on #8).
  - A classifier over the existing seeded random streams (item 5 of the plan on #8).
- **Step 0 (the original model of the 1258 frames)**: the repository has no run record of it. The only trace is one sentence in [2026-11-27-imu-gap-incomplete-hold](2026-11-27-imu-gap-incomplete-hold.md) ("the 1258 missed frames of the earlier model with the gap check disabled were not classified"). A search of the tree and of the git history (`git log -S` on the numbers, on "gap check disabled", on "stream model", and the commit messages around the hold check) finds no model source, no seeds and no total. So the model cannot be rerun, and 1258 (of 8113) is retired as not reproducible. The counts below replace it; no number here is adjusted to match it.
- **Method (Step 1)**: the test-only stream model computes, for every frame, the largest interval between the last pose stamp (the model's own, taken from the frames that returned a pose; it ignores resets) and the frame stamp, over the IMU stamps that were fed to the module. It does not read the module's queue. The streams are the random streams of `ReplayRunnerRandomStreamsTest` (seeds 1 to 100), run with `on_imu_gap: off` in the module and the runner letting gaps through (`run_probe`), so the odometry integrates across the holes and no source mutant is needed. H is the set of frames where the model says the hold is above `max_imu_gap` (0.05 s, plus 1e-6). Each frame of H goes to the first class that matches:
  1. C1: no pose returned (model artefact).
  2. C2: a pose with a changed `reset_count` (not integrated from the last pose; model artefact).
  3. C3: the hold on upstream's real queue is at most `max_imu_gap` + 1e-6 (the stream and the queue differ; model artefact).
  4. C4: uncovered (the queue ends before the scan end) with a real hold above the limit. The oracle before [#70] did not judge these.
  5. C5: covered, with a real hold above the limit, flagged by the probe oracle.
  6. C6: anything else (an oracle bug).
- **Pass line**: every frame of H is in exactly one class and C6 = 0.
- **Predictions (written before the first run)**:
  - C6 = 0.
  - Among the frames of H that the earlier, covered-only oracle did not flag (H minus C5), C4 is the largest class and holds at least half of them.
  - Item 4: all three assertions hold on current main: no pose integrated across a hold above `max_imu_gap` (covered and uncovered), LOST within `imu_gap_reset_max` + 2 frame periods of frame time after the jump, `hold_check_trips() == 0`.
  - No prediction is made for the size of H.
