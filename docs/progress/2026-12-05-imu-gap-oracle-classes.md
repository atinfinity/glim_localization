# IMU gap oracle: classes of the frames a stream model flags ([#8](https://github.com/atinfinity/glim_localization/issues/8))

- **Change**: test-only, in `glim_localization/test/test_replay_runner.cpp`. No source change.
  - A test that sends one IMU sample stamped +1000 s at 4.0 s through `AsyncOdometryEstimation`, then the normal stream (item 4 of the plan on [#8](https://github.com/atinfinity/glim_localization/issues/8)).
  - A classifier over the existing seeded random streams (item 5 of the plan on [#8](https://github.com/atinfinity/glim_localization/issues/8)).
- **Step 0 (the original model of the 1258 frames)**: the repository has no run record of it. The only trace is one sentence in [2026-11-27-imu-gap-incomplete-hold](2026-11-27-imu-gap-incomplete-hold.md) ("the 1258 missed frames of the earlier model with the gap check disabled were not classified"). A search of the tree and of the git history (`git log -S` on the numbers, on "gap check disabled", on "stream model", and the commit messages around the hold check) finds no model source, no seeds and no total. So the model cannot be rerun, and 1258 (of 8113) is retired as not reproducible. The counts below replace it; no number here is adjusted to match it.
- **Method (Step 1)**: the test-only stream model computes, for every frame, the largest interval between the last pose stamp (the model's own, taken from the frames that returned a pose; it ignores resets) and the frame stamp, over the IMU stamps that were fed to the module. It does not read the module's queue. The streams are the random streams of `ReplayRunnerRandomStreamsTest` (seeds 1 to 100), run with `on_imu_gap: off` in the module and the runner letting gaps through (`run_probe`), so the odometry integrates across the holes and no source mutant is needed. H is the set of frames where the model says the hold is above `max_imu_gap` (0.05 s, plus 1e-6). Each frame of H goes to the first class that matches:
  1. C1: no pose returned (model artefact).
  2. C2: a pose with a changed `reset_count` (not integrated from the last pose; model artefact).
  3. C3: the hold on upstream's real queue is at most `max_imu_gap` + 1e-6 (the stream and the queue differ; model artefact).
  4. C4: uncovered (the queue ends before the scan end) with a real hold above the limit. The oracle before the INCOMPLETE hold check did not judge these.
  5. C5: covered, with a real hold above the limit, flagged by the probe oracle.
  6. C6: anything else (an oracle bug).
- **Pass line**: every frame of H is in exactly one class and C6 = 0.
- **Predictions (written before the first run)**:
  - C6 = 0.
  - Among the frames of H that the earlier, covered-only oracle did not flag (H minus C5), C4 is the largest class and holds at least half of them.
  - Item 4: all three assertions hold on current main: no pose integrated across a hold above `max_imu_gap` (covered and uncovered), LOST within `imu_gap_reset_max` + 2 frame periods of frame time after the jump, `hold_check_trips() == 0`.
  - No prediction is made for the size of H.

## Results

- **Run**: `test_replay_runner` in Docker (amd64, `glim_localization:main-4f81643`), 10 chunks of 10 seeds (`Seeds/ReplayRunnerRandomStreamsTest.EveryFrameTheStreamModelFlagsFallsInExactlyOneClassAndNoneIsAnOracleBug`). 100 streams, 13 frames each (the frames from 3.8 s to 5.0 s), 1300 frames in all. 8113 is not reproduced: this stream set is not the earlier one.
- **Counts** (sum over the 10 chunks):

| H | C1 | C2 | C3 | C4 | C5 | C6 |
|---|----|----|----|----|----|----|
| 224 | 0 | 31 | 0 | 136 | 53 | 4 |

  The classes add up to H (31 + 136 + 53 + 4 = 224): every frame is in exactly one class.
- **Predictions against results**:
  - C6 = 0: wrong. C6 = 4, in 4 of the 100 streams (seeds 60, 67, 86, 95; chunks 0, 5, 6, 7). The pass line "C6 = 0" is not met.
  - C4 is the largest class among the frames of H the covered-only oracle did not flag (H minus C5 = 171): right. C4 = 136 of 171 (80 %), and C2 is next with 31.
  - Item 4: right, see below.
- **The 4 C6 frames**: all four are poses with no real hold at all, that is the module had no last pose to integrate from (`frames` empty) while `reset_count` did not change in this call. This is the first pose after a reset that was applied at an earlier frame, which the classes of the plan have no place for (C2 requires `reset_count` to change in the same call). The first one is the frame at 4.500 s of seed 60 (`reset_count` 3). The source supports this reading: `apply_pending_reset` clears `frames` and increments `reset_count` in the same `insert_frame`, so an empty `frames` with an unchanged count means the reset frame itself returned no pose, and the next pose is the C6 frame. It does not look like an oracle that misses a real integration, because the oracle has no last pose to measure from there, but the plan's rule stands: C6 > 0 is recorded, and by the plan the oracle change is the next PR. Changing the classes instead would move the pass line after the result, so it needs a new rule posted on #8 first. The test checks that C6 has exactly this form, and that the classes agree with the probe oracle's count; both guard the classifier's own consistency only, because the probe oracle and the classes read one hold measure. They hold by construction and do not detect a fault in the module or in the oracle.
- **Outside H**: the probe oracle flags 8 integrations above the limit (7 covered, 1 uncovered) in frames the stream model does not put in H, so H is not a superset of what the oracle flags. In all: 53 + 7 = 60 covered and 136 + 1 = 137 uncovered integrations above the limit with the policy off. The test checks that the classes and the oracle's own count agree (C5 plus the covered ones outside H, C4 plus the uncovered ones outside H). Why the model misses these 8 was not traced (the model ignores resets and takes frames in call order, so replayed old frames and resets are the likely cause).
- **Item 4** (`AForwardJumpThroughTheAsyncWrapperIntegratesNoHoldAndGoesLostWithinTheResetLimit`): all three assertions hold on current main. No pose is integrated across a hold above `max_imu_gap` (covered `max_hold` and uncovered `max_uncovered_hold` at most 0.05 s, and no result is stamped after the jump). The state is LOST, and the first frame that found it LOST is within `imu_gap_reset_max` + 2 frame periods after the jump. `hold_check_trips() == 0`. The wrapper release was not tested before; the existing `AForwardJumpThroughTheAsyncWrapperFailsClosed` checks LOST, `reset_count` 0 and no pose after 4.0 s, and not the oracle values, the LOST latency or the trip count.
- **Local mutants** (reverted, none committed):
  - Item 4, source: 5 rejected stamps never go LOST (`kImuFaultRejects` 100000): not caught, by either test. The gap policy goes LOST on the 1000 s hole 0.5 s later ("IMU gap of 1000.010 s exceeds 0.500 s"), so the two layers cover each other.
  - Item 4, source: the same, and the gap policy never goes LOST (both `gap_longest_ > imu_gap_reset_max` tests off): caught (the new test fails on the state and on the first LOST frame, and so does the old one).
  - Item 4, source: the same as the first, the gap detection off, and the hold check limit raised to 1e9: caught (the smoother throws on the 1000 s hold and the test binary aborts).
  - Item 5, test: the oracle flag threshold raised by 0.1 s: caught in 10 of 10 chunks (C6 frames with a real hold).
  - Item 5, test: C4 and C5 conditions swapped: caught in 10 of 10 chunks (the cross-check with the oracle's count).
  - Item 5, test: the C2 class removed: caught in 9 of 10 chunks (the tenth has no C2 frame).
- **Run time**: the classifier takes about 1.0 to 1.2 s per chunk, 10.6 s for the 10 chunks (spread over ctest jobs), the item 4 test 0.25 s. Memory is as for the existing random streams test.
- **Not verified**: `scripts/ci.sh` was not run (no local CI); the new tests ran only as the `test_replay_runner` binary, in amd64 Docker. The 10 existing instances of the random stream suite (one parameterized test over 10 chunks) pass with the refactored stream generator.
- **Open** in [#8](https://github.com/atinfinity/glim_localization/issues/8): C6 = 4 (by the plan, the oracle change is the next PR; a change of the classes needs a new rule posted on #8 first), the 8 frames outside H, and the remaining items of the plan.
