# IMU gap: the integrations outside H and a stall in the async wrapper ([#8](https://github.com/atinfinity/glim_localization/issues/8))

The rule was posted before any run: [frozen rule "outside-H trace and wrapper stall"](https://github.com/atinfinity/glim_localization/issues/8#issuecomment-7497057692). Lines do not move after a run.

- **Change**: test-only, in `glim_localization/test/test_replay_runner.cpp`. No source change, no GLIM change.

## Method

- **Part 1, trace**: `ReplayRunnerRandomStreamsTest.EveryFrameTheStreamModelFlagsFallsInExactlyOneClass` (seeds 1 to 100, `on_imu_gap: off`). `ProbeOdometry` records, for every frame the oracle flags and the stream model does not, the module's reference (`frames.back()->stamp` before the call), the model's last pose stamp, the real and the model hold, `covered`, the oracle's largest interval (a, b) (the first one if two are equal), and whether a fed stamp lies in (a + 1e-9, b - 1e-9). First match: T1 (references differ by more than 1e-9; a module with a pose and a model without one counts as different), T2 (same reference and a fed stamp inside (a, b)), T3 (anything else). The test asserts that each frame is in exactly one class and that T3 = 0, and prints one line per frame with seed, stamp, class, both references, both holds, covered, (a, b) and whether the reference stepped back. "Stepped back" is read from the published pose stamps of the run: the pose before the last pose with the reference's stamp has a later stamp. It is printed only. C1 to C6a and their asserts are unchanged.
- **Part 2, stall**: two new tests through `AsyncOdometryEstimation` with `ProbeOdometry`, `perturbed_start_params()` (policy `reset`, `max_imu_gap` 0.05 s, `imu_gap_reset_max` 0.5 s), the synthetic dataset (IMU 100 Hz, scans without duration). IMU samples with a stamp in (4.035, 4.025 + D) are never inserted. S1: D = 0.3 s, k = 3 frames (4.1 to 4.3 s). S2: D = 0.8 s, k = 8 frames (4.1 to 4.8 s). The frames up to 4.0 s and the IMU up to 4.03 s are inserted and the test waits for `workload() == 0`; then the k frames are inserted without IMU and the test waits for `workload() == k` (30 s deadline, a deadline fails the test, no sleep as a check); then the rest is fed and the test calls `join()`. Pass lines are those of the rule.

## Predictions (written before the run)

- Part 1: 8 frames as before (7 covered, 1 uncovered). T1 = 0, T2 = 8. In every T2 frame the reference stepped back. The last two are predictions only.
- Part 2: all lines hold on current main. S1 has 4 or 5 frames without a pose. `incomplete_drops()` is 0 in both cases (reported, not a pass line).

## Results

Run: `test_replay_runner`, `Seeds/ReplayRunnerRandomStreamsTest.*` (10 chunks) and the two stall tests, Docker arm64 (CPU, `BUILD_WITH_CUDA=OFF`). All 22 tests passed on the first run.

### Part 1

- **Pass line met on arm64**: 8 frames outside H, each in exactly one class, T1 = 0, T2 = 8, T3 = 0. C1 to C6a are unchanged (chunk sums as in [the C6a entry](2026-12-07-imu-gap-oracle-c6a.md): H 224, C2 31, C4 136, C5 53, C6a 4, C6 0).
- 7 covered, 1 uncovered. In all 8 the reference stepped back (the pose before it has a later stamp).

| seed | stamp (s) | class | reference (s) | holds: real / model (s) | covered | interval (a, b) | stepped back |
|---|---|---|---|---|---|---|---|
| 70 | 4.5 | T2 | 3.52127209 | 0.6887 / 0.01 | yes | (3.52127209, 4.21) | yes |
| 2 | 4.5 | T2 | 4.12233884 | 0.1877 / 0.01 | yes | (4.12233884, 4.31) | yes |
| 62 | 4.8 | T2 | 4.22820086 | 0.2818 / 0.01 | yes | (4.22820086, 4.51) | yes |
| 3 | 4.3 | T2 | 4.01835055 | 0.0916 / 0.01 | yes | (4.01835055, 4.11) | yes |
| 5 | 4.4 | T2 | 4.13357744 | 0.0764 / 0.01 | yes | (4.13357744, 4.21) | yes |
| 46 | 4.5 | T2 | 3.50708294 | 0.7029 / 0.01 | yes | (3.50708294, 4.21) | yes |
| 17 | 4.8 | T2 | 4.16805985 | 0.4419 / 0.01 | yes | (4.16805985, 4.61) | yes |
| 69 | 4.5 | T2 | 2.99829727 | 1.3117 / 0.02 | no | (2.99829727, 4.31) | yes |

In every frame the model's last pose equals the module's reference (to the 6 digits the print shows; the test checks 1e-9). The cause reads as predicted: a replayed older frame got a pose with the policy off, so the module's reference is that older frame, the IMU samples after it are in the fed stamps, and the model's hold is one sample interval; upstream integrated across the long interval (a, b).

### Part 2

| | S1 (D 0.3 s, k 3) | S2 (D 0.8 s, k 8) |
|---|---|---|
| workload during the stall | 3 | 8 |
| results while stalled | one per frame up to 4.0 s, none later | same |
| after `join()`: results / frames, workload | 121 / 121, 0 | 121 / 121, 0 |
| `max_hold`, `max_uncovered_hold`, `hold_check_trips()` | within 0.05 + 1e-6, 0 | same |
| `reset_count`, reason, state | 1, IMU_GAP, never LOST | 0, LOST |
| frames after 4.0 s without a pose | 3 | 80 |
| last frame has a pose | yes | no (LOST to the end) |
| first frame that finds LOST | none | 4.1 s |
| `incomplete_drops()` | 0 | 0 |

All pass lines hold. S1: the three frames inside the hole are dropped (IMU gap of 0.3 s), then the pose is reset. S2: no pose after 4.03 s.

### Predictions against results

- Part 1: 8 frames, 7 covered and 1 uncovered: right. T1 = 0, T2 = 8: right. The reference stepped back in every T2 frame: right.
- Part 2: all lines hold on current main: right. **S1 has 4 or 5 frames without a pose: wrong**, it has 3 (exactly the frames inside the hole; the frame after the resume has a pose). `incomplete_drops()` is 0 in both cases: right.

### Local mutants (on the test, reverted, none committed)

8 run; 6 killed, 2 survived.

- Killed: T2 never matches (14 tests fail); the T2 epsilon widened from 1e-9 to 0.3 s (8 fail); the hole not applied (the frames are released at once, the stall lines fail); S1 expecting the S2 outcome (2 fail); the wrapper run with `on_imu_gap: off` (4 fail); the wait deadline set to 0 s (4 fail: a deadline fails the test).
- Survived: the T1 branch dropped. T1 = 0 on these streams, so no frame is classified differently; T1 is covered by the printed counts only. Survived: the wait for `workload() == k` replaced by no wait. The k frames are in the input queue as soon as they are inserted, so `workload() == k` already holds; the wait does not prove that the wrapper thread has looked at the frames, which is the limit of a check without sleeping (the plan for this test excludes a sleep-based negative check; the frozen rule does not mention it). The line that the wrapper returned no result for them is therefore weaker than the line that it returned all of them afterwards.

### Time

The two stall tests take 0.76 s and 0.36 s. The changed random-stream test is unchanged within noise (0.93 to 1.15 s per chunk).

### Not verified

amd64 (CI only; `ctest --output-on-failure` does not print a passing test, so the per-frame table is arm64 only), `scripts/ci.sh`. The 8 frames and T2 = 8 are arm64 counts; on amd64 the pass line (T3 = 0) is what the CI checks.

### Open

[#8](https://github.com/atinfinity/glim_localization/issues/8): nothing left in this entry; the issue's close decision is the owner's.
