# IMU gap oracle: class C6a ([#8](https://github.com/atinfinity/glim_localization/issues/8))

The rule was posted before this run: [frozen rule "oracle class C6a"](https://github.com/atinfinity/glim_localization/issues/8#issuecomment-7477520219). The earlier result stays recorded as failed (C6 = 4, [2026-12-05-imu-gap-oracle-classes](2026-12-05-imu-gap-oracle-classes.md)); this entry is a new run under a new rule.

- **Change**: test-only, in `glim_localization/test/test_replay_runner.cpp`. No source change. Class C6a is added after C5 and before C6: a pose was returned, the module had no last pose to integrate from (`frames` empty), and `reset_count` did not change in this call. C1 to C5, the stream model, H, the threshold, the seeds and the chunks are unchanged. The test asserts the pass line (every frame of H in exactly one class, C6 = 0) and keeps the consistency checks with the probe oracle's count. It prints the per-chunk counts and the seed and stamp of every C6a frame.
- **Run**: `test_replay_runner`, `Seeds/ReplayRunnerRandomStreamsTest.*`, 10 chunks of 10 seeds, Docker arm64 (CPU, `BUILD_WITH_CUDA=OFF`). All passed.

| | H | C1 | C2 | C3 | C4 | C5 | C6a | C6 |
|---|---|----|----|----|----|----|-----|----|
| arm64, sum | 224 | 0 | 31 | 0 | 136 | 53 | 4 | 0 |

  Per chunk (H / C2 / C4 / C5 / C6a): 0: 30/7/13/9/1, 1: 21/5/13/3/0, 2: 8/0/4/4/0, 3: 15/2/10/3/0, 4: 23/4/13/6/0, 5: 28/4/16/7/1, 6: 29/2/19/7/1, 7: 18/1/13/3/1, 8: 32/3/22/7/0, 9: 20/3/13/4/0. C1, C3 and C6 are 0 in every chunk. Outside H (covered/uncovered): 7/1 in all, as before.
- **C6a frames**: seed 60 at 4.5 s, seed 67 at 4.8 s, seed 86 at 4.7 s, seed 95 at 4.9 s.
- **Pass line**: met on arm64. Every frame of H is in exactly one class (31 + 136 + 53 + 4 = 224) and C6 = 0.
- **Predictions against results**:
  - C6a holds exactly 4 frames, one each in seeds 60, 67, 86, 95, the first at 4.500 s of seed 60: right.
  - On amd64, H and C1 to C5 are 224, 0, 31, 0, 136, 53: not run here. amd64 runs only in CI (the per-chunk counts are in the CI log of `build-and-test`). The arm64 counts equal these numbers, so there is no difference to report from this side.
  - A difference between architectures does not fail the run: not applicable, none seen on arm64.
- **Local mutants** (on the test, reverted, none committed):
  - C6a dropped (`else if (false)`): killed, 4 of 10 chunks fail (0, 5, 6, 7).
  - C6a without the `reset_count` condition: survived. C2 comes first, so the condition is implied by the order; it documents the rule.
  - C6a placed before C2: survived. No C2 frame has an empty `frames`, so the two classes do not overlap in these streams.
  - C6 assert removed: survived on its own, because C6 is 0 and the C6a class takes the four frames. With C6a also dropped it survives too, because the sum check and the C6-form check both accept those frames as C6; the C6 = 0 assert is then the only check that would catch it, and here it is the one removed.
  - C6a without the "no last pose" condition: survived. After C5 only C6 frames remain, so the condition does not change any count; the C6 = 0 assert and the form check do not see C6a membership. C6a = 4 is not asserted (the rule's pass line does not ask for it); the prediction is checked in this entry by the printed counts.
- **Not verified**: amd64 (CI only), `scripts/ci.sh`.
- **Open** in [#8](https://github.com/atinfinity/glim_localization/issues/8): the 8 integrations the probe oracle flags outside H (7 covered, 1 uncovered), not traced, and the other items of the plan.
