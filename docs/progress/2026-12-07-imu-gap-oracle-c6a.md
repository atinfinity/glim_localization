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
  - On amd64, H and C1 to C5 are 224, 0, 31, 0, 136, 53: **not checked**. amd64 was not run here, and the CI log cannot settle it: `ctest --output-on-failure` does not print the output of a passing test. The arm64 counts equal these numbers. The CI job `build-and-test` does run this test on amd64, so the pass line (C6 = 0) and the C6a form check hold there when it is green.
  - A difference between architectures does not fail the run (the pass line is C6 = 0). None is seen on arm64; the amd64 counts are not known.
- **Form check**: after the review, the test counts the C6a frames of the rule's form (a pose, no last pose so no real hold, `reset_count` unchanged) apart from the class condition, and asserts that this count equals the C6a count, as the old C6-form check did for C6. It asserts only the rule's definition of C6a and adds no pass line. Rerun on arm64, all 10 chunks: same counts, 20 tests passed.
- **Local mutants** (on the test, reverted, none committed): 7 in all, 2 killed, 5 survived.
  - Killed: C6a dropped (`else if (false)`), 4 of 10 chunks fail (0, 5, 6, 7).
  - Killed: C6a without the "no last pose" condition and C5 narrowed (`&& false`) so that C5 frames fall through to C6a: the form check fails in several seeds (10, 40, 50, 60, 90, ...).
  - Survived: C6a without the "no last pose" condition alone. This is equivalent on these streams: after C5 no frame is left over (C6 = 0 without C6a, except the four C6a frames, which have no real hold), so the wider condition takes the same frames, and the form check holds. The form check guards the case where a frame with a real hold would reach C6a (the killed mutant above).
  - Survived: C6a without the `reset_count` condition. C2 comes first, so the order implies it.
  - Survived: C6a placed before C2. No C2 frame has an empty `frames` in these streams.
  - Survived: C6 assert removed. C6 is 0 anyway.
  - Survived: C6a dropped and the C6 assert removed. The sum check and the C6-form check accept those frames as C6, so the C6 = 0 assert is the only check that would catch it, and it is the one removed.
  - C6a = 4 is not asserted (the pass line does not ask for it); it is checked here by the printed counts.
- **Not verified**: amd64 (CI only), `scripts/ci.sh`.
- **Open** in [#8](https://github.com/atinfinity/glim_localization/issues/8): the 8 integrations the probe oracle flags outside H (7 covered, 1 uncovered), not traced, and the other items of the plan.
