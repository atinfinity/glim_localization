# Pair a frame with its status by frame id ([#10](https://github.com/atinfinity/glim_localization/issues/10))

- **Change**: `FrameEstimate` carries `frame_id` (`EstimationFrame::id`, set in `EstimateBridge::add_frame`; -1 = not given). `LocalizationPublisher::on_status` publishes the stored frame only when the stamp and the frame id both match. At the same stamp with another id the stored frame is dropped and counted in `unpaired_frames()`; `~/status` and `/diagnostics` are still published. No `.msg` or `.srv` change.
- **Decisions**: the reset count is not part of the key (a reset status already drops the stored frame and comes before the frames of the new run). The stamp-0 stamping of a reset status before any time is known is kept: the reset's `min_stamp` may be far ahead (a held R1 pose), and using it would put a wall-clock stamp into `~/status` under `use_sim_time` without `/clock`. It is pinned by a test and one DESIGN sentence.
- **Verification** (Docker, arm64, image `glim_localization:main-4f81643`, the core and `build_colcon.sh` built on this tree):
  - New tests: `StatusOfAnotherFrameAtTheSameStampDoesNotPublishThePendingFrame`, `FrameWithoutAnIdPairsByStamp`, `ResetStatusBeforeAnyTimeIsKnownIsStampedZero` (`test_localization_publisher`) and `FrameCarriesItsIdSoThatAStatusOfAnotherFrameDoesNotPairWithIt` (`test_estimate_bridge`, through `EstimateBridge::add_frame` and `add_status`; checked by `unpaired_frames`, not by a published pose). First run: `test_localization_publisher` 39 passed, `test_estimate_bridge` 3 passed.
  - Mutations, each applied to the source, rebuilt and run, then restored with `git checkout`:
    - id comparison removed (`if (true)`): `StatusOfAnotherFrameAtTheSameStampDoesNotPublishThePendingFrame` and the bridge test fail.
    - `-1` treated as an id (`frame_id == status.frame_id`): `FrameWithoutAnIdPairsByStamp` fails, with 24 other publisher tests that feed frames without an id (each waits out the 10 s timeout; counted in review, the first count of 17 was too low).
    - `~/status` not published at header stamp 0: `ResetStatusBeforeAnyTimeIsKnownIsStampedZero` fails.
    - reset status stamped with `status.stamp`: `ResetStatusBeforeAnyTimeIsKnownIsStampedZero` fails, with `ResetStatusIsStampedWithTheLastFrameStamp` and `ResetStatusWithZeroStampIsNotAFrameTime`.
    - `estimate.frame_id = ...` removed in `EstimateBridge::add_frame`: the bridge test fails; the publisher tests pass.
  - After restoring, `build_colcon.sh` and the full `scripts/test_colcon.sh` on the final tree: PASS, 29 of 29 ctest tests (gtests, launch tests and linters). A first full run failed `cpplint` on three doc-comment lines over 100 characters in `localization_publisher.hpp`; they were reflowed and the run repeated.
  - Not run: `scripts/ci.sh`, the core tests, amd64, CUDA.
  - `test_estimate_bridge` and `test_r2_single_instance` ran but were missing from the lists of `scripts/test_colcon.sh` that fail a run in which a test disappears; added after the run above, so checked by CI only.
- **Open**: integer-nanosecond stamps end to end are not done.
