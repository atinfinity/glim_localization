# frames_without_gyro in the status ([#286](https://github.com/atinfinity/glim_localization/issues/286))

- **Change**: `~/status` has a new last field, `int32 frames_without_gyro`, and `/diagnostics` has the value `frames_without_gyro` (as text). It counts the frames that were not published because the IMU data had no gyro sample near their stamp (an IMU gap, or a frame handled more than 30 s behind the newest IMU sample, see [2026-12-06-gyro-horizon.md](2026-12-06-gyro-horizon.md)). Until now the count was only in the log and in the stopping summary. A frame refused this way has no status of its own, so the count shows in the next status of any kind (paired, unpaired, reset, LOST). `pose_age` and `input_backlog_drops` keep their position; the new field is appended.
- **Design**: the publisher holds the count (`std::atomic<size_t>`, no lock). `EstimateBridge::add_frame` calls the new `LocalizationPublisher::note_frame_without_gyro()` in its rejection branch. The publisher does not read the count through a lookup lambda into the bridge, as it does for `input_backlog_drops`: the bridge calls the publisher while it holds its `mutex_`, and `EstimateBridge::frames_without_gyro()` takes the same mutex, so a lookup would deadlock. The bridge keeps its own counter for the stopping summary. A new publisher is made at each attach, so the count starts again from 0 after a detach and an attach, with no code for it. The value saturates at `INT32_MAX` in the message, as `input_backlog_drops` does.
- **No diagnostics level**: a level needs its own rule (what count is a warning depends on the IMU rate and the queue bound). The value is there to be read. The level and the message are the same with 0 and with 7 noted frames (tested).
- **No launch test**: the host timing that would be needed to make a frame 30 s late is not reproducible, as decided in the #286 design. The bridge test with a real publisher covers the path.

## Verification

Docker (Ubuntu 24.04, ROS 2 Jazzy, arm64 image on the development Mac, shared with other sessions): `scripts/build_core.sh` with the core tests skipped, then `scripts/build_colcon.sh`. The pass lines were fixed before the first run.

- `test_localization_publisher`: 73 of 73 passed (3 new). With no note every status has 0, and after 3 notes the paired, unpaired, reset and LOST statuses all have 3, with the same number as text in `/diagnostics`; a further note gives 4. The count saturates at `INT32_MAX` (the test notes 2^31 times, about 4 s). The diagnostics level and message are identical with 0 and with 7 notes, for TRACKING, DEGRADED and LOST.
- `test_estimate_bridge`: 7 of 7 passed (1 new, with a real publisher and an observer on `~/status` and `~/pose`). 100 Hz IMU from 0.0 to 35.0 s, frames at 1.0 s and 5.5 s, each followed by its status: the status at 1.0 s has count 1 and no pose is published for it, the status at 5.5 s has count 1 and its pose is published. After a detach and an attach again the first status has count 0.
- `scripts/test_interfaces.sh` passed: it pins the new last field in the full message text, and the C++ and Python consumers round-trip it.
- Linters of `glim_localization_ros2` 9 of 9 (copyright, cppcheck, cpplint, cpplint_derived, flake8, lint_cmake, pep257, uncrustify, xmllint) and of `glim_localization_msgs` 3 of 3. The first run of uncrustify found one continuation line in the new bridge test; it was rewritten and the linters were run again before the commit.
- Not run here: the launch tests (they read no `frames_without_gyro`); CI runs them.

Mutants (each applied alone, rebuilt with `build_colcon.sh`, the two unit test binaries run, then restored with `git checkout`; the Python sed of the first attempt for 1, 2 and 6 did not change the file on the Mac's BSD sed, so they were redone with a Python script and the change was checked with `git diff --stat`):

| # | Mutant | Result |
| --- | --- | --- |
| 1 | the note is not called | killed by `FramesWithoutGyroReachTheStatusAndAFreshAttachStartsAtZero` |
| 2 | the note is also called for a served frame | killed by `FramesWithoutGyroReachTheStatusAndAFreshAttachStartsAtZero` (the 5.5 s status would have count 2) |
| 3 | the status reads a constant 0 | killed by `FramesWithoutGyroAreZeroUntilNotedThenInEveryStatus`, `FramesWithoutGyroSaturateAtInt32Max` and the bridge test |
| 4 | the diagnostics key is dropped | killed by `FramesWithoutGyroAreZeroUntilNotedThenInEveryStatus` and `FramesWithoutGyroSaturateAtInt32Max` |
| 5 | the saturation is removed | killed by `FramesWithoutGyroSaturateAtInt32Max` |
| 6 | the note is called twice | killed by `FramesWithoutGyroReachTheStatusAndAFreshAttachStartsAtZero` |

Mutants 1, 2 and 6 are killed by the bridge test only: the publisher tests call `note_frame_without_gyro()` themselves, so the call site in the bridge is covered by that one test.

- **Docs**: `docs/ros2.md` (the `~/status` row, the `/diagnostics` row, the bounded latency list) and the #286 paragraph of `docs/DESIGN.md`.
- **Open**: CI on amd64 and arm64. The second queue-bound session reads `without_gyro` from the stopping summary, so it does not depend on this change.
