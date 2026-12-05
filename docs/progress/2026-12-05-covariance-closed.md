# Covariance rule closed as a documented limitation ([#262](https://github.com/atinfinity/glim_localization/issues/262))

- **Decision**: stop. [#262](https://github.com/atinfinity/glim_localization/issues/262) closes as not planned, a documented limitation like [#170](https://github.com/atinfinity/glim_localization/issues/170). The publishing PR (PR D) is not written. PRs A to C ([#266](https://github.com/atinfinity/glim_localization/pull/266), [#265](https://github.com/atinfinity/glim_localization/pull/265), [#267](https://github.com/atinfinity/glim_localization/pull/267)) stay as record-only tools; the result entry came with [#268](https://github.com/atinfinity/glim_localization/pull/268). No new rule is written.
- **Numbers**: [the rule runs](2026-12-05-covariance-rule-runs.md). The rule before any run: [the record entry](2026-12-05-covariance-record.md).

> [!NOTE]
> Nothing is published. No node sets a covariance from the smoother, and the diagonals in [ROS 2](../ros2.md#pose-and-twist-covariance) stay operator values.

## Reasons

- The first comment on the issue fixed this outcome before any run: PR D ships only if L1 to L5 pass, otherwise the issue closes as a documented limitation.
- Another scene, chosen so that the plain run stays within the stop bound, would be chosen by its result. That moves the pass line after the data.
- The stop is not a technicality. In the plain scene the x error is 5.37 to 70.1 m (seed 1) and 13.3 to 69.1 m (seed 2) over the window; in seed 1 every frame is TRACKING or INITIALIZING with a pose. A covariance inflated along the axis might pass the NEES line (not evaluated), but the estimate itself is tens of metres off: a setup the runs assumed (the 5 m stop of the record entry) does not hold. The 265x gap is a real finding, but it is a detector result, and the rule did not test acting on it.
- Reopening needs data not read here (the [#168](https://github.com/atinfinity/glim_localization/issues/168) recordings, never run, or real data) and a rule posted before that data is read. That is a new issue.

## What stays

- PRs A to C: with `estimate_covariance` (off by default), the smoother marginal and the effective point counts are filled into the core `LocalizationStatus` and recorded in the replay `frames.csv` ([replay](../replay.md)). No ROS node publishes them.
- `s` = 12.285 and the threshold 15.62 are measurements on synthetic scenes (`s` from one run, the threshold from four feature runs and one plain run), not defaults. Neither goes into a config.

> [!WARNING]
> Do not read `s` or the threshold as tuning values. They were calibrated on synthetic scenes and the rule that used them did not pass.

## What was never run

- The L4 threshold lines (the stop came first).
- The hard case on the [#168](https://github.com/atinfinity/glim_localization/issues/168) recordings.
- `sim_eval_room`.
- L6.
- The twist NEES.
- The Jetson measurement.
- The ROS half of L1.

## Correction to the result entry

The [result entry](2026-12-05-covariance-rule-runs.md) says that the amendment states the 5 m stop. It does not: the amendment on the issue ([comment](https://github.com/atinfinity/glim_localization/issues/262#issuecomment-7437020415)) has no such line (checked with `gh issue view 262 --comments`). The stop was written before any run, in the "Open" list of [the record entry](2026-12-05-covariance-record.md): "Stop if the plain x error is over 5 m inside the window". The verdict does not change: the stop was fixed before any run either way, so the L4 lines were not evaluated and L1 to L5 did not all pass.
