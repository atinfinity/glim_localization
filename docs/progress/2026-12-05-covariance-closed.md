# Covariance rule closed as a documented limitation ([#262](https://github.com/atinfinity/glim_localization/issues/262))

- **Decision**: stop. #262 closes as not planned, a documented limitation like [#170](https://github.com/atinfinity/glim_localization/issues/170). The publishing PR (PR D) is not written. PRs A to C stay as record-only tools behind `estimate_covariance` (default false). No new rule is written.
- **Numbers**: [the rule runs](2026-12-05-covariance-rule-runs.md). The rule before any run: [the record entry](2026-12-05-covariance-record.md).

> [!NOTE]
> Nothing is published. No node sets a covariance from the smoother, and the diagonals in [ROS 2](../ros2.md#pose-and-twist-covariance) stay operator values.

## Reasons

- The first comment on the issue fixed this outcome before any run: PR D ships only if L1 to L5 pass, otherwise the issue closes as a documented limitation.
- Another scene, chosen so that the plain run stays within the stop bound, would be chosen by its result. That moves the pass line after the data.
- The stop is not a technicality. In the plain scene the pose is 13 to 70 m wrong while the state is TRACKING. A covariance inflated along the axis would pass the NEES line and tell an EKF nothing it can use: the defect is in the estimate, not in its reported uncertainty. The 265x gap is a real finding, but it is a detector result, and the rule did not test acting on it.
- Reopening needs data not read here (the #168 recordings, never run, or real data) and a rule posted before that data is read. That is a new issue.

## What stays

- PRs A to C: `estimate_covariance` (off by default) records the smoother marginal and the effective point counts in the replay `frames.csv` only ([replay](../replay.md)).
- `s` = 12.285 and the threshold 15.62 are measurements of one scene, not defaults. Neither goes into a config.

> [!WARNING]
> Do not read `s` or the threshold as tuning values. They were calibrated on one synthetic scene and the rule that used them did not pass.

## What was never run

- The L4 threshold lines (the stop came first).
- The hard case on the #168 recordings.
- L6.
- The twist NEES.
- The Jetson measurement.
- The ROS half of L1.

## Correction to the result entry

The [result entry](2026-12-05-covariance-rule-runs.md) says that the amendment states the 5 m stop. It does not: the amendment on the issue (comment 7437020415) has no such line (checked with `gh issue view 262 --comments`). The stop was written before any run, in the "Open" list of [the record entry](2026-12-05-covariance-record.md): "Stop if the plain x error is over 5 m inside the window". The verdict does not change.

## Reopening

Only with data not read here and a rule posted before that data is read, in a new issue.
