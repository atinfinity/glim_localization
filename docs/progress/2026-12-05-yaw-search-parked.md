# The yaw search finding is parked until other real data ([#210](https://github.com/atinfinity/glim_localization/issues/210))

- **Change**: docs only. [#210](https://github.com/atinfinity/glim_localization/issues/210) stays open and waits for the next real-data route of [#5](https://github.com/atinfinity/glim_localization/issues/5). [ROS 2](../ros2.md#initial-pose-yaw-search) gets a warning on the first-scan rejection and its recourse, [DESIGN 5.3](../DESIGN.md#53-initialization-and-relocalization) marks the undeskewed first scan as a known limitation, and [status.md](../status.md#limitations) says that the follow-up is parked. No code, config or default changes: the 0.7 threshold and every search key stay as shipped.

## Decision

Deskewing the first scan before scoring is not added now, neither as a default nor as an opt-in key, and no new rule is posted on #210 now.

- **The frozen rule already answers it.** In every outcome of the [rule](https://github.com/atinfinity/glim_localization/issues/210#issuecomment-7414627553) "the defaults stay as shipped and item 3 is still required before item 4", and item 4 asks whether the threshold, or what the score measures, should change. Scoring a deskewed scan changes what the score measures. The result was O3 ("wait for item 3"), not O2, the only outcome that opened a tool PR ([entry](2026-12-05-yaw-search-start-stamps.md)). Writing deskew code now, or running the read stamps again with new code, would move the line after the result.
- **The evidence does not carry a change.** Prediction 3 missed: the first-frame deficit was 0.288 at 1.014 rad/s and 0.281 at 2.316 rad/s, so it does not follow the gyro rate, and nothing in those runs separates deskewing from anything else special about frame 0 ([entry](2026-12-05-yaw-search-start-stamps.md#what-this-cannot-show)). Deskewing stays the leading physical explanation, since frames 1 to 3 read within 0.04 of the tracked ratio. But a prediction written now for those stamps would be written knowing their ratios. A synthetic run with motion would only show that the code deskews, not that it removes the real rejection, and the 0.7 margin (right yaw 0.997 against a runner-up of 0.865 to 0.891, [#210](https://github.com/atinfinity/glim_localization/issues/210)) was set on scans without skew.
- **Waiting fails safe.** The failure is a rejection of a right pose (LOST until a pose is given again), never the acceptance of a wrong one. On that sequence four of five later starts were accepted, so sending the current pose again works as a recourse ([ROS 2](../ros2.md#initial-pose-yaw-search)). The relocalizer of [#3](https://github.com/atinfinity/glim_localization/issues/3) does not wait on this.

## State of the items of #210

| Item | State |
|---|---|
| 1. Search score against tracker ratio | Done: same function, level and points; the search and frame 0 differ from later frames in deskewing and pose ([entry](2026-12-05-yaw-search-start-stamps.md#item-1-search-score-against-tracker-ratio-code-reading)) |
| 2. Later start stamps | Done: O3, rejected at 598.552 s (0.485), accepted at the other four stamps (0.727 to 0.993) |
| 3. Other real data | No data yet: Odyssey Tunnel gave no usable map (gate M failed on both map runs, [entry](2026-12-05-odyssey-tunnel-gate-m.md)), so no yaw search ran there |
| 4. Threshold or what the score measures | Blocked on item 3 |

## Code facts for later

Read on main at `6999187`:

- `run_init_search` (`glim_localization/src/glim_localization/odometry/odometry_estimation_localization.cpp:816`) builds the cloud from the raw preprocessed points, with no deskewing.
- Deskewing needs the IMU samples during the scan (`stamp` to `scan_end_time`), not only those before it. **Not verified**: that the upstream IMU queue already covers the scan end when `run_init_search` runs.
- In general only a gyro-only deskew is possible (the velocity of a given pose is usually zero), and it can be done once in the body frame for all candidates.

## Reopening condition

A commitment, not a rule with predictions. When a route of #5 passes gate M, the #5 rule for that route carries the item 3 rows of #210, posted before any run:

> Item 3 of #210: at N start stamps on a fixed time grid of the query (fixed in the rule), `exact_nosearch`, `exact_search` and `yaw90_search` with the shipped search keys, reported per stamp as `scripts/yaw_search_starts.py` prints them (`r_tracked`, `r_first`, `r_search`, gyro, outcome). A second set of N stamps on the same grid, offset by half a step, is **held out**: not run and not read under this rule. It is used only by a later rule of #210 item 4 (the same scan scored with and without gyro deskewing, 0.7 unchanged), posted before any held-out run.

The held-out set lets item 4 be tested on unread real data without a third dataset. A scoring tool or a deskew change is opened only after item 3 is read, under that item 4 rule.

## Open

- [#210](https://github.com/atinfinity/glim_localization/issues/210): item 3 with the next real-data route of [#5](https://github.com/atinfinity/glim_localization/issues/5), then item 4.
