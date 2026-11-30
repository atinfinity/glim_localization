# Inlier ratio against pose error: what the simulation says about `degraded_inlier_ratio` ([#9](https://github.com/atinfinity/glim_localization/issues/9))

- **Change**: results of `sim/scripts/calibrate_degraded.py` ([#110](https://github.com/atinfinity/glim_localization/pull/110)) on the stored runs of the suites `offsets`, `mapchange` (run 3) and `drops`, and a short section "Degraded threshold" in `docs/sim_eval.md`. No code and no config change. The default of `degraded_inlier_ratio` stays **0.3**.
- **Decisions**:
  - **The default stays 0.3, and the simulation does not support a change.** The tool needs at least 100 good and 100 bad frames and bad frames from both `offsets` and `mapchange`. `mapchange` has 0 bad frames in all 7 variants, so the tool answers `insufficient` (exit 1) and prints no threshold table and no interval. Nothing was fitted, and no threshold was scored by hand outside the tool.
  - **Why the evidence is insufficient.** All bad frames that count come from one source, `offsets` (6223). Those runs start from offset initial poses on the true map (the suite lists 29 wrong convergences); the share of bad frames that are not wrong convergences was not examined. The second source has two questions. A false DEGRADED (a changed map lowers the ratio of frames whose pose is still good) is covered for these maps by the 4172 good frames of the seven variants: even `walls_only_two` (`changed_share` 0.3430: the share of scan points further than 0.2 m from the map, measured at the ground truth poses) keeps all 596 frames good, with a lowest ratio of 0.623. A missed bad frame (a wrong pose on a changed map) has no data, because the `mapchange` runs have no bad frame. No scoring was done outside the tool for `offsets` or `drops` (the tool withholds its threshold table when the evidence is insufficient). None of this shows that 0.3 is right.
  - `drops` has 76 bad frames. They do not count for the two-source rule, because the runs reuse the baseline's scans, and no statement is made about them.
  - **Baseline.** `mapchange/base_a` (596 frames, all good, lowest ratio 0.952) is counted once, from `mapchange` (fixed order mapchange, drops, offsets). The candidates `drops/base_a` and `offsets/exact` are listed and not counted; the trajectories of `mapchange/base_a` and `drops/base_a` are byte-identical.
  - **Provenance of `offsets`.** The `offsets` results record no `code_commit`, `core_tree` or thread count; the tool shows "not recorded". The code of these runs is not a commit in the history: [the offset sweep entry](2026-11-30-sim-offset-sweep.md) says run 2 and `boundary_full` used a pre-review state of the second commit that is not in the history. Stated here, not recorded by the runs: the stored files date from 2026-11-30 20:55 to 21:00 (local time), before the branch was rebased (`10c6cf1`, the base of the `mapchange` runs, is dated 22:23), and the suite code changed in between. The core tree at the runs was `f2bc67ef`, the core tree of `10c6cf1` is `6d695cb7` (the `core_tree` of `mapchange` and `drops`); `git diff f2bc67ef 6d695cb7` changes only `test/CMakeLists.txt` and `test/test_bias_observability.cpp`, so the localizer source is the same. The thread count is read from the config: `config_sha256` a4614ba7... is equal in all three `results.json`, and `threads.rewritten` of `mapchange` and `drops` shows that their one-thread config replaced `num_threads` 2 (and `init_yaw_search_num_threads` 0), so the `offsets` runs used 2 threads. `mapchange` and `drops` record the one-thread config and `core_tree` 6d695cb7dcfd, so the tool did not refuse to pool; the code of `mapchange` is `d416143a634b`, that of `drops` `659099eabc6c` (a commit that may no longer exist, see [the drops entry](2026-11-30-sim-drops.md)).
  - **Skipped rows break a streak.** The tool counts every estimated row that is not `INITIALIZING` (this includes 5 `LOST` rows of `offsets` with ratio 0). For the "5 frames in a row" rule, any other row (start search, frames after a reset, no estimate) resets the count and ends a bad episode, so five new frames are needed after one. How the monitor treats such rows was not compared with this rule.
  - **One world, one machine.** One recording of one room (`sim_eval_room`), dataset `f5419d41...`, one trajectory of 60 s, aarch64 (Docker on one machine). The ratios of this scene are 0.95 and higher at the truth; no distortion, bias or moving object. Nothing here transfers to a real sensor without the same statistic from real data.
  - Not done: a threshold table by `--allow-mixed-code` or by renaming a source; the tool's refusals are not worked around.
- **Verification**: host, `python3 sim/scripts/calibrate_degraded.py --source offsets=<offsets run>/scenarios/offsets --source mapchange=<mapchange run>/scenarios/mapchange --source drops=<drops run>/scenarios/drops --gt <mapchange run>/dataset/traj_gt.txt --out <dir>` on commit `ec608c0` (the tool uses the standard library only; it was run with `uv run` and the three packages, which it does not need); exit 1, status `insufficient`. All three `results.json` carry `dataset_sha256` f5419d41...; the three `dataset/traj_gt.txt` are byte-equal. Tables and the source of every number follow the list.
- **Open**:
  - A threshold needs bad frames from a map change that the localizer actually tracks badly, and the same statistic from real recordings, not only from this simulated room. Until then 0.3 stays as it is. For the seven tested maps the lowest ratio of any frame is 0.623, but those frames are all good and say nothing about bad ones; 0.3 is not a calibrated value.
  - Other trajectories and seeds, the second larger world, moving objects, and drops through the ROS nodes are not covered ([#9](https://github.com/atinfinity/glim_localization/issues/9) stays open for them).

## Tables

| source | threads | code_commit | runs | initializing (apart) | usable | good | bad | left out |
|---|---|---|---|---|---|---|---|---|
| offsets | not recorded (2 from the config) | not recorded (pre-review state, core tree f2bc67ef stated) | 83 | 584 | 19166 | 12940 | 6223 | 3 |
| mapchange | one-thread config | d416143a634b | 7 | 28 | 4172 | 4172 | 0 | 0 |
| baseline (`mapchange/base_a`) | one-thread config | d416143a634b | 1 | 4 | 596 | 596 | 0 | 0 |
| drops | one-thread config | 659099eabc6c | 37 | 196 | 16626 | 16549 | 76 | 1 |
| total | | | | | 40560 | 34257 | 6299 | 4 |

Per map variant (all frames good, 0 bad; ratio of the replayed frames):

| variant | changed_share | pierced_share | min | p5 | median |
|---|---|---|---|---|---|
| same | 0.0000 | 0.0005 | 0.952 | 0.962 | 0.975 |
| no_island | 0.0862 | 0.0000 | 0.937 | 0.949 | 0.967 |
| no_objects | 0.1897 | 0.0000 | 0.744 | 0.764 | 0.812 |
| added6 | 0.0000 | 0.1629 | 0.957 | 0.965 | 0.991 |
| no_objects_added6 | 0.1869 | 0.1628 | 0.810 | 0.822 | 0.877 |
| no_east_wall | 0.0132 | 0.0004 | 0.925 | 0.940 | 0.977 |
| walls_only_two | 0.3430 | 0.0000 | 0.623 | 0.662 | 0.710 |

Every number is in `calibration.md` and `calibration.json` of that run, which come from `results.json`, `runs/<name>/frames.csv` and `traj_localization.txt` of the three suites. The join had 0 frames without a pose line and 0 pose lines without a frame in every source. Not run in CI and not rerun for this entry (no replay).
