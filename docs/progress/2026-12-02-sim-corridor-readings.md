# Corridor world: the reading script ([#145](https://github.com/atinfinity/glim_localization/issues/145)), PR 2

- **Change**: `sim/scripts/corridor_readings.py` computes rule v1 of the [corridor entry](2026-12-02-sim-corridor.md#rule-fixed-before-the-first-recording) from finished runs: the offline replay (`replay`) or the benchmark runs of `bench_run.sh` (`bench`). Tests in `scripts/tests/test_corridor_readings.py` with synthetic runs; usage in [docs/sim_eval.md](../sim_eval.md#corridor). `compare_methods.py`, `bench_run.sh`, the recorder and the session driver are not changed. Rule v1, its thresholds and the phases are not changed.

## Decisions (before any host data)

- **The state behind "silent" for the node.** The benchmark records no state: `bench_recorder.py` writes `clouds.csv`, `poses.csv`, `traj.txt` and `resources.json`, and from `/diagnostics` keeps only the received count and the `num_tiles` summary. The node publishes no pose for a LOST frame (`LocalizationPublisher::publish_frame`) and does publish DEGRADED poses. So for a benchmark run, "silent" is: **at least 95 % of the clouds of B in `clouds.csv` got a pose in `traj.txt`** (same stamp within 1 ms; the phase of a cloud is the ground-truth x at its stamp). This sees LOST and not DEGRADED, so it can call a run silent that reported DEGRADED. It also counts a cloud that was dropped or not processed (lost in transport, skipped, the node behind) as "no pose", which errs toward "not silent"; that limit is written here before the session and stated beside the result. The baseline has no state; the same source applies to it. For the offline replay the source stays the `state` column of `frames.csv`, as the rule says.
- **Rejected**: recording the state from `/diagnostics` in `bench_recorder.py`. Diagnostics are published on every level change (WARN for DEGRADED, ERROR for LOST), so it would see DEGRADED, but it changes the benchmark machinery that the other sessions share; it can be its own change, and the rule then gets a new entry before it is used.
- **A run without a verdict**: a run directory without `resources.json` (the run did not finish), one that `compare_methods.py` marks `error` in the corridor's `benchmark.json`, or one whose `clouds.csv` or `traj.txt` cannot be read is listed as `error`, and the other runs are read.
- **Recovers in C** with no pose in the last 5 s is `False` (not a recovery), not a vacuous `True`.
- **Attributed** in `bench`: the method's runs in the control's `benchmark.json` are exactly 3, all `pass`; the script never decides an outcome. In `replay` (first look): the control within 0.1 m and 1 deg from 3 s on.
- **Supplementary readings, added after the first look** (beside v1, never replacing it, never changing a verdict): the onset (stamp and ground-truth x of the first pose with |e_x| > 0.5 m) for both modes, and the share of each `num_tiles` value per phase for the replay. The node's run has only the `num_tiles` summary of the recorder, so no per-phase share there.
- **basin.py not imported**: it pairs poses with the nearest ground truth within 10 ms and measures the 3D error with numpy (through `scenarios.py`); the rule needs per-axis errors and the yaw, interpolated. The script is standard library only and follows the per-frame reading of `frames.csv` of basin.py.

## Verification

- Host Python (Mac), `pytest scripts/tests/test_corridor_readings.py`: 31 passed. The same in the main image with `GLIM_LOC_PYTHON`, together with `test_sim_world.py`, whose `PHASE_B` the new test compares: 81 passed (Docker, arm64).
- Mutants (10, all killed): the bounds of A and C, the drift bound (≥ 0.5 m), the cross bound (< 0.1 m), the silent bound (≥ 0.95), no pose in the last 5 s, the last-5-s window, control 3 of 3, the sign of e_x, the pose share of the B clouds. After review, 7 more on the pinned bounds and the error runs, all killed: recovery < 0.1 m, the window from exactly 5 s before the end, the control < 0.1 m, < 1 deg and from exactly 3 s, the `error` outcome, no `resources.json`.
- **Reproduces the first look**: `corridor_readings.py replay` on the two first-look outputs gives every number of the [first-look table](2026-12-02-sim-corridor.md#first-look-offline-replay-cpu-odometry) (poses, e_x first / last, max |e_x|, |e_y| / |e_z|, yaw, TRACKING share, inlier median and min, per phase and world), and per run: corridor drifts, silent (1.000), does not recover (32.001 m), dip change 1.843 m, not attributed; control drifts, silent, recovers (0.004 m), not within 0.1 m from 3 s on. Supplementary: onset at 37.1 s, x 56.2 m (corridor) and 42.0 s, x 66.0 m (control).

## Session validity (fixed before the session)

The validity verdict of `compare_methods.py` covers only map and offset sessions, so for the corridor and control sessions, which are plain sessions, it is fixed here, before any host data. A world's session is **valid** when:
- the driver saw no foreign container before any run;
- every run started under the driver's load limit;
- every method has 3 runs.

Otherwise the session is invalid and gets one rerun, never a third. A run that finished and is marked `error` (above) counts as one of the 3 runs, does not make the session invalid, and is reported as an error. A run that fails inside `bench_run.sh` stops a plain session (`sim_benchmark.sh`), so the remaining runs are missing and the session is invalid.

## Open

- The benchmark session (PR 3) on the shipped defaults (50 m tiles), as the owner decided; the tiling effect of the diagnosis ([#169](https://github.com/atinfinity/glim_localization/pull/169)) is [#170](https://github.com/atinfinity/glim_localization/issues/170).
