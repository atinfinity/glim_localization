# Fast rotation world: the reading script ([#145](https://github.com/atinfinity/glim_localization/issues/145)), PR 2

- **Change**: `sim/scripts/rotation_readings.py` computes the rule of the [rotation entry](2026-12-02-sim-rotation.md#rule-fixed-before-the-first-recording) per step from finished runs: the offline replay (`replay`) or the benchmark runs of `bench_run.sh` (`bench`), in the shape of `corridor_readings.py`. Tests in `scripts/tests/test_rotation_readings.py` with synthetic runs; usage in [docs/sim_eval.md](../sim_eval.md#fast-rotation). The rule, its bounds and the phases are not changed; `compare_methods.py`, `bench_run.sh`, the recorder and the session driver are not changed.

## Decisions (before any host data)

- **The phases** are a constant of the script; a test compares them with the segment table of `test_sim_world.py` (to 1e-4 s).
- **Errors**: the ground truth is interpolated by stamp in position and in the wrapped yaw. Over the 10 ms between ground-truth samples, the nearer sample's yaw (as in the corridor script) would be up to 0.9 deg off at 3 rad/s, which is close to the recovery bound of 1 deg.
- **"Silent" for the benchmark runs**: the benchmark records no state, and the node publishes no pose for a LOST frame, so a step that does not hold the burst is silent when **at least 95 % of the scans of spin k and shake k in `clouds.csv` got a pose** (same stamp within 1 ms). This is the source fixed for the corridor ([readings entry](2026-12-02-sim-corridor-readings.md)), with the same limits: it does not see DEGRADED, and it counts a dropped cloud as "no pose". It equals the posed condition of "holds the burst", so in `bench` a step that breaks by its error alone is silent, and one that breaks by missing poses is not. The baseline has no state; the same source applies. In `replay` the source is the `state` column of `frames.csv`; a burst that breaks by missing poses alone (no pose beyond the bounds) is not silent.
- **Scans and poses**: in `replay` the scans are the rows of `frames.csv`, and a scan has a pose when `traj_localization.txt` has a pose of the same stamp to the millisecond (the replay writes both from the same stamp). In `bench` the scans are the rows of `clouds.csv`, matched within 1 ms (above).
- **The ground truth must cover the ladder** (spin 1 to cruise 4): an empty or shorter `traj_gt.txt` is an error (exit 2 with a message), not a run whose every pose is dropped and reads as a break at 0.5 rad/s.
- **Without `<bench>/benchmark.json`** the `error` check of `compare_methods.py` is skipped and the outcome beside each run is `None`; the other checks (no `resources.json`, unreadable files) still apply.
- **Recovery with no pose** in the last 2 s of the hold or of the cruise is not a recovery.
- **Attributed** in `bench`: the method has 3 runs, none of them an error, and step 1 holds in each. In `replay` (first look): step 1 holds.
- **A run without a verdict**, as for the corridor: a run directory without `resources.json`, one that `compare_methods.py` marks `error` in `<bench>/benchmark.json`, or one whose `clouds.csv` or `traj.txt` cannot be read is listed as `error`, and the other runs are read. The outcome of `compare_methods.py` is copied beside each run; the script never decides it.

## Session validity (fixed before the session)

The validity verdict of `compare_methods.py` covers only map and offset sessions. The rotation session is a plain session, so its validity is fixed here, before any host data. It is **valid** when:
- the driver saw no foreign container before any run;
- every run started under the driver's load limit;
- every method has 3 runs.

Otherwise the session is invalid and gets one rerun, never a third. A run that finished and is marked `error` counts as one of the 3 runs, does not make the session invalid, and is reported as an error; that method is then not attributed. A run that fails inside `bench_run.sh` stops a plain session (`sim_benchmark.sh`), so the remaining runs are missing and the session is invalid.

## Verification

- Host Python (Mac), `pytest scripts/tests/test_rotation_readings.py`: 33 passed; 35 after review (the ground-truth coverage check, with one mutant, the check reduced to "not empty", killed). In the dev image with `GLIM_LOC_PYTHON`, together with `test_sim_world.py` (whose phase table the new test compares) and `test_corridor_readings.py`: 127 passed (Docker, arm64).
- Mutants (14, all killed): the burst bounds (< 0.3 m, < 3 deg), the posed bound (>= 0.95, killed after a test at exactly 0.95 was added), the burst without the shake, the recovery bounds (< 0.1 m, < 1 deg), the recovery window from 2.1 s, recovery without a pose, the first break taken as the highest, the replay silent bound (>= 0.95), the bench silent always true, attribution ignoring error runs, the `error` outcome ignored, the nearer-sample yaw.
- **Reproduces the first look**: `rotation_readings.py replay` on the stored first-look output gives the [first-look table](2026-12-02-sim-rotation.md#first-look-after-the-recording) (per step: spin, shake and recovery max in m and deg, posed share, holds), first break none, attributed, and no silent step. One cell differs: the max yaw error over spin 4 is 0.02348 deg. The scratch script had printed 0.0235, which the table then rounded again to 0.024. The table now says 0.023 (a rounding fix; the reading is unchanged).
