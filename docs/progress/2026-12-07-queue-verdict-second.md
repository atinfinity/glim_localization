# Recorder and verdict tool for the second queue-bound session ([#260](https://github.com/atinfinity/glim_localization/issues/260))

- **Change**: the tools half of the second queue-bound run, written before its data exists. The rule it implements is [posted on #260](https://github.com/atinfinity/glim_localization/issues/260#issuecomment-7471812829); nothing in it moves after the first run.
  - `sim/scripts/queue_recorder.py` subscribes to `/clock` (best effort, as the player publishes it) and writes, for every status row, the last `/clock` value it had seen: `status.csv` has an 8th column `clock_seen` (NaN before the first `/clock` message), and `run.json` has `clock_end`, the last value of the run (null without any). The `without_gyro` count is already in `run.json` through `stopping_summary`.
  - `scripts/r2_queue_verdict.py` judges a status for its age only if `clock_seen` is finite and at most `clock_end - 1.0`. G-load reads the maximum finite age over the judged rows of each UL run (replacing the median of the last 10). P2 reads the judged rows from 3 s after the first pose on, and a BL run with fewer than 50 judged finite ages fails P2 (counted in the P2 window, from 3 s after the first pose on; the ages before it do not count). A valid run without the `clock_seen` column or with a null `clock_end` gives `undetermined` with `clock_unobserved`, after the `clock_mismatch` guard. P4 (the stopping summary counts 0 `without_gyro` in every valid run of every cell; a missing summary fails; the run is not void) is written to the verdict as `p4`, next to `lines` and not in them; `statements` keeps "5 is a sound starting value" (P1 to P3, the same as `overall`) and the P4 statement apart. P1, P3, P4 and the drop and status counts of P2 read the whole run. The reported predictions use the judged ages (BL 0.5 to 1.3 s with 100 judged ages, UL 5 to 25 s with 0 frames without gyro and a pose for at least the received scans minus 2).
  - `scripts/r2_queue_run.sh`: only the header comment (8 columns).
- **Decisions**: the cut follows the clock in the recorder (one process, one executor), with the 1.0 s margin, not the wall time of the player's exit and not a cut by stamp; see the advice that fixed it. The 50-age minimum, and the 100 of the BL prediction, count the judged finite ages in the P2 window (an earlier version counted the whole run, which let a run with 20 of its 60 ages before the window pass; review found it). P4 reads no age, so it is reported also when the verdict is undetermined for `clock_mismatch` or `clock_unobserved`; its statement is `undetermined` when a cell needed for the verdict lacks its 3 valid runs, as the starting-value statement is. A `/clock` stall in the middle of a run is not detected: only the final value is used.
- **Fixture**: `scripts/tests/data/clock_check_40x_status.csv` is the 40x check of the clock (synthetic bag, no real data), reduced to `stamp`, `pose_age`, `clock_seen` and `after_exit` (302 rows). Of the 175 statuses after the player exit none is judged; the judged maximum is 19.23 s (the unjudged tail reads 17.4 s falling to 0 while the true ages were above 30 s).

## Verification

Docker (Ubuntu 24.04, ROS 2 Jazzy, arm64 image on the development Mac). The lines were fixed before the first run.

- `test_r2_queue_verdict.py` and `test_queue_recorder.py`: 176 passed. The whole `scripts/test_python.sh`: 2044 passed, 1 skipped. `bash -n scripts/r2_queue_run.sh` and `py_compile` of both scripts passed; `scripts/check_forbidden_slots.sh` passed. CI runs no other Python linter on `scripts/` and `sim/scripts/` (no flake8, pyflakes or ruff is installed in the image, and `ci.sh` does not call one).
- The recorder's ROS part (`record`) has no unit test, as before: the subscription and the column order are covered by `status_row` and `build_result` only. The first run of the session is its first use on a bus.
- The 12 run directories of the first session (not committed, local check): `r2_queue_verdict.py` still gives `undetermined` with `clock_mismatch` (exit 2), as the guard comes before the clock observation.

Mutants (each applied alone to `scripts/r2_queue_verdict.py`, the two test files run with `-x`, then the file restored):

| # | Mutant | Result |
| --- | --- | --- |
| 1 | the cut removed (every row judged) | killed by `test_the_cut_is_clock_end_minus_one_second_inclusive` (and the G-load and P2 judged-row tests) |
| 2 | the margin 0 | killed by `test_the_cut_is_clock_end_minus_one_second_inclusive[999.001-False]` |
| 3 | `<=` to `<` at the cut | killed by `test_the_cut_is_clock_end_minus_one_second_inclusive[999.0-True]` |
| 4 | a NaN `clock_seen` judged | killed by `test_the_cut_is_clock_end_minus_one_second_inclusive[nan-False]` |
| 5 | G-load over all rows | killed by `test_g_load_reads_a_row_only_if_it_is_judged[999.001-False]` |
| 6 | the 50-age minimum removed | killed by `test_p2_needs_fifty_judged_finite_ages_in_the_window[79-False]` |
| 7 | a null `clock_end` judges every row instead of `clock_unobserved` | killed by `test_a_missing_clock_observation_is_undetermined` |
| 8 | a missing summary passes P4 | killed by `test_p4_fails_for_a_frame_without_gyro_or_a_missing_summary_in_any_cell[None-U1]` |

## Open

- The 12 runs of the second session and the docs-only entry with the result are the next step; they are not part of this change.
