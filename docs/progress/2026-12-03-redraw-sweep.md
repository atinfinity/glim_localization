# Corridor: the redraw sweep tool ([#187](https://github.com/atinfinity/glim_localization/issues/187)), PR 3

- **Change**: new `sim/scripts/redraw_sweep.py` and `scripts/tests/test_redraw_sweep.py`, and a usage part in [docs/sim_eval.md](../sim_eval.md#corridor). Until now the drop datasets of [#183](https://github.com/atinfinity/glim_localization/issues/183) and the K reading of [#187](https://github.com/atinfinity/glim_localization/issues/187) were scratch scripts. `make` writes the drop datasets. `read` gives the K reading of their replays. The replays themselves are not run by the tool; the loop is in its `--help`. The test is picked up by `scripts/test_python.sh` like the other `scripts/tests`. No change to rule v1, `corridor_readings.py`, `replay_drop.py`, a config or a world.
- **Decisions**:
  - **Scheme** (as S1' of [#183](https://github.com/atinfinity/glim_localization/issues/183)): set k drops k single frames. Each one is the first frame at or after t = START + i * STEP s, for i = 0 .. k - 1, relative to the first frame. The defaults are k = 11 .. 20, START 1.0 and STEP 0.4, so the last drop is at 8.6 s, in phase A. The times are exact decimals. Nothing is random, so the same source gives the same datasets. A different number of dropped frames is enough to redraw the random grid sampler for the rest of the run. The drops go through `scripts/replay_drop.py`, imported, not copied. `<out>/sweep.json` lists the sets and their drop times.
  - **Reading**: rule v1 comes from `corridor_readings.py` (`pose_errors`, `phase_table`, `rule`), so the phases, "recovers in C" and max |e_x| over B are the same code as the corridor readings. Per set it gives K = the runs that recover in C, and K_B = those runs that also have max |e_x| over B <= 0.5 m. The 0.5 m bound is inclusive, as the drift bound of the rule. The spread is max - min of e_x at the last pose of A. The median times are over every `estimated` frame of every readable run, pooled, as in the X6 reading of [#187](https://github.com/atinfinity/glim_localization/issues/187).
  - A run that cannot be read, or that has no pose in B, is listed as an error. It counts in N, never in K. Rejected: a run with an error aborting the whole reading, because one crashed replay would hide the other nine.
- **Verification**:
  - Host, Python 3.11: `scripts/tests/test_redraw_sweep.py` 15 passed. Docker (image `main-4f81643`, arm64, Python 3.12): with `test_corridor_readings.py` and `test_replay_drop.py`, 159 passed and 1 skipped (the unwritable-parent test, skipped as root).
  - **make against S1'**: `make` on the control corridor dataset with the defaults. Every `meta.json` of k11 .. k20, including `source_sha256` and the removed stamps, is equal to the datasets of [#183](https://github.com/atinfinity/glim_localization/issues/183) S1', and so are the point file lists.
  - **read against the X6 reading of X2** (the X2 runs of [#187](https://github.com/atinfinity/glim_localization/issues/187) step 2, read on the host). It reproduces the numbers of the scratch reading:

    | | T1 | T2 round 1 | T2 round 2 |
    |---|---|---|---|
    | K / K_B | 10 / 10 of 10 | 10 / 10 of 10 | 10 / 10 of 10 |
    | worst max \|e_x\| over B | 0.13 m | 0.13 m | 0.13 m |
    | e_x end A | +0.008 .. +0.015 | +0.010 .. +0.014 | +0.010 .. +0.014 |
    | spread e_x end A | 0.007 m | 0.004 m | 0.004 m |
    | median preprocess + odometry | 12.60 ms (4.49 + 8.02) | 10.69 ms (2.65 + 7.99) | 10.60 ms (2.65 + 7.91) |

  - Mutations of `redraw_sweep.py` (each applied, the test run, the file restored): times of non-estimated frames counted, K counted as K_B, the B bound exclusive, the drop times shifted by one step, e_x of the first pose of A, K_B without the recovery, the existing output check removed, an unreadable run dropped from N, the mean instead of the median. All 9 were killed. Three of them survived the first version of the tests, which was then strengthened.
- **Open**: the benchmark host session of [#187](https://github.com/atinfinity/glim_localization/issues/187) runs the sweep on both worlds; nothing here is a result of that session.
