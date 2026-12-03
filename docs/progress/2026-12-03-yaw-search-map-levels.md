# Yaw search and the map levels with X2 ([#187](https://github.com/atinfinity/glim_localization/issues/187))

- **Change**: none. This entry closes the open question of the [step-2 entry](2026-12-03-control-drift-step2.md): why the initial-pose yaw search ends elsewhere with X2 (`map_voxel_resolutions` [0.25, 0.5, 1.0]).
- **Result**: **the 2.0 m map level decides it.** With the 2.0 m level, the search reaches the wrong match 2.98 m away and rejects it as out of range, whether or not a 0.25 m level is added. Without it, no candidate moves more than 0.88 m, and the pose is rejected for a low score, whether or not the 0.25 m level is there.
- **Defaults**: unchanged. The CPU default stays [0.5, 1.0, 2.0], and X2 stays a documented option.

## Method

The reading rule and the predictions were written down before the first run and not edited afterwards.

**Setup**
- Offline replay on the Mac (Docker, arm64).
- The binary is the one of the step-2 e2e, built at 4e7349d. Between 4e7349d and 2ccdc76 only docs, `sim/scripts/redraw_sweep.py` and its test changed.
- The input is the synthetic e2e dataset.

**Arms**: a 2x2 on the level list. Only the CPU config changes.

| Arm | `map_voxel_resolutions` |
|---|---|
| D (default) | [0.5, 1.0, 2.0] |
| X2 | [0.25, 0.5, 1.0] |
| A4 | [0.25, 0.5, 1.0, 2.0] |
| B2 | [0.5, 1.0] |

The code accepts any non-empty, positive, finite, strictly ascending list, so four levels are valid.

**Instruments**

*M1, the gate case.*
- The e2e case `pose_t4_yaw0_search_mt2.5` runs 3 times per arm.
- The cases `t8` and `t0.5_yaw90` run alongside it as controls.

*M2, the candidates one by one.*
- The log prints no line per candidate. So each of the 24 yaw starts (15 degree steps) runs alone. The config turns the search into a single candidate:
  - `init_yaw_search_range_deg` 0;
  - `init_yaw_search_min_inlier_ratio` 0;
  - `init_yaw_search_max_translation` 0.001.
- The yaw start is put into `--init-pose`.
- The existing "out of range" message then prints that candidate's score, end yaw and distance.
- M2 counts only if the 24 rows rebuild M1's summary message in that arm.

**Reading rule** (fixed before the runs, copied as registered, with the outcome codes written as words). It applies to the M1 outcome; an arm whose 3 runs disagree reads "unstable" and decides nothing. M2 only describes and does not override the table.

| B2 | A4 | Reading |
|---|---|---|
| low score | out of range | (a): the 2.0 m level is necessary and sufficient for this match |
| out of range | low score | (b): the 0.25 m factor moves the registration; the 2.0 m level is not the cause |
| low score | low score | both needed; use M2: if A4 reaches 2.98 m but scores under 0.7, it is (c), else (a)+(b) |
| out of range | out of range | (d): each change alone is tolerated; only X2's combination fails |

## Verification

**Validity**: the arms reproduce the logged messages.
- D and X2 reproduce the step-2 e2e messages exactly, 3 of 3.
  - D: 0.959 at 179.9 degrees, 2.98 m, best within 0.619.
  - X2: 0.458 at -107.1 degrees, with no "beyond" clause.
- In each arm, the 24 M2 rows rebuild M1's message to the printed resolution, so M2 is valid in all four arms.
- No end distance lies within 0.03 m of the 2.5 m bound. The closest is 2.54 m.

**M1** (`pose_t4_yaw0_search_mt2.5`, 3 runs per arm, all identical):

| Arm | Outcome | Message |
|---|---|---|
| D | out of range | 0.959 at 179.9 deg, 2.98 m (best within 0.619) |
| X2 | low score | best 0.458 at -107.1 deg |
| A4 | out of range | 0.867 at 179.9 deg, 2.98 m (best within 0.477) |
| B2 | low score | best 0.588 at -106.7 deg |

The controls agree in all four arms: `t8` is rejected for a low score, and `t0.5_yaw90` is accepted and passes evaluate.

**Reading**: B2 gives a low score and A4 gives out of range, so the table selects **(a)**.

**M2** (24 candidates per arm, descriptive):

*With the 2.0 m level* (D and A4):
- The same 3 starts (165, -165 and 180 degrees) reach the 2.98 m match. In D, the start at -150 degrees also ends far (2.54 m, 0.763), on neither far match.
- Starts from -15 to 30 degrees reach a second far match at yaw 0, 2.83 to 2.90 m away. It scores 0.87 to 0.88 in D and 0.76 to 0.78 in A4, below the 2.98 m match in both.

*Without it* (X2 and B2):
- No candidate moves more than 0.88 m, and each end yaw stays within 10 degrees of its start.
- X2 and B2 end at almost the same poses: end yaw within 1.4 degrees, distance within 0.16 m.
- B2 scores 0.10 to 0.14 higher, consistent with scoring at 0.5 m rather than 0.25 m.

*In no arm* does any candidate reach the true position, 4 m away. This case is a rejection in every arm. Only the kind of rejection changes.

**The scoring side effect**: in the 10 starts where D and A4 end at the same place (distance within 0.05 m, end yaw within 1 degree), A4 scores 0.09 to 0.14 lower in all 10. This is the finest level scoring, as noted in step 2. Adding the 0.25 m level does not change which match wins: the same 3 starts end at 2.98 m. In the other 14 starts the end pose differs: its distance from the given pose by up to 0.53 m, and its end yaw by up to 9 degrees.

**Predictions** (as registered, then the observation)
- P1 **held**: B2 is rejected for a low score with no candidate over 0.7 beyond 2.5 m. No candidate ends beyond 0.88 m.
- P2 **held**: A4 is rejected as out of range at 2.98 +/- 0.05 m, yaw 180 +/- 1 degrees, with a score in [0.80, 0.95]: lower than D's 0.959, over 0.7. Observed 0.867.
- P3 **held**: in D at most 3 of the 24 candidates end at the 2.98 m match, all starting at 150 degrees or more off; in X2 and B2 the same starts end within 2.5 m with a score under 0.7. Observed: exactly 3, ending at 0.63 m or less, scoring 0.541 or less.
- P4 **held**: `t0.5_yaw90` passes and `t8` is rejected for a low score in all 4 arms. The `t8` scores differ by arm (D 0.431, X2 0.257, A4 0.322, B2 0.347).
- P5 **first clause held, second undetermined**: where a candidate ends at the same place in D and A4 (10 starts), A4 scores lower in all 10. Whether A4's top candidate is the same start as D's cannot be decided: D's top is a three-way tie at the printed resolution.

**Deviations**: none changes a result.
- The evaluate limits of the controls are the `replay_robustness.py` defaults, because the suite log does not print the call.
- Only the CPU config was edited, as in the step-2 X2 reference. Its `diff` against that reference is empty.

**Cost**: about 65 s of Docker time on the Mac. No GPU host was used.

## What this does and does not show

**Shows**
- In this e2e case, the difference between D and X2 comes from dropping the 2.0 m level, not from adding the 0.25 m level.
- The coarse level widens how far the search can move. In this case it moves the search to a wrong match, which the test expects to be rejected as out of range.

**Does not show**
- Whether A4 cures the control corridor as X2 does.
- Whether A4 passes the rest of the e2e and the benchmark worlds.
- What A4 costs in time and memory.

A4 was not run anywhere else. Any default change needs its own pre-registered check against the step-2 gates.

## Open

Two possible code changes. Each needs its own issue first:
- coarse levels used only by the yaw search;
- scoring at a fixed resolution independent of the level list.
