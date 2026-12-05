# Covariance rule runs L1 to L5 ([#262](https://github.com/atinfinity/glim_localization/issues/262))

- **Result**: the rule does not pass. L1, L2, L3 and L5 pass, the L4 gap passes, but L4 hits its stop condition (the plain position error along x is over 5 m in every frame of the window), so the L4 lines with the threshold were not evaluated. The amendment states that stop as a check of the setup (the 6 m map margin), not as a pass line; this entry reads "stopped" as "L4 not met". **PR D may proceed only if all of L1 to L5 pass; it does not proceed.** PRs A to C stay as record-only tools; what #262 does next is the owner's decision on the issue.
- **Rule**: [the frozen rule](https://github.com/atinfinity/glim_localization/issues/262#issuecomment-7436810555), [the amendment before any run](https://github.com/atinfinity/glim_localization/issues/262#issuecomment-7437020415) and [the reading of "room e2e"](https://github.com/atinfinity/glim_localization/issues/262#issuecomment-7437889766). No pass line, band, percentage, window or threshold method moved. Each run was made once; nothing was rerun after its output was read.
- **Setup**:
  - NEW = origin/main `7b0050b` (PR C merged); REF = `4b8a521` (main before PR C). Mac arm64 Docker (8 GB), CPU build, Release, `BUILD_TESTS=ON`, `BUILD_WITH_CUDA=OFF`.
  - Datasets: `synthetic_replay_dataset --scene <s> --submaps 16 <out> 60 <seed>`; the 12 s dataset is the one of `scripts/test_replay_e2e.sh` (default scene, 5 submaps, default seed). One dataset set generated with the NEW generator; REF replays the same files.
  - Config: the shipped CPU config with every `*num_threads` set to 1 (one thread in the replay, the preprocess and the yaw search), `estimate_covariance` true for key on. The init pose is the first ground truth pose offset by (0.3, -0.2, 0.1) m and 3 deg about z, as in the e2e script. Runs were sequential, never in parallel.
  - Peak RSS is `ru_maxrss` of the replay process (`wait4`), because `/usr/bin/time` is not in the image.
- **Map extent check** (x of `map.pcd`, 16 submaps; passes, the expected range is -20 to 170 from the review note): -20.03 to 170.03 on all seven 60 s maps (symmetric 1 and 2, asymmetric 1 to 3, plain 1 and 2). The walls and floor span -15 to 164; the rest is point noise and margin.

## L1 and L2: identity

Exact identity on four datasets: the 12 s symmetric e2e dataset and the 60 s, 16-submap symmetric, asymmetric and plain datasets, seed 1.

| Dataset | Poses | L1: REF = NEW key off, trajectory (bytes) | L1: `frames.csv` without `t_*` columns | L2: key on = key off, trajectory (bytes) |
| --- | --- | --- | --- | --- |
| e2e 12 s | 121 | identical | identical | identical |
| symmetric 60 s | 601 | identical | identical | identical |
| asymmetric 60 s | 601 | identical | identical | identical |
| plain 60 s | 601 | identical | identical | identical |

- **L1: PASS. L2: PASS.**
- Also: with the key on, the columns of the key-off `frames.csv` (without `t_*`) equal the key-off file on the four datasets (informational).
- `sim_eval_room` is not run (Gazebo world, not the replay e2e). The ROS half of L1 (every stage 1 test passes unmodified) belongs to PR D and is not run.

## L3: NEES

`evaluate.py --nees`, settle 3 s, 571 frames per run, coverage 1.000, `num_singular` 0 and `num_without_covariance` 0 in every run. The covariance is the raw recorded one (s = 1). Scaled means and fractions divide the NEES by s, which is the same as P times s.

- **s = mean NEES / 6 on asymmetric seed 1 = 73.709 / 6 = 12.285** (not over 100).

| Run | Mean NEES, raw | Mean NEES / s | Fraction below 16.81 (NEES / s) | Fraction below 16.81, raw | `num_singular` | `num_without_covariance` | Band [2, 18] and at least 90 % |
| --- | --- | --- | --- | --- | --- | --- | --- |
| asymmetric seed 1 (calibration) | 73.709 | 6.000 | 0.912 | 0.189 | 0 | 0 | not a test run |
| symmetric seed 1 | 46.847 | 3.813 | 0.995 | 0.145 | 0 | 0 | pass |
| symmetric seed 2 | 44.081 | 3.588 | 1.000 | 0.147 | 0 | 0 | pass |
| asymmetric seed 2 | 51.948 | 4.229 | 0.961 | 0.186 | 0 | 0 | pass |
| asymmetric seed 3 | 48.059 | 3.912 | 0.956 | 0.264 | 0 | 0 | pass |

- **L3: PASS.** The means are below the expected 6 (3.6 to 4.2), inside the band.
- **Twist NEES: not evaluated** (`evaluate.py` has no velocity or twist NEES and the dataset has no velocity error check), so the linear twist block does not ship and the twist stays stage 1.

## L4: degenerate directions

Window: settle 3 s on the feature runs, 10 s on plain.

| Item | Value |
| --- | --- |
| P95 of `N_min` on plain seed 1 (501 frames) | 0.96 |
| P5 of `N_min`, four feature runs, pooled (reading: the four L3 test runs, symmetric 1 and 2 and asymmetric 2 and 3; with the calibration run as a fifth, see below) | 254.3 |
| P5 per run | symmetric 1 320.2, symmetric 2 324.5, asymmetric 2 232.8, asymmetric 3 241.7 |
| Gap, pooled / worst per run | 264.9x / 242.5x (at least 3x: pass) |
| Threshold, geometric mean of pooled P5 and P95 | 15.62 (not used, see the stop below) |
| With asymmetric seed 1 as a fifth run (informational) | pooled P5 250.7, gap 261.1x, threshold 15.51 |
| Plain P5 / median of `N_min` (informational) | 0.6 / 0.7 (seed 1), 0.6 / 0.7 (seed 2) |

- **Stop condition hit: the plain position error along x is over 5 m inside the window.** Plain seed 1: x error 13.4 m at the first window frame (10 s), between 5.37 m (at 60 s) and 70.1 m over the window (ATE translation mean 43.5 m, 501 frames evaluated, coverage 1.000, all frames TRACKING or INITIALIZING with a pose). Plain seed 2: between 13.3 m and 69.1 m (ATE mean 44.4 m). The error is not monotone: the estimate reaches x of about 160 m, near the far end of the map, at 47 to 49 s, then moves back along -x (to 126 m in seed 1, 137 m in seed 2, at 60 s) while the ground truth moves forward from 97 to 121 m. The estimate drifts along the corridor from the start, so the 6 m margin of the amendment does not hold. As the rule says, the run is not repeated and the lines with the threshold (`--degenerate-threshold`, `--corridor-axis`, the flagged fractions and the plain NEES line) were not evaluated. For the record only, the plain raw NEES mean is 7.1e7 and 6.99e7 with 0 % of frames below 16.81 in both seeds, so the plain NEES line would fail too. This uses the recorded covariance; the published one would add the degenerate-direction variance, which `evaluate.py` does not apply.
- **Hard case on the plain-corridor recordings of [#168](https://github.com/atinfinity/glim_localization/issues/168): not run (recordings not on the host).**
- **L4: stopped; read as not met** (see Result).

## L5: cost

Symmetric seed 1, 60 s, one thread, 601 frames, runs back to back (key off, then key on, after the 12 s warm-up pair).

| | Key off | Key on | Added | Bound |
| --- | --- | --- | --- | --- |
| `t_odometry_ms` median | 9.86 | 11.65 | 1.80 | at most 3.0 |
| `t_odometry_ms` P99 | 11.24 | 13.21 | 1.98 | at most 10 |
| Peak RSS (MB) | 564.4 | 569.0 | 4.6 | at most 50 |
| Dropped frames | 0 | 0 | 0 | same |

- **L5: PASS** (descriptive on other scenes: asymmetric added median 2.05 ms, P99 2.45 ms; plain 1.45 ms, 0.99 ms; the 12 s run 1.60 ms, P99 -2.51 ms from a noisy off run). The Jetson measurement is not run.

## Verdicts

| Line | Verdict |
| --- | --- |
| L1 key off identical | pass (ROS half and `sim_eval_room` not run) |
| L2 key on identical | pass |
| L3 NEES | pass (s = 12.285) |
| L4 degenerate | stop: plain x error over 5 m in the window; gap 265x passes; threshold lines not evaluated; hard case not run |
| L5 cost | pass |
| Overall | **fail, PR D does not proceed** |

- **Stop conditions checked**: s above 100 (no, 12.285); L4 gap below 3x (no, 265x); plain x error over 5 m in the window (yes); map extent (passes).
- **Not run**: `sim_eval_room` (Gazebo world, not the replay e2e); the L4 hard case (recordings not on the host); the L4 lines with the threshold (stop); the ROS half of L1 and L6 (PR D); the twist NEES; the Jetson.
- **Raw output**: `i262runs/` in the session scratchpad (`raw/{ref_off,new_off,new_on}/<dataset>` with `traj_localization.txt`, `frames.csv` and the replay logs, `ev1.json` with the per-frame NEES, `l12.txt`, `an1.txt`, `l5.txt`). It is not part of the repository.
- **Open**: why the plain corridor drifts past 5 m by 5 s (13.4 m at 10 s) on the synthetic scene (the unobservable direction the estimate is not constrained along), and whether the stop condition, which the amendment set from the 6 m map margin, should be restated before a new rule is written. A new rule is a decision for the owner on the issue, not part of this entry.
