# Control corridor: one-thread recovery under a sampler redraw ([#183](https://github.com/atinfinity/glim_localization/issues/183))

- **Change**: documentation only. Follow-up of [#181](https://github.com/atinfinity/glim_localization/issues/181) ([entry](2026-12-03-node-vs-replay-control.md)). CPU offline replays of the control corridor (`corr_feat`) in which each run gets a different draw of the random grid sampler. No code, no rule, no threshold changed. One sentence in [status.md](../status.md#limitations).
- **Result**: the one-thread recovery of the reference replay is luck. With one preprocess thread, 2 of 10 new draws recover in phase C (K1 = 2). With two preprocess threads, 0 of 10 recover (K2 = 0). At one thread the control fails in 8 of 10 draws. Two threads are not shown to be worse; the registered test (K1 - K2 >= 5) could not fire at K1 = 2.

## Why a redraw

glim's `CloudPreprocessor` passes one persistent RNG and `num_threads` to `gtsam_points::randomgrid_sampling`. Each thread seeds its own RNG from it, and the blocks go to threads by `schedule(guided, 4)`. So the thread count changes which points are picked in each voxel, but not how many: `num_points_preprocessed` is identical at every stamp in the runs compared. A cloud that is never preprocessed, whether lost in DDS in the node or removed by `scripts/replay_drop.py` in the replay, does not advance that RNG, so every later cloud is sampled differently. Dropping k clouds therefore gives a new draw for each k. Equal drop sets give equal streams.

## S1 (void)

S1 was the plan in the issue: 10 one-thread replays, where dataset j (1..10) drops j single clouds at t = 1.0, ..., j.0 s. Its third gate required e_x at the end of phase A to be within 5 mm of the reference replay (E0 of [#181](https://github.com/atinfinity/glim_localization/issues/181), `5a211d85`).

Results of its three gates:
- **Control**: byte-identical to E0, **pass**.
- **Prefix** (equal to E0 before the first drop): **pass**, 10 of 10.
- **e_x at the end of A**: **failed in 10 of 10**, off by -50 to +319 mm.

The third gate was a design flaw. It asked the output to be unchanged by the very redraw that S1 measures. Every redraw in the [#181](https://github.com/atinfinity/glim_localization/issues/181) data also moves e_x in phase A, by 26 to 427 mm at its largest (5 to 427 mm at the end of A), except the odometry-only 2-thread runs, which stay at 0 mm. So S1 is void by its own rules, and its R (5 of 10 reproduce) was not read against the table of [#183](https://github.com/atinfinity/glim_localization/issues/183).

**Unregistered observation, not a verdict:**

| j | md5 | Poses | Leaves t / x | max \|e_x\| B [m] | Recovers C | #181 verdict | e_x end A - E0 [mm] |
|---|---|---|---|---|---|---|---|
| 1 | `7ca8a0ad` | 1239 | 56.9 / 95.8 | 5.97 | no | perturbed | -45.0 |
| 2 | `196cf456` | 1238 | 55.7 / 93.4 | 7.56 | yes | perturbed | -49.6 |
| 3 | `cfd9fe5e` | 1237 | 55.2 / 92.4 | 71.98 | no | reproduces | -15.6 |
| 4 | `d138ad3a` | 1236 | 55.7 / 93.4 | 7.58 | no | perturbed | -14.8 |
| 5 | `f3d09945` | 1235 | 46.7 / 75.4 | 40.09 | no | reproduces | +192.4 |
| 6 | `69b654fe` | 1234 | 55.7 / 93.4 | 11.64 | no | reproduces | -46.5 |
| 7 | `7d492121` | 1233 | 46.7 / 75.4 | 38.08 | no | reproduces | +206.7 |
| 8 | `bb79c42a` | 1232 | 54.5 / 91.0 | 1.16 | yes | perturbed | -20.0 |
| 9 | `5b30e4ed` | 1231 | 46.1 / 74.2 | 76.85 | no | reproduces | +318.8 |
| 10 | `aef017dd` | 1230 | 47.4 / 76.8 | 7.74 | no | perturbed | +249.8 |

## Why the measure changed

- **"Holds"** means staying within 0.5 m of E0, so it measures closeness to one arbitrary draw. E0 itself has e_x = 1.115 m at the end of A and 1.75 m in B. In S1, 0 of 10 runs held, yet 2 of 10 recovered. The measure must be absolute: recovery in C by rule v1.
- **"Harmless as data"** cannot be shown on the output side. It can be shown on the input side (the robot is stationary while clouds are dropped), which is what the new gate checks.
- **Only new draws count.** The measure was chosen after S1 was seen. So S1' uses new drop sets (k = 11 to 20 clouds at 0.4 s spacing), whose per-cloud seed sequences neither S1 nor [#181](https://github.com/atinfinity/glim_localization/issues/181) produced, and S1 is not pooled with it. The E3 sets of [#181](https://github.com/atinfinity/glim_localization/issues/181) with 15 and 17 drops reached the same shift counts, but at other stamps, so the sequences differ.

## S1' plan (copied verbatim, fixed before any run)

This plan was fixed in the planning notes before any S1' run (notes saved at 07:14, first S1' replay at 07:17, evaluation script saved before any S1' replay output). It was not posted publicly beforehand.

- Datasets k = 11..20: `replay_drop.py` drops k single clouds at t = 1.0, 1.4, 1.8, ... s (0.4 s apart, last at 8.6 s). Stream shifts 11 to 20 are unseen.
- Arm T1: shipped one-thread config. Arm T2: same datasets, preprocess `num_threads` 2, odometry 1.
- Gates, all on inputs or bookkeeping:
  - no-drop control equals E0 (`5a211d85`);
  - each T1 run equals E0 up to its first drop;
  - ground truth moves less than 0.01 m between t = 0 and 9.0 s (if not, shrink the window before running, not after);
  - pose count is 1240 minus k and the replay exits 0.
- Measure: K = runs that recover in C (rule v1 of `corridor_readings.py`). Reported beside it, not judged: reproduces (#181 definition), e_x at the end of A, leave stamp.
- Reading of K1 (arm T1): K1 >= 8 robust; K1 <= 3 the E0 recovery is luck; 4 to 7 marginal.
- Reading of threads: 2 threads counts as worse only if K1 - K2 >= 5.
- Predictions: K1 <= 3; K1 - K2 < 5.
- The measure was chosen after seeing S1 (2 of 10 recover there). That is why S1' uses only new draws and S1 is not pooled.

## Setup

- Docker on a Mac (arm64), image `glim_localization:main-4f81643`, the core build of [#181](https://github.com/atinfinity/glim_localization/issues/181) (main `278370e`). `replay_drop.py`, the core and `corridor_readings.py` are unchanged up to this branch's base.
- The [#181](https://github.com/atinfinity/glim_localization/issues/181) inputs (52 sha256 verified there) are mounted read-only.
- One replay at a time, with no other container running. The host's 1 min load was 1.3 to 2.3.
- All runs use `--init-pose` with the first ground-truth pose, the 50 m map, and the config of `LOCALIZE_PREPARE_ONLY=1 sim/scripts/localize.sh`.
- T2 differs from it only in `num_threads` of `config_preprocess.json` (2).
- Wall time per replay: 20 to 23 s for T1, 17 to 19 s for T2, 24 s for the control.

## Gates

Checked in this order, all **pass**:
- **Ground truth**: it moves 0.000 m between t = 0 and 9.0 s (x = 5.0 m throughout), checked before any replay. The window was not shrunk.
- **Control**: the no-drop control is `5a211d85`, byte-identical to E0.
- **T1 prefix**: each of the 10 T1 runs has the same 9 lines as E0 before the first drop at 1.0 s. T2 is not gated on this: two threads differ from E0 from the first pose.
- **Bookkeeping**: every replay exits 0, and each run has 1240 - k poses. The stamps missing from each run are exactly the k intended ones.

## Results

The measure is "Recovers C". The other columns are reported beside it, not judged. "Leaves" is the first pose more than 0.5 m (in e_x) from E0.

**T1** (one thread), **K1 = 2**:

| k | md5 | Poses | Recovers C | max \|e_x\| B [m] | e_x end A [m] | Leaves t / x | #181 verdict |
|---|---|---|---|---|---|---|---|
| 11 | `81e1cbdb` | 1229 | no | 73.96 | 1.295 | 46.7 / 75.4 | reproduces |
| 12 | `3881483e` | 1228 | **yes** | 1.34 | 1.176 | 56.4 / 94.8 | perturbed |
| 13 | `d1313b82` | 1227 | no | 75.84 | 1.466 | 45.7 / 73.4 | reproduces |
| 14 | `a3a41298` | 1226 | no | 75.13 | 1.316 | 46.7 / 75.4 | reproduces |
| 15 | `040047fe` | 1225 | no | 71.98 | 1.445 | 46.0 / 74.0 | reproduces |
| 16 | `8177f0f1` | 1224 | no | 31.26 | 1.161 | 55.2 / 92.4 | reproduces |
| 17 | `e04ed3ed` | 1223 | no | 29.68 | 1.121 | 55.3 / 92.6 | reproduces |
| 18 | `8b752077` | 1222 | **yes** | 6.15 | 1.124 | 56.4 / 94.8 | perturbed |
| 19 | `70f56de7` | 1221 | no | 75.83 | 1.323 | 46.7 / 75.4 | reproduces |
| 20 | `82c89695` | 1220 | no | 73.96 | 1.093 | 55.2 / 92.4 | reproduces |

**T2** (preprocess 2 threads, odometry 1), **K2 = 0**:

| k | md5 | Poses | Recovers C | max \|e_x\| B [m] | e_x end A [m] | Leaves t / x | #181 verdict |
|---|---|---|---|---|---|---|---|
| 11 | `1e1b4ee4` | 1229 | no | 29.70 | 1.108 | 55.3 / 92.6 | reproduces |
| 12 | `8b1b2e73` | 1228 | no | 2.15 | 1.113 | 56.8 / 95.6 | perturbed |
| 13 | `6d7d7aa6` | 1227 | no | 37.47 | 1.093 | 55.2 / 92.4 | reproduces |
| 14 | `0bee7663` | 1226 | no | 75.25 | 1.452 | 46.0 / 74.0 | reproduces |
| 15 | `fdb6d23c` | 1225 | no | 76.01 | 1.453 | 45.8 / 73.6 | reproduces |
| 16 | `7000517a` | 1224 | no | 11.71 | 1.109 | 55.5 / 93.0 | reproduces |
| 17 | `25d3af0d` | 1223 | no | 73.97 | 1.321 | 46.7 / 75.4 | reproduces |
| 18 | `9bed9f15` | 1222 | no | 73.98 | 1.099 | 55.3 / 92.6 | reproduces |
| 19 | `d564d74b` | 1221 | no | 5.57 | 1.105 | 55.5 / 93.0 | perturbed |
| 20 | `c7b3edea` | 1220 | no | 30.18 | 1.114 | 55.2 / 92.4 | reproduces |

Beside K, not judged:
- 8 of 10 runs reproduce in each arm.
- Every run leaves E0.
- e_x at the end of A spans 1.093 to 1.466 m in T1 and 1.093 to 1.453 m in T2.

## Reading

- **K1 = 2, so the E0 recovery is luck** (K1 <= 3). The reference replay's recovery in C is one favourable draw of the sampler, not a property of the one-thread path: at one thread the control fails in 8 of 10 draws.
- **K1 - K2 = 2: two threads are not shown to be worse.** The registered test (worse only if K1 - K2 >= 5) could not fire at K1 = 2. The 2-thread failures of [#181](https://github.com/atinfinity/glim_localization/issues/181) are consistent with a redraw; a thread effect is not excluded.
- **Unregistered pattern, consistent but not tested.** In 20 of 20 runs, those with e_x of 1.29 m or more at the end of A leave at x 73 to 75 m; the others leave at x 92 to 96 m. The fate looks set by drift inside A. This is an observation for the benchmark follow-up, not a finding.

## Predictions

| Prediction | Outcome |
|---|---|
| K1 <= 3 | **held**: K1 = 2 |
| K1 - K2 < 5 | **held**: 2 |

## Consequences

- **A benchmark follow-up proceeds** (planned; no issue exists yet). It reports corridor verdicts as k of N redraws, with a lossless node arm, in a control world that holds. Its first step is to explain the 1.1 m e_x at the end of A in E0. Its criteria for the new control world:
  - the spread of e_x at the end of A over 10 redraws is at most 0.05 m;
  - K >= 9 of 10 at both thread counts.
- **A thread-count-independent sampler is not pursued.** It needed K1 >= 8 and K1 - K2 >= 5. Instead, [status.md](../status.md#limitations) states that a one-thread replay is reproducible but its outcome in this world is one draw.
- **The withheld-frames test stays deferred.** That test (a replay option `--withhold-frames` that preprocesses a cloud but does not feed it to the odometry, separating missing data from the redraw) runs only if K1 >= 4. This result does not meet that, so it waits until the benchmark follow-up delivers a control world that holds.
- **Unchanged**: the missing-cloud warning ([#184](https://github.com/atinfinity/glim_localization/issues/184)), the `points_qos` default, and no node session.
