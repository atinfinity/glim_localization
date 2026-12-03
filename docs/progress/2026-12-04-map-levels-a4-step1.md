# Map levels A4 as a default candidate, step 1 ([#196](https://github.com/atinfinity/glim_localization/issues/196))

- **Change**: none to the code or the configs. This entry records step 1 of [#196](https://github.com/atinfinity/glim_localization/issues/196): the check of A4 (`map_voxel_resolutions` [0.25, 0.5, 1.0, 2.0], nothing else changed) as the default, against today's default D [0.5, 1.0, 2.0]. A4 keeps the 2.0 m level, which the [yaw search entry](2026-12-03-yaw-search-map-levels.md) found decides the e2e search case.
- **Result**: **step 1 fails at gate M4.** M0 holds and M1 to M3 pass, but the full robustness suite has 2 cases that D passes and A4 does not.
- **Decision**: under the frozen rule, the CPU and GPU defaults stay [0.5, 1.0, 2.0], X2 ([0.25, 0.5, 1.0]) stays a documented option, and step 2 (the benchmark host session) does not happen. No other list is tried in [#196](https://github.com/atinfinity/glim_localization/issues/196).

> [!IMPORTANT]
> The candidate, gates, lines and predictions were fixed in the issue body before any run and were not edited (its sha1 was checked before the first run and again after the last). Nothing was rerun after a result was read.

## Setup

- Offline CPU replay on the Mac (Docker, arm64), 2026-12-04 04:08 to 04:43 JST.
- Source: origin/main `f99e880`. Image `glim_localization:main-4f81643` (the image of the [#187](https://github.com/atinfinity/glim_localization/issues/187) runs), a new build volume, core built once. Every arm ran on this one binary.
- Configs: copies of the [#187](https://github.com/atinfinity/glim_localization/issues/187) configs. A4 arms change only `map_voxel_resolutions`, in both the CPU and the GPU json (the replay is CPU, so the GPU json is inert). For M1 and M4 the tree's two configs were edited to A4 in the experiment tree, uncommitted.
- Threads: T1 has every thread count at 1. T2 in the corridor has preprocess 2 and odometry 1; in the yard and room it is the shipped threads.
- `replay_args.json` shows the intended effective list in every run of every gate.
- One lock per batch, no other container running. The load at the start of each batch was 2.1 to 3.3, except at the start of the M4 A4 arm (5.25).

## Gates against the frozen lines

| Gate | Line (frozen, shortened) | Result | Verdict |
|---|---|---|---|
| M0 validity | `test_replay_e2e.sh` exits 0; D on the undropped control at T1 has e_x at the end of A in +1.0 to +1.2 m; effective list as intended | exit 0; e_x +1.115 m (trajectory byte-identical to E0, default, of the [map voxel resolutions entry](2026-12-03-replay-map-voxel-resolutions.md)); list [0.5, 1.0, 2.0] everywhere | holds |
| M1 synthetic e2e | exit 0 with A4, and `pose_t4_yaw0_search_mt2.5` rejected as out of range | exit 0 (determinism check 0 m); out of range: 0.867 at 179.9 deg, 2.98 m, beyond 2.50 m | pass |
| M2 control corridor | per arm: K_B >= 9 of 10, spread of e_x at the end of A <= 0.05 m, time <= 1.5x | see below | pass, 3 of 3 arms |
| M3 yard and room | per arm: no D TRACKING frame leaves TRACKING, no new reset, no LOST; ATE RMSE and max each rise by at most 1 mm; time <= 1.5x; peak RSS <= 1.5x | see below | pass, 6 of 6 arms |
| M4 yaw search | no case that D accepts within the limits (0.1 m, 1 deg) ends otherwise with A4; no case that D rejects is accepted beyond the limits with A4 | 2 cases D accepts end LOST with A4 | **fail** |

**M2** (drop sets k11 to k20, D and A4 interleaved per drop set, 60 replays, all exit 0). The time denominator is D on the same 10 drop sets in the same batch.

| Arm | A4 K_B (LOST) | A4 e_x end of A [m] | Spread [m] | Worst max \|e_x\| in B [m] | Median pre+odo A4 / D [ms] | Ratio |
|---|---|---|---|---|---|---|
| T1 | 10 of 10 (0) | -0.010 to +0.009 | 0.019 | 0.12 | 14.18 / 13.14 | 1.08x |
| T2 round 1 | 10 of 10 (0) | -0.008 to +0.010 | 0.017 | 0.12 | 12.31 / 11.30 | 1.09x |
| T2 round 2 | 10 of 10 (0) | -0.008 to +0.010 | 0.017 | 0.12 | 12.69 / 11.29 | 1.12x |

D in the same batches, not judged: K_B 0 of 10 in every arm (spread 0.350 to 0.373 m, worst max |e_x| in B 75.84 to 78.70 m), as known for the default.

**M3** (D and A4 interleaved, 12 replays of 600 poses, all exit 0; D at T1 byte-identical to the [#187](https://github.com/atinfinity/glim_localization/issues/187) runs). Every arm: 596 of 600 TRACKING in both D and A4, no TRACKING frame lost, no reset, no LOST.

| World | Arm | ATE RMSE D / A4 [mm] | ATE max D / A4 [mm] | Time D / A4 [ms] (ratio) | Peak RSS D / A4 [MiB] (ratio) |
|---|---|---|---|---|---|
| yard | T1 | 4.0 / 3.9 | 8.6 / 7.6 | 15.52 / 19.10 (1.23x) | 854.3 / 1066.0 (1.25x) |
| yard | T2 r1 | 4.0 / 3.8 | 8.5 / 7.6 | 10.06 / 12.89 (1.28x) | 861.1 / 1076.1 (1.25x) |
| yard | T2 r2 | 4.0 / 3.8 | 8.5 / 7.6 | 10.16 / 12.32 (1.21x) | 857.4 / 1080.0 (1.26x) |
| room | T1 | 2.5 / 2.3 | 7.7 / 6.8 | 15.81 / 18.51 (1.17x) | 767.1 / 948.0 (1.24x) |
| room | T2 r1 | 2.5 / 2.3 | 7.4 / 6.6 | 10.09 / 12.43 (1.23x) | 765.9 / 951.3 (1.24x) |
| room | T2 r2 | 2.5 / 2.3 | 7.4 / 6.6 | 10.47 / 12.91 (1.23x) | 757.5 / 945.9 (1.25x) |

The ATE does not rise anywhere: RMSE falls by 0.16 to 0.18 mm and max by 0.71 to 1.05 mm. Map load (reported, not judged): A4 0.041 to 0.100 s, D 0.029 to 0.198 s.

## M4: the full robustness suite

`replay_robustness.py --suite full --jobs 3 --keep-runs`, one input (the M0 e2e dataset) for both arms, 208 cases each. D 04:34:18 to 04:37:44 (206 s, load 2.09 at the start); A4 04:37:49 to 04:42:05 (255 s, load 5.25 at the start). Both suite runs exit 0; the full suite is reported only, so its exit code does not judge the cases. No case timed out.

| Outcome | pass | inaccurate | rejected_low_score | rejected_ambiguous | lost | low_tracking |
|---|---|---|---|---|---|---|
| D | 101 | 56 | 22 | 12 | 9 | 8 |
| A4 | 100 | 52 | 22 | 11 | 19 | 4 |

192 cases keep their outcome and 16 change:

| Case | D | A4 | Judged |
|---|---|---|---|
| `pose_t3_yaw45_nosearch` | pass (ATE max 0.011 m, mean inlier 0.959) | lost (LOST at 10.2 s, ATE max 132.8 m, mean inlier 0.335) | **violation** |
| `map_drop90` | pass (ATE max 0.019 m, mean inlier 0.495) | lost (LOST at 4.9 s, ATE max 0.0097 m, mean inlier 0.165) | **violation** |
| `pose_t2_yaw10_search` | rejected_ambiguous (0.997 at -10.0 deg against 0.952 at 169.9 deg) | pass (accepted at -10.0 deg, score 0.903, ATE max 0.010 m) | no: rejected to accepted within the limits |
| `pose_t0_yaw45_nosearch`, `pose_t0.5_yaw45_nosearch` | inaccurate | low_tracking | no |
| `pose_t1.5_yaw45_nosearch` | lost | inaccurate | no |
| `pose_t1.5_yaw60_nosearch`, `pose_t2_yaw90_nosearch`, `pose_t3_yaw90_nosearch`, `pose_t4_yaw90_nosearch` | low_tracking | lost | no |
| `pose_t1.5_yaw90_nosearch`, `pose_t2_yaw60_nosearch`, `pose_t3_yaw60_nosearch`, `pose_t4_yaw30_nosearch` | inaccurate | lost | no |
| `pose_t8_yaw135_nosearch` | low_tracking | inaccurate | no |
| `map_drop95` | low_tracking | lost | no |

The 13 changes in the last six rows are between failure kinds: neither side is accepted within the limits. No change is between two kinds of rejection. Of the 99 cases with the yaw search, only `pose_t2_yaw10_search` changes.

**Why the fail counts.** The gate is named "yaw search", but its frozen line covers every case of the full suite, so the two non-search violations count. Neither uses the yaw search: one is an unsearched start pose, the other a map change.

**The two violations**
- `pose_t3_yaw45_nosearch`: D converges and passes; A4 diverges to an ATE max of 132.8 m and ends LOST. Its mean inlier ratio is 0.335.
- `map_drop90` (90 % of the map points removed): A4 stays accurate (ATE max 9.7 mm) but ends LOST. It never leaves INITIALIZING: 49 frames INITIALIZING, then LOST at 4.9 s, with inlier ratios of about 0.16 throughout. D, with ratios of about 0.49, reaches TRACKING in its first second.

> [!NOTE]
> A reading, not a finding: `map_drop90` looks like the quality monitor reacting to a lower inlier ratio from the 0.25 m level, not a wrong pose. The shipped `degraded_inlier_ratio` is 0.3 and `lost_frames` 50, and A4's ratio stays under 0.3 for the 50 frames to LOST, which is consistent with it. The monitor's state was not traced, and no run tested this reading.

**Nothing was rerun.** Each M4 case is one run per arm. The reading script crashed once after printing the violations; it was fixed and read the same `results.json` again.

**The load at the A4 start, and determinism.** The A4 arm started at a load of 5.25, against 2.09 for D. Whether that matters depends on whether the suite is deterministic, and that is not established:
- `test_replay_e2e.sh` checks determinism on one case only: two sequential replays of the e2e run (shipped config, two threads), with the same `stamp_ns` and `result` columns and poses within 1e-3 m. In M1 that check gave 0 m.
- [docs/replay.md](../replay.md) says the e2e checks determinism, but says nothing about the run-to-run determinism of the full suite. It notes that amd64 and arm64 give slightly different errors for the same case, and that the quick suite uses only cases with a wide margin for that reason.
- The suite cases use the shipped config, with `num_threads` 2 in the preprocess and the odometry. An [earlier entry](2026-12-01-imu-gap-gyro-bridge.md) found shipped two-thread runs not byte-deterministic, and [status.md](../status.md#limitations) claims byte reproducibility only for one-thread replays and does not say whether two-thread replays repeat. In this session too, the two-thread rounds 1 and 2 of M3 (shipped threads) differ in bytes (yard D `7eb7a8e5` against `2e748300`), though not in the table's ATE columns.

So each M4 outcome is one sample of a run that is not known to be repeatable. A repeat could differ in a case near a boundary, and this entry cannot say whether the load played a part. The rule fixes the result anyway: nothing is retried after a result is read, so the fail stands.

**Yaw search scores at the same end pose** (A4 minus D, descriptive):
- accepted in both arms (65 cases, end yaw within 0.031 deg): -0.090 to -0.095;
- `rejected_ambiguous` t3 cases: -0.094 to -0.095;
- `rejected_low_score` t8 cases: -0.106 to -0.109;
- `rejected_low_score` t6 cases: -0.130 to -0.151. Most t6 cases end at a different yaw in A4; at the same end yaw (within 1 deg; yaw5, yaw10, yaw20) the drop is -0.135 to -0.151, with `pose_t6_yaw10_search` at -0.151 (0.596 to 0.445).

## Predictions

| # | Prediction (short) | Verdict | Observed |
|---|---|---|---|
| P1 | M1 passes; out of range at 2.98 m, score 0.85 to 0.89 | **held** | 2.98 m, 0.867 |
| P2 | M2 K_B 10 of 10 in all 3 arms; worst max \|e_x\| in B <= 0.2 m; spread <= 0.02 m | **held** | 10 of 10; 0.12 m; 0.019 / 0.017 / 0.017 m |
| P3 | time 1.10x to 1.35x in every cell, Mac and host | **broken** (Mac) | M2 1.08x and 1.09x are under 1.10x (1.12x in range); M3 1.17x to 1.28x in range. Host not run |
| P4 | M3 all 6 arms pass; largest ATE max rise in the yard, 0.3 to 0.9 mm; peak RSS 0.9x to 1.2x | **broken** | the arms pass, but the ATE max falls everywhere, and peak RSS is 1.24x to 1.26x |
| P5 | M4: no case changes between accepted and rejected; A4 scores 0.05 to 0.15 lower at the same end pose | **broken** | `pose_t2_yaw10_search` flips from rejected to accepted; the `pose_t6_yaw10_search` drop is 0.151 at the printed resolution |
| P6 to P8 | step 2 (host) | not tested | step 2 not unlocked |

## Deviations

None changes a result.
- The source is origin/main `f99e880`, newer than the commit the plan named. The commits between them change only docs.
- The A4 arms change both the CPU and the GPU json; [#187](https://github.com/atinfinity/glim_localization/issues/187) changed the CPU json only. The replay is CPU, so the GPU json is inert.
- M2 runs one batch of 20 replays per arm, D and A4 interleaved per drop set. The time denominator is the median over all estimated frames of the 10 D runs of the same batch.
- The first M3 launch failed before any replay: the script lacked the execute bit. No replay ran and no result existed; after the fix it was launched again. This is a setup fix, not a retry of a result.
- M3 used the [#187](https://github.com/atinfinity/glim_localization/issues/187) judge with X2 renamed to A4 and the time line set to the frozen 1.5x.
- M4 ran D with the HEAD jsons mounted read-only over the A4-edited tree files, then A4 on the edited tree. The search cases use `init_yaw_search_max_translation` 0, the suite default.
- The M4 reading script crashed after printing the violations (the accepted search result is a dict, not a string). It was fixed to read it; the outcomes come from the same `results.json`, and nothing was rerun.

**Cost**: about 35 min of Docker time on the Mac. No host was used.

## Decision under the rule

Step 1 stops at its first failed gate, M4, which is also its last; no gate was skipped. Under the decision rule:
- the CPU default (the two CPU configs and the fallback in the code) stays [0.5, 1.0, 2.0];
- the GPU default (the two GPU configs) stays [0.5, 1.0, 2.0];
- X2 stays a documented option ([Map voxel resolutions](../maps.md#map-voxel-resolutions)), and the [benchmark](../benchmark.md#map-voxel-resolutions-option) records this check;
- step 2 does not happen, and no other list is tried in [#196](https://github.com/atinfinity/glim_localization/issues/196).

## What this does and does not show

**Shows**
- On this binary and Mac, A4 cures the control corridor at T1 and T2 (10 of 10 in each arm), costs 1.08x to 1.28x the time and about 1.25x the RSS, and does not raise the ATE in the yard and room.
- In one run of the full suite, A4 turns two passing cases without the search into LOST, one of them a divergence to 132.8 m.

**Does not show**
- Why A4 diverges in `pose_t3_yaw45_nosearch`, or why `map_drop90` ends LOST. The quality monitor reading above is untested.
- Whether the M4 outcomes repeat: each is one run, under a different load per arm, of a suite not known to be deterministic.
- Anything on amd64, on the GPU, or in the node.

## Open

- The A4 failure modes are in [#197](https://github.com/atinfinity/glim_localization/issues/197):
  - the divergence of `pose_t3_yaw45_nosearch` without the search;
  - the quality monitor's inlier-ratio threshold (`degraded_inlier_ratio`) against finer map levels, which score lower.
- A possible approach, not yet planned: coarse levels used only by the yaw search, so the tracking levels can be finer without changing what the search reaches (as in the [yaw search entry](2026-12-03-yaw-search-map-levels.md#open)).
