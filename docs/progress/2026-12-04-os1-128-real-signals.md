# Wrong-pose signals, map conditioning and the node at 1x on the OS1-128 sample ([#5](https://github.com/atinfinity/glim_localization/issues/5))

- **Change**: docs only. The three [#5](https://github.com/atinfinity/glim_localization/issues/5) items of the frozen rule were run as written: A1, the ratio and residual at right and wrong poses ([#203](https://github.com/atinfinity/glim_localization/issues/203)), with the map conditioning ratio on real data ([#205](https://github.com/atinfinity/glim_localization/issues/205)); A2, the node at 1x on a real bag ([#13](https://github.com/atinfinity/glim_localization/issues/13)). [status.md](../status.md#limitations) gets one real-data sentence. Two follow-ups: [#209](https://github.com/atinfinity/glim_localization/issues/209) (the sweep script cannot find the CPU odometry module in the dev image) and [#210](https://github.com/atinfinity/glim_localization/issues/210) (the shipped yaw search rejected the right pose).
- **Rule**: [frozen rule](https://github.com/atinfinity/glim_localization/issues/5#issuecomment-7411776114) and [clarifications](https://github.com/atinfinity/glim_localization/issues/5#issuecomment-7411997585), both posted before any run; the runs use the merge commit of [#208](https://github.com/atinfinity/glim_localization/pull/208), `559d8bf` ([note](https://github.com/atinfinity/glim_localization/issues/5#issuecomment-7412744492)). Every run was made once; nothing was rerun or changed after a result was read.

> [!WARNING]
> The reference is GLIM's own trajectory on the full sequence, not ground truth. "Right" and "wrong" mean "agrees or disagrees with GLIM" (within 0.5 m and 5 deg; beyond 2 m or 30 deg). Errors shared with GLIM cancel.

## Data and setup

- **Data**: GLIM's public `os1_128_01_downsampled` (ROS 2), `os1_128_01_downsampled.tar.gz` from [Zenodo record 7233945](https://zenodo.org/record/7233945), SHA-256 `c9ef22dfbeded4e3731a98804c0c9d4360f5039b418d7e2f5a19e85b55da7f94`. `bag_to_replay.py` wrote 1153 frames and 11525 IMU samples (relative per-point times, nothing excluded).
- **Provenance note**: these counts are the same as those of the "private OS1-128 recording" of the earlier smoke test ([PROGRESS](../PROGRESS.md), [real-data prep](2026-11-25-real-data-prep.md)): 1153 frames and 11525 IMU samples. This entry does not say that the two are the same bag.
- **Setup**: `scripts/smoke_os1_128.sh` at `559d8bf` passed (map from the first 80 s, localization on the held-out tail from 85 s, 302 of 302 frames, ATE 0.0251 m against GLIM's 1122 poses; Step 1 recorded 0.0232 m, in the Status section of [#5](https://github.com/atinfinity/glim_localization/issues/5)). The sweep (`scripts/os1_128_pose_sweep.sh`) reused that run's config and cached prefix map, checked against its cache keys; `sweep_meta.json` records `559d8bf`, clean tree. Shipped config plus the OS1 `T_lidar_imu`, shipped threads, `record_map_conditioning: true`. Mac arm64 Docker (image `glim_localization:main-4f81643`), CPU, host shared with another session.
- **A2**: a throwaway wrapper (not in the repo) around the unchanged `sim/scripts/bench_recorder.py`: the shipped launch with `use_sim_time`, the prefix map, `ros2 bag play` at 1x from start offset 85.021 s (first scan at the tail stamp), shipped QoS. The node was active before playback and every run played 302 scans to the end (no A2 run is void).

## A1: replay sweep

The gate of E passed: `exact` without the search estimated 302 of 302 frames, ATE RMSE 0.0251 m (below 0.05 m).

| Case | No search: outcome (exit) | Rows | TRACKING / DEGRADED / LOST | right / between / wrong | ATE [m] | Search on: best ratio, yaw correction |
|---|---|---|---|---|---|---|
| `exact` | completed (0) | 302 | 298 / 0 / 0 | 301 / 0 / 0 | 0.0251 | rejected: 0.685, 2.7 deg |
| `near` (0.5 m, 2 deg) | completed (0) | 302 | 298 / 0 / 0 | 301 / 0 / 0 | 0.0253 | rejected: 0.686, 0.7 deg |
| `yaw45` | lost (1) | 50 | 0 / 0 / 1 | 0 / 0 / 50 | 9.60 | rejected: 0.685, -42.3 deg |
| `yaw90` | lost (1) | 50 | 0 / 0 / 1 | 0 / 0 / 50 | 19.75 | rejected: 0.685, -87.3 deg |
| `yaw180` | lost (1) | 121 | 10 / 80 / 1 | 0 / 0 / 121 | 6.76 | rejected: 0.685, -177.3 deg |
| `t4` | completed (0) | 302 | 298 / 0 / 0 | 296 / 1 / 4 | 0.353 | rejected: 0.686, 2.7 deg |
| `t8` | lost (1) | 50 | 0 / 0 / 1 | 0 / 0 / 50 | 29.77 | rejected: 0.236, 3.1 deg |

- Rows not in the three states are INITIALIZING (49 in `yaw45`, `yaw90` and `t8`, which never left it before LOST; 30 in `yaw180`; 4 elsewhere). One row per completed run has no reference stamp within 0.01 s (unpaired).
- **Every search run was rejected**, the exact pose included: the best inlier ratio was below `init_yaw_search_min_inlier_ratio` 0.7, with 24 of 24 candidates scored in about 3.2 s. The replay exits 1 and writes no estimated frame (one `dropped` row). See [#210](https://github.com/atinfinity/glim_localization/issues/210).
- **One blind run**: `yaw180` without the search, 10 wrong frames in TRACKING. `t4` converged to the right pose (its 4 wrong frames are not TRACKING). With the position-only classes of [#203](https://github.com/atinfinity/glim_localization/issues/203), `yaw180` has 16 right, 9 between and 96 wrong frames: 16 frames near GLIM's position but turned count as wrong only through the rotation term.

**Signals** (right TRACKING frames of `exact`, `near` and `t4`, pooled; blind frames of `yaw180`):

| Signal | Right TRACKING (n = 890): min / p1 / median / p99 / max | Blind (n = 10): min / median / max |
|---|---|---|
| `inlier_ratio` | 0.699 / 0.729 / 0.947 / 0.996 / 0.997 | 0.278 / 0.310 / 0.316 |
| `residual` | 0.236 / 0.240 / 0.368 / 0.477 / 0.500 | 1.745 / 1.807 / 2.027 |
| `map_conditioning` | 0.0845 / 0.0958 / 0.218 / 0.354 / 0.377 | 0.0078 / 0.0084 / 0.0089 |

Zero-flag thresholds (ratio below 0.699161, residual above 0.499937, and their OR) each flag 10 of 10 blind frames; `map_conditioning` below 0.0844765 also flags 10 of 10 (descriptive). The secondary views (right frames at or after 3 s, 813 of them; position-only classes) give the same flags.

**Criterion S: undetermined.** 1 blind run (needs 2) and 10 blind frames (needs 100); 890 right TRACKING frames meet their guard. The 10 out of 10 flagged above is therefore no evidence of separation: one run, ten consecutive frames of one place.

**Item 3 ([#205](https://github.com/atinfinity/glim_localization/issues/205)), `exact` without the search**: 302 estimated frames, no `nan`, none below 0.03 (0 of 302). Min 0.0845, p5 0.102, median 0.218, p95 0.329, max 0.377. For comparison only: 0.03 is the lower end of the synthetic room-and-corridor band before the corridor, and the plain corridor read 0.005 ([#205 entry](2026-12-04-map-conditioning-ratio.md)). No threshold, no verdict. The plot over time that the rule asks for was made; it is attached to a [PR comment](https://github.com/atinfinity/glim_localization/pull/211#issuecomment-7413249753) and not committed. With the search the run was rejected, so it has no frames.

## A2: node at 1x, 3 runs

| Run | CPU per scan [ms] | CPU [% of a core] | Latency median / p95 / max [ms] | Played | Not received | Received, no pose | Peak RSS [MiB] | 1-min load before / after |
|---|---|---|---|---|---|---|---|---|
| 1 | 78.5 | 78.5 | 43.6 / 49.1 / 94.9 | 302 | 2 | 1 | 2782 | 2.34 / 2.55 |
| 2 | 76.9 | 76.9 | 41.9 / 49.4 / 105.7 | 302 | 0 | 1 | 2781 | 2.50 / 2.37 |
| 3 | 80.6 | 80.6 | 42.6 / 64.5 / 125.0 | 302 | 0 | 1 | 2786 | 2.50 / 3.39 |

- The scan without a pose is the first one in every run: the node dropped it for an IMU gap (593.552 to 593.652 s), because playback starts mid-bag and the first IMU sample comes after the first scan. Run 1 also missed 2 scans at the node's input, so 3 of 302 scans (1.0 %) had no pose there; runs 2 and 3, 1 of 302 (0.3 %).
- ATE against GLIM, for reference: 0.024 m RMSE in every run, over 298 to 300 poses.
- **Final state: not captured.** The wrapper read one `/diagnostics` message after playback and got the relocalize entry, not the state. The last scan of every run has a pose and the node log shows no state change, but that is not the state.

## Predictions

| # | Prediction | Result |
|---|---|---|
| 1 | `exact` and `near`, with and without the search: 302 of 302, ATE below 0.05 m | **Miss.** Without the search: 302 of 302, 0.0251 and 0.0253 m. With the search both were rejected. |
| 2 | At least 3 of the 5 large-offset runs without the search are blind | **Miss.** 1 (`yaw180`). `yaw45`, `yaw90` and `t8` ended LOST after 50 rows without TRACKING; `t4` converged. |
| 3 | Right frames: median ratio below 0.99 | **Hit.** Median 0.947. |
| 4 | S does not hold | **Not decidable**: S is undetermined. |
| 5 | The `map_conditioning` interquartile ranges of right and blind frames overlap | **Miss.** Right 0.131 to 0.254, blind 0.0081 to 0.0087, from 10 frames of one run. |
| 6 | Node: more than 124 ms of CPU per scan, and one run with more than 5 % of scans without a pose | **Miss.** 76.9 to 80.6 ms; at most 1.0 % without a pose. |

## Decisions (section F)

- **S undetermined.** Why: on this sequence the wrong starts mostly end LOST (`yaw45`, `yaw90`, `t8` never left INITIALIZING) or converge (`t4`); only `yaw180` was blind, for 10 frames, and the search runs gave no frames at all. [#203](https://github.com/atinfinity/glim_localization/issues/203)'s decision stands (documented limitation, no detector study). No further cases are added on this sequence.
- **Item 3**: record only, for [#205](https://github.com/atinfinity/glim_localization/issues/205).
- **A2: the decision is not complete.** The first F row has two triggers. The 5 % trigger does not fire (worst run 1.0 %). The final-state trigger cannot be evaluated, because the final state was not captured, so the first row cannot be excluded. Both rows agree that the numbers are only indicative and that nothing is tuned from them, and that is all this entry takes from A2. No real-time claim. No issue is opened: the rule forbids a rerun after reading, and capturing the final state belongs in the next node run, tracked on [#5](https://github.com/atinfinity/glim_localization/issues/5).
- **The search rejections** are a finding about the shipped search settings on one scene, not a defect proven in general (section G): [#210](https://github.com/atinfinity/glim_localization/issues/210). No setting is tuned from this run.

## Deviations

- **Sweep, first attempt**: it stopped before any replay with "the module libodometry_localization_cpu.so ... is not on LD_LIBRARY_PATH". The replay key looks up the config's modules on `LD_LIBRARY_PATH` only, and in the image that module is only in `/ws/build/core`, on the replay binary's RUNPATH. The sweep was run again with `/ws/build/core` prepended to `LD_LIBRARY_PATH`; nothing else changed and no frame had been written. Bug: [#209](https://github.com/atinfinity/glim_localization/issues/209).
- **A2 final state**: not captured (above).
- **A2 evaluation**: the summary of each run says `error` because one pose has no GLIM reference within the stamp tolerance (as the one unpaired row in A1). This is the ATE check of `compare_methods.py`, not a node failure; the ATE above is over the other poses, and the table does not use it.

## What this cannot show

- **One sequence, one sensor, one map, one day.** Any threshold read here is fitted and scored on the same frames.
- **Map density.** One map density; it does not test the synthetic reason against a fixed threshold (a right pose reads about 0.995 on a full map and 0.5 on a thinned one).
- **Dependence.** Frames within a run are consecutive scans of one place, and the 14 runs share 30 s of data. The 10 blind frames are one run.
- **No ground truth.** Errors shared with GLIM cancel; the class limits (0.5 m, 2 m, 30 deg) are far above the 2 cm consistency.
- **Times.** Shared host, Docker on a Mac. The A2 numbers say nothing about another machine, and do not settle the 0.61 to 1.06 time ratio of Step 1.

## Open

- [#209](https://github.com/atinfinity/glim_localization/issues/209): the sweep's module lookup.
- [#210](https://github.com/atinfinity/glim_localization/issues/210): the yaw search score on real scans.
- [#5](https://github.com/atinfinity/glim_localization/issues/5): the [#203](https://github.com/atinfinity/glim_localization/issues/203) item (ratio and residual at right and wrong poses on real data) is undetermined on this sequence, not settled; it needs other real data.
- [#5](https://github.com/atinfinity/glim_localization/issues/5): the A2 final state was not captured, so the A2 decision under F is not complete; the next node run on a real bag should read the state from the node's status (no separate issue, see Decisions).
- [#5](https://github.com/atinfinity/glim_localization/issues/5): "Test a perturbed initial pose and map changes" stays open (map changes on real data are not covered).
