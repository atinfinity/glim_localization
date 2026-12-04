# The yaw search at later start stamps of the OS1-128 tail ([#210](https://github.com/atinfinity/glim_localization/issues/210))

- **Change**: docs only. [#210](https://github.com/atinfinity/glim_localization/issues/210) asks why the shipped yaw search rejected the right pose on GLIM's public OS1-128 sample (best ratio 0.685 against 0.7, [#5 entry](2026-12-04-os1-128-real-signals.md)). This entry covers its items 1 and 2: item 1, how the search score differs from the ratio the tracker reports; item 2, whether the right yaw still scores below 0.7 when the search starts later in the same tail. Both are answered by the same 16 runs, made with the script of [#213](https://github.com/atinfinity/glim_localization/pull/213). No code, config or default changes.
- **Rule**: [frozen rule](https://github.com/atinfinity/glim_localization/issues/210#issuecomment-7414627553), posted before any run; the runs use `e4f78e5`, the merge commit of [#213](https://github.com/atinfinity/glim_localization/pull/213) ([note](https://github.com/atinfinity/glim_localization/issues/210#issuecomment-7415445198)). Every run was made once; nothing was rerun, added or changed after a result was read. No run is void.

> [!WARNING]
> The ratios of the reference frames were read before the rule was written: the `exact` run without the search of [#5](https://github.com/atinfinity/glim_localization/issues/5), including its ratio at the five frames used below (0.783, 0.906, 0.946, 0.995, 0.991), and the gyro rates at them. The start stamps are a fixed 5 s grid, not chosen from those values, but the predictions were written knowing them. The reference is GLIM's own trajectory, not ground truth.

## Item 1: search score against tracker ratio (code reading)

Read on main at `fd40103`, before the runs:

| Aspect | Search (`run_init_search`, `score_candidate`) | Tracker (`evaluate_map_quality`) | Different? |
| --- | --- | --- | --- |
| Function | `map_inlier_ratio` | `map_inlier_ratio` | No |
| Voxel level | finest level of at least 0.5 m (`inlier_ratio_level`, [#200](https://github.com/atinfinity/glim_localization/issues/200)) | same | No. Not a cause. |
| Correspondence distance | none: voxel occupancy (`gtsam_points::overlap`) | same | No. Not a cause. |
| Points | all preprocessed points in the IMU frame (10130 at 593.552 s) | `frame->frame`, same preprocessed points | No |
| Deskewing | none (comment at `odometry_estimation_localization.cpp:820`) | frame 0: none, as upstream builds it; later frames: deskewed with the IMU prediction | **Yes, from frame 1 on** |
| Pose | LM (10 iterations, all levels, no IMU, rigid 6 DoF) from the candidate | frame 0: the given pose; later: smoother estimate | **Yes** |
| Tiles | reselected at the registered pose | those chosen at the IMU prediction | Minor, same parameters |

So the search and the tracker's frame 0 score the same undeskewed scan with the same function; they differ in the pose (the search refines it). The tracker's later frames differ from both in deskewing and pose. The runs measure, per start stamp `s`, three ratios of the same scan:

- `r_tracked`: the frame at `s` in the earlier `exact` run without the search (deskewed, estimated pose);
- `r_first`: frame 0 of a run without the search started at `s` at GLIM's pose (not deskewed);
- `r_search`: the search score of a run with the search started at `s`.

`r_tracked - r_first` is the first-scan deficit, `r_search - r_first` the gain of the search's refinement.

## Setup

- **Data and map**: as the [#5 rule](https://github.com/atinfinity/glim_localization/issues/5#issuecomment-7411776114): `os1_128_01_downsampled`, prefix map of the first 80 s (the cached map of the passing smoke run, mounted read-only), shipped config plus the OS1 `T_lidar_imu`, `record_map_conditioning: true`, search keys as shipped (range 180 deg, step 15 deg, threshold 0.7). Reference: GLIM's 1122 poses (`map_full/traj_glim.txt` of the cache).
- **Build**: `e4f78e5`, clean tree (`sweep_meta.json`), core built in Docker; 492 of 492 tests passed. Mac arm64 Docker (image `glim_localization:main-4f81643`), CPU.
- **Cache lock**: the smoke run's output is mounted read-only, with a separate writable file bound over `cache/.lock` so that the sweep can take its lock without writing to the cache.
- **No [#209](https://github.com/atinfinity/glim_localization/issues/209) workaround**: `LD_LIBRARY_PATH` was not changed.
- **Runs**: the gate (`exact` with the search at 593.552 s), then per start stamp `exact_nosearch`, `exact_search` and `yaw90_search` (turned 90 deg about map z through the IMU position), each to the end of the tail. Start stamps: frames 50, 100, 150, 200 and 250 of the 302 tail frames; `--start` is the stamp minus 0.01 s, the initial pose GLIM's pose at that stamp. Exit codes: 0 everywhere, except 1 for the gate and both search runs at 598.552 s, all three search rejections.

## Gate

Passed: rejected, 24 of 24 candidates, best ratio 0.686 (within 0.01 of 0.685).

```text
initial pose search (yaw) at 593.552 s rejected the given pose: best inlier ratio 0.686 (yaw correction 2.7 deg) is below 0.700 (runner-up 0.237 at -27.5 deg; 24 of 24 candidates in 3.374 s); the localization is lost until it is initialized again
```

## Results per stamp

The scan and the ratios. Gyro is the mean gyro norm over the scan; frame 0 offset is the distance of the tracker's frame 0 pose from the given pose in the run without the search.

| Start [s] | Gyro [rad/s] | GLIM speed [m/s] | `r_tracked` | `r_first` | Frames 1 to 3 | `r_search` | `r_tracked - r_first` | `r_search - r_first` | Frame 0 offset |
|---|---|---|---|---|---|---|---|---|---|
| 598.551899509 | 2.316 | 1.243 | 0.783 | 0.502 | 0.778, 0.769, 0.746 | 0.485 | 0.281 | -0.017 | 0.092 m, 2.42 deg |
| 603.551314660 | 0.802 | 1.238 | 0.906 | 0.759 | 0.905, 0.898, 0.897 | 0.747 | 0.148 | -0.011 | 0.148 m, 1.15 deg |
| 608.549479980 | 0.569 | 1.115 | 0.946 | 0.921 | 0.947, 0.946, 0.949 | 0.916 | 0.025 | -0.005 | 0.093 m, 0.83 deg |
| 613.550329949 | 0.377 | 1.206 | 0.995 | 0.994 | 0.995, 0.993, 0.991 | 0.993 | 0.001 | -0.001 | 0.110 m, 0.43 deg |
| 618.550219070 | 1.014 | 1.263 | 0.991 | 0.703 | 0.989, 0.983, 0.987 | 0.727 | 0.288 | 0.024 | 0.205 m, 0.56 deg |

The searches. `exact_search` and `yaw90_search` gave the same best and runner-up scores at every stamp (`yaw90_search` at 598.552 s: 0.470, runner-up 0.207); the yaw corrections of `yaw90_search` are those of `exact_search` minus 90 deg, within 0.1 deg (at 598.552 s: -87.1 against 2.9 deg). All searches scored 24 of 24 candidates. Search time per stamp (`exact_search` / `yaw90_search`): 598.552 s 3.757 / 3.699 s, 603.551 s 3.358 / 3.663 s, 608.549 s 3.718 / 3.876 s, 613.550 s 3.970 / 3.756 s, 618.550 s 4.038 / 4.027 s.

| Start [s] | `exact_search`: result, best, yaw correction | Runner-up, gap | `yaw90_search`: result, yaw correction | Accepted pose from GLIM | Frames TRACKING / DEGRADED / LOST | right / between / wrong (unpaired) | ATE RMSE [m] (`exact_search` / `yaw90_search`) |
|---|---|---|---|---|---|---|---|
| 598.551899509 | rejected (low score), 0.485, 2.9 deg | 0.210, 0.275 | rejected (low score), -87.1 deg | no frame estimated | - | - | - |
| 603.551314660 | accepted, 0.747, -0.9 deg | 0.237, 0.510 | accepted, -90.9 deg | 0.161 m, 1.86 deg: right | 198 / 0 / 0 | 201 / 0 / 0 (1) | 0.0243 / 0.0242 |
| 608.549479980 | accepted, 0.916, 0.2 deg | 0.251, 0.666 | accepted, -89.8 deg | 0.119 m, 1.13 deg: right | 148 / 0 / 0 | 151 / 0 / 0 (1) | 0.0238 / 0.0238 |
| 613.550329949 | accepted, 0.993, 0.2 deg | 0.326, 0.667 | accepted, -89.8 deg | 0.122 m, 0.52 deg: right | 98 / 0 / 0 | 101 / 0 / 0 (1) | 0.0250 / 0.0251 |
| 618.550219070 | accepted, 0.727, -0.7 deg | 0.277, 0.450 | accepted, -90.7 deg | 0.386 m, 0.89 deg: right | 48 / 0 / 0 | 51 / 0 / 0 (1) | 0.0664 / 0.0664 |

The frame counts and classes (classes of the #5 rule: right within 0.5 m and 5 deg of GLIM) are the same for both search runs at each stamp. A rejected search exits 1 and estimates no frame.

## Predictions

| # | Prediction | Result |
|---|---|---|
| 1 | Gate reproduces: rejected, best ratio within 0.01 of 0.685 | **Hit.** Rejected, 0.686, 24 of 24. |
| 2 | `exact_search` rejected at 598.552 s with a score below 0.685, accepted at 608.549, 613.550 and 618.550 s (no prediction at 603.551 s) | **Hit.** Rejected at 598.552 s with 0.485; accepted at 608.549 (0.916), 613.550 (0.993) and 618.550 s (0.727). It was also accepted at 603.551 s (0.747). |
| 3 | `r_first < r_tracked` at all five stamps; the deficit largest at 598.552 s and smallest at 613.550 s | **Miss.** `r_first < r_tracked` at all five (deficit 0.001 to 0.288) and the smallest is at 613.550 s (0.001), but the largest is at 618.550 s (0.288), not 598.552 s (0.281). |
| 4 | `r_search - r_first` between 0 and 0.08 at all five stamps | **Miss.** Negative at four stamps (-0.017, -0.011, -0.005, -0.001); 0.024 only at 618.550 s. |
| 5 | Where `exact_search` is accepted, `yaw90_search` is accepted at a right pose | **Hit.** Accepted at a right pose at all four such stamps (603.551, 608.549, 613.550, 618.550 s). |

## Outcome: O3 (mixed)

- **Not O1**: the right yaw scored at least 0.7 at 4 of the 5 stamps (0.747, 0.916, 0.993, 0.727), but prediction 3 misses.
- **Not O2**: the only stamp where the right yaw scored below 0.7 is 598.552 s (0.485 and 0.470), where `r_tracked` is 0.783, below 0.9.
- **What it changes, per the rule**: recorded as mixed, with the tables above. The defaults stay as shipped. No further stamps on this sequence. Item 3 of [#210](https://github.com/atinfinity/glim_localization/issues/210), the search with the shipped settings on other real data, comes next and is still required before item 4 (whether the threshold, or what the score measures, should change).

> [!NOTE]
> No threshold is read from these numbers, and none of the observations below is a result of the rule.

## Observations

Stated as observations only; none was predicted, and none decides anything.

- **618.550 s**: frame 0 read 0.703 at GLIM's pose while the tracked frame at the same stamp read 0.991, and frames 1 to 3 read 0.983 to 0.989. The accepted search pose there was 0.386 m from the given pose, the largest frame 0 offset of all runs (0.205 m without the search, also the largest of those), and its ATE RMSE over 51 frames was 0.0664 m, against 0.0238 to 0.0251 m at the other stamps.
- **`r_search - r_first` is negative at four stamps**: the search's refined pose scored lower than GLIM's pose on the same scan at 598.552, 603.551, 608.549 and 613.550 s, by 0.001 to 0.017. Prediction 4 assumed that the refinement does not lower the score, as at 593.552 s in [#210](https://github.com/atinfinity/glim_localization/issues/210) (frame 0 0.643, search 0.685); here it raised it only at 618.550 s.
- **The deficit is not ordered by gyro rate**: by gyro rate the stamps run 598.552 (2.316 rad/s), 618.550 (1.014), 603.551 (0.802), 608.549 (0.569), 613.550 s (0.377); by deficit 618.550 (0.288), 598.552 (0.281), 603.551 (0.148), 608.549 (0.025), 613.550 s (0.001). Only the first two are swapped, but 618.550 s has less than half the gyro rate of 598.552 s and a slightly larger deficit.
- **The deficit is mostly gone by frame 1**: at every stamp frames 1 to 3 read within 0.04 of `r_tracked`, while frame 0 read up to 0.288 lower.
- **At 598.552 s** the tracked ratio itself is below 0.8: 0.783, and 0.746 to 0.778 at frames 1 to 3.

## What this cannot show

- **One sequence, one map, six scans** (the gate and five stamps).
- **Confounding**: the start stamp and the place are confounded with the rotation rate.
- **Attribution**: `r_tracked - r_first` attributes the deficit to deskewing only by exclusion; nothing here separates deskewing from anything else special about frame 0.
- **No threshold**: a threshold cannot be read from these numbers.
- **No ground truth**: the reference is GLIM's trajectory; errors shared with GLIM cancel.

## Open

- [#210](https://github.com/atinfinity/glim_localization/issues/210): item 3 (the search on other real data at a known right pose, under its own rule), then item 4.
