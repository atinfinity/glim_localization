# Map form measurement: dump, compiled dump and PCD export ([#223](https://github.com/atinfinity/glim_localization/issues/223))

- **Change**: [What to load at run time](../getting_started.md#what-to-load-at-run-time) keeps its recommendation. Its "not benchmarked" and "not attributed" statements are replaced by the numbers below, the "use 9 with 50 m tiles" sentence gets the note that these maps did not exercise it, and the yaw search finding is stated. No default changes (`--grid-size` 20, `map_max_submaps` 5). Documentation only.
- **Measured**: 99 offline replays (`glim_localization_replay`, CPU odometry, 2 threads, `--k-neighbors` 10), commit `bb9a852` (clean tree, the build of the [#5](https://github.com/atinfinity/glim_localization/issues/5) InnerCity runs), image id `sha256:d0b6b75a91ad9f830520a524da375320ed0b46c7eb6e28ca7f2cf5c676d6b448`, arm64 Docker on a shared Mac, one container at a time, three rounds in fixed arm orders, 37.9 min. The rule was fixed before the first run ([rule](https://github.com/atinfinity/glim_localization/issues/223#issuecomment-7500226214), [inputs](https://github.com/atinfinity/glim_localization/issues/223#issuecomment-7500692727), [result](https://github.com/atinfinity/glim_localization/issues/223#issuecomment-7501530324)).
  - Arms: A1 dump as written, A2 compiled dump, A3 dump with `map_max_submaps` 2, A4 export compiled with `--grid-size 20`, A5 export with `--grid-size 50`, A6 the A5 map with `map_max_submaps` 9 (the exports with `--voxel-size 0.1`; `map_max_submaps` 5 unless stated).
  - Maps: the synthetic corridor of [#61](https://github.com/atinfinity/glim_localization/issues/61) (seeds 42 to 44, four cases each, 12 runs per arm), the Gazebo yard of [#147](https://github.com/atinfinity/glim_localization/issues/147) (3 runs per arm, hashes checked), InnerCity3 on the InnerCity1 map (A1, A2, A5, 3 runs each, gate E of #5).
- **Results** (corridor ATE: mean over passing tracking runs; yard: median of 3; T is the median time per frame, relative within this session only):

  | Map | Arm | Passes | ATE | T ms | Peak RSS MB | Tiles per frame |
  |---|---|---|---|---|---|---|
  | corridor | A1 | 12/12 | 5.19 mm | 6.88 | 469 | 3.74 |
  | | A2 | 12/12 | 5.19 mm | 6.82 | 470 | 3.74 |
  | | A3 | 12/12 | 7.18 mm | 4.19 | 269 | 2.00 |
  | | A4 | 12/12 | 12.14 mm | no T (spread 0.224) | 310 | 2.66 |
  | | A5 | 11/12 | 5.24 mm | 3.23 | 266 | 2.00 |
  | | A6 | 11/12 | 5.24 mm | 3.31 | 263 | 2.00 |
  | yard | A1 | 3/3 | 13.91 mm | 17.23 | 1220 | 5.00 |
  | | A2 | 3/3 | 13.91 mm | 18.38 | 1224 | 5.00 |
  | | A3 | 3/3 | 19.01 mm | 8.68 | 670 | 2.00 |
  | | A4 | 3/3 | 13.99 mm | 6.50 | 1026 | 3.97 |
  | | A5 | 3/3 | 11.65 mm | 6.14 | 807 | 2.53 |
  | | A6 | 3/3 | 11.65 mm | 5.91 | 813 | 2.53 |
  | InnerCity3 | A1 | gate E 3/3 | 0.2425 m | 64.08 | 6774 | 5.00 |
  | | A2 | gate E 3/3 | 0.2426 m | 64.41 | 6776 | 5.00 |
  | | A5 | gate E 3/3 | 0.2441 m | 19.64 | 3482 | 3.32 |

  Minimum yaw search margin on the corridor (3 searches per arm): A1 and A2 0.106, A3 0.101, A4 0.066, A5 and A6 -0.012 (2 of 3 accepted).
- **Verdicts**:
  - **R1 (the PCD export as the recommended form): not met**, on the corridor only. A5 against A1: passes 11 against 12, yaw searches accepted 2 against 3, minimum margin -0.012 against 0.106. Everything else was met: yard passes, ATE (corridor +0.06 mm, yard -2.27 mm, from the unrounded values), T ratio 0.471 and 0.357, InnerCity3 gate E. The failing run is `search_yaw60` on seed 44: scores 0.905 at a 119.9 deg correction and 0.893 at the true -60 deg, rejected as ambiguous, the replay stopped LOST. The guidance stays.
  - **R2 (`--grid-size` default 50): not met**, by the same run (11 against 12, 2 against 3, margin -0.012 against 0.066). ATE was met (corridor 6.9 mm and yard 2.3 mm better than A4) and yard T was met (0.945); corridor A4 has no T, which counts as not met. 20 stays.
  - **"Use 9 with 50 m tiles": outcome 4, not exercised by these maps.** A6 used the same number of tiles as A5 in every frame on the corridor and the yard (corridor trajectories byte-equal, yard ATE within 0.003 mm). The sentence stays with that note.
- **Predictions**: 2 of 6 hit (3 and 6).
  - Miss 1: R1 failed, but not by the margin alone: one search was rejected outright, which also cost a pass. The yard half held.
  - Miss 2: A1 and A2 agree in passes and ATE, but yard T differs by 6.7 % (18.38 against 17.23 ms), above 5 %.
  - Hit 3: A3 on the yard 19.01 mm, T 8.68 against 17.23 ms.
  - Miss 4: R2 failed by the yaw search, not by time (A5 was not slower than A4).
  - Miss 5: the same number of tiles in every frame and byte-equal corridor trajectories, but the yard trajectories of A6 and A5 differ (ATE within 0.003 mm).
  - Hit 6: A2 1411 of 1411 at 0.2426 m.
- **Deviations**:
  - The rule's "exact" tracking start on the corridor was clarified before the first run: the four #61 cases are used as they are, and "exact" means `e2e` (0.3, -0.2, 0.1 m and 3 deg off). No count or pass line changed.
  - One run (`s44 A5 offset_b`) was not started on its first turn by the lock guard and ran on the one more try at the end, as the rule allows. The load at every start was below 2.0 (highest 1.99). No map void, no run missing, no rerun.
- **What this cannot show**:
  - One synthetic corridor (3 noise draws), one Gazebo yard, one urban drive; CPU only; one shared host, so times are ratios within the session.
  - The yaw search result is one rejection in three starts on a symmetric corridor. It says the 50 m export can cost the search margin there, not how often.
  - The export and the dump differ in tiles and points per frame as well as in format, so the speed gap is not attributed to the format itself.
  - On InnerCity3 the reference is good to a few decimetres: only the pass and the time are read there.
- **Open**:
  - GPU arms, on the next host session;
  - the same forms on real data, [#5](https://github.com/atinfinity/glim_localization/issues/5);
  - whether 9 matters on a map that fills more than 5 tiles of 50 m (none measured here).
