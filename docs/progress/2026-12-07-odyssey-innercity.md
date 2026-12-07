# Odyssey InnerCity: map age tested on one urban route, criterion A does not hold ([#5](https://github.com/atinfinity/glim_localization/issues/5))

- **Change**: none in the code. This entry records the result of the InnerCity route of the independent-traversal evaluation, run by the rule that was posted on #5 before the mapper and before any localization run ([rule](https://github.com/atinfinity/glim_localization/issues/5#issuecomment-7470025494)). Code: `bb9a852b0a718c13c865674ba86805f3c4e5e4ef` ([PR 290](https://github.com/atinfinity/glim_localization/pull/290)); both sweeps wrote `dirty: false` to `sweep_meta.json`. Results as posted: [gate M](https://github.com/atinfinity/glim_localization/issues/5#issuecomment-7470114241), [runs and criteria](https://github.com/atinfinity/glim_localization/issues/5#issuecomment-7470890627).
- **Data** (not committed): [Odyssey](https://odyssey.uni-goettingen.de/), [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/), [arXiv:2512.14428](https://arxiv.org/abs/2512.14428) (Kurda, Steuernagel, Jung, Baum), route InnerCity. InnerCity1 (2025-06-02) is the map; InnerCity3 (the same day, 119 min later) and InnerCity2 (2025-10-24, 144 days later) are the queries. All three: OS1-128 (128 x 2048), M300 IMU at 250 Hz, identity extrinsic; the setup is equal on both dates as far as the files show.

  | | InnerCity1 (map) | InnerCity3 (query) | InnerCity2 (query, 144 days later) |
  |---|---:|---:|---:|
  | archive size [bytes] | 12447991733 | 17892729901 | 15893966892 |
  | SHA-256 of the archive | `8f4e5109c9497f9864f3033a38746048339b427bdd3aed9241037f1793c035e8` | `7f43c42bfb4e5a0471785c76805055ff3a81d4a797aa98d869554789f7bfcaff` | `e0abff04d889211bb5d0df0eaace26b19baf83c690820bf20fa9b988a10c3166` |
  | LiDAR frames converted (none missing or empty) | 2948 | 4294 | 3810 |

- **Rule** (frozen before any run): a 400 m window W of InnerCity1's reference path, fixed mechanically from the raw files; a map-only gate M on a rigid fit over the map poses of W (1.0 m line); 20 runs, one each; gate E (setup); criterion A (age); criterion S (pose-error signals); five predictions; and a table E that maps each result to a decision. The full text is in the [rule comment](https://github.com/atinfinity/glim_localization/issues/5#issuecomment-7470025494).
- **Window W**: InnerCity1's arc length 10 m to 410 m, 831 map frames; the runs use W shortened by 20 m at both ends. All limits lie between two frames.

  | Name | Limit [s] | Frames |
  |---|---|---:|
  | fit window, InnerCity1 | 1748860115.25 to 1748860198.35 | 831 |
  | InnerCity3 pass through W (gate M) | 1748867237.25 to 1748867388.15 | 1509 |
  | InnerCity2 pass through W (gate M) | 1761301135.95 to 1761301255.45 | 1195 |
  | InnerCity3 start `w` to end | 1748867244.35 to 1748867385.45 | N = 1411: 662 moving, 749 standing |
  | InnerCity2 start `w` to end | 1761301139.85 to 1761301252.85 | N = 1130: 543 moving, 587 standing |

- **Gate M**: passes. Mapper on InnerCity1 (shipped mapping config, mapper alone): 2948 frames, 171 submaps, `failed: false`, 2917 trajectory poses. Output, identical for both queries because the fit and its 831 poses do not depend on the query: `selected 831 of 2917, max 0.708 m at stamp 1748860115.300046, median 0.239 m, p95 0.549 m, coverage ok`.
- **The 20 runs**: each ran once; nothing was rerun and none is void. Both sweeps reused the one map. Every localization run of InnerCity3 started at `w`, with the start moved by `s` along the reference direction of travel and turned by `yaw` about map z. "Wrong frames" are the report's class (error above 2 m or 30 deg); none of them was a blind frame (wrong and TRACKING), in any run. The wrong frames of `s4`, `s8` and `s16` without the search were all INITIALIZING, at the start of the window before the run converged; every later frame is TRACKING.

  | Run (InnerCity3) | no search: outcome, exit | no search: frames estimated, wrong | search: outcome, exit, score |
  |---|---|---|---|
  | `exact` | completed, 0 | 1411 of 1411, 0 | completed, 0, 0.9763 |
  | `near` (0.5 m, 2 deg) | completed, 0 | 1411 of 1411, 0 | completed, 0, 0.9763 |
  | `s4` | completed, 0 | 1411 of 1411, 1 | completed, 0, 0.9760 |
  | `s8` | completed, 0 | 1411 of 1411, 6 | **rejected**, 1, best 0.663 |
  | `s16` | completed, 0 | 1411 of 1411, 29 | **rejected**, 1, best 0.275 |
  | `yaw45` | **lost**, 1 | 50 of 1411, 50 | completed, 0, 0.9759 |
  | `yaw90` | **lost**, 1 | 50 of 1411, 50 | completed, 0, 0.9763 |
  | `yaw180` | **lost**, 1 | 50 of 1411, 50 | completed, 0, 0.9759 |

  InnerCity3: 12 runs completed (exit 0) and 4 ended with exit 1 (`rejected`: `s8_search`, `s16_search`; `lost`: `yaw45_nosearch`, `yaw90_nosearch`, `yaw180_nosearch`). The two rejections stop at the first frame ("initial pose search (yaw) at 1748867244.400 s rejected the given pose ... is below 0.700"; runner-up 0.171 at 44.2 deg and 0.168 at 43.6 deg, 24 of 24 candidates). The three lost runs have 50 estimated window frames each, all wrong (49 INITIALIZING and 1 LOST), and no moving frame right.

  InnerCity2 (`exact` and `near`, each with and without the search): all 4 completed, exit 0, 1130 of 1130 frames estimated, right 1130, wrong 0. Search scores: `exact` 0.9123, `near` 0.9115.
- **Gate E**: passes. `Gate E: passes: exact_nosearch@w rows 1411 and estimated 1411 of 1411, right 1411 of 1411 (100.0 %), ATE rmse 0.2425 m`.
- **Criterion A** (`exact_nosearch@w`, moving frames, InnerCity2 against InnerCity3): does not hold.

  | | InnerCity3 exact | InnerCity3 near (guard) | InnerCity2 exact | Age effect | Line |
  |---|---:|---:|---:|---:|---:|
  | right share | 1.0000 | 1.0000 | 1.0000 | 0.00 pts | > 5 pts |
  | DEGRADED, LOST or missing | 0.0000 | 0.0000 | 0.0000 | 0.00 pts | > 2 pts |
  | median `inlier_ratio` of right TRACKING frames | 0.9693 | 0.9692 | 0.9333 | 0.036 lower | > 0.1 |

  The guard (`near` against `exact` on InnerCity3) differs by 0.0001 in the ratio and by nothing in the other two lines. ATE RMSE over the window: 0.2425 m (InnerCity3) and 0.2894 m (InnerCity2). Mean error vector over right moving frames in the map frame: (+0.028, -0.008, +0.033) m and (+0.002, -0.001, +0.063) m, so no horizontal offset between the two dates' references shows up. Over all frames (descriptive) the ratio effect is 0.0505 (0.9569 against 0.9064).
- **Criterion S**: undetermined (`0 blind runs < 2; 0 blind frames < 100`). The wrong-yaw starts without the search ended LOST, the offset starts converged after INITIALIZING frames, and no run had a wrong TRACKING frame, so the zero-flag thresholds (`inlier_ratio` < 0.879201, `residual` > 0.724028, `map_conditioning` < 0.108476) flag 0 of 0 blind frames.
- **Search on `exact`**: accepted on both queries, with score 0.9763 (InnerCity3) and 0.9123 (InnerCity2). Neither run has a blind frame.
- **Predictions**:
  1. Gate M maximum 0.3 to 0.7 m: **missed** (0.708 m, at the first frame of the fit window).
  2. Gate E passes: held.
  3. A does not hold, with the ratio lower by 0.02 to 0.1: held (0.036).
  4. S undetermined: held.
  5. The search rejects `exact` with a score below 0.7 on both queries: **did not hold** (accepted, 0.9763 and 0.9123).
- **Decisions** (table E of the rule):
  - A does not hold: "map changes" is recorded as tested for age on one urban route, 144 days apart. Controlled changes stay with the synthetic suite.
  - S undetermined: the item from [#203](https://github.com/atinfinity/glim_localization/issues/203) is recorded as not decidable on the public data tried, because no run here had blind frames.
  - The search accepts `exact` and that run has no blind frame: for [#210](https://github.com/atinfinity/glim_localization/issues/210), the OS1-128 rejection is not general.
- **Limits**:

  > [!WARNING]
  > This is one route, one run per case, and two drives. Age is not separated from traffic, parked cars or foliage. More than half of each query's window is standstill, and those frames decide nothing. The criteria rest on 662 and 543 moving frames. The map is older than the query; the reverse is not tested. The start velocity is the reference's (oracle). The 16 InnerCity3 runs share 141 s of data. The map outside W is not checked by any gate and is not used.

  The right share was already 100 % in all three runs, so this says nothing about larger or different changes.
- **How it was run**: Docker limited to 8 GB on an arm64 Mac, CPU, shipped config and threads. The mapper took 76.2 s and peaked at 4.66 GB RSS (indicative, shared host). The sweeps mounted the main repository's `.git` read-only so that `sweep_meta.json` could read the clean state of the tree; no command, number or option changed.
- **Open**:
  - Closing [#5](https://github.com/atinfinity/glim_localization/issues/5) is the owner's decision.
  - [#210](https://github.com/atinfinity/glim_localization/issues/210) gets the note that the OS1-128 rejection is not general.
