# Independent-traversal evaluation on Odyssey ([#5](https://github.com/atinfinity/glim_localization/issues/5))

- **Change**:
  - `scripts/odyssey_to_replay.py` converts one Odyssey sequence to a replay dataset and builds its ground truth; `scripts/odyssey_align.py` puts the query run's ground truth into the map frame; `scripts/odyssey_eval.sh` builds the map, localizes and evaluates. How to run: [replay](../replay.md#independent-traversals-odyssey).
  - Unit tests: `scripts/tests/test_odyssey_to_replay.py` (synthetic data), run by `scripts/test_python.sh`.
- **Data** (not committed): [Odyssey](https://odyssey.uni-goettingen.de/), CC BY 4.0, [arXiv:2512.14428](https://arxiv.org/abs/2512.14428) (Kurda, Steuernagel, Jung, Baum), route Marketplace, runs Marketplace2 (map) and Marketplace3 (query), chosen before any result was seen. Both are from the same day, about 69 minutes apart, so this is not a long-term test.

  | | Marketplace2 | Marketplace3 |
  |---|---:|---:|
  | archive size [bytes] | 9868987986 | 8373200464 |
  | SHA-256 of the archive | `a08f66fc3132e10070c8569f0d4313fffbf290e666b1631c3299211cb99fc2c6` | `17994a8a0b52b4c64dabf256bfc051b3c3a6008770481931bde05bec21964ff2` |
  | LiDAR frames | 2250 | 1911 |
  | duration [s] | 224.9 | 191.0 |
  | route length [m] | 976.07 | 944.00 |

  The server gave no checksum; integrity rests on the sizes and `gzip -t`.
- **Dataset facts checked against the paper**:
  - Ouster 128 x 2048 at about 10 Hz (262144 points per file, about 230 thousand valid). Per-point `t` runs from 0 to 100 ms; the paper's 1e7 ns is a typo for 1e8. Invalid points have NaN xyz but a valid `t`, so a row is not all NaN.
  - The MEMS IMU is **250 Hz, not 300 Hz** (4.0 ms period, no gaps). The reference is 200 Hz, no gaps.
  - The ground truth file is `refsys/lidar_poses_ref.txt`; the paper's name `ground_truth_poses.txt` is absent.
  - **The published ground truth is not metric.** Against the reference positions (ECEF from latitude, longitude, height), a rigid fit leaves 0.174 m (Marketplace2) and 0.169 m (Marketplace3) rms, an affine fit 3.1 and 3.7 mm. The published east axis is 0.2 % too short (ratio 0.9980) and the north axis 0.1 % too long (1.0010, 1.0009), as from a spherical Mercator projection. A longer baseline grows the error, so the published file is not used. The ground truth here is the reference position (lever arm zero, as the paper states) and orientation, interpolated at the LiDAR stamps, in an ENU frame at the first fix. `geo.json` relates two runs exactly; nothing is fitted.
- **Reference floor** (from the paper): inter-run consistency 0.076, 0.075, 0.066 m per axis (N, W, U; 0.125 m in 3D, from ICP, an upper bound), cadastre check 0.27 m horizontal. The reference's own sigma here has a median of 0.053 m and a maximum of 0.19 m per axis. Errors below about 0.1 m cannot be resolved.
- **Method**: the GLIM map of Marketplace2 is fitted to that run's ground truth (rigid, no scale); Marketplace3's ground truth goes into the map frame through both georeferences. The Marketplace3 estimate is never fitted. Nothing was tuned; the configs are the shipped ones with an identity extrinsic. The initial pose and velocity are Marketplace3's ground truth, so the unperturbed start is an oracle.
- **Verification** (Docker, arm64, Apple M3 host, 8 GB Docker memory shared with other work, CPU module, image `glim_localization:main-4f81643`, scripts as in commit `0c82f7d` apart from comment and docstring edits):
  - **Map**: 2250 frames in 70 s, 114 submaps, peak RSS 2.95 GB, 2219 trajectory poses. The GLIM trajectory of Marketplace2, rigidly fitted to its ground truth, is off by 0.328 m rmse, 0.799 m max, 0.595 deg. Its scale against ECEF is 1.0007 (sim3 fit), so the map is metric. Of the residual, 0.246 m rms is vertical and 0.217 m rms horizontal; the largest mean over a 100 m section is the first one (0.57 m).
  - **Localization**: three replays of Marketplace3, 1911 frames each, all estimated (4 INITIALIZING, 1907 TRACKING, no DEGRADED or LOST). **Diagnostic, not the result:** subtracting the map trajectory's own error at the same places (matched by position and heading, 1880 of 1880 poses) from the localization error leaves 0.158 m rmse, 0.572 m max for replay 1. So the 0.33 m is mostly the map; what is left is tracker error plus the reference's inter-run error (0.125 m in 3D). The script for it is not in the repository.

    | run | ATE translation rmse / mean / max [m] | ATE rotation rmse [deg] | RPE 1 m translation / rotation rmse | odometry mean / p95 / p99 [ms] | time / data |
    |---|---|---:|---|---|---:|
    | control: Marketplace2 on its own map | 0.322 / 0.292 / 0.799 | 0.600 | 0.022 m / 0.031 deg | 53.5 / 44.2 / 1019 | 0.78 |
    | Marketplace3, replay 1 | 0.331 / 0.297 / 0.751 | 0.579 | 0.025 m / 0.032 deg | 51.7 / 42.4 / 963 | 0.75 |
    | Marketplace3, replay 2 | 0.331 / 0.297 / 0.750 | 0.579 | 0.025 m / 0.032 deg | 49.8 / 41.5 / 922 | 0.73 |
    | Marketplace3, replay 3 | 0.331 / 0.297 / 0.751 | 0.579 | 0.025 m / 0.032 deg | 83.4 / 85.3 / 1540 | 1.17 |
    | initial pose + (0.5, 0.5) m, 2 deg | 0.331 / 0.297 / 0.750 | 0.579 | 0.025 m / 0.032 deg | 57.7 / 49.7 / 1085 | 0.83 |
    | initial pose + (1.5, 1.5) m, 10 deg | 0.331 / 0.297 / 0.750 | 0.579 | 0.025 m / 0.031 deg | 60.5 / 54.5 / 1116 | 0.86 |

    The accuracy columns are after the first 3 s (`--settle 3`). The replays agree to 0.0001 m rmse; the frame count and the state counts are equal. Timing varies a lot (replay 3 is 1.6 times slower, and 22.7 % of its frames are slower than the frame period; the perturbed runs and possibly replay 3 shared the host with other containers), so it says nothing about real time. Frame times have a long tail (p99 about 1 s in every run), as in earlier measurements.
  - **Initial pose**: translation error of the first frames, map error included (unperturbed: 0.68 m, then 0.76 m): with 0.5 m / 2 deg 0.58 m and then 0.75 m; with 1.5 m / 10 deg (2.1 m) 2.16, 2.12, 2.08, 1.97, 1.50, 0.60 m, then 0.75 m at 1 s. Both end like the unperturbed run. Each case was run once. Larger offsets and a wrong yaw beyond 10 deg were not tried.
  - **The rotation error of about 0.6 deg is not explained fully.** It is not the tracker alone: the map trajectory of Marketplace2 itself shows it (0.595 deg), and a joint fit of a world-fixed and a body-fixed offset leaves 0.33 deg. The fitted map frame is tilted by about 0.8 deg against the reference's up. The M300's rest acceleration is 0.74 deg off the reference's up in the LiDAR frame; the M300's own orientation output differs from the reference by 0.32 deg. Whether this is a sensor mounting or an accelerometer bias effect was not determined. The rotation numbers are therefore an upper bound for the tracker.
  - Earlier failure, fixed before these results: the first attempt at the map stage stopped in `odyssey_align.py` with a `KeyError` (stale report keys), after the map was built; the map was reused.
- **Limits**: one route, two runs on one day, one sensor setup, CPU module on arm64, default config. No long-term change, no map change, no rain or night, no far initial pose, no global relocalization. No independent check of the reference itself beyond the paper's figures.
- **Open** ([#5](https://github.com/atinfinity/glim_localization/issues/5)): other routes and seasons; map change and a perturbed start beyond 1.5 m / 10 deg; the rotation offset above; why the GLIM map trajectory is off by 0.33 m (the mapping config and its loop closures were not examined), since the map error dominates the result.
