# The damping of the first pose does not explain the slow recovery after a turn gap ([#117](https://github.com/atinfinity/glim_localization/issues/117))

- **Change**: a measurement only. No code, config or default changed.
- **Decisions**:
  - Question: before [#120](https://github.com/atinfinity/glim_localization/pull/120) the self-reset after an IMU gap of 0.3 s in a turn started 17.5 deg off and needed 1.45 s to recover. One candidate was the damping on the first pose (`init_pose_damping_scale`, default 1e2). Fixed before the runs: below 0.05 m within 0.5 s after the window end means the damping; ATE max above 0.5 m means the map matching settles in a wrong minimum; anything else is inconclusive.
  - Result by that criterion: the second, for both values. What the runs show is narrower: **the damping is not the cause**. The velocity prior, the bias damping and the IMU factors were not varied, and a slow convergence per update is not separated from a wrong minimum. No further conditions were added.
- **Verification** (one simulated recording, not real data; case `imu_turn_0p3` of `drops`, one thread, CPU, arm64, image `glim_localization:main-4f81643`; code `c5c831a`, before #120, library `c2efe9884df8`, replay `200ddc431435`; the three configs differ only in that key). The control is byte-identical to the stored run (trajectory `0e138d0b49df`). The values 1e0 and 1e-2 differ from each other by at most 3.2e-6 in a pose component, so the damping is already negligible at 1e0; both differ from the control.

  | Scale | Yaw error of the reset frame | ATE max | Below 0.05 m after the window end |
  | --- | --- | --- | --- |
  | 1e2 (control) | -17.47 deg | 1.1242 m | 1.451 s |
  | 1e0 | -17.47 deg | 1.1405 m | 1.451 s |
  | 1e-2 | -17.47 deg | 1.1405 m | 1.451 s |

  In all three the state is `TRACKING` from 0.55 s after the window end with a position error of 0.62 m, which grows to 1.12 m or more; the inlier ratio is 0.55 to 0.68 until the first frame below 0.05 m, where it is 0.975 (control) or 0.980, and 0.958 to 0.989 from there to the end.
- **Open**: the cause of the slow recovery. On this recording the gyro bridge of [#120](https://github.com/atinfinity/glim_localization/pull/120) removes such a start, so it is not followed up. An initial pose that is off by 30 deg in yaw recovers slowly too ([offset sweep](2026-11-30-sim-offset-sweep.md)); whether the cause is the same is not known.
