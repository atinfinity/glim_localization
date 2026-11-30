# The IMU gap self-reset turns with the gyro ([#117](https://github.com/atinfinity/glim_localization/issues/117))

- **Change**: after an IMU gap of at most `imu_gap_reset_max`, the self-reset no longer holds the last orientation. It turns it with the bias-corrected gyro from the last pose to the reset frame (`bridge_with_gyro` in `gyro_bridge.hpp`: rate linear between consecutive samples, also across the hole; velocity constant in the body frame; position over the same steps). The gyro history is filled in `insert_imu` (reset mode only), trimmed at each pose but not at dropped frames, cleared on LOST, external reset and IMU clock restart, and limited to `imu_gap_reset_max` + 2 s. Without cover the orientation is held as before, with a warning. `ResetExtrapolation`, `frames.csv`, the parameters and the defaults are unchanged; the wheel extrapolation and `relocalize()` are not touched. `sim/scripts/drops.py` pins the settle time of the turn rows.
- **Decisions**:
  - The bridge is a trapezoid across the hole. It is exact only when the rate is nearly linear there. Errors above about 10 deg may still not recover.
  - Turn rows pinned: 0.1, 0.3, 0.45 s, below 0.05 m from at most 3.0 s after the window end (same limit as the other places, set before the runs). No limit, weight or default was changed.
  - A gap right after an external reset has no gyro history and falls back to the held orientation (test `HoldsTheOrientationWithoutGyroCover`).
  - Existing wheel reset tests now expect the bridged pose, with an analytic allowance for the single step across the hole, (w dt)^2 / 24 * v dt (1.6 mm at 0.8 rad/s and 2 m/s). Straight cases keep 1 mm.
- **Verification** (arm64, Docker, image `glim_localization:main-4f81643`, CPU; one simulated recording, not real data: dataset sha256 `f5419d41...`, 601 frames):
  - Prediction on the stored `imu.csv` with the header: bridge yaw error at turn 0.1, 0.3, 0.45 s +0.017, -0.044, -0.234 deg (held: -10.75, -17.84, -24.78). Stop rule 1 deg: met.
  - Unit tests 433 of 433. The new tests against the unfixed module: `GyroBridgesATurn` and 4 others in `test_wheel_odometry` fail (position 0.199 m against 0.0026 m, yaw 22.9 deg). 8 mutants (bias sign, skipped hole, velocity not rotated, straight position, left rotation, history trimmed at drops, always fallback, no clear on external reset): 8 killed, library hash changed each time and equal after the restore (`0b4f7de6...`).
  - `drops`, new binary (replay `046d4758...`), twice, commits `ef1f3a8` and `1298a07`, exit 0, 29 pass and 9 recorded; the two runs have equal bytes in all 40 runs. Second run with the turn pins: passed. Turn rows:

    | Case | Resets | ATE max (whole run) | Rotation max | Below 0.05 m after the window end | Yaw at the reset frame (after matching) |
    | --- | --- | --- | --- | --- | --- |
    | 0.1 s | 1 | 0.0077 m (before 0.114) | 0.09 deg (9.2) | 0.151 s (0.35) | +0.013 deg |
    | 0.3 s | 1 | 0.0077 m (1.124) | 0.09 deg (17.5) | 0.151 s (1.45) | +0.001 deg |
    | 0.45 s | 1 | 0.0077 m (3.626) | 0.09 deg (24.3) | 0.176 s (7.38) | -0.018 deg |

    The yaw is the estimate after map matching, not the raw reset request. Hold, slalom and t20 (0.1 to 0.45 s): pins pass, 0.1 to 0.176 s.
  - Against a base build of main (`200ddc43...`), same image: `drops` 28 of 40 runs byte-identical, the 12 that differ are exactly the 0.1, 0.3, 0.45 s cases of the four places. `offsets` (with a one-thread config, because the shipped two-thread runs are not byte-deterministic) 84 of 84 identical. `mapchange`: both pass; the suite comparison differs in 4 of 9 trajectories (`same`, `no_island`, `no_east_wall`, `walls_only_two`) and every compiled map differs, as `map_compiler` is not reproducible ([#106](https://github.com/atinfinity/glim_localization/issues/106)). With the new binary on the maps of the base run, 9 of 9 trajectories are byte-identical.
- **Open**: [#117](https://github.com/atinfinity/glim_localization/issues/117) stays open for the status change or a follow-up. Not tested: real data, GPU, `boundary_full`, amd64, the ROS build.
