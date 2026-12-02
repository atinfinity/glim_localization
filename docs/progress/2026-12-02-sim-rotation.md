# Fast rotation world: a ladder of yaw rates ([#145](https://github.com/atinfinity/glim_localization/issues/145)), PR 1

- **Change**: a Gazebo world `sim_eval_yard_spin` (the yard with another run), selected with `SIM_WORLD` like the other yard worlds (one-thread compile and replay); tests of the run, the phases, the path and the fit of the run to the IMU gates of `check_data.py` in `scripts/tests/test_sim_world.py`; a section in [docs/sim_eval.md](../sim_eval.md#fast-rotation). This PR adds the world, the rule and the predictions, and a first look with the offline replay on one machine. The reading script (PR 2) and the benchmark session (PR 3) follow.

> [!NOTE]
> **Not deskewing.** `gpu_lidar` renders every scan at one instant and the clouds have no per-point time, so this case has no motion distortion: it tests large rotations between scans (up to about 17 deg per scan at 3 rad/s and 10 Hz), rate reversals, and the initial guess of each method (IMU-predicted or from the previous motion). It does not test deskewing. The Gazebo IMU has white noise only (0.002 rad/s, 0.02 m/s^2), no bias, scale error or range limit, so the methods that use it get an almost perfect gyro. Both are said again with every result of this case.

## Decisions (fixed before the first recording)

- **World** (`sim/worlds/sim_eval_yard_spin.sdf`): the models, physics, plugins and rig of `sim_eval_yard.sdf` (a test compares them), so the map is the yard's. The yard rather than the room: the run needs about 28 m of straight in a part with structure in range, which the yard has along y = 4 m west of its open area (x < 44 m); the room's straights are shorter.
- **Run**: start at (4, 4, 1) facing +x; hold 2 s, 0 to 1 m/s in 2 s, 1 m/s for 3 s (**P0**, 0 to 7 s). Then four steps, k = 1..4 with the peak yaw rate A = 0.5, 1, 2, 3 rad/s, in this order (a method that breaks at a high rate is read last). Each step is six segments:
  - **stop** 1 s (1 to 0 m/s);
  - **spin** in place: `w` bump of amplitude A over 4 pi / A s (25.13, 12.57, 6.28, 4.19 s), one full turn; peak angular acceleration A^2 / 4 (up to 2.25 rad/s^2);
  - **hold** 4 s;
  - **start** 1 s (0 to 1 m/s);
  - **shake** while driving at 1 m/s: `w` sine of amplitude A, 2 cycles in 2 s, zero net yaw; the rate reverses every 0.5 s, the yaw swings up to A / pi rad (0.95 rad at 3 rad/s), the angular acceleration peaks at 2 pi A (18.8 rad/s^2 at 3 rad/s) and the centripetal force at A m/s^2. Left first in steps 1 and 3, right first in steps 2 and 4 (amplitude -1 and -3), so that the sideways shifts of the shakes (0.2 to 0.9 m) cancel in part;
  - **cruise** 3 s at 1 m/s.
  Then a stop over 1 s and a hold to 105 s (`SIM_DURATION=105`, 1051 scans). The heading is +x after every spin and every shake. The integrated path stays within x 4 to 32 m and y 3.6 to 4.5 m, 3.6 m or more from every piece. Seed 1.
- **Top rate 3 rad/s** (172 deg/s): 17 deg between scans at 10 Hz, the range of a fast handheld or legged platform and above a ground vehicle's, inside the range of any MEMS gyro. Without distortion a faster step would grow less realistic rather than harder in the way that matters, so there is none.
- **Phases**, by simulation time from the segment list (the plugin is a function of simulation time only; a test pins the table):

  | Step | A [rad/s] | spin [s] | hold [s] | shake [s] | cruise [s] |
  |---|---|---|---|---|---|
  | 1 | 0.5 | 8.0 to 33.1327 | 33.1327 to 37.1327 | 38.1327 to 40.1327 | 40.1327 to 43.1327 |
  | 2 | 1 | 44.1327 to 56.6991 | 56.6991 to 60.6991 | 61.6991 to 63.6991 | 63.6991 to 66.6991 |
  | 3 | 2 | 67.6991 to 73.9823 | 73.9823 to 77.9823 | 78.9823 to 80.9823 | 80.9823 to 83.9823 |
  | 4 | 3 | 84.9823 to 89.1711 | 89.1711 to 93.1711 | 94.1711 to 96.1711 | 96.1711 to 99.1711 |

  P0 is 0 to 7 s; the end (stop and hold) is 99.1711 to 105 s. A pose belongs to a phase by its stamp, start included, end excluded.
- **Map**: as in the main table: sdf2map (density 400, voxel 0.05 m, seed 42) to `map.pcd`, `map_compiler --grid-size 50 --voxel-size 0.1 --num-threads 1`, `map_export.pcd` for the baselines.

### Assumptions checked before writing the world

- **The plugin takes the durations**: `ScriptedMotion` reads `duration` as a double and requires only > 0; the profile is a function of the simulation time, so 4.1887902 s is fine. Read, not run.
- **The benchmark takes a 105 s run**: `bench_run.sh` plays the whole bag at rate 1.0 with no limit on the play (the corridor's 124 s and the loop's 600 s ran); its waits are for start-up only. Read, not run.
- **The fit to `check_data.py`** (the corridor's first recording failed its gyro check by design: a straight run has no yaw rate). Every gate against this run:
  - hold (gravity over the first 2 s): the run holds 2 s, as every world.
  - gyro z, peak rate above 0.3 rad/s: 3 rad/s.
  - gyro z rmse below 0.02 rad/s and horizontal acceleration rmse below 0.1 m/s^2 with a peak above 0.3 m/s^2: a host-free model of the rig (1 ms steps, the profile's velocities, the yaw read before each step, the IMU at the yaw axis, the rig's noise, the dataset's stamps) is run through `check_data.check_imu` itself. On the room's run the model reproduces the recordings so far (gyro z rmse 0.0005 to 0.0007 rad/s, acceleration 0.0062 to 0.0064 m/s^2) for an IMU lag of -2 to -1 ms or of -5.5 to -4 ms (the check's even-length moving averages shift the two sides by different half windows, so the model's best lag is not 0). On this run the model passes for every lag from -8 to +4 ms (gyro z rmse 0.0023 to 0.0068 rad/s at the room's lags, 0.0159 at +4 ms) and fails the gyro check from +6 ms. So the margin is at least 6 ms beyond the lags that match the room. Tests: `test_the_rig_model_reproduces_the_imu_checks_of_the_room_recordings`, `test_the_spin_run_passes_the_imu_checks_from_8_ms_before_to_4_ms_after_the_lags_of_the_room`, `test_the_spin_run_would_fail_the_gyro_check_with_a_lag_6_ms_beyond_the_room`. A direct estimate on the room recording (gyro z against the ground-truth rate, the lag of least rmse on a 0.25 ms grid) gives -0.5 ms, with a flat minimum (0.00201 at 0, 0.00200 at -0.5 ms; noise-limited).
  - scan to map (every frame's median distance at most 0.05 m): the main risk at high rates, if the scans were rendered at another time than their stamp. Measured on the room recording's end turn (31 frames, 50.5 to 53.5 s, ground-truth rate 1.09 to 1.57 rad/s) with the ground-truth time shifted by dt: the mean median is 0.0298 m at dt = 0 and grows symmetrically (0.0302 at +/-1 ms, 0.0312 at +/-2 ms, 0.0371 at +/-6 ms). The render offset is therefore 0 within 1 ms, and a turn at 3 rad/s should not move the medians; the recordings so far have a worst frame of 0.030 to 0.032 m.
  - counts, periods, first stamps: as every world, for 105 s.
- **Motion model of the NDT baseline** (lidar_localization_ros2 `6f6cf9a`, `registration_seed_policy.hpp` and `param/localization.yaml`, read on GitHub): with the IMU, the seed of each scan is the IMU preintegration (`use_imu_preintegration: true`), with guards (`imu_prediction_correction_guard_yaw_deg: 4`, `imu_seed_consistency_max_rotation_error_deg: 5`); without the IMU (`--no-imu` sets `use_imu_preintegration` false), the seed is the previous scan's motion (`predict_pose_from_previous_delta: true`), a constant velocity guess. What the guards do in a fast turn was not read.

## Rule (fixed before the first recording)

For a run, the poses of the method are matched to the ground truth by stamp (`traj_gt.txt`, interpolated), in the map frame, which is the world frame.

- Translation error: the 3D distance between the estimated and the true position. Yaw error: the absolute wrapped difference of the yaws.
- **Holds the burst** (step k): the max translation error over the poses of spin k and shake k is below 0.3 m and the max yaw error below 3 deg, and at least 95 % of the scans in spin k and shake k have a pose.
- **Recovers** (step k): every pose in the last 2 s of hold k and in the last 2 s of cruise k is within 0.1 m and 1 deg (and there is at least one pose in each).
- **Holds at A**: both. **First break** of a run: the lowest A of a step that does not hold, or none. A step after a break is read and marked "after a break".
- **Silent** (a step that does not hold the burst): at least 95 % of the scans of spin k and shake k whose pose is beyond 0.3 m or 3 deg are TRACKING (`frames.csv` in the replay; for the node, the share of scans with a pose, the source fixed for the corridor in [the readings entry](2026-12-02-sim-corridor-readings.md), since the node publishes DEGRADED poses and none for LOST).
- **Control**, inside the same run: step 1 (0.5 rad/s, below the turns of the room and the corridor, 1.57 rad/s, which the methods pass). **Attributed** to the rate for a method: step 1 holds in 3 of 3 runs of the session (for the first look: in the one replay); else that method's ladder is reported, not attributed. No second world and no second session.
- The outcomes of the benchmark (`compare_methods.py`, [docs/benchmark.md](../benchmark.md)) and the session validity rules apply unchanged. The table shows counts over 3 runs, never a majority.

## Predictions (fixed before the first recording)

1. **check_data.py passes**: gyro z rmse between 0.002 and 0.007 rad/s, horizontal acceleration rmse between 0.006 and 0.011 m/s^2, worst scan-to-map frame below 0.035 m.
2. **glim_localization, CPU and GPU odometry**: first break none; in step 4 the max translation error over the burst is below 0.15 m and the yaw error below 1.5 deg; every step recovers; outcome `pass` or `inaccurate`; GPU and CPU have the same first break and burst errors within 0.05 m of each other. The first look (CPU odometry, offline replay) shows the same.
3. **NDT with the IMU**: first break none or at 3 rad/s. **Low confidence**: the IMU seed is almost exact here, but what its guards (4 deg, 5 deg) do in a turn of 17 deg per scan was not read.
4. **NDT without the IMU**: first break at 2 or 3 rad/s, in a shake (the constant velocity guess is wrong by about 2 pi A x (0.1 s)^2 rad at a reversal, 3.6 deg per rad/s of A; in a spin by A^2 / 4 x (0.1 s)^2, at most 1.3 deg); it recovers in the cruise after the break. **Low confidence**: NDT's basin in rotation at a 1 m resolution was not measured.

## Stop rules

- `check_data.py` fails: stop and report with its JSON. The run, the world and the gates are not changed to make it pass; any change (for example a lower top rate) is a new rule in a new entry, written before the next recording, and the failed recording is listed there. If the cause is the check's own resolution, that is reported as such and still needs the new entry.
- No change of the world, the run, the phases or the rule after the first recording is seen. Every method holding at 3 rad/s is a result, not a reason to add a faster step (that is another case).
- Step 1 does not hold for a method: that method is "not attributed", with no rerun to fix it.
- An invalid session gets one rerun, never a third.
