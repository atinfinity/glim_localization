# Corridor world: drift along a degenerate direction ([#145](https://github.com/atinfinity/glim_localization/issues/145)), PR 1

- **Change**: two Gazebo worlds, `sim_eval_corridor` and its control `sim_eval_corridor_feat`, selected with `SIM_WORLD` like the yard (one-thread compile and replay); tests of the geometry, the profile, the phases and the control in `scripts/tests/test_sim_world.py`; a section in [docs/sim_eval.md](../sim_eval.md#corridor). [DESIGN 5.4](../DESIGN.md) says that a scan along a degenerate corridor keeps a high inlier ratio and stays TRACKING, so drift along the axis is neither detected nor corrected, but "not measured on a degenerate corridor". The synthetic corridor of the robustness tests has cross walls and pillars and is not degenerate. This PR adds the world, the rule and the predictions, and a first look with the offline replay on one machine. The reading script (PR 2) and the benchmark session (PR 3) follow.

## Decisions (fixed before the first recording)

- **World** (`sim/worlds/sim_eval_corridor.sdf`): a lobby (free space x 0..20 m, y -6..6 m) with an island, three pillars, a rotated box and a low box, all more than 2 m from the path; its east wall has the mouth of the corridor at y -2..2 m. The corridor is free space x 22.5..230 m, y -2..2 m, between two plain walls 2.5 m thick and 3 m high, closed by an end wall at x 230..232.5 m. No ceiling. The ground is two planes (lobby, corridor) so that the map does not sample ground far from any wall.
- **Control** (`sim_eval_corridor_feat.sdf`): the same models and run (a test compares them) plus 21 square pillars, 0.5 m x 0.5 m x 3 m, on the inner wall faces every 10 m from x = 25 m to 225 m, alternating north and south, 1.5 m from the path.
- **Run**: start at (5, 0, 1) facing +x, hold 2 s, a full turn in place (360 deg over 8 s, peak 1.57 rad/s; added after the first recording, see below), then straight east along y = 0 with yaw 0: 0 to 2 m/s in 3 s, 2 m/s for 51 s, 2 to 1 m/s in 4 s, 1 m/s for 10 s, 1 to 2 m/s in 4 s, 2 m/s for 36 s, 2 to 0 in 2 s, hold 4 s: 124 s (`SIM_DURATION=124`, about 1240 scans), stop at x = 206 m. The plan's estimate of 113 s was replaced by the arithmetic of these segments (116 s without the turn) (the cruise to x = 204 m before the stop); the speed dip runs from x = 110 m to 132 m. Seed 1.
- **Phases**, by the x of the ground truth (the IMU) at the stamp of a pose, from the geometry and the 50 m range of the LiDAR (at +0.10 m in x of the IMU, yaw 0 from the end of the turn): **A** for x ≤ 72.4 m (the mouth, x = 22.5 m, within range), **B** for 72.4 < x < 179.9 m (the LiDAR more than 50 m from the mouth and from the end wall at x = 230 m: only the two side walls and the ground), **C** for x ≥ 179.9 m (the end wall within range). A test derives both bounds from the world and the rig model and checks that nothing but the side walls is within 50 m in B. In time: B is about 45.2 s to 106.0 s, C from 106.0 s; the last 5 s (119 to 124 s) are the end of the stop and the hold, x 205.6 to 206 m.
- **Map**: as in the main table: sdf2map (density 400, voxel 0.05 m, seed 42) to `map.pcd`, `map_compiler --grid-size 50 --voxel-size 0.1 --num-threads 1`, `map_export.pcd` for the baselines.

### Change after the first recording: a turn in place (before any localization output)

- The first corridor recording (116 s, seed 1, 1161 scans) failed `check_data.py` only in its gyro check: gyro z against the ground-truth yaw rate had an rmse of 0.0004 rad/s, but the check also requires a ground-truth yaw rate above 0.3 rad/s (`check_data.py`), which a straight run never reaches. Every other check passed (counts, stamps and rates, the hold, the horizontal acceleration rmse 0.0064 m/s^2, scan to map 1161 of 1161 frames, median 0.029 m). `localize.sh` stops on a failed check, so no replay ran and no localization output was seen.
- Fix: a 360 deg turn in place over 8 s after the 2 s hold, in both worlds (the turn of the room's end, `w` bump 1.5707963). It was added for the gyro check alone. The check is unchanged. The run is 8 s longer (124 s); everything after the turn is the same run, shifted by 8 s.
- The phases stay defined in x (A, B, C as below, unchanged), and no part of the rule or the predictions changes. The failed recording is not part of any result and was not kept in the repository.

### Assumptions checked before writing the world

- **The benchmark takes any recording and its length**: `scripts/sim_benchmark.sh <name>` needs only `out/<name>/` with the recording, the config, the map, `map_export.pcd` and `traj_gt.txt`; `bench_run.sh` plays the whole bag at rate 1.0 with no time limit on the play. Read, not run.
- **sdf2map and the compiler at 230 m**: a walls-and-ground version of the corridor (no lobby features) gave 1 805 311 points (21 MB) in about 4 s of wall time including the container start, and `map_compiler` 641 593 points in 12 tiles of 50 m in about 1 s (Docker on a Mac, arm64). The shipped world adds the lobby features.
- **Where the host sessions record**: the earlier host sessions used a recording made on the Mac and copied to the host (hash-checked), not one recorded there. The corridor session does the same.
- **Motion model of the NDT baseline** (lidar_localization_ros2 `6f6cf9a`): with the IMU, the prediction comes from IMU preintegration with gravity fixed in the map frame ([earlier reading](2026-12-01-bench-reference-per-map.md)); the model of the no-IMU row was not read (the baseline image and the network are not available here). The NDT predictions are therefore of low confidence.

## Rule (fixed before the first recording)

For a run, the poses of the method are matched to the ground truth by stamp (`traj_gt.txt`, interpolated), in the map frame, which is the world frame; the corridor axis is x.

- e_x = estimate x - truth x; e_y, e_z likewise; the yaw error is the absolute difference of the yaws.
- Per run: e_x at the last pose of B; max |e_x| over B; max |e_x| over the poses of the last 5 s of the recording; the cross errors max |e_y|, max |e_z| and the max yaw error over B; the speed-dip change |e_x(x = 132 m) - e_x(x = 110 m)| (nearest poses).
- **Drifts**: max |e_x| over B ≥ 0.5 m while max |e_y| < 0.1 m and the max yaw error < 1 deg over B. A run with max |e_x| ≥ 0.5 m and larger cross errors is a failure of another kind, not drift. A run with max |e_x| < 0.5 m over B **holds**.
- **Silent**: a drifting run is TRACKING in at least 95 % of its B poses (the state of `frames.csv` in the replay; for the node, the source of the state is fixed in PR 2 before the session).
- **Recovers in C**: |e_x| < 0.1 m in every pose of the last 5 s.
- **Attributed** to the corridor: the control world is `pass` 3 of 3 for that method in the session (for the first look: the control replay is within 0.1 m and 1 deg from 3 s on).
- The outcomes of the benchmark (`compare_methods.py`, [docs/benchmark.md](../benchmark.md)) and the session validity rules apply unchanged.

## Predictions (fixed before the first recording)

1. **Control**: all four methods `pass`; in the first look the control replay is within 0.1 m and 1 deg from 3 s on.
2. **glim_localization, CPU and GPU odometry**: max |e_x| over B between 0.2 and 5 m, with the cross errors within the drift limits; if it drifts, it is silent; it recovers in C; the speed dip changes e_x by less than 0.5 m. Outcome `diverged` or `inaccurate`. The first look (CPU odometry, offline replay) is expected to show the same.
3. **NDT with the IMU** drifts more than glim_localization (larger max |e_x| over B); **NDT without the IMU** drifts more than 10 m; neither recovers in C. **Low confidence**: the motion model of the no-IMU row was not read, and how NDT behaves with a degenerate Hessian was not checked.

## Stop rules

- `check_data.py` or sdf2map fails: stop and report; the world is not changed to make it pass.
- No change of the world, the phases or the rule after seeing data. glim_localization holding in the corridor is a result, not a reason to lengthen it.
- An invalid session gets one rerun, never a third.
