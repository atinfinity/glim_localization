# Offline replay and evaluation

No ROS is needed. The replay reads a simple dataset (`meta.json`, `imu.csv`, `points/*.bin`, optional `wheel_odom.csv`; format in [DESIGN 6.5](DESIGN.md#65-offline-replay-phase-4)). Python tools run from the venv in the image:

```bash
alias py='env -u PYTHONPATH $GLIM_LOC_PYTHON'
```

Unless prefixed with `scripts/docker_run.sh`, the commands below run inside the container after the build (see [Build and test](build.md#build-and-test)). A map comes from [Map preparation](maps.md).

## Synthetic end to end

```bash
scripts/docker_run.sh scripts/test_replay_e2e.sh
```

Generates a 12 s synthetic map and dataset, localizes from an offset initial pose on the GLIM dump and on a PCD map, and checks accuracy (0.1 m, 1 deg after 3 s), determinism and exit codes, and runs the quick suite of [Robustness on synthetic data](#robustness-on-synthetic-data). Results are in `out/phase4_e2e/`.

## Robustness on synthetic data

`scripts/replay_robustness.py` replays the synthetic data from perturbed initial poses and against changed maps:

- **Initial pose:** the ground truth at the first frame, moved by a translation along the xy diagonal (1, -1)/sqrt(2) and rotated about the world z axis. Each pose is replayed with the yaw search (`init_yaw_search`) off and on.
- **Map change:** the scans stay the same. The map PCD is changed and compiled with `map_compiler`: points removed at random, pillars and low boxes removed, boxes added beside the path, or all of these together. The replay starts from the offset of the end-to-end test.
- **Pass:** the replay exits 0 and `evaluate.py` meets 0.1 m and 1 deg after 3 s.
- **Outcome:** each case is classified as one of the following:
  - `pass`;
  - `inaccurate`: exit 0 but outside the limits, which is a wrong convergence;
  - `lost`;
  - `rejected_<reason>`: the yaw search rejected the pose, as `ambiguous`, `low_score`, `truncated`, `no_candidate` or `out_of_range`;
  - `low_tracking`;
  - `timeout`: each replay and each evaluation gets `--timeout`, 120 s by default;
  - `error`: an exception in the script, recorded for that case only;
  - `exit<N>`: any other replay exit code.
- **Quick suite:** each case has an expected outcome, not just pass or fail, so a crash or a bad argument does not count as the expected failure. The cases are:
  - 0.5 m and 10 deg without the search: pass;
  - 0 m and 90 deg without the search: lost or inaccurate;
  - 0.5 m and 90 deg with the search: pass;
  - 8 m with the search: `rejected_low_score`;
  - 4 m with the search and `init_yaw_search_max_translation` 2.5 m: `rejected_out_of_range` (a wrong convergence without the bound);
  - 50 % of the points removed: pass;
  - 12 boxes added: pass.

  All of them are far from the measured boundary.

> [!WARNING]
> A wrong convergence is not detected online. A given pose 45 deg or 4 m off without the search, or 4 m off with the search, can converge to a wrong pose: the replay exits 0 with a high tracking ratio and a pose up to 36 m off; only `evaluate.py` against the ground truth shows it. No threshold on the inlier ratio, the residual or the map correction separates these cases from passing ones across the sweep ([measurement](progress/2026-11-26-wrong-convergence-signals.md)), and neither does a challenger search around the estimate ([spike](progress/2026-11-27-challenger-spike.md)). Keep the initial pose within about 2 m on this corridor, and enable `init_yaw_search` when the yaw is uncertain. With the search, `init_yaw_search_max_translation` (2.5 m on this corridor) rejects the 4 m cases as `rejected_out_of_range` instead ([measurement](progress/2026-11-27-init-search-max-translation.md)); the cases without the search are not covered. The 2 m is not a general bound: in the simulated room, a start 1 to 2 m off in one direction converged 2.5 m off with the status TRACKING and the inlier ratio above the DEGRADED threshold, while 2 m off in the other three directions converged correctly ([Basin of the initial pose](sim_eval.md#basin-of-the-initial-pose-basin), [#162](https://github.com/atinfinity/glim_localization/issues/162)).

```bash
# quick: the cases above; test_replay_e2e.sh runs it, so CI does too (about 15 s)
scripts/docker_run.sh bash -c 'env -u PYTHONPATH $GLIM_LOC_PYTHON scripts/replay_robustness.py --suite quick'
# full: the whole grid, reported only (about 9 min with --jobs 3 on 8 arm64 cores)
scripts/docker_run.sh bash -c 'env -u PYTHONPATH $GLIM_LOC_PYTHON scripts/replay_robustness.py --suite full --jobs 3 --out /ws/out/robustness_full'
```

The results are in `<out>/results.md` and `<out>/results.json`, written even when a case fails. Other options: `--scene` (`symmetric`, the corridor above, by default; `asymmetric`, the scene of the [relocalizer rule](progress/2026-12-05-relocalizer-rule.md), with `--suite full` only, generated into `<out>/input_asymmetric`), `--input` (reuse a `synthetic_replay_dataset` output of that scene), `--search-max-translation` (`init_yaw_search_max_translation` of the cases with the search, 0 by default), `--keep-runs`, `--settle`, `--max-trans`, `--max-rot-deg`, `--timeout`. The measured boundary is in [the progress entry](progress/2026-11-25-real-data-prep.md).

> [!NOTE]
> The numbers in the progress entry are from arm64. amd64 gives slightly different errors for the same case. For example, the combined map change has an ATE max of 0.072 m on arm64 and 0.086 m on amd64. For this reason the quick suite uses only cases with a wide margin.

## Demo animation

<img src="media/replay_synthetic.gif" width="720" alt="Localization on the synthetic replay data in an oblique 3D view: the map colored by height above a light gray floor, the current scan in red, the current pose in orange, the estimate in blue and the ground truth dashed">

`docs/media/replay_synthetic.gif` is rendered offscreen from the synthetic end-to-end run above; it has a ground truth (dashed). The README shows the [real-data clip](#real-data-clip) instead. To regenerate it after `test_replay_e2e.sh`:

```bash
scripts/docker_run.sh bash -c 'env -u PYTHONPATH $GLIM_LOC_PYTHON scripts/render_demo.py \
  --data /ws/out/phase4_e2e/input/data --run /ws/out/phase4_e2e/run1 --map /ws/out/phase4_e2e/input/map.pcd \
  --out docs/media/replay_synthetic.gif'
```

> [!NOTE]
> The default view is `--view oblique`, a fixed 3D camera above and beside the run; the README uses it. `--view top` draws the earlier top-down 2D view, and `--view chase` a camera that follows the pose.

- `render_demo.py` draws, per estimated frame, the map points, the current scan moved to the map frame by the estimate, the current pose (an orange dot with a thin dark edge, and a heading arrow), the estimated trajectory so far, the ground truth (`<data>/traj_gt.txt` when it exists; `--gt`, `--no-gt`), and the state and inlier ratio from `frames.csv`. Frames that are not `estimated` are skipped.
- 3D views (`oblique`, `chase`): the map is cropped to the trajectory plus `--margin` (default 6 m) and the scan is drawn in red. The floor (map points up to 0.15 m above the floor level, which is the 0.5th percentile of the cropped map heights rounded to 0.1 m) is drawn as smaller light gray points, so the scan keeps its contrast on it. The points above are colored by height in 16 levels of viridis without its yellow end. The key in the header starts at the floor cut, and the floor is in the legend. The pose also has a dark up axis (its tilt) and a stem to the surface below, and thin blue lines drop from the estimate to the surface below it every 0.6 m of path (the surface is the most common height of the map points within 0.35 m in x y, so a wall or pillar next to the path is not taken for it): they show the height of the path above the floor, and that it passes over the low boxes in the corridor. Points are projected by a pinhole camera in numpy and drawn far to near; points behind the camera are dropped. `--azimuth` (default -110 deg), `--elevation` (default 42 deg) and `--distance` (default 0.9 times the box diagonal, at least 0.5) place the oblique camera, which keeps the whole trajectory in view even where it leaves the map, and `--aspect` (default 0.5) sets the plot height to width.
- `--scan-color #RRGGBB` (default red `#e53935`) and `--scan-size` (a multiple of the default point size, default 1) restyle the scan. The defaults are unchanged, so the synthetic and yaw search clips render as before.
- Top view (`--view top`): the map in gray from above. `--z-min` and `--z-max` draw only the map and scan points in a map-frame height band, for example `--z-min 1.0 --z-max 3.0` to hide the floor and the low boxes, which the path passes over and would otherwise seem to drive through. The band also applies to the 3D views.
- The map is a PCD file (ascii or binary); non-finite points are dropped. Pass `--t-lidar-imu` with the value of `config_sensors.json` when it is not the identity.
- The output is a GIF or WebP, chosen by the extension. The layout is `--width` px wide (default 720) and is rendered at `--scale` times that (default 2, so 1440 px); the README shows it at `width="720"`, so it stays sharp on high-density screens and in a column wider than 720 px. A GIF uses one palette of `--colors` entries (default 256) that holds black, white, the text, state, plot and height colors exactly, plus adaptive colors from the first, middle and last frames; frames are mapped to it without dithering. Other options: `--fps`, `--stride`, `--max-frames`, `--max-map-points`, `--max-scan-points` (default 4000 for top, 1000 for the 3D views), `--title`.
- Text uses `--font` (default `Noto Sans`). The image installs it (`fonts-noto-core`) and builds the matplotlib font cache after it, so the committed GIFs use Noto Sans when rendered in the image. Where the font is missing, the script warns on stderr and uses DejaVu Sans, which ships with matplotlib.
- The published image therefore includes `fonts-noto-core` under the SIL Open Font License 1.1; the license text is in `/usr/share/doc/fonts-noto-core/copyright` in the image. No font file is in this repository.
- Keep each committed file at about 2 MB or less, and commit only the image: never a bag, dataset or map.

### Real-data clip

`docs/media/replay_os1_128.gif` (the README) is rendered from the held-out tail of the [smoke test](#evaluation-mapper) on the OS1-128 sequence `os1_128_01_downsampled` ([Zenodo](https://doi.org/10.5281/zenodo.7233945), CC BY 4.0, credit in the README). The map is the 80 s prefix map and the replay starts at 85 s. Run `scripts/smoke_os1_128.sh` first, then export the prefix map as a PCD file and render. `map_compiler` refuses an existing output, so remove `/ws/out/os1_map` and `/ws/out/os1_map.pcd` before a second run; the CUDA image keeps the cache in `cache-cuda/`, not `cache/`:

```bash
scripts/docker_run.sh bash -c '/ws/build/core/tools/map_compiler /ws/out/smoke_os1_128/cache/map_prefix/dump /ws/out/os1_map --export-pcd /ws/out/os1_map.pcd &&
  env -u PYTHONPATH $GLIM_LOC_PYTHON scripts/render_demo.py --data <dataset> --run /ws/out/smoke_os1_128/run/replay_heldout \
    --map /ws/out/os1_map.pcd --no-gt --t-lidar-imu 0.006253 -0.011775 0.007645 0 0 0 1 --stride 3 --margin 25 --z-max 12 \
    --max-map-points 120000 --scan-color '#ff00ff' --scan-size 1.4 --max-scan-points 3200 --title "glim_localization on a prebuilt map (OS1-128)" --out docs/media/replay_os1_128.gif'
```

- There is no ground truth, so `--no-gt` draws none. GLIM's own trajectory is a consistency reference, not a truth, and is not drawn.
- `--scan-color '#ff00ff'`, `--scan-size 1.4` and `--max-scan-points 3200` make the scan a bold magenta, which stands out on the height colors and apart from the orange pose, so the clip shows where the scan lies on the walls, trees and floor.
- `--margin 25` and `--z-max 12` crop the outdoor map to the path and drop the tree tops, and the map is a random subset of 120000 points (`--max-map-points`), so the file stays near 2 MB.

### Yaw search clip

`docs/media/replay_yaw_search.gif` shows the initial yaw search ([#3](https://github.com/atinfinity/glim_localization/issues/3)) on the same data: the replay starts from a pose with the yaw about 60 deg off, the search finds the right yaw on the first scan, and tracking starts. `--init-search` adds two held images before the run: the first scan placed by the given pose ("INITIAL GUESS"), then by the pose the search picked ("YAW SEARCH", with the yaw correction and the number of candidates). It reads `replay_args.json` and the `init_search` record of `summary.json`, so the run needs `init_yaw_search: true` in a copied config; without an accepted search the script exits 2.

```bash
scripts/docker_run.sh bash -c '
  rm -rf /ws/out/config_yaw /ws/out/run_yaw &&
  cp -r glim_localization/config /ws/out/config_yaw &&
  sed -i "s/\"init_yaw_search\": false/\"init_yaw_search\": true/" /ws/out/config_yaw/config_odometry_localization_cpu.json &&
  /ws/build/core/tools/glim_localization_replay --data /ws/out/phase4_e2e/input/data --config /ws/out/config_yaw \
    --map /ws/out/phase4_e2e/input/map --out /ws/out/run_yaw --init-pose 5.3 -0.2 1.1 0 0 0.5225 0.8526 &&
  env -u PYTHONPATH $GLIM_LOC_PYTHON scripts/render_demo.py \
    --data /ws/out/phase4_e2e/input/data --run /ws/out/run_yaw --map /ws/out/phase4_e2e/input/map.pcd \
    --init-search --max-frames 60 --out docs/media/replay_yaw_search.gif'
```

<img src="media/replay_yaw_search.gif" width="720" alt="Yaw search on the synthetic replay data: the first scan placed by an initial pose with the yaw about 60 deg off, then by the pose the search picked, then tracking">

## Real bag

```bash
# 1. Convert a rosbag2 (sqlite3 or mcap) to a replay dataset
py scripts/bag_to_replay.py <bag_dir> --out /ws/out/dataset [--points-topic /points] [--imu-topic /imu] [--acc-scale 9.80665] [--point-clock-offset <s>|estimate] [--wheel-odom-topic /odom] [--gt traj.txt]

# 2. Localize
/ws/build/core/tools/glim_localization_replay --data /ws/out/dataset --config glim_localization/config \
  --map /ws/out/map --out /ws/out/run --init-pose x y z qx qy qz qw [--init-stamp <s>]

# 3. Evaluate against a reference trajectory (TUM, T_world_imu); traj_gt.txt is written only by --gt in step 1
py scripts/evaluate.py --est /ws/out/run/traj_localization.txt --gt /ws/out/dataset/traj_gt.txt \
  --frames /ws/out/run/frames.csv --out /ws/out/run [--settle 3] [--max-trans 0.1] [--max-rot-deg 1] [--plot]
```

- `bag_to_replay.py`: per-point time is detected as GLIM does (override with `--time-field`, `--time-mode`, `--time-scale`). `--acc-scale` is required when the accelerations look like units of g. Livox `CustomMsg` is not supported.
- Clock offset: with absolute per-point times, the first point of every frame must be within 1 s of the header stamp. By default a bag whose per-point times use another clock (for example the sensor clock, while the header and the IMU use the host clock) is rejected. If the header and IMU stamps share one clock and only the per-point times are offset, pass `--point-clock-offset`:
  - `--point-clock-offset <seconds>` adds the offset to every per-point time (header clock = point clock + offset). Use the `=` form for a value like `-inf` that argparse would take for an option; a plain negative number such as `-7.5` works.
  - `--point-clock-offset estimate` takes it from the first frame as header stamp - first point time.
  - After the offset there are two checks on the residual (first point after the offset - header). Each frame must be within 1 s of its header, which catches a wrong offset and large jumps. The residual may spread (max - min over all frames) over at most one scan period, taken as the median interval of the header stamps, which catches drift and smaller jumps. Changes below one scan period pass.
  - The value must be finite and at most 1e9 s (about 32 years). The option is refused for relative per-point times, `--time-mode relative`, and clouds without a time field.
  - The offset is printed, and `meta.json` records it under `conversion.point_clock_offset`: `source` (`given` or `estimated`), `offset_ns`, `offset_s`, `estimated_from_frame`, `definition` (`header clock = point clock + offset`), and the residual as min, median and max (`residual_s`). Without the option the field is `null`.
- Wheel odometry (optional): `--wheel-odom-topic` writes the twist of a `nav_msgs/Odometry` topic to `wheel_odom.csv`, as the ROS nodes take it. Messages with another `child_frame_id` than `--wheel-odom-child-frame` (default `base_link`, the base of `wheel_odom_T_imu_base`; `''` accepts any), a zero stamp or a non-finite value are excluded. `--wheel-odom-time-offset` is added to the header stamps. `meta.json` records the topic, the frame, the offset and the counts under `conversion.wheel_odom`. No usable message is an error. Replay it with `--wheel-odom on` and a config whose `wheel_odom_T_imu_base` is set for your robot.
- `glim_localization_replay`: `--init-pose` is `T_world_imu` in the map frame. Other options: `--init-vel`, `--start`, `--end`, `--max-frames`, `--max-imu-gap` (default 0.05 s), `--on-imu-gap abort|reset`, `--min-tracking-ratio` (default 0.9), `--wheel-odom on|off` (feed `wheel_odom.csv`; default: `wheel_odom_enabled` of the config). Outputs: `traj_localization.txt` (TUM), `frames.csv`, `bias.csv`, `summary.json`, `replay_args.json`. `summary.json` counts `imu_gap_resets` (self resets after an IMU gap), `hold_check_trips` (frames the hold check dropped as LOST) and `incomplete_drops` (uncovered frames dropped without a pose and without LOST); all three are 0 on a clean recording, and `scripts/smoke_os1_128.sh` prints them. Exit codes: 0 ok, 1 runtime failure (including LOST or a low tracking ratio), 2 bad arguments, config, map or initial pose, 3 invalid dataset (including IMU gaps), 4 no pose.
  - IMU bias: `bias.csv` has the header `stamp_ns,acc_x,acc_y,acc_z,gyro_x,gyro_y,gyro_z` and one row per estimated frame (the frames of `traj_localization.txt`), with the bias of the estimate that `insert_frame` returned for that frame: accelerometer in m/s^2, then gyro in rad/s, 17 significant digits. It is the smoother's estimate at that frame, not a later smoothed value. `stamp_ns` is the `frames.csv` stamp, so the two files join on it. It is always written, like the other outputs, so a bias.csv from an earlier run in the same directory never survives; `frames.csv` is unchanged.
  - Map conditioning (CPU config only, off by default): with `"record_map_conditioning": true`, `frames.csv` gets one more column at the end, `map_conditioning`. It is `lambda_min / lambda_max` of the translation block of the summed map Hessian, from fresh factors on every tile and level, linearized at the estimate of the frame. Near 0, the map holds the pose weakly along one direction (a plain corridor beyond lidar range); near 1, it holds every direction alike. It is `nan` for frames that were not estimated or had no map factor. It is recorded only: no threshold, state or estimate uses it, and the trajectory is the same with the key on or off. Each frame linearizes every map factor once more ([#205](https://github.com/atinfinity/glim_localization/issues/205)).
  - Covariance and observability (CPU config only, off by default): with `"estimate_covariance": true`, `frames.csv` gets these columns after the others, and the GPU module warns once and records nothing. The smoother's marginals are read after each frame's update, so the trajectory is the same with the key on or off, and with the key off the file is byte for byte the same as before. Each estimated frame costs two marginal queries on the smoother and one lookup of every scan point in the finest level of the used tiles ([#262](https://github.com/atinfinity/glim_localization/issues/262)). The columns are record-only: no node publishes them, and the rule to publish them did not pass ([decision](progress/2026-12-05-covariance-closed.md)).
    - `cov_00` .. `cov_55`: the upper triangle (`cov_ij`, i <= j, row-major) of the covariance of the IMU pose in the map frame, in the ROS order `[x y z rx ry rz]` (rotation about the map axes). It is `J Sigma J^T` with the marginal `Sigma` of the smoother (`X(i)`, Pose3 tangent order, right perturbation) as it is, with scale 1, no floor and no inflation, and `J` the Jacobian of `pose_covariance_jacobian` with the IMU frame as the base frame. The NEES of a rule uses these numbers raw.
    - `twist_cov_00` .. `twist_cov_22`: the upper triangle of the covariance of the linear velocity in the IMU frame (`twist_linear_covariance`: the marginal of `V(i)` rotated into the IMU frame, plus the rotation term; the velocity-pose cross term is dropped).
    - `n_eff_0`, `n_eff_1`, `n_eff_2`: the effective point counts of the translation, ascending. They come from the point-to-plane information of the scan against the map voxels (planar voxels only, `l0 <= 0.1 l1`), with the rotation marginalized, in the map frame. Each scan point adds at most 1 along any direction. `degenerate_axis_x`, `_y`, `_z`: the unit direction (map frame) of `n_eff_0`, the weakest direction. Both are written in every estimated frame, flagged or not, so that a threshold can be applied afterwards (`evaluate.py --nees --degenerate-threshold`). The config key `degenerate_min_effective_points` is read but the core does not flag with it yet.
    - All of them are `nan` for frames that were not estimated. When the marginal query fails (a singular system), the `cov_` and `twist_cov_` columns of that frame are `nan` and `n_eff_*` and the axis are still written; `evaluate.py --nees` counts such a frame as without covariance.

    > [!NOTE]
    > This is an instrument, not a detector. A low value says that the map does not hold one axis, not that the pose is wrong: in the probe of [#170](https://github.com/atinfinity/glim_localization/issues/170), the plain and the control corridor read about the same beyond x = 50 m.
- `evaluate.py`: ATE and RPE with evo (no realignment) and processing time statistics; writes `eval.json` and `eval.txt`, and exits 1 when a threshold or the pose coverage (`--min-coverage`, default 0.9) is not met.
- Set `T_lidar_imu` in `config_sensors.json` of a copied config for your sensor; the shipped configs use identity. Then pass `--config` your copied config instead of `glim_localization/config`.

> [!WARNING]
> `--point-clock-offset estimate` assumes that the header stamp is the time of the first point. If the driver stamps the end or the middle of the scan, every frame is shifted by the same error, up to one scan period, against the IMU. The residual in `meta.json` cannot show this: the estimate comes from frame 0, so the residual is near 0 by construction. Only an offset that you know (given as `--point-clock-offset <seconds>`) avoids it.

The GPU module is selected with `--config glim_localization/config/gpu` in the CUDA image; see [CUDA variant](build.md#cuda-variant).

## IMU dropouts and missing frames

`scripts/replay_drop.py` derives a replay dataset with IMU samples or LiDAR frames removed, from any replay dataset (synthetic or real). It needs no ROS and no numpy.

```bash
env -u PYTHONPATH $GLIM_LOC_PYTHON scripts/replay_drop.py <dataset> --out <new dataset> \
  [--drop-imu START:DUR]... [--drop-frames START:COUNT]... [--keep-every N] [--drop-random P --seed S]
```

- Times are seconds from the dataset start, the stamp of its first frame. Windows are half open: `--drop-imu 20:0.45` removes the IMU samples with `20 <= t < 20.45`. `--drop-frames 20:5` removes 5 frames in a row, starting at the first frame stamped at or after 20 s. `--keep-every N` keeps frames 0, N, 2N, ... of the source. `--drop-random P --seed S` drops each frame with probability P (`0 <= P < 1`).
- Every selection refers to the frames of the source and the selections are united, so the order of the options does not matter and one option does not change the random draw of another.
- Point files are hard links to the source (copies, with a message, when the output is on another device), `imu.csv` is written new, all other files are copied. `meta.json` gets the new counts and a `drop` record: removed counts per option and window, the seed, the stamps of the removed frames and the sha256 of the source dataset.
- The source is checked for exactly this: in `meta.json` the format, version 1, `stamp_definition`, a boolean `per_point_time`, `conversion` an object (if present), and `num_frames`, `num_imu` and `num_wheel_odom` (if present) equal to the files; for every point file the name, the header (magic, version, stamp equal to the name, `num_points` above 0, `point_step`, flags, reserved) and the size; in `imu.csv` and `wheel_odom.csv` the header, 7 columns, integer stamps within 64 bits and strictly increasing, finite decimal values. The points themselves are not read, so the replay can still reject a source that passes.
- An option that removes nothing (a window with no sample or frame, past the end, `--keep-every 1`, a random draw that dropped no frame with P above 0), a result with no frame or fewer than 2 IMU samples, a source that fails the checks above, an existing output and an output inside the source are errors (exit 2). The source is never modified. With no option the output is the source, byte for byte, except `meta.json`.

> [!WARNING]
> Because the point files are hard links, writing to one of them in place also changes the source. Copy the dataset first if you need to edit point files.

To check the effect of a dropout, replay the derived dataset with `--on-imu-gap reset` (see the IMU gap rules in [DESIGN.md](DESIGN.md#65-offline-replay-phase-4)).

## IMU offsets

`scripts/replay_imu_offset.py` derives a replay dataset whose IMU has a constant offset added to one or more channels, for example to see how the estimated bias (`bias.csv` of the replay) follows a known bias. It needs no ROS and no numpy.

```bash
env -u PYTHONPATH $GLIM_LOC_PYTHON scripts/replay_imu_offset.py <dataset> --out <new dataset> --offset CHANNEL=VALUE [--offset CHANNEL=VALUE]...
```

- `CHANNEL` is an `imu.csv` column: `acc_x`, `acc_y`, `acc_z` (m/s^2) or `gyro_x`, `gyro_y`, `gyro_z` (rad/s), in the IMU frame of the dataset. `--offset acc_x=0.2 --offset gyro_z=-0.01` adds 0.2 m/s^2 to every `acc_x` and -0.01 rad/s to every `gyro_z`. Each channel at most once.
- Only the offset columns are rewritten, as float64 sums with 17 significant digits; stamps and the other columns keep their text. All frames and IMU samples are kept.
- The output is built as by `replay_drop.py`, with the same checks of the source: point files are hard links, `imu.csv` is written new, all other files are copied (the same warning on hard links applies). `meta.json` gets an `imu_offset` record: the offset of every channel (0 for the others), the units, `num_imu` and the sha256 of the source dataset. Offsetting a derived dataset again keeps the earlier record under `previous`; the offsets add up in `imu.csv`. Each record holds only the offset of its own step, so the total offset of a dataset is the sum over the record and its `previous` chain. Other records of `meta.json` (such as `drop` of `replay_drop.py`) are kept.
- No `--offset`, an unknown or repeated channel, an offset of 0 or a non-finite one, a sum that is not finite, a source that fails the checks, an existing output and an output inside the source are errors (exit 2).

### Bias offset runs

`scripts/bias_offset_eval.sh` runs the fixed table of injected IMU offsets of [#99](https://github.com/atinfinity/glim_localization/issues/99) by repeating a finished replay on derived datasets and configs (inside the container, never in CI):

```bash
scripts/bias_offset_eval.sh R /ws/out/odyssey/eval/query/replay_1 /ws/out/odyssey/eval/query/align/traj_gt_map.txt /ws/out/bias_R
scripts/bias_offset_eval.sh O /ws/out/smoke_os1_128/run/replay_heldout /ws/out/smoke_os1_128/cache/map_full/traj_glim.txt /ws/out/bias_O
```

- Every run repeats the argv of the base run's `replay_args.json` with another `--data`, `--config` and `--out`, so the map, initial pose, velocity and stamps stay the same. The base must hold absolute `--data`, `--config` and `--map` paths, and the map must exist; otherwise the script stops before it writes anything.
- A first pass builds every derived dataset, config and replay argv (`runs/<id>.argv`) and computes the gaps; any failure there, including no gap time fast enough, stops the script before the first replay. The runs follow in a second pass.
- Suite `R`: R1-R9 are offset {none, `acc_x` +0.2 m/s^2, `gyro_z` +0.02 rad/s} x bias noise {x1, x100, x1000}; R10 repeats R1; R11/R12 set `imu_bias` in the sensors config (the file `config.json` names as `global.config_sensors`) to the acc/gyro offset; R13-R18 are {none, acc} x noise with LiDAR gaps. Suite `O`: no offset, x1/x100/x1000. The noise factor multiplies both `imu_bias_noise_acc` and `imu_bias_noise_gyro` of a copy of the base config.
- Gaps: `replay_drop.py --drop-frames` at `GAP_TIMES` (default 60, 100, 140 s) of `GAP_FRAMES` (default 5, 10, 5) frames. A time where the ground truth moves at 2 m/s or less over the next second moves on by 10 s, before any run. Two gaps that land within 1 s of each other are an error; they are not moved again.
- Outputs: `inputs.txt` (commit, sha256 of the dataset, config, ground truth, replay binary and map, and the gaps), `runs/<id>/` with `eval.json` of `evaluate.py --settle <s>` (`BIAS_EVAL_SETTLE`; default 3 for suite `R` as in `odyssey_eval.sh`, 0 for suite `O` as in the `smoke_os1_128.sh` ATE gate), `runs/<id>.status` with the replay and `evaluate.py` exit codes, `summary.tsv` and `summary.json`: the replay exit code, the `evaluate.py` exit code, whether the run finished (`summary.json` written), ATE translation and rotation rmse, RPE (1 m) rmse, frame and state counts, the bias share at the end, (bias of the offset run - bias of the no-offset run with the same noise and gaps) / offset from the last row of `bias.csv`, and the max translation error in the 1 s after each gap.
- The summary lists the runs that did not finish (a replay or `evaluate.py` exit code other than 0, or no `summary.json`; a LOST frame stops a replay with exit 1, and its ATE covers only the frames before it).
- Suite `R` prints the void checks of the rule: R10 against R1 (0.001 m ATE, equal counts), R1 within 0.30-0.36 m ATE and 1911 estimated frames, the `imu.csv` mean difference equal to the offset within 1e-6 (acc and gyro against the base, gap+acc against the gap dataset), and R11/R12 within 0.005 m ATE of R1. Suite `O` checks that each run estimates 302 of 302 frames. They are reported only; every run is made once and the output directory must be new.
- `DRY_RUN=1` prints the commands and writes only the configs and argv files.

## Independent traversals (Odyssey)

Builds a GLIM map from one run of an [Odyssey](https://odyssey.uni-goettingen.de/) route ([CC BY 4.0](https://creativecommons.org/licenses/by/4.0/), [arXiv:2512.14428](https://arxiv.org/abs/2512.14428); the replay datasets are converted from it) and localizes another run of the same route on it. Download two runs of one route (8 to 10 GB each as `.tar.gz`; the converted datasets are about the same size), check the archive listing for absolute paths, `..` and links, and extract each into its own empty directory. The container sees only the repository and the git-ignored `out/` (as `/ws/out`), so extract under `out/` or mount the data directory into the container. Results: [progress entry](progress/2026-11-30-odyssey-evaluation.md).

```bash
# 1. Convert both runs (needs the container's Python)
env -u PYTHONPATH $GLIM_LOC_PYTHON -I scripts/odyssey_to_replay.py <run A dir> --out /ws/out/odyssey/<A>
env -u PYTHONPATH $GLIM_LOC_PYTHON -I scripts/odyssey_to_replay.py <run B dir> --out /ws/out/odyssey/<B>

# 2. Map from A (control: localize A on its own map), then B on A's map
scripts/odyssey_eval.sh /ws/out/odyssey/<A> /ws/out/odyssey/<A> /ws/out/odyssey/eval self
REPLAYS=3 scripts/odyssey_eval.sh /ws/out/odyssey/<A> /ws/out/odyssey/<B> /ws/out/odyssey/eval query
INIT_PERTURB="0.5 0.5 2" scripts/odyssey_eval.sh /ws/out/odyssey/<A> /ws/out/odyssey/<B> /ws/out/odyssey/eval query_perturbed
```

- **Checks of the input:** the conversion fails on missing or empty frames (unless `--allow-missing-frames`), a point file that is not a whole number of records, per-point times beyond the sweep, and an IMU or reference with missing coverage or a gap.
- **Ground truth:** `odyssey_to_replay.py` builds it from the 200 Hz reference (`refsys/navsatfix.txt` positions, `refsys/imu.txt` orientation), in an ENU frame at the first fix. It does not use the published `lidar_poses_ref.txt`, whose east axis is about 0.2 % too short and north axis about 0.1 % too long; the file is only compared with the reference in `geo.json`.
- **Alignment:** `odyssey_align.py prepare` fits the GLIM map trajectory to run A's ground truth (rigid) and puts run B's ground truth into the map frame through both georeferences. Run B's estimate is never used in a fit, except by `compare`, whose SE(3)-aligned figures are for reference only.
- **Fit window:** `FIT_FROM` and `FIT_TO` (map run stamps [s], both ends included; default all poses) restrict the rigid fit to the map poses in that window, and that one fit places run B's ground truth for every run. Use them where the mapper drifts over the whole run (no loop closure) but the route used for localization is a stretch of it. `odyssey_align.py gate-m` takes `--fit-from/--fit-to`: it then checks every map pose in the window against `--limit`, and that every query pose in `--query-from` to `--query-to` has such a map pose within `--route-dist` (without a window: the map poses near the query route). `odyssey_pose_sweep.sh` passes them on to its own alignment and every run, and records them in `sweep_meta.json`; `alignment.json` records the window only when one is given.
- **Window report:** `scripts/odyssey_window_report.py` reads one or two `odyssey_pose_sweep.sh` output directories (`runs.tsv`, `align/traj_gt_map.txt`) and, for a stamp window of each, prints gate E, the map-age criterion A and the pose-error criterion S on moving window frames only (a frame is moving if the reference moved at least `--moving` m in 1 s around it). A window frame without an estimate counts as bad. Every threshold is a required option; it imports `frame_signals.py` and changes none of its reports.
- **Start:** the initial pose and velocity come from run B's ground truth, so an unperturbed start is an oracle.
- `T_LIDAR_IMU` (default identity) is the extrinsic written into the mapping and localization configs; the M300 output is already in the LiDAR frame. It must equal the one both datasets were converted with.
- The script deletes and overwrites nothing, and a run name must be new. The map is built once and reused only while the dataset, the mapping config with `T_LIDAR_IMU`, the tools, libraries and GLIM modules are the same (hashed into `map/cache_entry.json`); otherwise the script stops and needs another output directory.

## Evaluation mapper

`glim_localization_mapper` and `scripts/smoke_os1_128.sh` build a GLIM map and a reference trajectory from a replay dataset for a real-data consistency check. They are evaluation tools, not a supported mapper; build maps for real use with GLIM.

```bash
scripts/docker_run.sh scripts/smoke_os1_128.sh [--force] <replay dataset dir> [out dir]
```

The smoke test caches its two maps (`map_full` and `map_prefix`) in `/ws/out/smoke_os1_128/cache`, or `cache-cuda` in the CUDA image, so a second run skips the mapper and only localizes again. On the host, `/ws/out` is the git-ignored `out/`.

- **Rebuilds:** a map is rebuilt when its key changes. The key covers the dataset, the mapping config and extrinsics, the mapper arguments, the binaries, GLIM modules and libraries, and the split.
- **Checks:** a cached map is checked against its manifest before use. A bad entry is rebuilt, and the log names the cause.
- **Options:** `--force` rebuilds both maps.
- **Other cache directory:** `SMOKE_CACHE_DIR` sets one. It must be new, empty, or one the script created before, and it must not be inside the dataset or overlap the out dir.
- **One run at a time:** only one run uses a cache at a time.

The script header in `scripts/smoke_os1_128.sh` and section 6.5 of the [design](DESIGN.md) have the details.

The initial pose sweep of the [frozen rule on #5](https://github.com/atinfinity/glim_localization/issues/5#issuecomment-7411776114) replays 7 initial poses, each with `init_yaw_search` off and on and `record_map_conditioning` on, on the maps and config of a passing smoke run with a held-out tail, into a new directory. `frame_signals.py` then classifies every frame against GLIM's trajectory and evaluates the rule's criterion S:

```bash
scripts/docker_run.sh scripts/os1_128_pose_sweep.sh /ws/out/smoke_os1_128/run /ws/out/smoke_os1_128/cache /ws/out/os1_128_sweep
env -u PYTHONPATH $GLIM_LOC_PYTHON scripts/frame_signals.py --gt /ws/out/smoke_os1_128/cache/map_full/traj_glim.txt --tail-frames 302 \
  --plot-dir /ws/out/os1_128_sweep/plots /ws/out/os1_128_sweep/*search
```

The sweep holds the map cache lock of the smoke run for its whole run and records in `sweep_meta.json` the git commit, whether the tree was dirty, and the key of the replay binary with its libraries and the GLIM modules of the config (components in `replay_key.json`). The report applies the rule's void rule E first: unless `exact_nosearch` estimates every frame of the tail (`--tail-frames`, 302 in the rule; by default the most `frames.csv` rows of any run) with an ATE RMSE below 0.05 m, it prints only that run and `A1 VOID`, and exits 1.

For the [rule on #210](https://github.com/atinfinity/glim_localization/issues/210#issuecomment-7414627553), `SWEEP_RUNS` picks runs (for example `exact_search`) and `SWEEP_STAMPS` sets start stamps. For each stamp, `--start` is the stamp minus 0.01 s and the initial pose is GLIM's pose nearest the stamp; the runs go to `<stamp>/<run>/`. `scripts/yaw_search_starts.py <sweep> --reference <earlier run> --data <dataset> --gt <traj_glim.txt>` prints the rule's table per stamp. The gate (`SWEEP_RUNS=exact_search` without stamps, in its own sweep directory) is not in that table: read its search line from that run's `replay.log`, or with `scripts/frame_signals.py`. Its LOW_SCORE or TRUNCATED rejection there also names the runner-up.
