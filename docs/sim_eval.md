# Simulation evaluation (Gazebo)

A manual evaluation in a simulated world with exact ground truth, from [#9](https://github.com/atinfinity/glim_localization/issues/9) Step 1. It does not run in CI and adds nothing to the development image.

> [!NOTE]
> Results from simulation are optimistic, and much better than on real data:
> - `gpu_lidar` scans are instantaneous (no motion distortion).
> - The motion is planar: the height is fixed at 1 m, with no roll or pitch.
> - The IMU noise is white only, with no bias and no bias random walk.
> - The initial pose is the exact ground truth, so the run measures tracking, not initialization.
> - The map and the LiDAR see the same primitive geometry (sdf2map samples the world the sensor renders).
>
> Real sensors are covered by [#5](https://github.com/atinfinity/glim_localization/issues/5).

## Run

```bash
scripts/sim_eval.sh            # results in out/sim_eval/run/eval.json and eval.txt
scripts/sim_eval.sh my_run     # another directory under out/
SIM_DURATION=20 SIM_SEED=3 scripts/sim_eval.sh short
```

The script builds the simulation image `glim_localization:sim` (`docker/sim/Dockerfile`, about 6 GB) on the first run and refreshes it from the build cache on later ones. The rest runs in the development image `glim_localization:dev`. The out directory is emptied at the start of every run; a directory that `sim_eval.sh` did not create (no `.sim_eval_out` marker) is refused. The outputs are deleted inside a container, because they belong to the container user.

| Variable | Default | Used by |
| --- | --- | --- |
| `SIM_DURATION` | 60 | Simulated seconds. The scripted profile is 60 s; a shorter run cuts it. |
| `SIM_SEED` | 1 | `gz sim --seed`. |
| `SIM_TIMEOUT` | 900 | Wall seconds allowed for `gz sim` before the run fails. |
| `SIM_EVAL_MAX_TRANS`, `SIM_EVAL_MAX_ROT_DEG` | 0.05, 1.0 | Loose accuracy gate: `evaluate.py --max-trans`, `--max-rot-deg`. |

> [!WARNING]
> The `loc` service has its own build volume, not the one of `docker/compose.yaml`, so the first run builds the core there (a few minutes). `COMPOSE_PROJECT_NAME` selects the compose project and so these volumes and the network (default `glim_localization_sim`). Do not set it to the project name of another compose setup, or the runs share and overwrite its volumes. Clean up with `docker compose -f docker/sim/compose.yaml down -v` under the same project name.

On the development Mac (Docker, arm64, CPU only) one run takes about 45 s once the images and the core build exist. Measurements and the problems found are in the [progress entry](progress/2026-11-25-sim-eval-step1.md).

## RViz2 capture

`scripts/sim_viz.sh` runs `glim_localization_node` (R2) on the bag of a finished `sim_eval.sh` run and records RViz2. The picture shows:
- the map (`~/map`, gray);
- the scan aligned in the map frame (`~/aligned_points`, orange);
- the pose (`~/pose`);
- the estimated path (cyan) over the ground truth (white).

```bash
scripts/sim_eval.sh             # once: bag, map and config in out/sim_eval
scripts/sim_viz.sh              # out/sim_eval/viz/sim_viz.webp and sim_viz.png
scripts/sim_viz.sh my_run 0.5   # another sim_eval.sh output, played at half speed
```

| Step | Image | What |
| --- | --- | --- |
| 1. restamp | sim | `sim/scripts/restamp_bag.py` copies the bag to `viz/bag` with the log time of each message set to its header stamp. `record.sh` records faster than real time, so without this `ros2 bag play --clock` would publish a `/clock` that disagrees with the stamps. |
| 2. capture | sim (detached) | `sim/scripts/viz_capture.sh` starts Xvfb, `rviz2` with `sim/rviz/sim_viz.rviz` (no panels, a fixed camera over the room) and `sim/scripts/viz_paths.py` (the two paths: the ground truth as a 0.25 m wide white line under the 0.08 m wide cyan estimate, which shows as dots on it). It waits for `/clock`, records the screen at 10 fps with ffmpeg, and encodes an animated WebP, three times as fast as recorded (`SIM_VIZ_SPEEDUP`), at 5 fps and 640 px wide: about 3 MB for 60 s. |
| 3. localize | dev | `sim/scripts/ros_localize.sh` builds the ROS packages in the `loc` build volume on the first run. It then launches `localization.launch.py use_sim_time:=true` and plays `viz/bag` with `--clock` at the given rate (default 1.0). The config is the one of `localize.sh`, with these changes: the R2 `config_ros.json`, the sim topics, `global_shutter_lidar: true` (the clouds have no time field), `map_cloud_voxel: 0.2`, and the first ground truth pose as `init_T_world_imu`. |

The two containers are on the compose network and find each other with `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET` (`ROS_DOMAIN_ID`, default 42). RViz2 renders with llvmpipe, like Gazebo. Other variables:
- `SIM_VIZ_QUALITY` sets the WebP quality (default 30).
- `SIM_VIZ_CROP` sets the crop of the 3D view, `w:h:x:y` (default `928:628:16:62`).
- `SIM_VIZ_SETTLE` sets the wait between the node start and the playback, in seconds (default 5).
- `SIM_VIZ_WAIT` sets how long the capture waits for `/clock`, in seconds (default 1800). It covers the first build of the ROS packages. Once the playback has ended, `sim_viz.sh` waits at most the recording time plus 300 s for the capture.

The run fails when the node, `rviz2` or `viz_paths.py` exits early. Only one capture can run at a time: the capture container has a fixed name, and both runs would use the same `ROS_DOMAIN_ID`.

## Real bag

`scripts/bag_viz.sh` records RViz2 and checks what it shows for R2 or R1 on a real bag with a prebuilt map (a recording that is not in the repository, so nothing of it is committed):

```bash
scripts/bag_viz.sh <out name> --mode r2|r1-bag|r1-live \
  --bag <rosbag2 dir> --map <compiled map dir> --config <GLIM config dir> --ref <TUM file> [--rate 0.5]
```

- `--bag` is a rosbag2 directory (sqlite3 or mcap), `--map` a `map_compiler` output, `--config` the GLIM config of the data (topics and `T_lidar_imu`), `--ref` a TUM file in the map frame, for example the trajectory GLIM wrote when it built the map. The first pose of `--ref` is the initial pose (`init_T_world_imu`), and the estimated poses are compared with it. That is consistency with GLIM, not accuracy.
- The four paths are mounted read-only into the containers. The script writes only `out/<out name>/`, which it empties at the start and only when an earlier run of the script made it (marker `.bag_viz_out`). It uses the `glim_localization:sim` image (`rviz2`, Xvfb, ffmpeg) and the development image (node and bag playback); it does not build them.
- The log time of a real bag is the receive time, not the header stamp, so the first step copies the bag with `sim/scripts/restamp_bag.py` (log time = header stamp). `/tf_static` has no header and is written at the first stamp (any other headerless message fails the copy). LiDAR frames older than the first IMU sample are left out of the copy (`--not-before-topic`, here the IMU topic of the config): a localizer cannot use them, and with them `glim_rosbag` gives the first pose to such a frame and then resets itself after an IMU gap. All three modes get the same data, and the frame count of the checks is the count without them.
- The modes: `r2` runs `localization.launch.py use_sim_time:=true` and `ros2 bag play --clock --start-paused`; `r1-live` runs `localization_r1.launch.py use_sim_time:=true` (`glim_rosnode`) with the same playback (the player is resumed only after `sim/scripts/wait_graph.py` finds its publishers matched by the node, the probe and RViz2 in the ROS graph, within 120 s, otherwise the run fails: messages published before the subscriptions match are lost; the player gets a QoS override that offers `/tf_static` transient local, because the bag has no offered profile, the player would offer it volatile, and RViz2's TF listener, which starts before the player, would never receive it); `r1-bag` runs `localization_r1.launch.py bag:=<bag>` (`glim_rosbag`, `playback_speed` of `--rate` in `config_ros.json`, a `delay` of 25 s for RViz2 to discover the node). `sim/scripts/bag_localize.sh` writes the config: the data config with the shipped `config_ros.json` of R1 or R2 and the topics of the data config.
- RViz2 is the **shipped** `glim_localization_ros2/rviz/localization.rviz` (1400x900) with the R1 remappings of `localization_r1.launch.py` (`/glim_localization/{map,aligned_points,pose,odometry}` to `/glim_ros/...`) passed to `rviz2`, not `rviz:=true` itself: the development image has no `rviz2`. The screen of `viz_capture.sh` is set with `SIM_VIZ_RVIZ`, `SIM_VIZ_REMAP`, `SIM_VIZ_WAIT_TOPIC` and `SIM_VIZ_SIZE`; their defaults are those of `sim_viz.sh`.
- `r2` and `r1-live` send the message of the 2D Pose Estimate tool once, 60 s into the data: `/initialpose` with stamp 0, the `--ref` pose at that time moved by 0.3 m and 5 deg. It is the tool's message, not the click (a headless RViz2 cannot be clicked). `r1-bag` sends none and is the control: `reset_count` must stay 0.
- Record the rate with the result. On an 8 CPU, 8 GB arm64 Docker host, one run at the default 1.0 with a 128-beam LiDAR fell behind (frames dropped for a missing IMU sample); the runs in the progress entry use `--rate 0.5`.

The run exits 1 unless all of these hold (`sim/scripts/viz_probe.py`, run beside `rviz2` in the capture container, writes `probe.json` and `result.json`):
- `~/map`: one message with more than 10,000 points. `~/aligned_points`, `~/pose` and `~/odometry`: at least 0.9 times the LiDAR frames of the bag, the aligned points in the frame `map`. TF `map` to `odom` seen.
- Line-up: for each frame, the share of the **off-ground** aligned points with a `~/map` point in the same or a neighbouring 0.5 m voxel; the median over the frames is at least 0.8. A point is ground when it is less than 0.5 m above the lowest map point of its 1 m (x, y) cell (a point in a cell without map points is kept). Frames with fewer than 500 off-ground points do not count, and the counted frames must be at least 0.9 times the aligned messages. The same share with the cloud moved by 5 m along x (classified again after the move) must be below 0.5, or the run fails: this is the control that the check can fail. The share over all points is in `probe.json` for information only: the ground dominates it, and a cloud moved 5 m horizontally keeps a share above 0.5.
- RViz2 subscribes: for every `/glim_localization/...` topic of the RViz config (under `/glim_ros` for R1), the probe finds a node whose name starts with `rviz` among the subscribers, at the first `~/aligned_points` message and at the end. A wrong remapping fails this check.
- Pose against `--ref`, 3 s after the first pose: at most 0.5 m, with at least 0.9 times the LiDAR frames compared. The probe reported no error (`errors` of `probe.json`).
- `~/status` (a `ros2 topic echo` log): at least 0.9 times the LiDAR frames as complete messages (a cut-off document counts as incomplete and fails); never LOST. Without the message, `reset_count` and `last_reset_reason` are 0 throughout. With it: `reset_count` 0 before the message (data time of the probe's `~/pose` when it sent it) and 1 at the end; the first status with `reset_count` 1 has `last_reset_reason` 1 (`/initialpose`, not 2 for an IMU gap) and a stamp 0 to 2 s after the message (the reset status has the stamp of the last frame, so 0 s is normal; 2 s, 20 frames, leaves room for delivery and processing); a later status is TRACKING within 5 s of data after it, and the last status is TRACKING.
- The start of the data reaches the node. `r2`: the first IMU stamp of the `first IMU sample` line of the node's log is less than 0.1 s (one LiDAR period) after the first IMU stamp of the bag. GLIM's node (`r1-live`, `r1-bag`) logs no stamp, and a subscriber in another process only says what that subscriber got, so there is no such check for them. All modes: the first `~/status` is less than 0.1 s after the first frame of the filtered bag.
- The last frame of the recording differs from the first in more than 2 % of the pixels (gray level difference above 16), `rviz2.log` has no error line, and neither `rviz2.log` nor `play.log` has an `incompatible QoS` line (a publisher and a subscription that do not match: for example RViz2 asking `aligned_points` reliable of a best-effort publisher, which shows no aligned points while every other check passes). The colour of the aligned points in the PNG is not checked; a display that subscribes but does not render is therefore not caught.

The WebP and PNG (`out/<out name>/viz/sim_viz.webp`, `sim_viz.png`) show a private recording: look at them, do not commit or attach them. The measurements are in the [progress entry](progress/2026-11-30-rviz-real-bag.md).

## Chain

| Step | Image | What |
| --- | --- | --- |
| 1. record | sim | `sim/scripts/record.sh`: builds the `ScriptedMotion` plugin, then Gazebo Harmonic runs `sim/worlds/sim_eval_room.sdf` headless for `SIM_DURATION` s of simulation time. `ros_gz_bridge` and `ros2 bag record` (mcap) write the LiDAR points, the IMU and the IMU link pose to `bag/`. `sim/scripts/pose_to_tum.py` writes the pose topic as `traj_gt.txt` (TUM, `T_world_imu`, simulation time), and the real-time factor and the Gazebo version to `record.json`. |
| 2. map | sim | sdf2map samples the world (without the rig) into `map.pcd`, density 400 points/m², 0.05 m voxel, fixed seed. |
| 3. localize | dev | `sim/scripts/localize.sh`: `bag_to_replay.py --gt`, `map_compiler` (PCD path, 50 m tiles, 0.1 m voxel, plus `map_export.pcd` for the [benchmark](benchmark.md)), `sim/scripts/check_data.py`, the replay from the first ground truth pose, the status sequence, and `evaluate.py`, which never aligns trajectories (the world frame is the map frame). |

`check_data.py` fails the run before the replay when:
- a sensor or the ground truth has the wrong count for the duration, a first stamp more than one period after 0, or a gap;
- a LiDAR frame is outside the ground truth span;
- the IMU does not match the ground truth: gravity over the 2 s hold, gyro z against the yaw rate, and the horizontal acceleration against the second derivative of the position;
- a scan placed by the ground truth does not lie on the map (median point-to-map distance above 0.05 m). This catches a wrong extrinsic or a map in another frame. It is also consistent with scans rendered at their stamps, though a lag much shorter than a frame would not show.

The run fails after the replay on any LOST state, a replay error, or a pose error above the gate.

Outputs under `out/<name>/`: `bag/`, `traj_gt.txt`, `record.json`, `map.pcd`, `dataset/`, `map/`, `check_data.json`, `config/`, `run/` (`traj_localization.txt`, `frames.csv`, `eval.json`, `eval.txt`, plots, `status_sequence.json`) and `logs/`.

## World, rig and trajectory

- **World** (`sim/worlds/sim_eval_room.sdf`): an L-shaped room of 30 m x 20 m from primitives only. The walls are 2.5 m thick, thicker than the coarsest map voxel (2 m), so sdf2map's two faces of a wall never share a voxel. An island, pillars, a rotated box and a low box make the layout asymmetric. No ceiling. Shadows are off, the physics step is 1 ms, and `real_time_factor` 0 runs the simulation as fast as it can.
- **Rig** (`sim/models/sim_eval_rig`): `imu_link` with a 200 Hz IMU (white noise: gyro 0.002 rad/s, accelerometer 0.02 m/s²) and a 10 Hz `gpu_lidar` at (0.10, 0, 0.20) in the IMU frame with the same axes: 32 beams over ±15°, 1024 samples, 0.3 to 50 m, noise 0.01 m. `localize.sh` holds this extrinsic in one variable (`T_IMU_LIDAR`) for the config and the checks. The link is driven through prismatic x and y joints and a revolute yaw joint, so it has no collisions and its height is fixed at 1 m.
- **Trajectory**: the `ScriptedMotion` system plugin (`sim/plugins/scripted_motion`) sets the joint velocities from a list of segments in the world file: hold 2 s, accelerate to 1 m/s, a slalom east, three 90° left turns with a slalom west in between, stop, a full turn in place and hold, 60 s in total. It also publishes the world pose of `imu_link` at the first step and then at 100 Hz, stamped with simulation time, as the ground truth. A missing joint or link, a bad rate or segment, or a physics step that does not divide the pose period stops the server.

## Rendering

Docker on a Mac has no GPU, so `gpu_lidar` renders with Mesa llvmpipe through EGL (`--headless-rendering`, ogre2). The image sets no display. The sensors render in step with the simulation, so a slow renderer slows the run but does not change simulation time or the data. `gz sim` runs under `timeout` (`SIM_TIMEOUT`).

## Determinism

The trajectory is a function of simulation time only. With sensor noise set to 0, two recordings give bit-identical messages on all three topics. With the noise of the rig, the stamps, counts and ground truth are identical, but the noise samples differ between runs (the gz-sensors noise is not reproducible from `--seed`), so the errors change in the fourth decimal.

## Scenarios

[#9](https://github.com/atinfinity/glim_localization/issues/9) Step 2. Suites run on one finished recording of `sim_eval.sh`: nothing is re-recorded, so the cases of a suite compare with each other. The sensor noise differs between recordings (see Determinism), so cases from two recordings are not compared. Every result stores the sha256 of the dataset, the map and the config. Like the rest of this page, it does not run in CI.

```bash
scripts/sim_eval.sh my_run                    # once
scripts/sim_scenarios.sh my_run offsets       # out/my_run/scenarios/offsets/results.json, results.md, runs/
scripts/sim_scenarios.sh my_run boundary_full # the 12 boundary cases over the whole recording
```

`SIM_SCENARIOS_JOBS` (default 2) sets the replays in parallel. The suites run in the development image and build the core there when it is not built. The script refuses a directory without the `.sim_eval_out` marker and never changes the recording. Each suite directory is replaced on the next run.

### Offsets (`offsets`)

Same dataset, same map, another `--init-pose`. Each case replays the first 25 s (`--end 25`) and is evaluated with `--settle 3 --max-trans 0.1 --max-rot-deg 1`. Translations are along world +x or +y, yaw is about the world z axis, roll about the world x axis.

| Group | Cases (yaw search off) |
| --- | --- |
| x, y | 0.25, 0.5, 1, 1.5, 2, 3, 4, 6 m each |
| yaw | +/-5, +/-10, +/-15, +/-20, +/-30 deg, then 45, 60, 90, 180 deg |
| z+ | 0.2, 0.5, 1, 1.5, 2, 3, 4, 6, 10 m |
| z- | -0.5, -1, -2, -4 m (the recorded poses start at z 1.0, so -2 and -4 m put the pose at z -1.0 and -3.0) |
| roll | 2, 5, 10, 20, 30, 45, 60, 90, 180 deg |
| cross | 0.5, 1, 2, 3 m along +x with 10, 20, 30, 45 deg |
| exact | the ground truth pose |

Not covered: pitch, negative roll, other trajectories and scenes.

With the yaw search on (range 180 deg, step 15 deg): yaw 30, 90, 180 deg with 0, 1, 2, 4 m along +x, and 4 m with `init_yaw_search_max_translation` 2.5. These are reported, not pinned.

The suite exits 1 when:
- the exact pose does not pass with a maximum error below 0.05 m;
- in a series (x, y, yaw+, yaw-, z+, z-, roll) the smallest offset does not pass or the largest does: the grid does not reach the boundary. A replay that ends LOST counts as not passing. Only pass, inaccurate and lost count as results: a crash (any other exit code), `low_tracking`, a failed evaluation (no measured ATE behind pass or inaccurate) and a replay with fewer or more frames than the dataset has up to `--end` fail the suite and never satisfy a boundary;
- the negative control is not "inaccurate" with a measured ATE max above 0.1 m. It runs every time: the exact pose result is evaluated against a ground truth shifted by 0.5 m.

The report gives, per series, the largest offset below which every case passes and the first failure, every non-monotone case (a pass beyond a failure), and every wrong convergence (replay exit 0 but outside the limits) by name. Each case also has `settled_at_s` (the first stamp from which the translation error stays below 0.1 m to the end, null if it never does) and `final_error_xyz` (estimate minus truth at the last frame).

#### Change of the pass condition

The original condition (T6 design, 2026-11-30): "On every axis the smallest offset passes and the largest does not; otherwise the suite fails with 'grid does not reach the boundary'". The first run (dataset sha256 `f5419d41...`, 68 results: 67 cases and the control) exited 1: the z grid (0.2, 0.5, 1.0 m) and the roll grid (2, 5 deg) had no failure, while x, y and yaw reached theirs. Before the second run, on 2026-11-30, the grids of z and roll were extended once to the values above (17 new cases, none removed), and the check was made per series: yaw+ and yaw-, z+ and z- each need their own smallest pass and largest failure. That is stricter than the original "axis" check and so a change of the check; the tolerances (0.1 m, 1 deg, settle 3 s, exact below 0.05 m) and the exit rules are as before. The first grids ended at 1 m and 5 deg, where x still passed at 2 m and yaw at 20 deg, so run 1 does not show that z or roll tolerate more than x or yaw. Both runs are in the [progress entry](progress/2026-11-30-sim-offset-sweep.md).

`boundary_full` replays the last passing and the first failing offset of x, y, yaw+, z+, z- and roll (12 cases; yaw- is not in it) over the whole 60 s and lists, per case, the outcome, ATE max and settle time at 25 s and in the full run.

#### Result on the Gazebo recording (2026-11-30)

One recording, one sample per case; the progress entry has the numbers behind this section. Run 2 (85 results incl. the control, exit 0):

| Series | Last passing | First failure (25 s window) |
| --- | --- | --- |
| x | 2 m | 3 m, wrong convergence, ATE max 2.50 m |
| y | 0.5 m | 1 m, wrong convergence, ATE max 2.78 m |
| yaw+ / yaw- | 20 deg | 30 deg, wrong convergence, translation back below 0.1 m at 9.2 s / 7.4 s |
| z+ | 4 m | 6 m, LOST |
| z- | -2 m | -4 m, LOST |
| roll | 60 deg | 90 deg, LOST |

3 m along x fails, while 3 m with a 10 or 20 deg yaw error passes (cross_x3_yaw10, cross_x3_yaw20), so the x limit is a limit of the pure x offset. 29 cases converged wrongly (exit 0, outside the limits): 6 recovered inside the 25 s window (yaw +/-30 deg and cross yaw 30 deg, back below 0.1 m at 7.4 to 9.2 s) and 23 did not (all x of 3 m and more, y of 1 m and more, yaw of 45 deg and more, cross with 45 deg, and the six yaw search cases at 4 m). The settle times of the passing cases are 0.1 to 2.8 s (cross 3 m with 20 deg: 2.8 s, close to the 3 s `--settle`); z 1.5 m (1.1 s) is slower than x 2 m (0.8 s). Settle time is translation only. Between two runs the outcomes were equal but single values were not (x_6 ATE max 8.10 and 6.39 m; settle times of the recovered cases differ by up to 4.3 s).

x_3, x_4, the six yaw search cases at 4 m and y_1 to y_3 end 2.50 m off in x or y (2.498 to 2.504 m) at 25 s; the perimeter walls of this world are 2.5 m thick. Whether the localizer takes one wall face for the other (sdf2map samples both faces) is an inference that was not tested. x_6 and y_4/y_6 end elsewhere (6.11 and 5.41 m), so the x and y limits are properties of this scene and map, not capture ranges.

With the yaw search on, the pose 4 m off ends at the same 2.50 m error: the registered candidate is 1.50 m from the given pose, inside `init_yaw_search_max_translation` 2.5 (the bound is measured from the given pose, not the truth), with score 0.82 above 0.7. Correct poses move up to 2.0 m (`search_x2_*`). See [#3](https://github.com/atinfinity/glim_localization/issues/3).

Full length (`boundary_full`, exit 0, outcomes equal to the 25 s ones in all 12 cases):

| Case | At 25 s | Full run |
| --- | --- | --- |
| x_2, y_0p5, yaw_20, z_4, z_m2, roll_60 | pass | pass, ATE max 0.0069 to 0.0074 m |
| x_3 | wrong convergence, 2.50 m | wrong convergence; recovered: error 2.80 m at 27.9 s, below 0.1 m from 29.8 s |
| yaw_30 | wrong convergence | recovered at 8.9 s (ATE max 4.30 m) |
| y_1 | wrong convergence, 2.50 m in y | not recovered, 2.51 m in y at 60 s |
| z_6, z_m4, roll_90 | LOST | LOST (roll_90 ATE max 108.80 and 109.41 m) |

Not run in full: x_4, x_6, y_1p5 to y_6, yaw_m30, yaw_45 and more, all cross and search cases, and the yaw- series.
