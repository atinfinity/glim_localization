# Control corridor: why the node leaves the one-thread replay ([#181](https://github.com/atinfinity/glim_localization/issues/181))

- **Change**: documentation only. Offline bisection of the gap between the ROS 2 node runs of the [corridor benchmark session](2026-12-03-sim-corridor-results.md) ([#180](https://github.com/atinfinity/glim_localization/pull/180)) and the one-thread offline replay in the control world (`corr_feat`). No code, no rule, no threshold changed; the plan below was fixed in the issue before the first run and nothing was tuned after a result. One sentence in [status.md](../status.md#limitations).
- **Result**: two differences are each sufficient on their own. Two preprocess threads (the shipped value) reproduce the node's failure with every cloud replayed (3 of 3; with odometry threads also at 2, 5 of 5), and with one thread, dropping exactly the clouds one node run had no pose for reproduces it for 4 of the 6 runs. Two odometry threads alone, `global_shutter_lidar` and the initial pose source do not change the trajectory.

> [!NOTE]
> **Note of 2026-12-03 ([#183](https://github.com/atinfinity/glim_localization/issues/183), [entry](2026-12-03-sampler-redraw.md)).** The reference replay's recovery is one favourable draw of the random grid sampler: with one thread, 2 of 10 new draws recover in C, and with two preprocess threads 0 of 10. Two readings below are corrected as follows; the text below is left as written.
> - The eight 2-thread runs (E2, E2b preprocess 2) are about **one correlated draw** with small race jitter (all +198 to +241 mm in e_x at the end of A, all leaving at x 75 to 76 m), not 8 independent redraws.
> - E3 **mixes a redraw with missing data**: a cloud that is never preprocessed does not advance the sampler's RNG, so every later cloud is sampled differently. E3 does not show that dropped clouds alone are sufficient.

## Plan (copied from the issue before the first run)

All CPU offline replays on an arm64 machine, control world only, one change per step against a byte-reproducible reference; stop at the first step that reproduces (E3 runs regardless).

Definitions (fixed before the first run, same as PR #180):
- **leaves**: the first pose whose e_x differs from the reference replay's e_x at the same stamp by more than 0.5 m.
- **reproduces**: leaves, max |e_x| over B >= 9.7 m, and no recovery in C (rule v1 of `corridor_readings.py`).
- **holds**: never leaves. Anything else is "perturbed, not reproduced".

Steps:
- **E0 (1 run)**: shipped one-thread config, 50 m map, exact first pose. Pass when the trajectory is byte-identical to the reference replay; otherwise stop.
- **E1 (1 run)**: the node's own config with every thread count set to 1. If it leaves, flip `global_shutter_lidar`, the initial pose source and `init_yaw_search_num_threads` one at a time.
- **E2 (5 runs)**: E1 with the node's thread values. If at least one of 5 reproduces, split into preprocess-only and odometry-only 2 threads (3 runs each). Report whether the 5 runs are byte-identical.
- **E3 (6 runs + control)**: one thread, each dataset drops exactly the clouds one node run had no pose for (`scripts/replay_drop.py`); the no-drop control must equal E0.
- **E4 (9 runs)**, only if E2 and E3 do not reproduce: 2 threads on the 3 CPU drop datasets.
- **E5 (3 runs)**, only if E0 to E4 do not reproduce: the node itself on arm64, one thread.
- **E6**, only if E5 holds: CPU replay E0 + E2 on amd64.

Predictions: E2 reproduces (CPU runs 1 and 3 and GPU run 1 agree within 0.03 m up to x 132 m despite different lost clouds and backends); E3 does not.

## Setup

- Docker on a Mac (arm64), image `glim_localization:main-4f81643`, core built from main `278370e` (targets `odometry_localization_cpu`, `glim_localization_replay`, `map_compiler`), one replay at a time, no other container running (checked before each step); 1 min load of the host 2.0 to 3.6.
- Inputs rebuilt from the recording: the bag, `map.pcd` from `sdf2map` (seed 42) and the outputs of `SIM_WORLD=sim_eval_corridor_feat LOCALIZE_PREPARE_ONLY=1 sim/scripts/localize.sh` (dataset checks, 50 m map, one-thread config) match all 52 sha256 of the session's input list for this world (every entry but `.sim_eval_out`), `map/map_index.json` included.
- Reference: the one-thread replay of the session entry (`traj_localization.txt` md5 `5a211d85...`, max |e_x| over B 1.75 m, recovers in C).
- Node config: `bench/glim/run1/config` of the session (runs 2 and 3 are identical). Against the replay config it differs in `global_shutter_lidar` (true), `init_T_world_imu` (set; the replay uses `--init-pose`), `num_threads` 2 in `config_preprocess.json` and in the odometry config (the shipped values), `init_yaw_search_num_threads` 0, and `config_ros.json`, which the replay does not read. `init_yaw_search` is false in both, so the last thread key does nothing here.
- E1 sets every key ending in `num_threads` to 1 (as `scenarios.one_thread_config`), so `init_yaw_search_num_threads` is 1 in E1 and 0 again in E2. E1, E2 and E2b take the initial pose from the config (`init_pose_source: config`); E0 and E3 use `--init-pose` with the first ground-truth pose.
- E3: the dropped stamps are those of the node run's `clouds.csv` with no row in its `poses.csv`, t >= 1.0 s, one `--drop-frames <t>:1` per stamp; the output frame counts confirm 23, 15, 17 (CPU runs 1 to 3) and 8, 30, 23 (GPU runs 1 to 3) dropped clouds.
- The classification script and the drop lists are scratch files, not in the repository; `corridor_readings.py` supplies the rule v1 quantities.

## Results

Leaves: stamp and ground-truth x of the first pose more than 0.5 m (in e_x) from the reference. All replays exit 0.

| Step | Run | md5 | Poses | Leaves at t [s] / x [m] | max \|e_x\| B [m] | Recovers in C | Verdict |
|---|---|---|---|---|---|---|---|
| E0 | shipped one-thread config | `5a211d85` | 1240 | - | 1.75 | yes | holds; byte-identical to the reference: **pass** |
| E1 | node config, all threads 1 | `5a211d85` | 1240 | - | 1.75 | yes | holds; byte-identical to E0 |
| E2 | node config (2, 2, 0), run 1 | `67ba390f` | 1240 | 46.9 / 75.8 | 27.36 | no | **reproduces** |
| E2 | run 2 | `0fc92b43` | 1240 | 46.7 / 75.4 | 77.97 | no | **reproduces** |
| E2 | run 3 | `a2d9d73c` | 1240 | 46.7 / 75.4 | 75.95 | no | **reproduces** |
| E2 | run 4 | `08ef511b` | 1240 | 46.7 / 75.4 | 73.13 | no | **reproduces** |
| E2 | run 5 | `b3ed8635` | 1240 | 46.8 / 75.6 | 29.71 | no | **reproduces** |
| E2b | preprocess 2, odometry 1, run 1 | `209feff4` | 1240 | 46.8 / 75.6 | 46.16 | no | **reproduces** |
| E2b | preprocess 2, odometry 1, run 2 | `1a9e3a63` | 1240 | 46.7 / 75.4 | 44.33 | no | **reproduces** |
| E2b | preprocess 2, odometry 1, run 3 | `3031fbaf` | 1240 | 46.9 / 75.8 | 73.14 | no | **reproduces** |
| E2b | preprocess 1, odometry 2, run 1 | `0cf6c4c9` | 1240 | - | 1.75 | yes | holds |
| E2b | preprocess 1, odometry 2, run 2 | `512f6af2` | 1240 | - | 1.75 | yes | holds |
| E2b | preprocess 1, odometry 2, run 3 | `5fe313c6` | 1240 | - | 1.75 | yes | holds |
| E3 | no-drop control | `5a211d85` | 1240 | - | 1.75 | yes | holds; byte-identical to E0 |
| E3 | drops of CPU run 1 (23) | `9a3237c7` | 1217 | 50.6 / 83.2 | 1.46 | yes | perturbed, not reproduced |
| E3 | drops of CPU run 2 (15) | `26a61928` | 1225 | 55.2 / 92.4 | 35.44 | no | **reproduces** |
| E3 | drops of CPU run 3 (17) | `4a710083` | 1223 | 46.8 / 75.6 | 29.66 | no | **reproduces** |
| E3 | drops of GPU run 1 (8) | `bfde641b` | 1232 | 51.0 / 84.0 | 6.16 | no | perturbed, not reproduced |
| E3 | drops of GPU run 2 (30) | `9222391d` | 1210 | 45.6 / 73.2 | 34.74 | no | **reproduces** |
| E3 | drops of GPU run 3 (23) | `604840d5` | 1217 | 47.2 / 76.4 | 49.94 | no | **reproduces** |

- E1 held, so the flips of E1 were not run. E2 reproduced, so E2b ran; E4 (needs E2 and E3 not to reproduce), E5 and E6 were not run.
- **The five E2 runs are not byte-identical**: five different md5. All five leave within 0.2 s (x 75.4 to 75.8 m); max |e_x| over B ranges from 27 to 78 m.
- The odometry-only runs differ from E0 and from each other in bytes, but by at most 1e-9 m in position (the last printed digit) at every stamp.
- Wall time per replay: 16 to 19 s with one thread, 12 to 14 s for E2, 15 to 17 s for E2b.

## Predictions

| Prediction | Outcome |
|---|---|
| E2 reproduces | **held**: 5 of 5 |
| E3 does not reproduce | **missed**: 4 of 6 reproduce, 2 perturbed but not reproduced |

## Reading

- `global_shutter_lidar` and the initial pose source change nothing on this data (E1 is byte-identical to E0). E1 does not test `init_yaw_search_num_threads` (it sets the key to 1, as E0 has it). The key is inert here for other reasons: `init_yaw_search` is false in both configs, and the count is used only when the search runs (`odometry_estimation_localization.cpp`, lines 171 and 255); the odometry-only E2b runs have it at 0 and stay within 1e-9 m of E0.
- Two preprocess threads are sufficient: with every cloud replayed, offline, on arm64 and with the CPU odometry, the trajectory leaves the one-thread replay at x 75 to 76 m and does not recover, in 8 of 8 runs with two preprocess threads (E2, E2b). Two odometry threads with one preprocess thread do not move the trajectory by more than 1e-9 m (3 of 3).
- Dropped clouds are also sufficient, with one thread everywhere: 4 of the 6 node drop sets reproduce. The two that do not still leave the reference (at x 83 and 84 m).
- The failure is reproduced on arm64 with the CPU odometry. Which of the two causes acted in each node run is not separable from these data. The CPU node runs and GPU run 1 left at x 92 to 95 m (GPU run 1 at x 92.4 m) and GPU runs 2 and 3 at x 74 m; the E2 runs left at x 75 to 76 m, and the E3 sets left at x 73 to 92 m.
- Not shown: why a two-thread preprocess changes the result (only that it does, and that the runs differ from each other), and whether one preprocess thread in the node would avoid the failure when clouds are still dropped (E3 says drops alone can cause it). A fix is a separate issue.

## Open

- A fix (for example a preprocess result that does not depend on the thread count, or a documented one-thread advice) and the node with dropped clouds: separate issues.
