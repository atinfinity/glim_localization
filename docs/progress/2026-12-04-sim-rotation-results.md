# Fast rotation world: the benchmark session ([#145](https://github.com/atinfinity/glim_localization/issues/145)), PR 3

- **Change**: documentation only. Results in [docs/benchmark.md](../benchmark.md#results-fast-rotation) and "Not covered yet" updated. No code, no world, no rule, no threshold changed. The world, the run, the phases, the rule and the predictions are those of the [rotation entry](2026-12-02-sim-rotation.md); the reading script, the node's source of "silent" and the session validity are those of the [readings entry](2026-12-02-sim-rotation-readings.md).
- **Session**: block P4 of the host session of [#187](https://github.com/atinfinity/glim_localization/issues/187) ([its entry](2026-12-04-control-host-session.md)), with a plan frozen before any run. The benchmark host (Intel i7-9800X, Docker, amd64, RTX 2080 Ti for the GPU row; the host of the other tables), `sim_benchmark.sh spin 3` with `SIM_BENCH_GPU=1` and `SIM_BENCH_METHODS` unset, so 4 methods (`glim`, `lidarloc`, `lidarloc_noimu`, `glim_gpu`), 3 runs each, one run at a time, shipped config (no X2). Main at `2ccdc76` (clean tree, `dirty: false` in `host.json`), 2026-12-04 00:25 to 01:05 JST.

> [!NOTE]
> **Not deskewing.** The scans are instantaneous (no per-point time), so this case has no motion distortion: it tests large rotations between scans (up to about 17 deg per scan at 3 rad/s), rate reversals and the initial guess of each method. The Gazebo IMU has white noise only, no bias, so the methods that use it get an almost perfect gyro. Both hold for every number below.

## Validity

By the [rule fixed before the session](2026-12-02-sim-rotation-readings.md#session-validity-fixed-before-the-session) the session is **valid**. It is the first attempt, so one rerun would have been left; none is needed.

| Condition | Result |
|---|---|
| The driver saw no foreign container before any run | yes (no `foreign_containers` in `host.json`; one idle container of the owner, declared as expected, deviation D2) |
| Every run started under the load limit (1 min load, limit 1.0) | yes, 12 of 12, highest 0.99 (`host.json` `loads`) |
| Every method has 3 runs | yes, 4 x 3, no `error` run (`benchmark.json`) |

The driver wrote `valid` for the block (`blocks/P4/validity.txt`, exit 0). The GPU had only the allowed desktop daemon on it before and after the block (utilisation 0 %).

## Deviations

- **D3, the recording** (owner-approved, before G0): the first-look recording of the [rotation entry](2026-12-02-sim-rotation.md#first-look-after-the-recording), made on a Mac, was gone (its worktree had been removed). The plan says a new recording is a deviation of the rotation rule, and P4 goes ahead only if the owner agrees. The owner agreed, so the world was recorded again on the host with the first-look settings: `sim_eval_yard_spin`, seed 1, 105 s, `sim/scripts/record.sh` and `sdf2map` with the first-look flags, in the sim image of the session. The world, the run, the phases and the rule were not changed. `check_data.py` passes on it (prediction 1 below):

  | `check_data.py` | First look (Mac) | Session recording (host) |
  |---|---|---|
  | gyro z rmse against the ground-truth rate | 0.0046 rad/s (up to 3.00) | 0.0046 rad/s (up to 3.00) |
  | horizontal acceleration rmse | 0.0074 m/s^2 (up to 2.95) | 0.0073 m/s^2 (up to 2.95) |
  | scan to map | 1051 of 1051, worst 0.0311 m at 96.9 s, median 0.0302 m | 1051 of 1051, worst 0.0310 m at 97.4 s, median 0.0302 m |
  | scans, IMU samples | 1051, 21001 | 1051, 21001 |
  | `localize.sh` (CPU replay) | PASS, ATE max 0.0087 m | PASS, ATE max 0.0093 m |

  So the session ran on another recording than the first look. The first-look ladder stays as it was, on its own recording; it is not mixed with the session.
- **D2, the container**: one idle container of the owner was running for the whole session, declared with `SIM_BENCH_EXPECTED_CONTAINERS` and recorded in `host.json` (`expected_containers`), as in the [corridor session](2026-12-03-sim-corridor-results.md#validity).
- **Order**: a driver bug (D5 of the [#187 entry](2026-12-04-control-host-session.md#deviations)) stopped the first driver after P2 before any P1 run. A second driver ran P1, P3, P4, P5 and P6, so P4 ran as planned after P3 and before P5. It does not touch P4.
- The other deviations of the session (D1, D4, D6) concern [#187](https://github.com/atinfinity/glim_localization/issues/187) only.

## Readings

`sim/scripts/rotation_readings.py bench out/spin/bench --gt out/spin/traj_gt.txt --json rotation.json` from the `2ccdc76` checkout, host Python on the Mac, on copies of the run directories. Run again from main for this entry, it gives the same JSON. Outcomes from `compare_methods.py` (`benchmark.json`).

Each step cell is: the burst max (the larger of spin and shake) in m / deg, the share of the burst scans with a pose, and the verdict. "Breaks" is the first break of the run. Bounds of the rule: the burst below 0.3 m and 3 deg with at least 0.95 posed; recovery within 0.1 m and 1 deg over the last 2 s of the hold and of the cruise, with a pose in each.

| Method | Run | Step 1 (0.5 rad/s) | Step 2 (1) | Step 3 (2) | Step 4 (3) | Recovers | Outcome |
|---|---|---|---|---|---|---|---|
| glim_localization | 1 | 0.0096 / 0.041, 0.960, holds | 0.0054 / 0.035, 0.979, holds | 0.0057 / 0.029, 0.988, holds | 0.0048 / 0.025, 0.952, holds | steps 1 to 4, max 0.0064 m / 0.018 deg | pass |
| glim_localization | 2 | 0.0094 / 0.033, **0.941, breaks** | 0.0061 / 0.035, 0.938, no (after a break) | 0.0064 / 0.030, 0.940, no (after a break) | 0.0050 / 0.023, 1.000, holds (after a break) | steps 1 to 4, max 0.0066 m / 0.018 deg | pass |
| glim_localization | 3 | 0.0096 / 0.042, 0.989, holds | 0.0056 / 0.036, 0.986, holds | 0.0061 / 0.030, 0.988, holds | 0.0048 / 0.019, 0.952, holds | steps 1 to 4, max 0.0063 m / 0.018 deg | pass |
| glim_localization (GPU) | 1 | 0.0095 / 0.041, 0.982, holds | 0.0055 / 0.035, 0.952, holds | 0.0059 / 0.029, 0.964, holds | 0.0047 / 0.022, 1.000, holds | steps 1 to 4, max 0.0067 m / 0.017 deg | pass |
| glim_localization (GPU) | 2 | 0.0097 / 0.040, 0.989, holds | 0.0058 / 0.036, 1.000, holds | 0.0058 / 0.030, 0.988, holds | 0.0051 / 0.022, 1.000, holds | steps 1 to 4, max 0.0065 m / 0.017 deg | pass |
| glim_localization (GPU) | 3 | 0.0098 / 0.041, 0.982, holds | 0.0057 / 0.034, 1.000, holds | 0.0062 / 0.029, 1.000, holds | 0.0055 / 0.023, 1.000, holds | steps 1 to 4, max 0.0066 m / 0.017 deg | pass |
| NDT (IMU, default) | 1 | 0.0191 / 0.112, 0.996, holds | 0.0185 / 0.101, 0.993, holds | 0.0204 / 0.110, 0.988, holds | 0.0167 / 0.103, 1.000, holds | steps 1 to 4, max 0.0280 m / 0.064 deg | pass |
| NDT (IMU, default) | 2 | 0.0196 / 0.125, 0.993, holds | 0.0196 / 0.103, 0.986, holds | 0.0207 / 0.093, 0.988, holds | 0.0157 / 0.110, 0.984, holds | steps 1 to 4, max 0.0280 m / 0.051 deg | pass |
| NDT (IMU, default) | 3 | 0.0193 / 0.119, 0.978, holds | 0.0196 / 0.107, 0.986, holds | 0.0193 / 0.111, 0.964, holds | 0.0168 / 0.099, 1.000, holds | steps 1 to 4, max 0.0279 m / 0.041 deg | pass |
| NDT, no IMU | 1 | 0.0544 / 0.602, 0.996, holds | 0.0461 / 0.604, 1.000, holds | **4.8825 / 13.678, 0.831, breaks** | no pose, 0.000, no (after a break) | steps 1, 2 (max 0.0206 m / 0.041 deg); 3, 4 no | diverged |
| NDT, no IMU | 2 | 0.0553 / 0.634, 0.985, holds | 0.0546 / 0.697, 0.979, holds | **0.2293 / 17.125, 0.952, breaks, silent** | 5.8494 / 25.933, 0.065, no (after a break) | steps 1, 2 (max 0.0215 m / 0.089 deg); 3, 4 no | diverged |
| NDT, no IMU | 3 | 0.0536 / 0.576, 0.989, holds | 0.0448 / 0.573, 0.979, holds | **1.2722 / 14.701, 0.880, breaks** | 4.4945 / 16.035, 0.210, no (after a break) | steps 1, 2 (max 0.0217 m / 0.108 deg); 3, 4 no | diverged |

Per method, by the rule:

| Method | First break per run | Step 1 holds | Attributed | Step 4 burst max (3 runs) [m / deg] |
|---|---|---|---|---|
| glim_localization | none, 0.5, none | 2 of 3 | **no**: reported, not attributed | 0.0050 / 0.025 |
| glim_localization (GPU) | none, none, none | 3 of 3 | yes | 0.0055 / 0.023 |
| NDT (IMU, default) | none, none, none | 3 of 3 | yes | 0.0168 / 0.110 |
| NDT, no IMU | 2, 2, 2 | 3 of 3 | yes | after a break |

- **glim_localization, run 2** breaks at 0.5 rad/s by the posed share alone: 0.941, 0.938 and 0.940 of the burst scans of steps 1 to 3 have a pose (256 of 272, 136 of 145 and 78 of 83, against 259, 138 and 79 needed), below the 0.95 of the rule, while every burst error is below 0.01 m and 0.04 deg and every step recovers. Step 4 holds again (1.000). The run lost 49 clouds before the callback (`Not received`, shipped QoS; runs 1 and 3 lost 26 and 28, the GPU runs 8 to 24), and no received cloud was left without a pose (`Received, no pose` 0 in every glim_localization run). So the missing poses are the transport loss of [#129](https://github.com/atinfinity/glim_localization/issues/129), not a failed registration; the rule counts them, and the break stands. It is not silent (the posed share is the bench source of "silent"). Runs 1 and 3 hold step 4 at 0.952 (59 of 62, with 59 needed), on the same bound.
- **Attribution**: step 1 holds in 2 of 3 CPU runs, so by the rule the CPU ladder is reported, not attributed to the rate, with no rerun to fix it. The GPU odometry, both NDT rows: attributed.
- **NDT without the IMU** breaks in the shake of step 3 (2 rad/s) in 3 of 3 runs; its step 3 spin stays below 0.02 m and 0.16 deg. Run 2 is **silent** by the bench source (0.952 of the burst scans posed, 79 of 83 with 79 needed, exactly at the bound; 17.1 deg off). After the shake it publishes **no pose in the cruise of step 3** in any run (none from 80.98 to 83.98 s; the last poses are at 80.2, 80.6 and 80.1 s), so step 3 does not recover. The recovery maxima of step 3 that the script prints (0.011 to 0.013 m) are of the last 2 s of the hold, before the shake. Run 1 publishes nothing after 80.2 s; runs 2 and 3 publish again in step 4, where they are off by up to 8.4 m (run 2) and 4.5 m (run 3); after step 4, run 2 reaches 10.1 m (ATE max 10066 mm, at 103.1 s).
- CPU against GPU, burst max per step over the 3 runs: 0.0096 against 0.0098 m (step 1), 0.0061 / 0.0058, 0.0064 / 0.0062, 0.0050 / 0.0055 (step 4): within 0.0005 m.
- **One-scan margins**: GPU run 1 holds step 2 at 138 of 145 (0.952) with 138 needed, exactly at the bound: one more lost cloud would have broken it at 1 rad/s. The posed counts above were counted again from `clouds.csv` and `traj.txt` (a cloud has a pose when a pose has its stamp within 1 ms) and agree with the script.

## Against the predictions (fixed before the first recording)

From the [rotation entry](2026-12-02-sim-rotation.md#predictions-fixed-before-the-first-recording); the plan of the session added none.

| # | Prediction | Result | Held |
|---|---|---|---|
| 1 | `check_data.py` passes: gyro z rmse 0.002 to 0.007 rad/s, horizontal acceleration rmse 0.006 to 0.011 m/s^2, worst frame below 0.035 m | 0.0046 rad/s, 0.0073 m/s^2, 0.0310 m (on the D3 recording) | held |
| 2 | glim_localization CPU and GPU: first break none | GPU none in 3 of 3; CPU none, **0.5**, none | **broken** (CPU run 2, posed share) |
| 2 | step 4 burst below 0.15 m and 1.5 deg | CPU 0.0050 m / 0.025 deg, GPU 0.0055 / 0.023 | held |
| 2 | every step recovers | 24 of 24 steps (CPU and GPU) | held |
| 2 | outcome `pass` or `inaccurate` | 6 `pass` | held |
| 2 | GPU and CPU have the same first break | none against 0.5 in run 2 | **broken** |
| 2 | burst errors within 0.05 m of each other | within 0.0005 m per step | held |
| 3 | NDT with the IMU: first break none or 3 rad/s (low confidence) | none, 3 of 3 | held |
| 4 | NDT without the IMU: first break at 2 or 3 rad/s, in a shake (low confidence) | 2 rad/s, in the shake, 3 of 3 | held |
| 4 | it recovers in the cruise after the break | no pose in the cruise of step 3 in 3 of 3; 3 `diverged` | **broken** |

Three items are broken. The two of prediction 2 are one event: a run of the CPU odometry lost 49 clouds and fell below the posed share in the first three steps, with errors two orders below the bounds. The rule has no exception for transport loss, and none is made here. So the difference between CPU and GPU in first break and attribution is a few lost clouds (transport loss, [#129](https://github.com/atinfinity/glim_localization/issues/129)), not a difference in error: the burst errors match within 0.0005 m per step.

## What the session shows and does not show

- With instantaneous scans and an IMU without bias, a yaw rate of up to 3 rad/s (17 deg per scan, rate reversals with up to 18.8 rad/s^2) does not move the pose of glim_localization (CPU and GPU) or of NDT with the IMU by more than 0.021 m and 0.13 deg in any burst. NDT without its IMU seed (constant velocity guess) loses the pose in the shake at 2 rad/s and does not come back within the run.
- Nothing about deskewing, a gyro bias, scale error or saturation, real sensors, other worlds or rates above 3 rad/s. One recording, one world, 3 runs per method; the counts are counts, not rates.
- The CPU ladder of glim_localization is not attributed, by the rule. Whether the posed share would hold on the CPU with reliable QoS ([Scan loss arms](../benchmark.md#scan-loss-arms)) was not run.

## Open

- With this session every case of [#145](https://github.com/atinfinity/glim_localization/issues/145) has a valid session with all methods: the wrong initial pose ([entry](2026-12-02-bench-init-offset-results.md)), the degenerate corridor ([entry](2026-12-03-sim-corridor-results.md)) and the fast rotation (this entry), with the deskewing limit stated. The issue can close once this is merged.
- Deskewing (per-point time in the Gazebo recording) and an IMU with bias are not covered; listed in [Not covered yet](../benchmark.md#not-covered-yet).

## Files

On the Mac and on the host, not committed: the run directories (`bench/spin/<method>/run<k>`, without the bag), `benchmark.json`, `host.json`, the reading JSON and the session logs (frozen plan and its md5, deviations, driver log, gate logs, the sha256 list of the D3 recording). The images, the volumes and the host checkout stay on the host until this PR is merged.
