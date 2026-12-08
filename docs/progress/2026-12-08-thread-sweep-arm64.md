# Thread counts of the replay, arm64 leg ([#273](https://github.com/atinfinity/glim_localization/issues/273), item 1)

- **Rule**: the arm64 leg follows the [rule posted before the amd64 runs](https://github.com/atinfinity/glim_localization/issues/273#issuecomment-7504125956) without change. How the setup is read on the Mac, and the predictions, were [posted before any arm64 run](https://github.com/atinfinity/glim_localization/issues/273#issuecomment-7506308924). The amd64 leg is [this entry](2026-12-08-thread-sweep-amd64.md).
  - Driver: `scripts/thread_sweep.py` ([entry](2026-12-08-thread-sweep-driver.md)), unchanged.
  - Host driver: the amd64 one, with three changes: no GPU cells, the image and build volume below, and the Mac's own load sampled from `sysctl` every 5 s.
- **Binaries**: the core built from `8e8e1c2` (the main of this session) in a new build volume, in the CI arm64 image of that tree, `ghcr.io/atinfinity/glim_localization:094989dc…-arm64` (`sha256:0f50aaa8…`).
  - `git diff 4ae44d4 8e8e1c2` touches no file under `glim_localization/`, `glim_localization_msgs/`, `glim_localization_ros2/`, `third_party/` or `docker/Dockerfile`. So the core code is the same as in the amd64 leg.
- **Session**: Mac, Apple M3 (8 cores, 4 performance and 4 efficiency), Docker VM with 8 CPUs and 8 319 705 088 bytes. 2026-12-08, from 13:49 to 14:34 JST.
  - It ran 4 cells (synthetic and room × CPU × quiet and loaded), quiet first, with 5 rounds of the 6 CPU arms each. That is 120 runs.
  - `bench_foreign` found no other container before or after any cell.
  - Every replay and every evaluation exited 0. No run was void, and no run was left "not run: load".
  - Every run had the backend and odometry thread count of its arm in `replay_args.json`.
  - **Quiet cells**:
    - The Docker VM's 1-minute load was 0.85 to 0.99 when each run started.
    - Each cell started with the Mac's load below its limit of 4.0 (3.65 and 3.75).
    - Within the cells the Mac's load was 2.10 to 4.20. Two of the 137 samples, both in the synthetic cell, were at or above 4.0. As posted, that is recorded, not a reason to void a run.
  - **Loaded cells**: all 8 busy loops were alive at the end of every run.
    - The VM load was 1.11 to 11.41.
    - The low end is the first runs of the first loaded cell, while the 1-minute average was still rising after the quiet cells, as on amd64.
    - The Mac's load was 3.68 to 31.41.
  - **Inputs**: the same as amd64.
    - The synthetic replay was generated the same way (`synthetic_replay_dataset`, 120 frames + 1), with the same offset init pose.
    - The room data and config tree were copied from the amd64 host, with the bundle checked by its SHA-256.
  - **Pilot**: before the rule comment, one room replay with the shipped config checked the setup (6.1 ms odometry median). It is outside the sweep root and is not used by any line.
- **Results**: R values as in the amd64 entry: the arm's median of run medians divided by that of S, on the arm's own column. That column is `t_odometry_ms` for O4 and O8, and `t_preprocess_ms` for P4 and P8. "p95 n/j" means the p95 line was not judged, because R(S2) of that p95 is outside 0.97 to 1.03.

  | Cell | S [ms] | R(S2) odometry med / p95 | O4 | O8 | P4 | P8 |
  |---|---|---|---|---|---|---|
  | room CPU quiet | 6.36 (preprocess 3.24) | **0.956** / 0.964 | not resolved (0.640) | not resolved (0.780) | 0.670 **gain** | 0.565 **gain** |
  | synthetic CPU quiet | 6.15 | 0.997 / 1.012 | 0.603 gain | 0.832, p95 1.288 **regression** | 0.653 gain | 0.584 gain |
  | room CPU loaded | 37.87 | 1.025 / 1.028 | 1.095 **regression** | 1.624 **regression** | 1.164 **regression** | 1.278 **regression** |
  | synthetic CPU loaded | 40.23 | **1.032** / 0.984 | not resolved (1.126) | not resolved (1.941) | 1.050 regression (p95 n/j) | 1.576 regression (p95 n/j) |

  - **Not resolved**: R(S2) of the odometry median is outside 0.97 to 1.03 in the quiet room cell (0.956) and the loaded synthetic cell (1.032), so the O arms of those cells are not judged. Their R is in brackets for the record only.
  - **The P arms are judged on the preprocess column**: its noise is 0.999 and 1.000 (quiet) and 1.029 and 1.021 (loaded) on the median, inside the band. The p95 noise of the preprocess column is outside the band only in the loaded synthetic cell (1.133).
  - **P4 in the loaded synthetic cell**: R is 1.0502, just over the 1.05 line. It counts as a regression, as the rule reads.
  - **O8 in the quiet synthetic cell**: the median gains (0.832, 5 of 5 rounds), but the p95 is 1.288 with the p95 noise inside the band (1.012), so it is a regression.
  - **Rounds faster than S**: every gain was faster than S in 5 of 5 rounds. Every regression was faster in 0 of 5 rounds, except P4 loaded synthetic (1 of 5) and O8 quiet synthetic (5 of 5 on the median, a p95 regression).
  - **Reruns**: none is required. No cell or run is void, and the not resolved arms come from noise, not from void runs.
- **Verdict** (an arm64 candidate gains in the quiet room CPU cell and is a regression in no judged cell):
  - **`odometry_estimation.num_threads`: keep 2 on arm64.**
    - O4 and O8 are not judged in the quiet room CPU cell (noise 0.956), so neither gains there.
    - Both regress in the loaded room CPU cell (1.095 and 1.624), and O8 also regresses at p95 in the quiet synthetic cell.
  - **`preprocess.num_threads`: keep 2 on arm64.** P4 and P8 gain in the quiet room CPU cell (0.670 and 0.565), but both regress in both loaded cells.
  - With the amd64 verdict (keep 2 for both keys), **no default changes**.
- **Predictions**:
  - **CPU quiet, room**: O4 and O8 gain, P4 and P8 gain. P4 and P8: confirmed. O4 and O8: not judged (noise), so open.
  - **"O8 gains less over O4 than on amd64"**: confirmed on the synthetic cell, the judged one, and more strongly than predicted: O8 is slower than O4 (0.832 against 0.603), and its p95 regresses (1.288). The unjudged room R point the same way (0.780 against 0.640, p95 1.265).
  - **CPU quiet, synthetic about the same R as the room**: confirmed for P4 and P8 (0.653 and 0.584 against 0.670 and 0.565). For the O arms the room is not judged. Not predicted: the p95 regression of O8.
  - **CPU loaded, every O and P arm regresses on both data sets**: confirmed on the room. On the synthetic data P4 and P8 regress, and O4 and O8 are not judged (noise 1.032), with R of 1.126 and 1.941.
  - **O8 and P8 regress more than O4 and P4 under load**: confirmed in every judged loaded comparison (room O and P, synthetic P).
  - **Keep 2 for both keys on arm64**: confirmed.
- **Observations**:
  - On the M3, 8 odometry threads are slower than 4 even on a quiet host, and the p95 of O8 is above that of 2 threads. The likely cause is the 4 efficiency cores, but this session does not test it.
  - Under full CPU load the cost of more threads is smaller than on amd64 (room O8 1.62 against 5.75), but it is still a regression for every judged arm.
  - A host with some idle cores lies between the quiet and the loaded cells, and neither leg measures it.
- **Out of scope**: the same as the amd64 leg (no node, no dense real data, no load other than CPU-bound loops). Nothing here describes other arm64 hosts, such as the Jetson, or the GPU module on arm64.
- **Open**: none for item 1. Item 2 was done on 2026-12-07 ([entry](2026-12-07-os1-128-replay-remeasured.md)).
