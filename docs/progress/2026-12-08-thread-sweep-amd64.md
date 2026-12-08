# Thread counts of the replay, amd64 leg ([#273](https://github.com/atinfinity/glim_localization/issues/273), item 1)

- **Rule**: the measurement rule was [posted before any run](https://github.com/atinfinity/glim_localization/issues/273#issuecomment-7504125956). This session follows it as posted.
  - Driver: `scripts/thread_sweep.py` ([entry](2026-12-08-thread-sweep-driver.md)).
  - Binaries: the core built from `4ae44d4`, in the build volumes of the [#272 host session](2026-12-08-node-stage-breakdown-host.md) (images `glim_localization:i272h-cpu` and `i272h-cuda`). The driver is at `716b8db`.
- **Session**: i7-9800X (16 CPUs) with an RTX 2080 Ti, 2026-12-08 from 12:22 to 13:24 JST.
  - It ran 8 cells (synthetic and room × CPU and GPU × quiet and loaded), quiet first.
  - Each cell has 5 rounds, which is 30 runs for a CPU cell and 20 for a GPU cell, 200 runs in all.
  - `bench_foreign` found no other container before or after any cell.
  - Every replay and every evaluation exited 0, and no run was void. No run was left "not run: load".
  - **Quiet cells**: each run started below the 1-minute load limit of 1.0, at 0.12 to 0.99. Most runs started at 0.91 to 0.99, because the driver starts a run as soon as the load drops under the limit.
  - **Loaded cells**: all 16 busy loops were alive at the end of every run. The load was 15.6 to 22.6, except the first 9 runs of `synthetic_cpu_loaded`, the first loaded cell: the 1-minute average was still rising after the quiet cells (1.0 to 15.5 before those runs). All 16 loops were alive in those runs too, and the rule sets no load threshold for a loaded cell.
  - **Inputs**:
    - The synthetic replay is that of `scripts/test_replay_e2e.sh` (`synthetic_replay_dataset`, 120 frames + 1), with its offset init pose.
    - The room data is the `out/host272` recording, with the first GT row as the init pose.
    - For the GPU cells, the room config tree had the shipped `gpu/config.json` copied in. That copy is the preparation the rule allows.
- **Results**: the R values are the arm's median of run medians divided by that of S, on the arm's own column (`t_odometry_ms` for S2, O4 and O8, `t_preprocess_ms` for P4 and P8). "p95 n/j" means the p95 line was not judged, because R(S2) of that p95 is outside 0.97 to 1.03.

  | Cell | S [ms] | R(S2) med / p95 | O4 | O8 | P4 | P8 |
  |---|---|---|---|---|---|---|
  | room CPU quiet | 12.66 (preprocess 4.71) | 0.993 / 0.984 | 0.683 **gain** | 0.481 **gain** | 0.791 **gain** | 0.588 **gain** |
  | synthetic CPU quiet | 12.51 | 0.998 / 1.000 | 0.662 gain | 0.462 gain | 0.783 gain | 0.605 gain |
  | room GPU quiet | 4.37 | 1.001 / 0.997 | 0.941 gain | 0.891 gain | | |
  | synthetic GPU quiet | 3.01 | 0.993 / 0.990 | 0.945 gain | 0.924 gain | | |
  | room CPU loaded | 18.20 | 0.976 / 0.990 (preprocess p95 0.951) | 2.081 **regression** | 5.749 **regression** | 2.311 **regression** (p95 n/j) | 4.812 **regression** (p95 n/j) |
  | synthetic CPU loaded | 19.30 | **1.036** / 0.997 | not resolved | not resolved | 1.257 regression | 1.439 regression |
  | room GPU loaded | 7.70 | **0.836** / 1.140 | not resolved | not resolved | | |
  | synthetic GPU loaded | 3.93 | 1.011 / 1.126 | 2.712 regression (p95 n/j) | 3.270 regression (p95 n/j) | | |

  - R(S2) is the noise of the odometry column. For the P arms the rule uses the noise of the preprocess column. That noise is inside the band for the P arms in every CPU cell: 0.991 to 1.014 on the median.
  - "Not resolved" means R(S2) of the odometry median is outside 0.97 to 1.03, so the O arms of that cell are not judged.
  - Every gain was faster than S in 5 of 5 rounds. Every regression and every not resolved arm was faster in 0 of 5, except O4 in the room GPU loaded cell (1 of 5).
  - No rerun is required: no cell is void, and the not resolved arms come from noise, not from void runs.
- **Verdict** (an amd64 candidate gains in the quiet room CPU cell and is a regression in no judged cell):
  - **`odometry_estimation.num_threads`: keep 2 on amd64.** O4 and O8 gain in the quiet room CPU cell (0.68 and 0.48), but both regress in the loaded room CPU cell (2.1 and 5.7).
  - **`preprocess.num_threads`: keep 2 on amd64.** P4 and P8 gain in the quiet room CPU cell (0.79 and 0.59), but both regress in the loaded room CPU cell and in the loaded synthetic CPU cell.
  - No default changes. The rule makes no default change in this session in any case, because the arm64 leg has not run.
- **Predictions**:
  - **CPU quiet, O4 gains on the room**: confirmed (0.683).
  - **"Gains less on the synthetic data"**: refuted. The synthetic gain is about the same (0.662).
  - **"O8 adds little over O4"**: refuted. O8 almost halves the odometry time (0.48 against 0.68).
  - **CPU loaded, O8 regresses at p95**: confirmed. It regresses at the median too, 5.7 times S on the room. **O4, which was left open**: regresses (2.1).
  - **GPU, O4 and O8 stay within 0.95 to 1.05**: refuted.
    - In the quiet cells they gain a little (0.891 to 0.945).
    - In the loaded synthetic cell they regress (2.7 and 3.3).

    So the key does reach the GPU path, likely through its per-frame CPU work; the data shows the effect, not the mechanism.
  - **P8 gains on the room in the quiet cell**: confirmed (0.588). **P8 loaded, which was left open**: regresses.
- **Observations**:
  - Under full CPU load, more threads cost far more than they gain on a quiet host. Every extra thread competes with 16 busy loops for the same 16 CPUs. The result matches the yaw-search entry ([entry](2026-11-28-init-yaw-search-threads.md)), where 16 threads on a loaded host were about 3 times slower than 2.
  - The loaded cell is the worst case the rule chose: one CPU-bound loop per CPU. A host with some idle cores is between the quiet and the loaded cells, and this session does not measure it.
- **Open**:
  - The arm64 leg of item 1.
  - Item 2, the OS1-128 replay. No OS1-128 dataset is on this host.
