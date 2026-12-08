# First measurement on an NVIDIA Jetson, CPU odometry ([#231](https://github.com/atinfinity/glim_localization/issues/231))

- **Change**: none in the code or the defaults. This entry records the first session on an NVIDIA Jetson. The [rule](https://github.com/atinfinity/glim_localization/issues/231#issuecomment-7499655094) was posted before any run. The session was held until [#223](https://github.com/atinfinity/glim_localization/issues/223) closed, and resumed with the rule unchanged ([note](https://github.com/atinfinity/glim_localization/issues/231#issuecomment-7501975459)). The [result](https://github.com/atinfinity/glim_localization/issues/231#issuecomment-7503265063) follows the rule. [status.md](../status.md) and [benchmark.md](../benchmark.md) get one line each.
- **Setup**:
  - Board: Jetson Orin NX 16 GB (Super developer kit), L4T R39.2.0, Ubuntu 24.04, 8 x Cortex-A78AE, NVMe, power mode 40W.
  - Clocks and fan: the owner set the clocks with `jetson_clocks`, so all 8 CPUs ran at 1984 MHz. **The fan was fixed at its maximum** (pwm 255), which is the best case for cooling.
  - Image and tree: this project's arm64 CPU image (id `sha256:0f50aaa8079bb69ff85b2df41fa4877b871a61dc5976e55b4732c5a10b5d15bd`) in Docker. The tree is that of `6ffb828`: all 660 files had the same SHA-256 as `git archive`. It was built once on the board before the session start (colcon 5 min 18 s, not a measured run).
  - Session: 2026-12-08, 10:42:54 to 11:19:55 JST, one container at a time. Clocks, fan and load were read before and after every run, and every CPU frequency, every thermal zone and the fan at 1 Hz.
- **Validity**: no run was void and nothing was rerun. Every 1 Hz sample had all 8 CPUs at 1984 MHz and pwm 255 (5894 to 6137 rpm). `scaling_max_freq` did not change, and no foreign container ran.
- **Judged**:
  - L1 (every J1 run prints `RESULT: PASS`): **pass**, 3 of 3.
  - L2 (every J2 run is `pass` or `incomplete: transport loss`): **pass**, 3 of 3 `pass`.
- **Classified**:
  - C1 (J1): **slower than real time**. The ratio was 1.267, 1.242 and 1.251 (>= 1.00), and p99 was 127.8, 124.8 and 125.2 ms.
  - C2 (J2): **keeps up**. Latency p95 was 29.4, 28.7 and 28.2 ms (<= 100), with no received scan left without a pose.
  - C3 (T): **not throttled, time not changed**. The lowest CPU sample was 1984 MHz. The median of the latency medians was 26.83 ms for runs 1 to 3 and 26.26 ms for runs 18 to 20 (-2.1 %, limit 10 %). For the p95 it was 29.39 against 29.25 ms (-0.5 %, limit 15 %).
- **J1**: `scripts/smoke_os1_128.sh` on GLIM's public `os1_128_01_downsampled`, shipped config, `num_threads` 2, fan at max. Odometry time per frame in ms, as the script prints it:

  | Run | Maps | Mean | Median | p95 | p99 | Max | Processing time / data length | Frames over 100 ms | ATE rmse [m] |
  |---|---|---|---|---|---|---|---|---|---|
  | 1 | rebuilt | 113.2 | 115.5 | 125.5 | 127.8 | 179.6 | 1.267 | 97.7 % | 0.0247 |
  | 2 | reused | 110.8 | 113.1 | 122.2 | 124.8 | 176.9 | 1.242 | 96.7 % | 0.0247 |
  | 3 | reused | 111.5 | 114.1 | 122.8 | 125.2 | 179.2 | 1.251 | 96.7 % | 0.0247 |

  - Map build in run 1: the mapper took 79.5 s for the full map (1153 frames, 74 submaps) and 53.2 s for the prefix (801 frames, 50 submaps).
  - Map load: 1.90 s.
  - Peak RSS of the cached runs: 2818312 and 2807028 kB, measured on the largest child process. This is an upper bound for the replay.
  - The ATE is against GLIM's own trajectory. It is a consistency figure, not accuracy.
- **J2**: `glim_localization_node` on the Gazebo room bag at 1x (`sim/scripts/bench_run.sh`, `compare_methods.py`), fan at max.
  - Latency median: 25.8, 24.9 and 25.5 ms.
  - CPU per scan: 48.7, 47.6 and 47.8 ms.
  - Peak RSS: 805, 812 and 818 MiB.
  - Tracked share: 1.000.
  - Scans not received: 2, 1 and 1 of 601.
  - ATE: 2.5 mm.
- **T**: J2 run 20 times back to back (10:54:10 to 11:19:42, 25.5 min; the rule's 27 min was an estimate), fan at max.
  - Outcomes: all 20 `pass`.
  - Latency: median 24.3 to 26.9 ms, p95 26.5 to 29.5 ms.
  - Peak RSS: 800 to 818 MiB.
  - Scans not received: 1 to 5.
  - Temperature: the hottest zone in T was 53.3 C (`cpu-thermal`), the same as at the session start. The session peak, 56.4 C (`cpu-thermal` and `tj-thermal`), was in J1 run 1, which also built the maps.
  - Run time: 73 to 74 s for 18 runs; runs 3 and 6 took 104 and 99 s. Their latency was not out of line (medians 26.9 ms), and this session does not say where the time went.
  - Load: the runs of T follow each other without the load wait, as "back to back" in the rule; only run 1 waits. Runs 2, 15 and 17 started at a 1 minute load of 1.11 to 1.16, the tail of the run before. The void rule on the load applies to a wait of 300 s and was not applied inside T. This reading was in the runner before the session.
  - The 1 Hz log has 27 gaps of 2 s (about every 84 s, the drift of the logger's `sleep 1`) and one of 7 s, 13 s into J2 run 1, whose cause is not known. None of the samples it has shows a clock below 1984 MHz or a pwm other than 255.
- **Predictions** (fixed in the rule): 3 of 4 hit.
  - Hit P1: J1 3 of 3 `RESULT: PASS`, ATE 0.0247 m.
  - Hit P2: J1 mean 110.8 to 113.2 ms and ratio 1.242 to 1.267, within the predicted ranges. C1 is not `keeps up`.
  - Miss P3: the node was faster than predicted. Latency median 24.9 to 25.8 ms (predicted 37 to 82), CPU per scan 47.6 to 48.7 ms (70 to 160), and 1 to 2 scans not received (5 to 60). Pass, ATE, peak RSS and C2 were as predicted.
  - Hit P4: not throttled, hottest zone 53.3 C in T and 56.4 C over the session (below 75 C), time not changed.
- **Against the Mac arm64 references** (not judged):
  - The replay was about 3.4 times slower: mean 110.8 to 113.2 against 32.2 to 33.1 ms ([OS1-128 entry](2026-12-07-os1-128-replay-remeasured.md)).
  - The node was about 1.4 times slower: latency median 25.5 against about 18.4 ms ([stage entry](2026-12-07-node-stage-breakdown-cpu-arm64.md)).
  - The two factors differ a lot. The data, the sensor and the work per frame differ, and this session does not explain the gap. The predictions had assumed one factor of 3 for both.
- **What this cannot show**:
  - The default fan profile. It would be a separate `fan-default` arm with its own note, and is not run.
  - The GPU odometry: the CUDA image targets desktop GPUs.
  - The Gazebo yard and the NDT baselines.
  - A drift slower than the 25.5 min of T.
  - Any board-specific tuning.
  - Coverage: one board, one session and 3 runs per cell.
- **Open**:
  - Why the replay of the OS1-128 sample is 1.25 times slower than real time on this board while the node on the Gazebo bag keeps up.
  - The GPU odometry on the Jetson, a separate issue.
