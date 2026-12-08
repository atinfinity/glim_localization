# First measurement of the GPU odometry on an NVIDIA Jetson ([#319](https://github.com/atinfinity/glim_localization/issues/319))

- **Change**: none in the code or the defaults. This entry records the first session with the GPU odometry on an NVIDIA Jetson. The [rule](https://github.com/atinfinity/glim_localization/issues/319#issuecomment-7506618548) was posted before any run, and the [result](https://github.com/atinfinity/glim_localization/issues/319#issuecomment-7507620916) follows it. The board and the data are those of the [CPU session](2026-12-08-jetson-cpu.md). [status.md](../status.md) and [benchmark.md](../benchmark.md) get one line each.
- **Setup**:
  - Board: Jetson Orin NX 16 GB (Super developer kit), L4T R39.2, kernel 6.8.12-1021-tegra, 8 x Cortex-A78AE, 15 GiB RAM shared by the CPU and the GPU, power mode 40W.
  - Clocks and fan: set by the owner with `jetson_clocks`, so all 8 CPUs ran at 1984 MHz and the GPU at 1173 MHz (`min_freq` = `max_freq`, governor `performance`). **The fan was fixed at its maximum** (pwm 255), which is the best case for cooling.
  - Image and tree: the Jetson image of [docs/build.md](../build.md#jetson-variant) (`docker/Dockerfile.jetson`, CUDA 13.2, gtsam_points 1.2.2 built for sm_87; id `sha256:79db5aa827214633ddc0613ce37a96ef6db815d085876e131c0b9d967cd7de51`) with the `nvidia` runtime. The tree is that of `6812240`, and `scripts/check_cuda_image_inputs.sh` found the image inputs equal to it. It was built once on the board before the session start (not a measured run).
  - Session: 2026-12-08, 14:14:31 to 14:53:38 JST, one container at a time. Clocks, fan and load were read before and after every run. A host logger without root wrote every CPU frequency, the GPU frequency, every thermal zone, the fan and the system memory in use at 1 Hz, and the GPU load node at 10 Hz.
- **Validity**: no run was void and nothing was rerun. Every 1 Hz sample had all 8 CPUs at 1984 MHz, the GPU at 1173 MHz and pwm 255 (5524 to 6102 rpm during the runs). The clock readings after the session were those of its start, and no foreign container ran.
- **What counted as a GPU run** (fixed in the rule): in J1, the backend check of `SMOKE_BACKEND=gpu` and a GPU load above 0 in the 10 Hz host log inside the run; in J2 and T, the `gpu` record of `bench_gpu.py` (source `tegra`) with `odometry backend: gpu`, at least 10 samples, a load above 0 in one of them and a utilization before the run of at most 5 %.
- **Judged**:
  - L1 (every J1 GPU run prints `RESULT: PASS` with the load evidence): **pass**, 3 of 3. The load was above 0 in 56.7 to 57.4 % of the 10 Hz samples of each run.
  - L2 (every J2 GPU run is `pass` or `incomplete: transport loss`): **pass**, 3 of 3 `pass`, each with a GPU record (73 samples, a load above 0 in 18, 15 and 12, utilization before 0.0 %).
- **Classified**:
  - C1 (J1): **keeps up**. The ratio of processing time to data length was 0.392, 0.392 and 0.393 (<= 0.80), and p99 was 82.2, 80.3 and 83.1 ms (<= 100).
  - C2 (J2): **keeps up**. Latency p95 was 18.4 ms in each run (<= 100), with no received scan left without a pose.
  - C3 (T): **not throttled, time not changed**. The lowest CPU sample was 1984 MHz and the lowest GPU sample 1173 MHz. The median of the latency medians was 16.83 ms for runs 1 to 3 and 16.65 ms for runs 18 to 20 (-1.1 %, limit 10 %). For the p95 it was 18.38 against 18.28 ms (-0.6 %, limit 15 %).
- **J1**: `scripts/smoke_os1_128.sh` on GLIM's public `os1_128_01_downsampled`. Run 0 is the script as it is (CPU, `cpu-ref`) and built both maps; runs 1 to 3 reused them with `SMOKE_BACKEND=gpu` (`config/gpu`, `num_threads` 2). Odometry time per frame in ms, as the script prints it:

  | Run | Backend | Maps | Mean | Median | p95 | p99 | Max | Processing time / data length | Frames over 100 ms | ATE rmse [m] |
  |---|---|---|---|---|---|---|---|---|---|---|
  | 0 | cpu | rebuilt | 108.1 | 110.4 | 119.5 | 122.9 | 177.9 | 1.215 | 96.0 % | 0.0243 |
  | 1 | gpu | reused | 26.2 | 24.8 | 28.6 | 82.2 | 94.8 | 0.392 | 0.3 % | 0.0243 |
  | 2 | gpu | reused | 26.1 | 24.8 | 29.5 | 80.3 | 86.5 | 0.392 | 0.0 % | 0.0243 |
  | 3 | gpu | reused | 26.3 | 24.8 | 28.3 | 83.1 | 86.8 | 0.393 | 0.0 % | 0.0243 |

  - Against the CPU session (110.8 to 113.2 ms, ratio 1.242 to 1.267) the GPU odometry is 4.2 to 4.3 times faster, and the share of frames over the 100 ms period fell from 96.7 to 97.7 % to 0.0 to 0.3 %.
  - Map build in run 0 (CPU): 76.9 s for the full map and 51.0 s for the prefix. Map load: 1.89 to 1.91 s.
  - Peak RSS of the GPU runs, on the largest child process: 2207976, 2206936 and 2205916 kB (CPU session: 2818312 and 2807028 kB).
  - Host log: the GPU load had a median of 15 per mille and a maximum of 997 to 999 in runs 1 to 3. The system memory rose by 2115, 1848 and 1841 MiB. Run 0 rose by 3854 MiB but also built both maps, so it is no reference for the replay alone.
  - The ATE is against GLIM's own trajectory. It is a consistency figure, not accuracy.
- **J2**: `glim_localization_node` on the Gazebo room bag at 1x (`sim/scripts/bench_run.sh`, `compare_methods.py`). One `cpu-ref` run with the method `glim`, then 3 runs with `glim_gpu`.

  | Run | Latency median / p95 / max [ms] | First answered scan [ms] | CPU per scan [ms] | Peak RSS [MiB] | Not received (of 601) | Tracked share | ATE [mm] | System memory rise [MiB], host log / GPU record |
  |---|---|---|---|---|---|---|---|---|
  | `cpu-ref` | 25.9 / 29.1 / 31.4 | 30.9 | 48.9 | 807 | 1 | 1.000 | 2.5 | 930 / - |
  | 1 | 16.7 / 18.4 / 56.1 | 56.1 | 25.7 | 490 | 2 | 0.998 | 2.5 | 544 / 479 |
  | 2 | 16.6 / 18.4 / 55.1 | 55.1 | 25.6 | 490 | 1 | 1.000 | 2.5 | 532 / 472 |
  | 3 | 16.6 / 18.4 / 56.3 | 56.3 | 25.6 | 494 | 5 | 0.993 | 2.5 | 520 / 440 |

  - Against the CPU session (latency median 24.9 to 25.8 ms, CPU per scan 47.6 to 48.7 ms, peak RSS 805 to 818 MiB): the latency median is about 35 % lower, the CPU per scan about 46 % lower and the peak RSS about 40 % lower.
  - The GPU allocations of the Orin come from the system RAM and are not in the RSS. The system memory rise of the GPU runs (520 to 544 MiB in the host log) was still below that of the `cpu-ref` run (930 MiB), so this session shows no extra system memory for the GPU path on this bag. The rise includes the bag player, the recorder and anything else on the board, so it is an upper bound.
  - GPU record: `gpu_load_peak_percent` 9.9, 70.9 and 9.9; GPU clock 1173 MHz in every sample; `gpu_temp_max_c` 51.1 to 51.5. The 1 Hz peak varies this much because the load node gives the busy share of a short window.
  - In every GPU run of J2 and T the slowest scan was the first answered one (54.5 to 57.0 ms). The `cpu-ref` run answered its first scan in 30.9 ms.
- **T**: the J2 GPU run 20 times back to back (14:26:10 to 14:53:30, 27.3 min; the rule's 26 min was an estimate), fan at max.
  - Outcomes: all 20 `pass`, each with a GPU record (73 samples, a load above 0 in 13 to 18, utilization before 0.0 %).
  - Latency: median 16.4 to 16.9 ms, p95 18.1 to 18.5 ms.
  - Peak RSS: 487 to 498 MiB. `system_memory_peak_delta_mib`: 443 to 491.
  - Scans not received: 1 to 4.
  - Temperature: the hottest zone in T was 52.9 C (`tj-thermal`), from 52.3 C right before T. The session peak, 57.6 C (`tj-thermal`), was in J1 run 0, which also built the maps.
  - Run time: 77 s for 19 runs. Run 16 took 107 s: its node started 32.7 s after the run began instead of 2.7 s, and the bag player 36.7 s instead of 6.6 s. From the node start on it was like the others, and this session does not say where the time went.
- **`cpu-ref` runs** (same image and session, reported only):
  - Against the CPU session: J1 108.1 ms against 110.8 to 113.2 ms (2 to 5 % faster), J2 latency median 25.9 against 24.9 to 25.8 ms and CPU per scan 48.9 against 47.6 to 48.7 ms (0 to 4 % slower). The CPU row moves by at most 5 % with the new image and tree.
  - The GPU load node was above 0 in 2 of 1719 samples of J1 run 0 (14 and 152 per mille) and in 1 of 760 samples of the J2 `cpu-ref` run (16). So the node is not always 0 without the GPU backend, and a single nonzero sample is weak evidence. The GPU runs were far above that: 56.7 to 57.4 % of the samples in J1, 12.8 to 20.7 % in J2 and T.
- **Predictions** (fixed in the rule): 4 of 5 hit.
  - Hit P1: J1 3 of 3 `RESULT: PASS` with the load evidence, ATE 0.0243 m.
  - Hit P2: J1 mean 26.1 to 26.3 ms (predicted 18 to 65), ratio 0.392 to 0.393 (0.3 to 0.8), p99 below 100 ms, C1 `keeps up`.
  - Hit P3: J2 3 of 3 `pass` with the GPU record, ATE 2.5 mm, latency median 16.6 to 16.7 ms (11 to 27), CPU per scan 25.6 to 25.7 ms (15 to 50), peak RSS 490 to 494 MiB (400 to 750), 1 to 5 not received (0 to 10), C2 `keeps up`.
  - Hit P4: not throttled, hottest zone 52.9 C in T (below 75 C), time not changed, 20 of 20 runs with the GPU record.
  - Miss P5: `system_memory_peak_delta_mib` of the J2 GPU runs was 440 to 479 MiB, below the predicted 800 to 2300 MiB.
- **What this cannot show**:
  - The default fan profile. It would be a separate `fan-default` arm, and is not run.
  - GPU memory as such: the Orin has none of its own, and the system memory rise includes everything on the board.
  - The Gazebo yard, the NDT baselines, a second power mode and any GPU tuning (`map_gpu_*`, `num_threads`).
  - A drift slower than the 27 min of T.
  - Coverage: one board, one GPU model, one session and 3 runs per cell.
- **Open**:
  - Why the first answered scan of the GPU node takes 55 to 57 ms, against 31 ms on the CPU.
  - Why T run 16 started its node about 30 s later than the other runs.
