# GPU odometry on the Jetson with the default fan profile ([#319](https://github.com/atinfinity/glim_localization/issues/319))

- **Change**: none in the code or the defaults. This entry records the `fan-default` arm that the [GPU session](2026-12-08-jetson-gpu.md) left out. The [rule](https://github.com/atinfinity/glim_localization/issues/319#issuecomment-7512720894) was posted before any run, and the [result](https://github.com/atinfinity/glim_localization/issues/319#issuecomment-7513957635) follows it. [benchmark.md](../benchmark.md) gets one sentence.
- **Setup**: the board, the runs (J1, J2, T) and the lines of the GPU session, apart from these:
  - Fan: the owner set the clocks with `jetson_clocks` (40W, all 8 CPUs at 1984 MHz, GPU at 1173 MHz) and then restarted `nvfancontrol` with its default profile (`quiet`, `close_loop`). The fan was reported, not checked; a run was void if `nvfancontrol` was not `active` before or after it.
  - Tree and image: `b6f85cd` with the same Jetson image (`sha256:79db5aa827214633ddc0613ce37a96ef6db815d085876e131c0b9d967cd7de51`), built on the board right before the session start (not a measured run). The frame trace was off.
  - Inputs: made again on the board for [#335](https://github.com/atinfinity/glim_localization/issues/335) (the J1 dataset from GLIM's public `os1_128_01_downsampled`, sha256 checked; the room bag of the same world, seed and duration, not byte-identical).
  - Session: 2026-12-08, 18:44:35 to 19:23:26 JST.
- **Validity**: no run was void and nothing was rerun (28 of 28). `nvfancontrol` was `active` before and after every run. Every one of the 2324 samples of the 1 Hz host log had all 8 CPUs at 1984 MHz and the GPU at 1173 MHz; no foreign container ran.
- **Judged and classified**: L1 pass (3 of 3, GPU load above 0 in 55.8 to 57.1 % of the 10 Hz samples), L2 pass (3 of 3 `pass` with the GPU record). C1 `keeps up` (ratio 0.392 to 0.394, p99 82.6 to 83.3 ms), C2 `keeps up` (p95 18.2 to 18.5 ms, no received scan without a pose), C3 not throttled and time not changed (median latency 16.66 ms in runs 1 to 3 against 16.65 ms in runs 18 to 20, -0.1 %; p95 -0.6 %).
- **Against the fan at max**:

  | | Fan default | Fan at max |
  |---|---|---|
  | Fan pwm, min / median / max | 79 / 89 / 99 (session); 89 / 89 / 92 (T) | 255 |
  | Fan rpm (session) | 2174 to 2768 | 5513 to 6102 |
  | Fan pwm / rpm in J2, min / median / max | 89 / 89 / 92, 2461 / 2476 / 2568 | 255 |
  | Fan rpm in T, min / median / max | 2438 / 2468 / 2563 | - |
  | Hottest zone: J1 / J2 / T / right before T | 65.1 / 62.3 / 61.8 / 61.0 C | 57.6 / - / 52.9 / 52.3 C |
  | J1 GPU mean, p99 [ms] | 26.2 to 26.4, 82.6 to 83.3 | 26.1 to 26.3, 80.3 to 83.1 |
  | J1 GPU frames over 100 ms | 0.3 to 0.7 % | 0.0 to 0.3 % |
  | J2 GPU latency median / p95 [ms] | 16.5 to 16.7 / 18.2 to 18.5 | 16.6 to 16.7 / 18.4 |
  | J2 GPU CPU per scan [ms], peak RSS [MiB] | 25.6 to 25.7, 484 to 492 | 25.6 to 25.7, 490 to 494 |
  | T latency median / p95 [ms] | 16.4 to 16.8 / 17.9 to 18.5 | 16.4 to 16.9 / 18.1 to 18.5 |
  | `cpu-ref` J1 mean, ratio | 111.7 ms, 1.251 | 108.1 ms, 1.215 |
  | `cpu-ref` J2 latency median, CPU per scan [ms] | 26.9, 50.7 | 25.9, 48.9 |

  - The means and medians of the GPU rows are within 1 % of the fan-at-max session. The `cpu-ref` rows are 3 to 4 % slower, but the inputs differ (J1 ATE 0.0263 m in every run against 0.0243 m), so part of any difference is the inputs, not the fan.
  - The fan was above pwm 92 only during and right after J1 run 0, the CPU run that also builds both maps. Over T the hottest zone stayed at 61.3 to 61.8 C per run.
  - T: all 20 `pass` with the GPU record, every run 77.3 to 77.4 s long. The late node start of run 16 in the GPU session did not recur.
- **Predictions** (fixed in the rule): 4 of 4 hit. P1 L1 and L2 pass, C1 and C2 `keeps up`. P2 J1 GPU mean 26.2 to 26.4 ms (24 to 29), J2 latency median 16.5 to 16.7 ms (15 to 19). P3 not throttled, time not changed, hottest zone 61.8 C in T (above 52.9, below 75). P4 pwm below 255 in every T sample (at least half).
- **What this cannot show**: the board without `jetson_clocks`, another fan profile, a drift slower than the 27 min of T, a warmer room. One board, one session, 3 runs per cell.
