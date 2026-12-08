# Where the first frame of the GPU odometry spends its time ([#335](https://github.com/atinfinity/glim_localization/issues/335), [#336](https://github.com/atinfinity/glim_localization/issues/336))

- **Change**: none in the code. One measurement session on the Jetson with the section trace of [#337](https://github.com/atinfinity/glim_localization/pull/337) (`GLIM_LOCALIZATION_GPU_FRAME_TRACE`, see [benchmark.md](../benchmark.md)), under a [rule](https://github.com/atinfinity/glim_localization/issues/335#issuecomment-7509461579) posted before the first run. Results on [#335](https://github.com/atinfinity/glim_localization/issues/335#issuecomment-7512631375) and [#336](https://github.com/atinfinity/glim_localization/issues/336#issuecomment-7512632077).
- **Setup**: NVIDIA Jetson Orin NX 16 GB, 40W, `jetson_clocks`, fan at max (pwm 255), Docker, the Jetson image of `b6f85cd` (inputs unchanged since [#319](https://github.com/atinfinity/glim_localization/issues/319)). Data J1 of [#319](https://github.com/atinfinity/glim_localization/issues/319): GLIM's public `os1_128_01_downsampled`, maps built once with the CPU mapper by `scripts/smoke_os1_128.sh`, replay of the held-out tail with `config/gpu` and `--max-frames 20` (R4: all 302 frames). Node arm: J2 of [#319](https://github.com/atinfinity/glim_localization/issues/319) (the Gazebo room bag). One process per run; extra time = `t_total_ms` of frame 0 minus the median of frames 4 to 19 of the same run. Arms: R0 trace off (3 runs), R1 trace on (5), R2 `CUDA_MODULE_LOADING=EAGER` (5), R3 `map_gpu_prefetch` false (5), R1' drift check (2), R4 all frames (3), N1 node (3).
- **Board state**: all 8 CPUs at 1984 MHz and the GPU at 1173 MHz in every one of 3071 samples of a 1 Hz host log, fan pwm 255 throughout, hottest zone 54.0 C, largest gap 1.1 s, no foreign container. No run was void; 26 of 26.

## Verification

> [!WARNING]
> **The validity line V1 failed**, so the predictions of the rule were not judged. Frame 0 of the first R0 run (trace off) took 121.8 ms, outside the posted 76 to 105 ms; runs 2 and 3 took 91.2 and 83.8 ms. That run was the first process after the preparation; a cold cache is the likely reason, not tested. The second part of V1 holds: median R1 / median R0 0.935, within the posted 10 %. V2 (sections within the total, `misses` 5 in frame 0) and V3 (at least 70 % explained) passed.

Frame 0 against frames 4 to 19, R1, medians over 5 runs (ms):

| | total | clone | select | acquire | factors | quality | residual |
|---|---|---|---|---|---|---|---|
| frame 0 | 85.3 | 9.4 | 5.3 | 44.9 | 0.1 | 16.8 | 9.0 |
| frames 4 to 19 | 25.3 | 1.9 | 5.0 | 0.0 | 0.1 | 11.8 | 6.4 |
| excess | 60.1 | 7.4 | 0.2 | 44.9 | 0.0 | 5.0 | 2.6 |

> [!NOTE]
> **About three quarters of the extra time of frame 0 is the synchronous upload of the first map tiles** (`acquire`, 5 tiles, `misses` 5, no prefetch wait). The named sections explain 96 % of the extra time, 98 % with the drop of the residual under EAGER (V3).

- **EAGER module loading** (R2): frame 0 81.1 ms, 4.2 ms less than R1; `odometry_setup_seconds` 0.074 against 0.065 s.
- **Prefetch off** (R3): frame 0 85.3 ms, -0.1 ms against R1. The prefetch does not reach frame 0.
- **Drift** (R1', end of the replay arms): -0.5 ms against R1.
- **`odometry_setup_seconds`**: 0.064 to 0.087 s in every replay run (the node has no `summary.json`).
- **Node** (N1): the first answered scan has a latency of 55.7 to 56.9 ms, of which 43.0 to 43.5 ms is its own processing; it waits only 2.9 to 3.6 ms longer than the later scans (median wait 9.8 ms). The processing time runs from the start of `insert_frame` up to the status update; the GPU frame 0 also covers the status update (map quality 3.4 ms, then the covariance and the callbacks), 3.9 ms more, which the node counts in the wait. Its GPU frame 0 takes 46.9 to 47.4 ms, with `acquire` 24.0 to 24.7 ms for 3 tiles.
- **Periodic spikes** ([#336](https://github.com/atinfinity/glim_localization/issues/336), R4): the same 6 frames in all 3 runs, 52, 101, 150, 199, 248 and 298 (every 49 to 50 frames), take 76.2 to 88.0 ms against a median of 24.9 to 25.0 ms. None is an upload (`acquire` 0.0 ms, `misses` 0). The time is in the residual outside the traced sections, which grows from about 56 ms at frame 52 to about 71 ms at frame 298 (about 7.6 ms in the R4 frames at or under 60 ms; 6.4 ms in frames 4 to 19).

## Decisions

- No fix in this session, as the rule said. The next step on [#335](https://github.com/atinfinity/glim_localization/issues/335) is to upload the tiles around the initial pose before frame 0, measured in a second session whose acceptance lines are posted first. If only the upload goes, frame 0 still keeps about 15 ms over the later frames (clone, quality and residual).
- On [#336](https://github.com/atinfinity/glim_localization/issues/336) the next step is one more trace point inside the residual, before any fix.

## Open

- [#335](https://github.com/atinfinity/glim_localization/issues/335): the warm-up fix and session B; the slow first process (121.8 ms) of R0 run 1.
- [#336](https://github.com/atinfinity/glim_localization/issues/336): which step in the residual the periodic spikes are.
- Not measured: the default fan profile, other data, a second board.
