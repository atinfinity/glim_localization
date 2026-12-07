# OS1-128 replay timing, re-measured three times ([#273](https://github.com/atinfinity/glim_localization/issues/273))

- **Change**: docs only. Item 2 of [#273](https://github.com/atinfinity/glim_localization/issues/273): `scripts/smoke_os1_128.sh` was run three times and all three runs are reported. The measurement note was posted on the issue before the runs ([note](https://github.com/atinfinity/glim_localization/issues/273#issuecomment-7472781297)). Nothing is gated and no default changes. [status](../status.md) and [ROS 2](../ros2.md) now quote these numbers instead of the 2026-11-24 ones.
- **Decisions**: every run is reported; a run would be discarded only if the script did not print `RESULT: PASS`. High load is annotated, never a reason to drop a run. The 2026-12-04 run is shown as an earlier data point, not as the result.

> [!NOTE]
> One sequence, one host, offline replay, a map made from the same recording. The reference is GLIM's own trajectory, so the ATE is consistency with GLIM, not accuracy.

## Setup

- **Commit**: `87efbdd` (origin/main at the time), `scripts/smoke_os1_128.sh` with the shipped config. Run in Docker (arm64 image, no network) on a shared Mac host.
- **Data**: GLIM's public `os1_128_01_downsampled` (the bag of the [2026-12-04 entry](2026-12-04-os1-128-real-signals.md)), converted with `bag_to_replay.py`. The mapper log of run 1 reports `mapped 1153 frames into 74 submaps ... 1122 trajectory poses`; the held-out replay estimated 302 of 302 frames. These counts match the 2026-11-24 run ([PROGRESS](../PROGRESS.md), "Real-data smoke test"): 1153 frames, 74 submaps, 1122 poses, 302 held-out frames. The 2026-12-04 entry also lists 11525 IMU samples for this bag.
- **Config and threads**: the shipped configs that the script copies into each output directory: `num_threads` 2 in the preprocessing and in the localization odometry, `init_yaw_search_num_threads` 0.
- **Runs**: run 1 used a new map cache, so both maps were rebuilt (`rebuilt (no cached map)`); runs 2 and 3 used the same cache and the log of each says `reused` for both maps, so all three replay on one map (map from the first 80 s, held-out tail of 302 frames). The runs were serialized with this project's other container runs; the Mac is shared, and other work on it was not controlled (the load is in the table).
- **Load**: `uptime` just before and after each run (1-minute load average). It was not controlled.

## Result

All three runs printed `RESULT: PASS`. Odometry time per frame in ms, as the script prints it.

| Run | Mean | Median | p95 | p99 | Max | Processing time / data length | Frames over the period (100 ms) | ATE translation rmse [m] | Load before | Load after |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 (`87efbdd`, maps rebuilt) | 32.3 | 33.0 | 37.0 | 44.2 | 58.9 | 0.394 | 0.0 % | 0.0282 | 1.35 | 3.47 |
| 2 (`87efbdd`, maps reused) | 33.1 | 33.7 | 38.5 | 46.5 | 55.1 | 0.403 | 0.0 % | 0.0282 | 3.47 | 3.66 |
| 3 (`87efbdd`, maps reused) | 32.2 | 32.9 | 37.8 | 47.7 | 57.8 | 0.393 | 0.0 % | 0.0282 | 3.66 | 3.30 |
| *2026-12-04 (`559d8bf`, single run, load not recorded)* | *32.4* | *33.0* | *36.1* | *41.6* | *51.2* | *0.397* | *0.0 %* | *0.0251* | *not recorded* | *not recorded* |

Over the three runs: mean 32.2 to 33.1 ms, p99 44.2 to 47.7 ms, max 55.1 to 58.9 ms, ratio 0.393 to 0.403. No frame took longer than the 100 ms period and the largest value was 58.9 ms. The replay of the 302 frames took 13.3 to 13.6 s per run (`replay_heldout` in `timings.tsv`); the load after run 1 and during runs 2 and 3 was higher than before run 1 (the load before and after is of the whole host, not only of the container).

The ATE translation rmse of the three runs is 0.0282 m, against 0.0251 m on 2026-12-04 and 0.0254 m on 2026-11-24. This entry does not explain the difference.

## The earlier figure

The earlier figure (p99 1600 ms, max 2525 ms; 2026-11-24, [PROGRESS](../PROGRESS.md)) was one run of a recording with the same frame and IMU counts, before the CachedFactor fix ([#141](https://github.com/atinfinity/glim_localization/issues/141)), which removed a batch stall. Its second run that day already gave a ratio of 0.64. The old commit was not run again, so this entry does not attribute the difference to [#141](https://github.com/atinfinity/glim_localization/issues/141) alone (code, load and possibly the bag differ).

The 2026-12-04 run (`559d8bf`) is a single run, 307 commits behind `87efbdd`; odometry, map factor builder and replay runner changed since. Its timings are in no progress entry (the 2026-12-04 entry quotes only its ATE); they are taken from its smoke log.

## What this cannot show

- Real-time capability. It is one sequence of 30 s on one shared host, replayed offline, with the odometry only (no ROS node, no transport). Real-time capability remains not established.
- Which change removed the spikes. The old commit was not rerun, and the code, the load and possibly the bag differ.
- That the 2026-11-24 recording and `os1_128_01_downsampled` are the same bag. The frame, submap and pose counts match, but the 2026-11-24 data is called private in PROGRESS and no first stamp was recorded then.
- A spread under load. The load stayed between 1.35 and 3.66 and was not varied. Three runs give a range, not a distribution.
- Accuracy: the reference is GLIM's own trajectory.

## Open

- Item 1 of [#273](https://github.com/atinfinity/glim_localization/issues/273) (thread counts) stays open; this entry does not change the thread settings or the value 5 of `max_queued_frames`. The issue is not closed.
