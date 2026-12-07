# Local map measurement: the rule is not met ([#229](https://github.com/atinfinity/glim_localization/issues/229))

- **Change**: the measurement of the [plan](2026-12-07-local-map-plan.md) was run with the [harness](2026-12-07-local-map-harness.md) and the [script](2026-12-07-local-map-measure-script.md) ([#306](https://github.com/atinfinity/glim_localization/pull/306), [#307](https://github.com/atinfinity/glim_localization/pull/307), [#308](https://github.com/atinfinity/glim_localization/pull/308)). Lines 1, 2 and 3 pass, and line 4 fails, so the rule is not met. No default changes, and options 1 and 2 stay opt-in. `docs/ros2.md` says so, and there is no PR 5.
- **Decisions**:
  - The method is the one fixed on the issue before any run:
    - the [pre-run comment](https://github.com/atinfinity/glim_localization/issues/229#issuecomment-7480478117);
    - the [session and stricter readings](https://github.com/atinfinity/glim_localization/issues/229#issuecomment-7482223596);
    - the [pilot](https://github.com/atinfinity/glim_localization/issues/229#issuecomment-7482637562);
    - the [yard input change](https://github.com/atinfinity/glim_localization/issues/229#issuecomment-7486352270).
  - The full result is in the [result comment](https://github.com/atinfinity/glim_localization/issues/229#issuecomment-7489789533).
  - Line 4 counts every message of the option 1 runs, the `~/map` message as well as each `~/local_map` message. This reading was posted on the issue at 2026-12-07 21:36 JST. It has been in `scripts/local_map_verdict.py` since `baf4201` (2026-12-07 20:50 JST), merged as `c2a5b99`. The first measured run started at 21:53 JST.
  - The failing message is the option 1 `~/map` overview, not a local cloud.

## Verdict per line

| Line | Measured | Pass line | Result |
|---|---|---|---|
| 1. Points held by a viewer, max | option 1 660 853 / today 5 745 049 = 0.1150 | at most 0.25 | pass |
| 2. Peak RSS (`VmHWM`, median of 3), harness | option 1 4 122 216 kB, today 4 728 416 kB | not above today | pass |
| 2. Peak RSS, R2 node | option 1 4 123 612 kB, today 4 730 084 kB | not above today | pass |
| 3. Yard odometry time, B minus A | median -2.440 ms (allowed +0.401); p95 -2.629 ms (allowed +0.885) | within max(5 %, range of A) | pass |
| 4. Build time p95, 366 option 1 builds | 9.308 ms | at most 200 ms | pass |
| 4. Largest message of the option 1 runs | 6 474 097 bytes, the `~/map` message | at most 5 000 000 bytes | **fail** |

> [!WARNING]
> Line 4 fails in each of the 3 option 1 route runs. Only 3 of the 369 messages are over the line: the one `~/map` message per run, 539 499 points at `map_cloud_voxel: 2.0`, 6 474 097 bytes. The 366 `~/local_map` messages are 1 150 465 to 1 456 357 bytes (median 1 334 263). The node-static option 1 runs carry the same `~/map` message.

## Predictions next to results

| Quantity | Arm | Predicted | Measured | |
|---|---|---|---|---|
| `~/map` points / size | today | 3.4-4.2 M / 41-50 MB | 5 745 049 / 68.9 MB | miss |
| | option 1 | 0.25-0.35 M / 3-4 MB | 539 499 / 6.47 MB | miss (the line 4 failure) |
| `~/local_map` points / size, max | options 1 and 2 | at most 150 k / 1.8 MB | route 121 354 / 1.46 MB; yard 147 187 / 1.77 MB | hit |
| Points held, max | today | 3.4-4.2 M | 5 745 049 | miss |
| | option 1 | at most 0.5 M (about 12 %) | 660 853 (11.5 %) | miss on the count |
| | option 2 | at most 150 k (about 4 %) | 121 354 (2.1 %) | hit |
| Peak RSS over `publish_map: false` | today | +200 to +300 MB | harness +691.0 MB, node +688.8 MB | miss |
| | option 1 | at most +40 MB | harness +70.3 MB, node +67.7 MB | miss |
| | option 2 | at most +20 MB | harness +16.3 MB | hit |
| Local build time p95 | options 1 / 2 | 20-60 ms | 9.308 / 11.983 ms | miss (faster) |
| Publishes on the route / standing | today | 1 / 0 | 1 / 0 | hit |
| | options 1 and 2 | at most 160 (expected 20-40) / 0 | 122 / 0 per run | miss on the expected range |
| Odometry time per frame | today (C) | baseline | median -1.3 %, p95 +0.5 % against A | hit |
| | option 1 (B) | within noise | median -30 %, p95 -28 % against A | miss (faster, not explained) |

MB is 10^6 bytes. `VmHWM` is in kB as `/proc` reports it (1024 bytes).

## Per arm

- **Harness `VmHWM` medians** [kB]: `false` 4 053 568, today 4 728 416, option 1 4 122 216, option 2 4 069 444.
- **Node `VmHWM` medians** [kB]: `false` 4 057 468, today 4 730 084, option 1 4 123 612.
- **Route builds**: 122 local clouds per run in options 1 and 2, all while moving and none while standing, at 2.5 s intervals at the median (the 5 m gate at 2 m/s). `publish()` p95: 0.316 ms (option 1), 0.359 ms (option 2).
- **Yard**, `processing_time` medians of the run medians / p95s: A 8.022 / 9.408 ms, B 5.582 / 6.779 ms, C 7.914 / 9.452 ms. B published 4 local clouds per run and one `~/map` of 1 398 points. The yard (60 m x 40 m) is smaller than `local_map_radius`, so the stress setting loads the query path rather than the build path. Why B is faster than A and C was not investigated.

## Session

- **Code**:
  - `c2a5b99`: the build, map, pilot, route, node-static, yard recording and the first yard set.
  - `17a9c22`: the yard runs that count.
  - Between the two, only the measurement scripts, their tests and the script entry changed (5 files). The build was reused.
- **Images**: `sha256:d0b6b75a91ad…` (dev, arm64) for every run; `sha256:fe4e62d00ed2…` (sim) for the recording.
- **Host**: Mac, Apple M3, arm64 Docker with 8 CPUs and 8 319 705 088 bytes, one container at a time.
  - Host 1-minute load (limit 4.0): 0.86 to 3.69.
  - Docker VM load (limit 1.0): 0.00 to 0.95.
  - Every run that counts has an ok `host_check.json`.
- **Map M**: `make_synthetic_cloud.py --points 10000000 --size 1000`, then `map_compiler`, 2660 tiles. Pilot: node 4 730 508 kB, harness 4 727 704 kB, both below 5 GB.
- **Invalid runs, kept and not read**:
  - `route/opt2_2.invalid-1`: stopped by hand during the run, no result, repeated.
  - `yard/{A,B,C}_{1,2,3}.invalid-1`: the shipped best effort input lost clouds before the node. Statuses for 601 scans: A 594, 584, 593; B 569, 578, 591; C 591, 565, 597. Repeated once with a reliable input, all 601 of 601.

## Deviations

- Containers were started with a plain `docker run --rm` instead of compose, because compose could not create a network on this host. The yard was recorded the same way.
- The yard cloud input was reliable, depth 5, in all three arms. So line 3 holds for that input, not for the shipped best effort one.

## Open

- Not measured: RViz drawing, a GPU host, the Jetson, R1, option 2 on the node and the yard, and line 3 with the best effort input.
- A new attempt at the default, under a message size rule written for it before any run: [#310](https://github.com/atinfinity/glim_localization/issues/310).
