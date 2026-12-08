# Local map retry: the rule is met ([#310](https://github.com/atinfinity/glim_localization/issues/310))

- **Result**: all six lines pass under the [rule](https://github.com/atinfinity/glim_localization/issues/310#issuecomment-7504223828) fixed before any run ([tooling](2026-12-08-local-map-retry-rule.md)). `scripts/local_map_verdict.py` prints `VERDICT: PASS`. Option 1 with a 3.0 m overview (`publish_map: true`, `map_cloud_voxel: 3.0`, `publish_local_map: true`) is tested here.
- **What follows**: as the rule says, both `config_ros.json` get these defaults in their own PR, with the tests and the docs. This entry changes no default.
- **No run was invalid**, and none was repeated. The 30 measured runs are the first ones. The one earlier pilot was void (see Session).

## Verdict per line

| Line | Measured | Pass line | Result |
|---|---|---|---|
| 1. Points held by a viewer, max | option 1 353 622 / today 5 745 049 = 0.0616 | at most 0.25 | pass |
| 2. `VmHWM`, median of 3, harness | option 1 4 086 396 kB, today 4 726 772 kB | not above today | pass |
| 2. `VmHWM`, median of 3, R2 node | option 1 4 087 352 kB, today 4 729 728 kB | not above today | pass |
| 3. Yard `processing_time`, B minus A | median 23.607 - 23.453 = +0.154 ms (allowed +1.173); p95 27.605 - 27.323 = +0.282 ms (allowed +1.366) | within max(5 % of A, range of A) | pass |
| 4 build. Query start to `publish()`, p95 of 360 option 1 builds | 51.887 ms | at most 200 ms | pass |
| 4 `~/map`. Largest of the 9 option 1 messages | 2 787 325 bytes | at most 5 000 000 | pass |
| 4 `~/local_map`. Largest of the 372 option 1 messages | 1 811 785 bytes (yard B) | at most 5 000 000 | pass |

MB is 10^6 bytes. `VmHWM` is in kB as `/proc` reports it (1024 bytes).

## Predictions next to results

| Quantity | Arm | Predicted | Measured | |
|---|---|---|---|---|
| `~/map` points / bytes | option 1 | 232 268 / 2 787 325 (hit range 232 000-232 500) | 232 268 / 2 787 325 in all 9 | hit, exact |
| | today | 5.74-5.75 M / 68.9-69.0 MB | 5 745 049 / 68.94 MB | hit |
| | yard B | 450-800 points | 720 (8 752 bytes) | hit |
| `~/local_map` points / bytes, max | route, options 1 and 2 | 120.7-122.0 k / 1.45-1.47 MB | 121 354 / 1.456 MB | hit |
| | yard B | 140-150 k / 1.68-1.80 MB | 150 973 / 1.81 MB | miss, just above |
| Line 1 ratio | option 1 / today | 0.061-0.063, about 353 600 held | 0.0616, 353 622 | hit |
| Pilot `VmHWM` | node, harness | 4.6-4.9 GB each, map M | 4.84 GB each, map M | hit |
| `VmHWM` over `publish_map: false` | today | +640 to +720 MB | harness +690.3, node +686.9 MB | hit |
| | option 1 | +36 to +47 MB, harness and node | harness +34.6, node +29.1 MB | miss, lower |
| | option 2 | +12 to +20 MB, harness | +16.5 MB | hit |
| Build time p95 | option 1 | 10-30 ms | 51.887 ms (option 2 52.078 ms) | miss, slower |
| Publishes on the route / standing | options 1 and 2 | 122 / 0 per run | 120 / 0 per run | miss on the count |
| Yard time, B / A | median, p95 | 0.65-1.05, line 3 passes, sign not predicted | 1.007, 1.010 | hit |
| Line 4 `~/map`, largest of 9 | option 1 | 2 787 325 bytes, pass | 2 787 325, pass | hit |
| Line 4 `~/local_map`, largest | option 1 | below 1.8 MB, in a yard B run, pass | 1 811 785 bytes in yard B, pass | miss on the size, hit on the run and the pass |
| Verdict | | PASS | PASS | hit |

- **Build time**: the p95 is about 5.6 times the 9.3 ms of [#229](https://github.com/atinfinity/glim_localization/issues/229) on the Mac, though still a quarter of the line. This host's build time (median 47.9 ms) was not predicted from a measurement on it. Not investigated.
- **Yard**: B is not faster than A here. The 30 % gain of B in [#229](https://github.com/atinfinity/glim_localization/issues/229) is not reproduced on this host, and it stays unexplained.
- **Route publishes**: 120 builds per run, at 2.6 s intervals at the median, against 122 at 2.5 s in [#229](https://github.com/atinfinity/glim_localization/issues/229). Every one is matched by a received `~/local_map` message.

## Per arm

- **Harness `VmHWM` medians** [kB]: `false` 4 052 620, today 4 726 772, option 1 4 086 396, option 2 4 068 696.
- **Node `VmHWM` medians** [kB]: `false` 4 058 888, today 4 729 728, option 1 4 087 352.
- **Route**:
  - Options 1 and 2 built 120 local clouds per run, all while moving and none while standing.
  - Build median 47.861 / 48.242 ms (options 1 / 2). `publish()` p95 0.855 / 0.878 ms.
  - The three runs of each arm gave the same messages.
- **Yard**: `processing_time` medians of the run medians / p95s: A 23.453 / 27.323 ms, B 23.607 / 27.605 ms, C 22.952 / 26.591 ms.
  - Every run received 601 of 601 scans with a status, no backlog drop, and ended in `TRACKING`.
  - B published 4 local clouds per run and one `~/map` of 720 points.

## Session

- **Host**: amd64, i7-9800X (16 CPUs), Ubuntu, native Docker, CPU build. One container at a time. 2026-12-08, 14:13 to 16:11 JST.
- **Code**:
  - Built at `0439a4f` in a clean clone with its own compose project.
  - Runs at `f5437f8`. That adds [#330](https://github.com/atinfinity/glim_localization/pull/330) to `scripts/local_map_measure.sh`. Between the two, no C++, CMake or package file changed, and none of the other changed scripts is called by the measurement.
- **Images**: `sha256:3f3ed8527f04…` (dev, amd64) for every run; `sha256:b0ab9859ea27…` (sim) for the yard recording.
- **Map M**: 2660 tiles, 10 000 000 points.
- **Pilot**: node 4 729 292 kB, harness 4 727 000 kB, both below 5 GB, so map M. [Posted](https://github.com/atinfinity/glim_localization/issues/310#issuecomment-7506777362) before the first measured run.
- **Load**:
  - Every run has an ok `host_check.json` and exit 0.
  - The host 1-minute load before each run was 0.00 to 0.96, and below 1.0 after each run once the rule's wait of up to 300 s had passed (at most 0.96).
  - `host_check.json` records the load right after the run, before that wait: up to 1.67, after the yard runs B 1, B 3 and C 2.
  - The yard `meta` `load1` (0.52 to 1.82) is read inside the container after the node starts. The rule does not use it.
- **Void pilot**: on this native Linux host the container (root) owned the run directory, so the host driver could not write `host_check.json`. The fix is [#330](https://github.com/atinfinity/glim_localization/pull/330). Kept as `pilot.invalid-1` and not read.

## Limits

As the rule states:
- one synthetic map, one amd64 CPU host, the R2 node, and a reliable cloud input on the yard;
- not measured: RViz drawing, how a 3.0 m overview looks, a GPU host, the Jetson and R1;
- the overview grows with the map area. It reaches 5 000 000 bytes at 416 657 points, so the line is no guarantee for larger maps.

## Open

- The default change, in its own PR.
- A size cap on the overview, for larger maps: not proposed here.
