# Benchmark results: scan loss arms ([#159](https://github.com/atinfinity/glim_localization/issues/159))

- **Change**: the session of the [plan](2026-12-02-bench-scan-loss-arms.md), read by the rule, the readings, the predictions and the stop rules fixed there before any run. Nothing was changed after the numbers were seen. The results are in [Scan loss arms](../benchmark.md#scan-loss-arms), and the R line is in the [configuration doc](../ros2.md).
- **Session**: one attempt on 2026-12-02, 10:52 to 11:56 JST. Commit `485552e` (the merge of [#163](https://github.com/atinfinity/glim_localization/pull/163)) on the benchmark host of the earlier tables, a clean checkout. The images were the `i105-*` images of [#147](https://github.com/atinfinity/glim_localization/issues/147), used as they were, with no rebuild of any image and no GPU method.
  - The command was `SIM_BENCH_METHODS=glim,glim_m2,glim_r,glim_k` with maps `sdf,dump,dump_pcd`, 3 runs, 36 runs in all. The inputs (recording, GLIM dump, prepared maps) are byte-identical to those of the [#147](https://github.com/atinfinity/glim_localization/issues/147) session (sha256 of all 158 files), and they were unchanged after the session.
  - Before the session, one wiring smoke ran one run per arm on `dump` (run 99, not timed, removed by the session's own preparation). Every arm wrote its `arm_ref.json`. Its log printed the poses per arm (glim 571, glim_m2 577, glim_r 601, glim_k 580), so these counts were seen before the session; nothing was changed after them.
  - At the start the host had no container, no GPU compute process but the desktop daemon, and a 1 min load of 1.61, right after the smoke runs; the session waited for the load, and the load before each of the 36 runs was 0.44 to 0.99; no run was left unstarted for load. Another project ran containers on the host before the session, and the session waited until they were gone.
- **Validity**: `Session: valid` (exit 0).
  - Every arm on `sdf`, the control, is 3 `pass`.
  - No run is `error`, every arm run has its checked `arm_ref.json` (`M2`: `map_max_submaps` 2; `R`: reliable, depth 5; `K`: `keep_last`, depth 20; `S`: no file), and no run was left out.
  - The shifted control of `glim` on `sdf` is `inaccurate` at 0.5 m and `diverged` at 2 m.
  - The `not received`, poses and latency median and p95 of all 36 runs were recomputed from `clouds.csv`, `poses.csv` and `resources.json` with a script of their own. They match `benchmark_maps.json` exactly.
- **Not received on `dump`** (of 601), by run:

| Arm | Runs | Median | Outcomes |
| --- | --- | --- | --- |
| S | 47, 35, 54 | 47 | 3 `pass` (tracked 0.914 to 0.941) |
| M2 | 15, 22, 14 | 15 | 3 `pass` |
| R | 0, 0, 0 | 0 | 3 `pass` (tracked 1.000) |
| K | 47, 41, 7 | 41 | 3 `pass` |

  The other maps: S 10, 18, 14 on `sdf` and 27, 19, 10 on `dump_pcd`; M2 7, 24, 14 and 8, 5, 3; R 0 in every run; K 19, 14, 7 and 1, 10, 13. Every received scan got a pose in all 36 runs ("received, no pose" 0).
- **Stop rule**: the S median on `dump` is 47, not below 10, and S is read (3 runs, none `error`), so the arms are read.
- **Reading** (M2 against S on `dump`): **undecided**. M2 loses 15, which is 0.32 of the 47 that S loses: more than a quarter (11.75) and less than half (23.5). The loss neither follows the processing time by the rule nor is it transport alone. Besides the rule:
  - on `sdf`, M2 and S both lose a median of 14, at 37 and 40 ms median latency;
  - on `dump_pcd`, M2 loses 5 against 19.
- **Recommendation rule**: **R passes**. Its 3 runs on `dump` are all `pass` with 0 clouds not received. No other arm passes: S, M2 and K each have runs with more than 6 lost. The cost of R against S on `dump` (medians of 3):
  - ATE 13.8 against 13.9 mm;
  - CPU per scan 167.4 against 156.4 ms;
  - latency median 63.7 against 62.0 ms;
  - latency p95 74.7 against 77.6 ms.

  R needs a reliable publisher: with a best effort publisher it receives nothing. The default is not changed in this issue.
- **Predictions against the results**:

| Arm | Predicted | Result | |
| --- | --- | --- | --- |
| S | 50 to 80 not received | 47 | wrong (just below) |
| S | 0 or 1 `pass` | 3 `pass` | wrong |
| M2 | at most 10 not received | 15 | wrong |
| M2 | 3 `pass` | 3 `pass` | right |
| M2 | median latency near 40 ms | 43.0 ms | right (no tolerance was fixed) |
| M2 | ATE within 5 mm of S | 18.7 against 13.9 mm (+4.8) | right, by 0.2 mm, and worse, not better |
| R | 0 not received | 0, 0, 0 | right |
| R | 3 `pass` | 3 `pass` | right |
| R | p95 latency above 300 ms | 73.2 to 77.8 ms | wrong |
| K | like S | 41 (7 to 47) not received, 3 `pass` | right in the median and the outcomes; one run lost 7 |

- **Other numbers** (medians on `dump`): S 62.0 ms median latency, 156 % of one core, 1197 MiB peak RSS; M2 43.0 ms, 129 %, 692 MiB with 2 tiles per frame against 5; R 63.7 ms, 167 %, 1268 MiB; K 62.0 ms, 156 %, 1257 MiB. CPU per scan exceeds the 100 ms period in every glim_localization cell (119 to 167 ms) because the node uses more than one core.
- **Uncertain**:
  - **S on `dump` did better than in [#147](https://github.com/atinfinity/glim_localization/issues/147)** (median 47 against 62 lost, 3 `pass` against 1). It used the same inputs, images and host, but another commit, other runs and another hour, and its tracked share of 0.914 to 0.941 is near the limit of 0.90. Its `pass` is not a fix: from this cell, 3 runs do not tell `pass` from `incomplete: transport loss`.
  - **Why R has no latency cost here** while [#129](https://github.com/atinfinity/glim_localization/issues/129) measured a p95 of 364 to 374 ms for the same setting is not explained. The two benchmarks differ in recording, map and session, and this is one session of 3 runs.
  - **The spread between runs is large** (K 7 to 47, M2 on `sdf` 7 to 24), so 3 runs per arm read the medians only coarsely. No arm was added and no run repeated after the numbers.
  - The mechanism of the loss is not separated: there is no callback time of the node (CPU per scan stands for it), and the loss appears on every map, also on `sdf` and `dump_pcd` at a median latency of 38 to 40 ms for S (`dump_pcd` costs the least: 38.0 ms and 121.3 ms of CPU per scan for S, against 39.6 and 125.0 ms on `sdf`).
- **Open**: whether to change the default `points_qos` to reliable is left to an issue of its own. It changes what a best effort publisher gets (nothing).
