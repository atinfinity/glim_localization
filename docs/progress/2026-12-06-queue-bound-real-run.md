# The input queue bound on real data: result of item 3 ([#260](https://github.com/atinfinity/glim_localization/issues/260))

- **Change**: docs only. The rule for item 3 ([comment](https://github.com/atinfinity/glim_localization/issues/260#issuecomment-7441567592), posted before any run) was run once: 12 runs, none void. The result is posted on the issue ([comment](https://github.com/atinfinity/glim_localization/issues/260#issuecomment-7441701131)). [ROS 2](../ros2.md#bounded-latency) now says what the run showed and when `pose_age` has a meaning. No code, YAML or default changes.
- **Conclusion: undetermined.** The script says "fail", but its only failing check reads an age that was not measurable on this bag. "5 is a sound starting value" is **not established**. No line moves, and no pass is claimed.

## Setup

- **Data**: GLIM's public `os1_128_01_downsampled` ROS 2 bag ([Zenodo record 7233945](https://zenodo.org/record/7233945)), tarball SHA-256 `c9ef22dfbeded4e3731a98804c0c9d4360f5039b418d7e2f5a19e85b55da7f94`. The held-out tail from start offset 85.021393 s: 302 scans, stamps 593.552 s to 623.648 s. The map is the prefix map of the `smoke_os1_128.sh` cache. Data, offset, map and config are those of A2 in [2026-12-04-os1-128-real-signals.md](2026-12-04-os1-128-real-signals.md).
- **Node**: the R2 node with the shipped launch and `use_sim_time`, the shipped config with the OS1 topics and `T_lidar_imu`, `init_T_world_imu` at GLIM's full-run pose of the first tail scan, the shipped subscriber QoS. `max_queued_frames` is set per cell; everything else is the same in all cells.
- **Player**: `ros2 bag play --clock 200 --rate R` from the offset, only the two sensor topics, with the QoS override `sim/config/os1_128_queue_player_qos.yaml` (SHA-256 `fecbb048aaf64a01d20a379b789a859ba825236b42cb9aecd42375dfd72b4c16`).
- **Tools**, all on main before the run (the harness ran from a clean tree at `b5c9b2c`):

  | Tool | Pull request | Merge commit |
  |---|---|---|
  | `scripts/r2_queue_verdict.py` | [#282](https://github.com/atinfinity/glim_localization/pull/282) | `3feb475` |
  | `scripts/r2_queue_run.sh`, `sim/scripts/queue_recorder.py` | [#283](https://github.com/atinfinity/glim_localization/pull/283) | `2f80538` |
  | player QoS override (`--player-qos`) | [#284](https://github.com/atinfinity/glim_localization/pull/284) | `b5c9b2c` |

- **Host**: Docker on an arm64 Mac, limited to 8 GB, one node at a time, shared with another session (the 1-min load is in the table).

## The 12 runs

Cells: U1 (bound 0, 1x), B1 (5, 1x), UL (0, 4x), BL (5, 4x), in the order U1, B1, UL, BL, three times. Every run: node active before playback, 302 scans played, player exit 0, override applied to both topics, harness not failed, final state TRACKING, never LOST, status count equal to the stopping summary. No void run, no rerun, and no fallback (UL8, BL8) was run.

| Cell | Run | Received | With a pose | Backlog drops | Without gyro | Load (1 min) | Error to the reference [m / deg] | Max `pose_age` raw [s] | Max relative to c [s] |
|---|---|---|---|---|---|---|---|---|---|
| U1 | 1 | 301 | 300 | 0 | 0 | 0.08 | reference | 1657782879.826 | 0.088 |
| U1 | 2 | 302 | 301 | 0 | 0 | 0.85 | 0.0029 / 0.014 | 1657782879.822 | 0.083 |
| U1 | 3 | 302 | 301 | 0 | 0 | 1.14 | 0.0028 / 0.013 | 1657782879.825 | 0.087 |
| B1 | 1 | 302 | 301 | 0 | 0 | 0.04 | 0.0026 / 0.014 | 1657782879.825 | 0.086 |
| B1 | 2 | 302 | 301 | 0 | 0 | 0.40 | 0.0026 / 0.014 | 1657782879.821 | 0.083 |
| B1 | 3 | 302 | 301 | 0 | 0 | 1.26 | 0.0030 / 0.014 | 1657782879.822 | 0.084 |
| UL | 1 | 299 | 97 | 0 | 201 | 0.62 | not computed | 1657782886.495 | 6.756 |
| UL | 2 | 299 | 93 | 0 | 205 | 0.52 | not computed | 1657782887.526 | 7.788 |
| UL | 3 | 296 | 95 | 0 | 200 | 1.34 | not computed | 1657782887.284 | 7.545 |
| BL | 1 | 299 | 223 | 75 | 0 | 0.52 | 0.041 / 0.062 | 1657782880.539 | 0.800 |
| BL | 2 | 299 | 219 | 79 | 0 | 0.83 | 0.019 / 0.040 | 1657782880.536 | 0.798 |
| BL | 3 | 296 | 220 | 75 | 0 | 1.41 | 0.020 / 0.067 | 1657782880.565 | 0.827 |

"Received" is the count in the node's stopping summary. "With a pose" excludes the first scan of every run, dropped while waiting for the first pose (an IMU gap of 0.100 s before it, as in A2). The errors are over 270 common stamps (U1, B1) and 195 to 200 (BL). c is defined under [Observations](#observations-post-hoc-not-a-verdict). The maxima are over the whole run.

## Verdict output

`scripts/r2_queue_verdict.py` on the 12 runs, exit code 1. An excerpt of its JSON, with the values verbatim and each run's checks put on one line (the full output also has the guards, P1, P3, the cells and the reported values):

```json
"overall": "fail",
"undetermined_reasons": [],
...
"P2": {
  "runs": {
    "1": {"checks": {"drops_above_zero": true, "age_bounded": false, "status_count_matches": true}, "pass": false, "age_max_from_3s": 1657782880.538891},
    "2": {"checks": {"drops_above_zero": true, "age_bounded": false, "status_count_matches": true}, "pass": false, "age_max_from_3s": 1657782880.5364037},
    "3": {"checks": {"drops_above_zero": true, "age_bounded": false, "status_count_matches": true}, "pass": false, "age_max_from_3s": 1657782880.4893632}
  },
  "pass": false,
  "age_limit_s": 2.0
}
```

The G-load guard is reported as `"pass": true`, with UL ages (median of the last 10 statuses) of 1657782880.137, 1657782880.179 and 1657782880.141 s.

> [!WARNING]
> **Conclusion: undetermined.** Every `pose_age` in all 12 runs carries a constant offset of about 1.66e9 s:
> - `ros2 bag play --clock` publishes the bag's receive time (epoch time, July 2022);
> - the OS1 header stamps are sensor time since boot (593 s to 624 s).
>
> The rule assumed one time base for both, without stating or guarding it. [2026-12-05-pose-age.md](2026-12-05-pose-age.md) already calls a very large age the sign of a clock mismatch, so these values are not ages. The P2 age fail and the G-load "pass" both come from the offset, not from the queue. The rule gives undetermined priority over fail. The node issue is [#285](https://github.com/atinfinity/glim_localization/issues/285).

## Results in three classes

### Judged as posted

| Line | Result |
|---|---|
| G-noise | pass: U1 runs 2 and 3 within 0.003 m and 0.014 deg of run 1 (line 0.05 m, 0.5 deg) |
| P1 (B1) | pass in all 3 runs: 0 drops, never LOST, ends TRACKING, 301 poses of 302 received, within 0.003 m and 0.014 deg |
| P3 (BL) | pass in all 3 runs: never LOST, ends TRACKING, within 0.041, 0.019 and 0.020 m, at most 0.067 deg (line 0.10 m, 1.0 deg) |
| P2 (BL), drops and status count | pass in all 3 runs: 75, 79 and 75 drops (25 to 26 % of the received scans), and the frame status count equals the stopping summary |

### Not judged

| Line or prediction | Why |
|---|---|
| P2, `age_bounded` | the age is offset by the time base |
| G-load, age part | the same; a guard that was not really evaluated is not established |
| Prediction 1 (all three lines pass) | not established, since P2 is not judged |
| Prediction 2, age part (B1 maximum below 0.2 s) | not judged; the observation below is consistent with it |
| Prediction 3, age part (UL ends at 5 to 25 s, BL maximum 0.8 to 1.3 s) | not judged; post hoc, the BL half is consistent with it (0.80 to 0.83 s relative to c), and the UL half is not (UL ends near 0 s relative to c, and its last-10 medians are 0.40 to 0.44 s) |

The drop part of prediction 3 (15 to 50 % of the scans in BL) holds at 25 %. The drop part of prediction 2 (0 drops in B1) holds. Prediction 4 (P3 is the least certain line) did not come into play: P3 passed.

### Observations: post hoc, not a verdict

All ages below are relative to one constant for all 12 runs: c = 1657782879.739 s, the smallest `pose_age` of U1 run 1 (the reference). They are the age relative to the fastest frame of the reference; the true age is larger by that frame's latency (about 0.04 s in A2). Values just below 0 (down to -0.009 s) are jitter around c.

| Cell | Max age relative to c [s] |
|---|---|
| U1 | 0.088, 0.083, 0.087 |
| B1 | 0.086, 0.083, 0.084 |
| BL | 0.800, 0.798, 0.827 (from 3 s after the first pose, as P2 reads it: 0.800, 0.798, 0.751) |
| UL (paired frames only, see below) | 6.756, 7.788, 7.545 |

Relative to c, the G-load medians of UL are 0.399, 0.440 and 0.402 s, under the 2.0 s line. Read that way, the age part of G-load would not have held and the 8x fallback would have been due. This reading is post hoc too: the UL ages come only from the frames that got a pose, which are the newest of each backlog batch.

### Not predicted: UL loses two thirds of its poses

In UL, 296 to 299 scans were received and none was dropped by the bound, yet only 93 to 97 have a pose. The stopping summary counts 201, 205 and 200 frames `without gyro`, and the node logs "a frame has no IMU sample within 0.02 s of its stamp: it is not published". Their statuses say TRACKING, with no pose and a NaN age. BL, U1 and B1 have none.

The poses of UL come in a first block of 19 to 22 frames, before the backlog builds up, and then in blocks of 7 to 10 frames (about 1 s of scans) separated by gaps that grow with the backlog. That matches the 1 s window of the node's gyro buffer, which is trimmed from the newest IMU sample while the odometry thread works through a batch of older frames. The issue, with the code reading and what is confirmed, is [#286](https://github.com/atinfinity/glim_localization/issues/286). So with an unbounded queue under overload, most poses are not published late but not published at all.

## Deviations

- **Player QoS override.** A2 played with the player's default QoS. This run used the override above (reliable, keep_last, depth 100 on the points and 1000 on the IMU), declared in the rule, to reduce drops on the player side at 4x. The harness checked that it covers exactly the played topics, and every `play.log` shows the override for both. The node subscribes best effort, so scans could still be lost before it: 1 in U1 run 1, 3 in UL and BL runs 1 and 2, 6 in UL and BL run 3. All are within the 2 % void line (6.04 scans).
- **Start offset 85.021393 s.** A2 states it as 85.021 s; this is the same offset at full precision, with the first scan at the tail stamp 593.552 s.
- None from the rule: the cells, order, lines and constants are those posted.

## Item 4

The code default of `max_queued_frames` stays 0, as fixed before the run, and `config/localization_live.param.yaml` keeps 5. This outcome changes neither.

## What this cannot show

- It is one sequence and one sensor, about 30 s long, on a shared host in Docker on a Mac.
- The load is emulated by the playback rate. It is not a slow host, and 4x also speeds up the IMU and the transport.
- The reference is consistent with GLIM, not ground truth.
- Latency: no age was measured on a common time base, so this run says nothing about the "Bounded latency" text beyond the drop count.
- A rerun on this bag is not a test any more: the offset-corrected numbers are known. Restamping the headers would change the data (receive-time jitter enters the deskew and the IMU pairing).

## Open

- [#285](https://github.com/atinfinity/glim_localization/issues/285): `pose_age` and `pose_age_warn` when the stamps are not on the node clock, a fixture bag with offset stamps, and a `clock_mismatch` guard in `r2_queue_verdict.py`.
- [#286](https://github.com/atinfinity/glim_localization/issues/286): poses lost under a backlog (gyro buffer window).
- The age line returns in the rule of the next real-data session, after [#285](https://github.com/atinfinity/glim_localization/issues/285), with a guard on the time base (for example, the 1x unbounded cell must show a median age between 0 and 0.5 s, else undetermined). Whether [#260](https://github.com/atinfinity/glim_localization/issues/260) closes before that is the owner's call.
