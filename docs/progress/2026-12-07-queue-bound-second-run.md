# The input queue bound on real data: second run, with the receipt-based age ([#260](https://github.com/atinfinity/glim_localization/issues/260))

- **Change**: docs only. The rule for the second session ([comment](https://github.com/atinfinity/glim_localization/issues/260#issuecomment-7471812829), posted before any run) was run once: 12 runs and one rerun of a void run. It judges what the [first run](2026-12-06-queue-bound-real-run.md) left undetermined: the age line, now that `pose_age` is measured from the receipt of the cloud ([#285](https://github.com/atinfinity/glim_localization/issues/285), [#291](https://github.com/atinfinity/glim_localization/pull/291)), and the poses lost under a backlog ([#286](https://github.com/atinfinity/glim_localization/issues/286), [#293](https://github.com/atinfinity/glim_localization/pull/293)). No code, YAML or default changes.
- **Conclusion: pass.** The verdict script exits 0 with `"overall": "pass"`. "5 is a sound starting value" = pass, and "the 30 s gyro horizon keeps the poses under a 4x backlog on this bag" = pass. No fallback to 8x was run.

> [!NOTE]
> This is one sequence, one sensor and an emulated load (see [What this cannot show](#what-this-cannot-show)). It supports 5 as a starting point, not as a tuned value.

## Setup

- **Code**: `87efbdd`, the merge commit of [#294](https://github.com/atinfinity/glim_localization/pull/294) (the verdict tool), which includes the receipt-based `pose_age` ([#291](https://github.com/atinfinity/glim_localization/pull/291)) and `frames_without_gyro` ([#293](https://github.com/atinfinity/glim_localization/pull/293)).
- **Data, node, player**: the same bag (GLIM's public `os1_128_01_downsampled`, held-out tail from start offset 85.021393 s, 302 scans), map, config and player QoS override as in the [first session](2026-12-06-queue-bound-real-run.md#setup). `max_queued_frames` is set per cell; everything else is the same in all cells.
- **Reference**: run 1 of U1 of this session. No run of the first session is used.
- **Host**: Docker on an arm64 Mac, shared with another session. The 1-min load average was 3.06 at the start of the 12 runs and 1.77 at the start of the rerun; each run's value is in the tables.

## The runs

Cells: U1 (bound 0, 1x), B1 (5, 1x), UL (0, 4x), BL (5, 4x), in the order U1, B1, UL, BL, three times (12 runs), as declared in the rule. Every run: node active before playback, 302 scans played, player exit 0, override applied, harness not failed, final state TRACKING.

> [!WARNING]
> BL run 3 attempt 1 was **void**: `scans_not_received`. The node received 295 of the 302 scans played, which is over the 2 % line (6.04 scans) of the first rule. By the void rule it got one rerun (attempt 2, valid: 299 received). Both are reported below; the verdict uses attempt 2. Before the rerun, the verdict was undetermined (`cell_BL_without_3_valid_runs`).

No other run was void, and no fallback (UL8, BL8) was run.

## Verdict output

`scripts/r2_queue_verdict.py` at `87efbdd` on the 12 valid runs, exit code 0 (`verdict_exit.txt`: `exit=0`). The key parts, verbatim:

```json
"overall": "pass",
"undetermined_reasons": [],
"guards": {
  "g_noise": {"errors": {"2": {"trans_m": 0.002813858239044189, "rot_deg": 0.013313368137315389, "n": 271},
                         "3": {"trans_m": 0.0027047620207898537, "rot_deg": 0.013711209452387463, "n": 271}},
              "pass": true},
  "g_load": {"ages": {"1": 7.060364668, "2": 8.020015336, "3": 8.216209172000001},
             "lost": false, "age_ok": true, "pass": true}
},
"lines": {
  "P1": {"pass": true, "runs": {"1": {"pass": true, "error": {"trans_m": 0.0030311527084125383, "rot_deg": 0.012927892770311446, "n": 271}},
                                "2": {"pass": true, "error": {"trans_m": 0.002777955554360792, "rot_deg": 0.01606151334405438, "n": 271}},
                                "3": {"pass": true, "error": {"trans_m": 0.0027251229769007165, "rot_deg": 0.01396659361370908, "n": 271}}}},
  "P3": {"pass": true, "runs": {"1": {"pass": true, "error": {"trans_m": 0.028942685899279057, "rot_deg": 0.0626535880647585, "n": 200}},
                                "2": {"pass": true, "error": {"trans_m": 0.04119636591672078, "rot_deg": 0.06494491309079543, "n": 199}},
                                "3": {"pass": true, "error": {"trans_m": 0.028735923464218795, "rot_deg": 0.07116463168354492, "n": 192}}}},
  "P2": {"pass": true, "age_limit_s": 2.0,
         "runs": {"1": {"pass": true, "age_max_from_3s": 0.8208173320000001},
                  "2": {"pass": true, "age_max_from_3s": 0.7608575000000001},
                  "3": {"pass": true, "age_max_from_3s": 0.783915}}}
},
"p4": {"pass": true},
"statements": {
  "starting_value_5_is_sound": "pass",
  "gyro_horizon_keeps_the_poses": "pass"
}
```

In P1 and P3, the per-run `checks` are all `true`; in P2, `drops_above_zero`, `age_bounded`, `ages_enough` and `status_count_matches` are all `true` in every run. Cells U1, B1, UL and BL are `complete` with 3 valid runs; the BL cell lists both attempts of run 3, with attempt 1 voided by `scans_not_received`. The guard `clock_mismatch` did not fire (`undetermined_reasons` is empty).

## Per cell

All numbers are from `reported` in `verdict.json`, except the void run, which the verdict does not report (its numbers are from its `run.json`). "Judged age max" is the maximum finite `pose_age` over the judged statuses (those the recorder saw while the clock was at least 1 s before the end). "Judged ages" is their count, and "window ages" the count from 3 s after the run's first pose, which P2 reads. Ages are in node clock seconds; the share is of the received scans.

### U1 (bound 0, 1x)

| Run | Received | With pose | Drops | Dropped share | Judged age max [s] | Judged ages | Window ages | Without gyro | Load (1 min) |
|---|---|---|---|---|---|---|---|---|---|
| 1 | 302 | 301 | 0 | 0 | 0.101 | 290 | 260 | 0 | 1.63 |
| 2 | 302 | 301 | 0 | 0 | 0.094 | 290 | 260 | 0 | 1.37 |
| 3 | 302 | 301 | 0 | 0 | 0.096 | 290 | 260 | 0 | 0.85 |

### B1 (bound 5, 1x)

| Run | Received | With pose | Drops | Dropped share | Judged age max [s] | Judged ages | Window ages | Without gyro | Load (1 min) |
|---|---|---|---|---|---|---|---|---|---|
| 1 | 302 | 301 | 0 | 0 | 0.095 | 290 | 260 | 0 | 1.04 |
| 2 | 302 | 301 | 0 | 0 | 0.099 | 290 | 260 | 0 | 1.36 |
| 3 | 302 | 301 | 0 | 0 | 0.090 | 290 | 260 | 0 | 1.06 |

### UL (bound 0, 4x)

| Run | Received | With pose | Drops | Dropped share | Judged age max [s] | Judged ages | Window ages | Without gyro | Load (1 min) |
|---|---|---|---|---|---|---|---|---|---|
| 1 | 298 | 297 | 0 | 0 | 7.060 | 216 | 188 | 0 | 1.37 |
| 2 | 299 | 298 | 0 | 0 | 8.020 | 208 | 179 | 0 | 1.58 |
| 3 | 299 | 298 | 0 | 0 | 8.216 | 205 | 177 | 0 | 1.06 |

### BL (bound 5, 4x)

| Run | Received | With pose | Drops | Dropped share | Judged age max [s] | Judged ages | Window ages | Without gyro | Load (1 min) |
|---|---|---|---|---|---|---|---|---|---|
| 1 | 299 | 223 | 75 | 0.251 | 0.821 | 211 | 188 | 0 | 1.27 |
| 2 | 298 | 222 | 75 | 0.252 | 0.776 | 210 | 187 | 0 | 1.66 |
| 3, attempt 1 (**void**, `scans_not_received`) | 295 | 219 | 75 | not reported | not reported (raw max of all statuses 0.803) | not reported | not reported | 0 | 0.99 |
| 3, attempt 2 (valid, used) | 299 | 215 | 83 | 0.278 | 0.800 | 204 | 181 | 0 | 0.85 |

Notes on the tables:

- "With pose" excludes the first scan of every run, dropped while waiting for the first pose, as in the first session.
- The `age_max_from_3s` that P2 judges (BL: 0.821, 0.761, 0.784 s) is the maximum over the window; it can be lower than the judged maximum over the whole run (BL run 2: 0.776 against 0.761).
- UL has 0 frames without a gyro in every run, and a pose for all received scans but one.

## The five predictions

| # | Prediction (before the run) | Result |
|---|---|---|
| 1 | P1, P2, P3 and P4 all pass, and no guard fails | **True.** All four lines pass, G-noise (at most 0.0028 m and 0.0137 deg) and G-load pass, `undetermined_reasons` is empty |
| 2 | B1 has 0 drops and a `pose_age` maximum below 0.2 s | **True.** 0 drops in the 3 runs; judged age maximum 0.095, 0.099 and 0.090 s |
| 3 | BL has a judged maximum of 0.5 to 1.3 s, at least 100 judged finite ages, and drops 15 to 50 % of the scans | **True.** Maxima 0.821, 0.776 and 0.800 s; 211, 210 and 204 judged ages; dropped shares 25.1, 25.2 and 27.8 % |
| 4 | UL has a judged maximum of 5 to 25 s, 0 frames without a gyro, and a pose for at least the received scans minus 2 | **True.** Maxima 7.06, 8.02 and 8.22 s; 0 frames without a gyro in all three; poses 297 of 298, 298 of 299 and 298 of 299 received (the minimum asked was 296, 297 and 297) |
| 5 | If a line fails, it is P2 | **Not applicable.** No line failed |

## Comparison with the first session

| | First session (UL) | This session (UL) |
|---|---|---|
| Frames without gyro | 201, 205, 200 (of 299, 299, 296 received) | 0, 0, 0 |
| Scans with a pose | 97, 93, 95 | 297, 298, 298 |

The first session's UL lost about two thirds of its poses and this one lost none. The code differs in several ways between the sessions (the first session ran at `b5c9b2c`, this one at `87efbdd`), among them the 30 s gyro buffer horizon of [#286](https://github.com/atinfinity/glim_localization/issues/286). The data show that the frames without a gyro went from about 200 to 0 under the same bag, rate and bound. They show nothing about which of the changes did it; attributing it to the 30 s horizon is consistent with the first entry's reading of the 1 s window (the poses came in blocks of about 1 s of scans), and with the UL ages here (7 to 8.2 s, far below 30 s), and no more than that.

The latency can now be read. The age of the first session was on the stamps' time base and could not be judged. Here the BL judged maximum is 0.78 to 0.82 s at 4x against the P2 limit of 2.0 s, and UL without a bound reaches 7.1 to 8.2 s, so the bound shortens the worst latency by about a factor of ten in this setup. B1 and U1 at 1x stay below 0.1 s.

## What this cannot show

- It is one sequence and one sensor, about 30 s long, on a Mac in Docker on a shared host.
- The load is emulated by the playback rate. It is not a slow host. The rate also speeds up the IMU and the transport.
- The age no longer includes the transport and driver latency before the receipt.
- The ages of the frames that the node works off after the player ends are not judged in any cell. In BL these are at most the queue at that moment. In UL they are the largest ages of the run, so the UL maxima are lower bounds.
- The reference is consistent with GLIM, but it is not ground truth.
- A sustained overload past 30 s of backlog is not covered: the longest UL backlog here is about 8 s.

## Deviations

- **Void rerun.** BL run 3 attempt 1 was void (`scans_not_received`, 295 of 302 received) and was rerun once as the rule says; see [The runs](#the-runs). The rerun ran with `rerun_bl3.sh`, the same command as the 12 runs with attempt 2.
- None otherwise. The 12 runs were run exactly as in `commands.sh`, in the declared order, with the declared cells, bag, offset, map, config, player QoS and code. `commands.log` shows no failed command and no run repeated other than BL run 3.

## Open

- Closing [#260](https://github.com/atinfinity/glim_localization/issues/260) is the owner's call.
- `config/localization_live.param.yaml` keeps 5 and the code default of `max_queued_frames` stays 0; this result changes neither.
