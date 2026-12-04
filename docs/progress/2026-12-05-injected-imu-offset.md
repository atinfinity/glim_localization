# Injected IMU offset on real data: results and decision ([#99](https://github.com/atinfinity/glim_localization/issues/99))

- **Change**: documentation only. This entry and one sentence in DESIGN 5.3. No config value, no default, no source, no patch. Follow-up of the synthetic study in [2026-11-30-accel-bias-observability.md](2026-11-30-accel-bias-observability.md); tools from [#215](https://github.com/atinfinity/glim_localization/pull/215) (`replay_imu_offset.py`, `bias.csv`) and [#217](https://github.com/atinfinity/glim_localization/pull/217) (`scripts/bias_offset_eval.sh`, see [replay.md](../replay.md#bias-offset-runs)).
- **Rule**: the [frozen rule](https://github.com/atinfinity/glim_localization/issues/99#issuecomment-7423690544) was posted on [#99](https://github.com/atinfinity/glim_localization/issues/99) before any run on real data. Every run was made once; nothing was rerun or changed after a result was seen. Every judgement below uses the unrounded values of `summary.json`; the tables show them rounded as in `summary.tsv`.

> [!NOTE]
> **Outcome: D1.** No channel shows harm at x1, so no default changes, the advice of DESIGN 5.3 (set `imu_bias` from a calibration) stays, and question 1 of [#99](https://github.com/atinfinity/glim_localization/issues/99) is recorded as not worth a patch. All predictions written before the runs held.

## Setup

- **Code**: commit `147f800` (main after [#215](https://github.com/atinfinity/glim_localization/pull/215) and [#217](https://github.com/atinfinity/glim_localization/pull/217)), binaries built from it in Docker (aarch64, Ubuntu 24.04 + ROS 2 Jazzy image). `inputs.txt` of both suites names `147f800a278f8980809ff58b882785cc297925d2` without `(modified)`.
- **Suite R**: Odyssey Marketplace3 (query, 1911 frames, 47825 IMU samples, about 191 s) on a map built from Marketplace2, as in [2026-11-30-odyssey-evaluation.md](2026-11-30-odyssey-evaluation.md): shipped configs, identity extrinsic, ground-truth start, ATE after the first 3 s. Base: `odyssey_eval.sh` `replay_1`.
- **Suite O**: OS1-128 held-out tail of `smoke_os1_128.sh` (302 frames), no offset, ATE from the start. Base: `replay_heldout`.
- **Offsets**: `acc_x` +0.2 m/s^2 and `gyro_z` +0.02 rad/s added to every IMU sample. "Noise xN" multiplies `imu_bias_noise_acc` (1e-5) and `imu_bias_noise_gyro` (1e-6) together. R11/R12 set `imu_bias` in the sensors config to the offset.
- **Gaps** (R13 to R18): 5, 10 and 5 frames dropped at 60, 100 and 140 s from the first frame. All three times passed the 2 m/s ground-truth speed check and were kept (`gaps: --drop-frames 60:5 --drop-frames 100:10 --drop-frames 140:5`); 1891 of 1911 frames remain.
- **Differences from earlier runs** (setup, not runs of the rule):
  - The Marketplace2 map was rebuilt at `147f800`. Its trajectory, rigidly fitted to the ground truth, is off by 0.337 m rmse (0.328 m in the earlier entry), and the base `replay_1` gives 0.3383 m ATE (0.331 m earlier). Both are inside the rule's R1 line (0.30 to 0.36 m), so the suite was started.
  - Both Odyssey datasets were converted fresh from the archives (Marketplace2 2250 frames, Marketplace3 1911 frames). The archive sizes and SHA-256 were checked against the earlier entry before the rule was posted and match.
  - The OS1-128 map cache was rebuilt (no cached map). The base held-out replay gives 302 of 302 frames and 0.0268 m ATE.

## Results

All 21 runs finished: replay exit 0, `summary.json` written, `evaluate.py` exit 0. Every R run without gaps has 1911 `estimated` frames (4 INITIALIZING, 1907 TRACKING), every gapped run 1891 (4, 1887), every O run 302 (4, 298). No DEGRADED or LOST frame and no other result in any run.

Suite R (share = bias share at the end on the offset channel; gap errors are the maximum translation error in the 1 s after each of the three gaps, G is the largest):

| Run | Offset | Noise | Other | ATE m | ATE deg | RPE m | Share | Gap errors m |
| --- | --- | --- | --- | ---: | ---: | ---: | ---: | --- |
| R1 | none | x1 | | 0.3382 | 0.6012 | 0.0262 | | |
| R2 | none | x100 | | 0.3382 | 0.6010 | 0.0262 | | |
| R3 | none | x1000 | | 0.3382 | 0.6011 | 0.0262 | | |
| R4 | acc | x1 | | 0.3381 | 0.6011 | 0.0264 | 0.071 | |
| R5 | acc | x100 | | 0.3382 | 0.6010 | 0.0263 | 0.957 | |
| R6 | acc | x1000 | | 0.3382 | 0.6010 | 0.0263 | 1.003 | |
| R7 | gyro | x1 | | 0.3384 | 0.6090 | 0.0256 | 0.323 | |
| R8 | gyro | x100 | | 0.3384 | 0.6085 | 0.0257 | 0.511 | |
| R9 | gyro | x1000 | | 0.3385 | 0.6031 | 0.0264 | 1.000 | |
| R10 | none | x1 | repeat of R1 | 0.3383 | 0.6011 | 0.0260 | | |
| R11 | acc | x1 | `imu_bias` set | 0.3382 | 0.6010 | 0.0264 | 1.000 | |
| R12 | gyro | x1 | `imu_bias` set | 0.3383 | 0.6011 | 0.0261 | 1.000 | |
| R13 | none | x1 | gaps | 0.3383 | 0.6027 | 0.0264 | | 0.2127 0.3042 0.3847 |
| R14 | none | x100 | gaps | 0.3383 | 0.6026 | 0.0264 | | 0.2138 0.3040 0.3847 |
| R15 | none | x1000 | gaps | 0.3382 | 0.6025 | 0.0262 | | 0.2134 0.3022 0.3846 |
| R16 | acc | x1 | gaps | 0.3382 | 0.6028 | 0.0262 | 0.070 | 0.2120 0.3037 0.3845 |
| R17 | acc | x100 | gaps | 0.3383 | 0.6025 | 0.0264 | 0.955 | 0.2136 0.3037 0.3846 |
| R18 | acc | x1000 | gaps | 0.3383 | 0.6025 | 0.0265 | 0.995 | 0.2139 0.3034 0.3849 |

Suite O:

| Run | Noise | ATE m | ATE deg | RPE m | Estimated |
| --- | --- | ---: | ---: | ---: | ---: |
| O1 | x1 | 0.0266 | 0.2683 | 0.0398 | 302 of 302 |
| O2 | x100 | 0.0268 | 0.2677 | 0.0408 | 302 of 302 |
| O3 | x1000 | 0.0259 | 0.2678 | 0.0410 | 302 of 302 |

## Void checks

None holds, so both suites are valid:

- R10 repeats R1: ATE 0.33827 m against 0.33825 m (difference 2e-5 m, line 0.001 m); result and state counts equal.
- R1: 0.33825 m, inside 0.30 to 0.36 m; 1911 of 1911 frames estimated.
- Derived `imu.csv`: the channel means differ by the offset within 1e-6, and by 0 on the other channels (acc: 0.2 on `acc_x`; gyro: 0.02 on `gyro_z`; gap + acc against the gap dataset: 0.2 on `acc_x`).
- R11 0.33825 m and R12 0.33827 m against R1 0.33825 m (line 0.005 m).
- `inputs.txt` names `147f800` without `(modified)`; no run was killed or ended with another exit code, and `evaluate.py` exited 0 on every run.
- Suite O: O1 estimates 302 of 302 and finished.

## Decision

Harm at x1 (harm = not finished, ATE above the baseline + 0.02 m, worse counts, or for the gap channel G undefined or above G(baseline) + 0.10 m):

| Channel | Run vs baseline | ATE m | Counts | G m | Harm |
| --- | --- | --- | --- | --- | --- |
| acc | R4 vs R1 | 0.33812 vs 0.33825 | equal | | no |
| gyro | R7 vs R1 | 0.33841 vs 0.33825 | equal | | no |
| gap | R16 vs R13 | 0.33824 vs 0.33833 | equal | 0.38448 vs 0.38467 (line 0.48467) | no |

No channel shows harm, so the outcome is **D1**: no default change; DESIGN 5.3 keeps its advice; question 1 is recorded as not worth a patch; [#99](https://github.com/atinfinity/glim_localization/issues/99) is closed by this change. "Removed at xN" has nothing to remove and is not used.

"No loss" holds at both x100 and x1000. It is reported for completeness; D1 does not use it.

- R2 / R3 against R1: ATE 0.33818 / 0.33821 m (line 0.34325), rotation 0.6010 / 0.6011 deg (line 0.6212), RPE 0.02621 / 0.02622 m (line 0.02825), counts equal.
- R14 / R15 against R13: G 0.38470 / 0.38460 m (line 0.40467), counts equal.
- O2 / O3 against O1: 302 of 302 each, ATE 0.02680 / 0.02589 m (below 0.05 m and below O1 0.02663 + 0.005 m).

## Bias shares and the model

Shares from `bias.csv` against the scalar model of [the synthetic entry](2026-11-30-accel-bias-observability.md) (T = 191 s, predictions posted with the rule):

| Channel | x1 measured / model | x100 measured / model | x1000 measured / model |
| --- | --- | --- | --- |
| acc (R4, R5, R6) | 0.0706 / 0.072 | 0.9566 / 0.957 | 1.0027 / 1.000 |
| gyro (R7, R8, R9) | 0.3232 / 0.323 | 0.5110 / 0.511 | 0.9998 / 1.000 |
| acc with gaps (R16, R17, R18), reported only | 0.0703 | 0.9548 | 0.9953 |

Every cell is inside the agreement band of the rule (x1 within a factor 1.5: acc 0.048 to 0.107, gyro 0.215 to 0.485; x100 and x1000 within 0.15). So, as fixed by the rule, question 1 is written as **consistent with the B(0) term limiting the smoother (model agreement)**. That B(0) is the cause is not shown; it would need the patch the rule does not call for.

The main reading: at x1 the smoother absorbs only 7 % of the accelerometer offset and 32 % of the gyro offset by the end of the drive, yet the ATE moves by less than 0.001 m (R4 -0.00013 m, R7 +0.00017 m against R1) and the gap error G by less than 0.001 m (R16 against R13). So on this drive an unabsorbed constant offset of this size leaves the metrics unchanged within the resolution of these runs (the rule cannot show differences below about 0.1 m against the reference). Why it does not matter, for example that the LiDAR factors carry the pose, is not tested. R7 has a rotation rmse 0.008 deg above R1 (0.6090 against 0.6012 deg); no line covers rotation at x1 and this is a single run.

R11 and R12 are within 0.005 m of R1 (above), so "setting `imu_bias` removes the effect" is stated for ATE only: there was no effect on ATE to remove.

## Predictions

| Prediction (posted before the runs) | Result |
| --- | --- |
| Shares agree with the model | hit, all six cells |
| ATE of R4 within 0.005 m of R1 | hit (0.00013 m) |
| ATE of R7 within 0.005 m of R1 | hit (0.00017 m) |
| G(R16) < G(R13) + 0.10 m | hit (0.38448 < 0.48467) |
| Outcome D1 | hit |

## Limits

Copied from the rule ("Cannot be shown by these runs"):

- a real uncalibrated IMU: one constant offset per run, on one axis, with no drift and no temperature effect; the sensor's own bias is unknown and only cancels in the difference;
- another sensor, route or day;
- errors below about 0.1 m against the reference;
- latency or real time;
- the ROS node;
- that B(0) is the cause (model agreement only);
- behaviour for gaps longer than 10 frames or at low speed.

Also: map loss was not reached in any run, so behaviour on map loss with a larger bias noise is not measured; the simulator-recording part of the gate in [#99](https://github.com/atinfinity/glim_localization/issues/99) was not run, as no default is proposed.

## Open

None for [#99](https://github.com/atinfinity/glim_localization/issues/99). A larger default bias noise would need a new issue with its own rule, including the latency measurement on a quiet machine.
