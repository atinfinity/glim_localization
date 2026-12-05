# IMU gap policy on a real recording: result of the rule "real-gap" ([#8](https://github.com/atinfinity/glim_localization/issues/8))

- **Change**: no code change. The rule ([comment](https://github.com/atinfinity/glim_localization/issues/8#issuecomment-7439809894), posted before any run) was run once per case. The posted body equals the local copy except for one trailing newline. All five cases pass, and all three predictions held. This is the result entry named in the [operator table entry](2026-12-05-imu-gap-operator-table.md).
- **Data**: Odyssey (CC BY 4.0), route Marketplace: run Marketplace3 (1911 frames, 47825 IMU samples at 250 Hz, about 191 s) on the map built from Marketplace2, rebuilt at `147f800` for [#99](https://github.com/atinfinity/glim_localization/issues/99) ([2026-11-30-odyssey-evaluation.md](2026-11-30-odyssey-evaluation.md), [2026-12-05-injected-imu-offset.md](2026-12-05-injected-imu-offset.md)). All four SHA-256 values were checked before the first run and matched the rule:

  | Input | SHA-256 |
  |---|---|
  | `imu.csv` | `078d4ca094bdd98b78fc24e3d14c2adc4d8476cff7a90f23c7c8082e6ee2c5e5` |
  | frames (1911 files of `points/`, hash of the listing) | `3f4d7532f762b53630178980ec88a521d9c5a5be63663cd0dda34a2436a98be7` |
  | map (571 files of the compiled map, hash of the listing) | `f3963de0b112d47d7ffb0aaa233b2cb99252c427fb13c7c24187a69883a2a19f` |
  | whole dataset (`dataset_hash` of `replay_drop.py`) | `123afb22becdaa8a2b5d85d22bec68def1679368996e88fa7eb315357a220837` |

  Every derived `meta.json` has `drop.source_sha256` equal to the dataset hash. Samples removed: G1 5, G2 76, G3 76, G4 150, as expected. The largest interval between kept samples is 0.024, 0.308, 0.308 and 0.604 s, as expected. The config is the shipped one with every `num_threads` key set to 1 (5 changes).
- **Build**: commit `3274d00191ed448b2d25e32666ebf7bb10f11caa` with a clean tree, core built in Docker (arm64, CPU module), `scripts/build_core.sh` passed with 590 of 590 tests. The image is the arm64 dev image that differs from the one of this commit only by the `nav2-costmap-2d` layer, as the rule states. All cases: `--on-imu-gap reset`, CPU, one thread.
- **Results** (hole positions from the rule: straight at 34.116549632 s, turn at 4.900538880 s):

  | Case | Hole | exit | resets (`imu_gap_resets` / `reset_count` rise) | trips | incomplete drops | LOST | frames without a pose | distance to G0 | verdict |
  |---|---|---|---|---|---|---|---|---|---|
  | G0 | none | 0 | 0 / 0 | 0 | 0 | no | 0 | - | pass |
  | G1 | 0.02 s straight | 0 | 0 / 0 | 0 | 0 | no | 0 | 0.00078 m at most over 1911 common frames (line 0.02 m); 0.0035 deg (not in the line) | pass |
  | G2 | 0.3 s straight | 0 | 1 / 1 | 0 | 0 | no | 5 (line 6) | 0.00022 m and 0.00070 deg at most over 1534 frames from reset + 3 s (line 0.10 m, 1.0 deg) | pass |
  | G3 | 0.3 s turn | 0 | 1 / 1 | 0 | 0 | no | 6 (line 6) | 0.00028 m and 0.0018 deg at most over 1827 frames from reset + 3 s (line 0.10 m, 1.0 deg) | pass |
  | G4 | 0.6 s straight | 3 | no `summary.json` / 0 | - | - | no | 0 (341 frames, then exit) | - | pass |

  - G2: the frames without a pose are at 34.1 to 34.4 s (`skipped_no_imu`) and 34.5 s (`dropped`); the reset frame is at 34.60 s; the log says "resetting the pose after an IMU gap of 0.308 s".
  - G3: the frames without a pose are at 4.8 to 5.2 s (`skipped_no_imu`) and 5.3 s (`dropped`); the reset frame is at 5.40 s.
  - G4: the exit was by the dataset check at the first frame whose IMU span covers the hole (34.100 s), with "IMU gap of 0.604 s ... (limit 0.050 s) after the last estimated frame or recovery". No `estimated` frame is at or after the hole end (34.716549632 s); the last estimated frame is at 34.0 s. Exit code 3, not LOST; the states seen are INITIALIZING and TRACKING only.
- **Predictions** (from the rule):
  - All pass: held.
  - G3 comes closest to its line: held on the frames without a pose (G3 6 of 6, G2 5 of 6). On the distance lines both are far inside (at least 350 times), and G3 is the larger of the two.
  - G4 exits with 3 before the odometry sees the hole: held.
- **Runs**: each case ran once. There was no void run and no rerun, and no line or hole moved. A first launch of G4 at 00:02:30 JST failed before any container started because a helper script of the run wrapper was missing; no replay ran and no output exists, so it is not a run of G4 (neither void nor failed). Read as a void run under the rule instead, the outcome is the same: one rerun, both reported here. After the script was restored, G4 ran once. G0 to G3 were not rerun. Timing is not judged (shared host).

> [!NOTE]
> This is one dataset (Marketplace, with the map rebuilt for [#99](https://github.com/atinfinity/glim_localization/issues/99)), and holes injected into a recording are not real driver faults. The result says that the gap policy passes its lines on this recording with these five holes. It does not show that every real IMU fault is handled.

- **Open**: nothing from the rule. The status of the rest of [#8](https://github.com/atinfinity/glim_localization/issues/8) is on the issue.
