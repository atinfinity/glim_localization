# Second, larger simulation world ([#9](https://github.com/atinfinity/glim_localization/issues/9))

## Change

- `sim/worlds/sim_eval_yard.sdf`: a 60 m x 40 m yard from primitives only, with its own 60 s profile (see the part "Second world (yard)" of `docs/sim_eval.md`).
- `SIM_WORLD` (default `sim_eval_room`) selects the world in `sim/scripts/record.sh`, the map step of `scripts/sim_eval.sh` and `sim/scripts/localize.sh`, through `sim/scripts/sim_world.sh`; `docker/sim/compose.yaml` passes it through. An unknown name exits before any container, build or file is touched.
- `scripts/tests/test_sim_world.py` (17 tests, no simulator). Nothing else changed: `bench_*`, `docs/benchmark.md`, `drops.py`, `scenarios.py`, `mapchange.py`, the rig, the plugin and the core are untouched.

## Decisions

- **Variable and helper.** One sourced file holds the list of worlds and the check, so that the three scripts cannot disagree; the world name inside the SDF must equal the file name (a test), because `record.sh` drives `/world/<name>/control`. With the variable unset (or empty) the values are the ones that were hard-coded (`sim_eval_room.sdf`, `sim_eval_room`) and `localize.sh` adds no argument.
- **One thread only for the other world.** The brief asks for `map_compiler --num-threads 1` and a one-thread replay for the yard; the room's chain keeps its shipped settings (`num_threads` 2), because changing them would change the room's behaviour. The config rewrite is `scenarios.one_thread_config`, the function of the scenario suites.
- **Layout.** The path was planned first and the pieces placed around it; a test requires more than 2 m between the integrated path and every piece (the rig has no collision). Speed 2 m/s against 1 m/s, two 90 deg left turns (bump segments, 6 s) and one slalom (sine, one cycle). Walls and blocks are at least 2.5 m thick, the pillars (0.8 to 1 m) and the low box are not walls. Open area: nothing but the perimeter east of x = 44 m.
- **Acceptance used as written; nothing tuned.** Limits, config and world were not changed after the first recording; the yard passed on the first recording.
- **Acceptance of "from 3 s on".** `localize.sh` gates the whole run (`--max-trans 0.05`, no settle time); the rule of the brief is `evaluate.py --settle 3 --max-trans 0.05`, run separately (both pass).
- **Not run in the room.** The room was not re-recorded; "default unchanged" rests on the unchanged expanded commands (a test checks the helper values and that the scripts have no world name left) and on the existing suites (below).

## Verification

Machine: Docker on a Mac, arm64, CPU only; images `glim_localization:sim` `sha256:fe4e62d00ed2746fd3f8bc25ae658c542d4813ad5b91622f4361fe055e6ef76b` (Gazebo 8.15.0) and `glim_localization:main-4f81643` `sha256:636e17f1a514b0ec76856457c1b1cfd931b87d9f1e23e6f3c7e74140255c2fcd`. Commits: world `7bad2a0`, selection `5948608` (the base is `a2c4683`). Seeds: `gz sim --seed 1`, sdf2map `--seed 42`; the sensor noise is not reproducible from the seed ([Determinism](../sim_eval.md#determinism)), so this is one sample. The steps of `scripts/sim_eval.sh` were run by hand (record, sdf2map, `localize.sh`) with `docker run --network none` because no compose network could be created (address pools exhausted) and the images are not rebuilt; the core was built once in a fresh volume with `BUILD_TESTS=OFF`, one job. `SIM_WORLD=sim_eval_yard` for all steps.

Recording: 601 LiDAR scans, 12001 IMU samples, 6001 poses; `record.sh` plus plugin build 25 s wall, the stepping 5.9 s (`wall_time_s` of `record.json`, 60 s / 5.885 s = 10.2; the 11.7 of `real_time_factor` is from the receive span of the pose messages, 5.12 s). sdf2map: 1622366 points. sha256: bag `6741d8fa...`, `traj_gt.txt` `23a1238a...`, `map.pcd` `df6b86fc...`, `dataset/meta.json` `c1f04963...`, the concatenated config files (one-thread, sorted by name) `beb2c94c...`. The recorded `sim_eval_yard.sdf` (sha256 `2abafbd969a5668db1ab58fcb6f0f531e81b4af695851a181ad658c9b8597422`) differs from the committed one in one comment line only (the name of the test file).

| Rule | Result |
| --- | --- |
| `check_data.py` | passes (counts, first stamps, periods, LiDAR in the span, IMU against the ground truth, scan to map: median of the per-frame medians 0.0308 m, worst frame median 0.0323 m at 35.9 s, limit 0.05 m) |
| two replays | `scenarios.compare_runs(run, run2)` returns no difference (trajectory bytes, `frames.csv` except the timing columns, `summary.json` except the timings) |
| replay exit | 0 (replay twice) |
| tracking ratio | 1.0 (limit 0.9); 600 of 601 frames estimated, the first has no IMU before it |
| error from 3 s on | max translation 0.0080 m (limit 0.05 m), max rotation 0.0700 deg; whole run max 0.0086 m, `localize.sh` gate passes |
| status sequence | INITIALIZING x5, TRACKING x596; no DEGRADED, no LOST, 0 IMU gap resets |

Next to the room (room figures: 2 threads, except the lowest ratio, which is one thread and another recording; the times are not comparable. The room's figures are from the [first entry](2026-11-25-sim-eval-step1.md), another recording and an older state of the code; the lowest ratio from [the calibration entry](2026-12-01-degraded-calibration.md)):

| | Room | Yard |
| --- | --- | --- |
| ATE translation rmse / max | 0.0025 / 0.0072 m | 0.0040 / 0.0086 m |
| ATE rotation rmse / max | 0.038 / 0.084 deg | 0.0303 / 0.0700 deg |
| RPE translation rmse / max | 0.0021 / 0.0055 m | 0.0022 / 0.0050 m |
| RPE rotation rmse / max | 0.026 / 0.053 deg | 0.0190 / 0.0671 deg |
| inlier ratio, TRACKING frames | lowest 0.952 (`mapchange/base_a`) | 0.906 to 0.9996, mean 0.963 |
| states | INITIALIZING x5, TRACKING x596 | INITIALIZING x5, TRACKING x596 |
| odometry time mean / max | 12.4 / 250 ms | 15.3 / 342 ms (one thread) |

Tests (dev image, before the added localize and compose tests; `test_sim_world.py`, `test_sim_mapchange.py`, `test_sim_drops.py`, `test_sim_scenarios.py`): 320 passed. Seven mutants of the selection logic, host `pytest` of `test_sim_world.py`, all killed by 1 to 6 tests (the scripts are not compiled, so there is no binary hash): default set to the yard; an unknown name accepted; `sim_world_one_thread` inverted; `record.sh` world name fixed to the room; the map step fixed to the room's SDF; the yard profile shortened by 1 s; `localize.sh` without the one-thread branch. Each was restored and the file passes again. A review found five survivors in `localize.sh` and the compose file (the branch condition `-gt 0` to `-ge 0`, the `compile_threads` expansion removed, `one_thread_config` replaced by `pass`, `compile_threads` emptied again, `- SIM_WORLD` removed); the tests that run a copy of `localize.sh` with stubs and read the compose services now kill all five (22 tests pass on the host).

## Open

- An output does not record its world. `SIM_WORLD` must be set again for a hand-run `localize.sh`; unset on a yard output it runs with 2 threads, silently. Writing `world` into `record.json` is a follow-up.
- One recording of one yard. The suites (`offsets`, `drops`, `mapchange`, `boundary_full`) and the benchmark are not run in the yard: their places and variants are tied to the room's path. Doing so is the next step of [#9](https://github.com/atinfinity/glim_localization/issues/9).
- The yard passes with a margin (0.0086 m against 0.05 m), so this recording does not show where the room's conclusions stop holding; the two worlds share the rig, the scene is still primitives with exact geometry and the motion is still planar.
- `localize.sh` gates the whole run, not "from 3 s on"; the first 3 s of this recording are inside the limit as well.
