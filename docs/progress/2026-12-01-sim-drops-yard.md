# Drops in the yard ([#9](https://github.com/atinfinity/glim_localization/issues/9))

## Change

- `sim/scripts/drops.py`: `PROFILES` holds what was tied to the room (places, speed ramp, turn window, abort case). The profile is chosen by the first ground-truth position ((3, 3, 1) room, (4, 4, 1) yard); any other start is `SuiteError` (exit 2) before a case is derived. The yard has the places hold 1.0, ramp 3.5 (centred), straight 12.0, turn 22.0 (centred), slalom 44.0 (centred), the abort case at straight, 44 cases. `results.json` gets `places.profile` for the yard only; a ramp case records `error_after_end_m` (the error of the first estimate at or after the window end), no other case does. Part "Drops in the yard" of `docs/sim_eval.md`.
- `judge` changes only by the ramp-only field. Unchanged: `scripts/sim_scenarios.sh`, `replay_drop.py`, `pin_results`, `render_markdown`, the core, the room's cases, arguments, pins, `results.md`.
- `scripts/tests/test_sim_drops.py`: 78 tests (9 new, no simulator): the room's case list as a literal written from main before the change, the yard's `--drop-imu` and `--drop-frames` arguments at the offset 0.005 s, each table against the `<segment>` list of its world file, the choice and refusal by start, a whole yard suite on the fake replay (profile and `error_after_end_m` only where they belong, absent in the room's report).

## Verification

Docker on a Mac, arm64, CPU; image `glim_localization:main-4f81643` (`sha256:636e17f1...`), core from main `0ab8022` built in its own volume; the suite ran the code of `dcf7636` with a clean tree (`core_tree` `20c8a6b8...`). The recording is the one of [the second-world entry](2026-12-01-sim-second-world.md), copied (tree hash of the copy equal to the source's) and never written to at the source. The suite was run with the container command of `sim_scenarios.sh` by hand, `docker run --network none` (no compose network).

Before the first replay: `measure_places` on the copy gave offset 0.001 s, the yaw-rate peak at 22.0 s (turn centre 21.999 s), hold and ramp checks passed, 44 cases. One case first (`imu_ramp_0p3` with the baseline and the control), then all 44: exit 0, no failure, 35 `pass` (34 with pins and the control) and 9 `recorded` (no pins); `base_a` = `base_b` = the stored `run/` trajectory bytes. Room regression: the room tests, the literal list, and `measure_places` and `make_cases` of the old and the new code on a stored room recording give equal places, guard and 38 cases (as JSON).

Differences from the expectations written before the first replay:

| Expected | Found |
| --- | --- |
| error of the first estimate after the ramp window about 0.005, 0.047, 0.106 m (0.5 a t^2 over the window) | 0.0061, 0.0050, 0.0095 m for 0.1, 0.3, 0.45 s (0.0075 m for 0.02 s). The prediction was wrong as a model: the bridge runs from the last pose to the first clean frame (spans 0.3, 0.5, 0.7 s, the frame after the window is dropped too), giving 0.047, 0.130, 0.252 m and 0.31, 0.52, 0.72 m/s; and `error_after_end_m` is the first published estimate, after the registration (INITIALIZING, inlier ratio 0.9996), so it could not measure the bridge. Against `base_a` at the same stamp it differs by 0.97, 3.44, 9.62 mm (0.45 s: 9.62, 1.80, 0.29, 0.17 mm over four frames); at other places 0.8 mm at most |
| turn rows inside the range of the hold and straight rows (0.1 to 0.15 s) | 0.151, 0.151, 0.176 s, as the slalom and ramp rows and as the room's turn. These are the 10 Hz frame grid (first estimate minus window end), not a property of the place; rotation max 0.07 deg, the baseline's |
| ramp settle pin possibly failing | passes (0.151, 0.151, 0.176 s) |
| offset 0.00 to 0.01 s | 0.001 s (the arguments in the test are those of 0.005 s) |
| a yard recording with the room profile fails the yaw-rate guard | it fails earlier, in the ramp check of `motion_start_s` (3.0 m against 1.0 m at the end of the ramp) |

Mutants of `drops.py`: the yard with the room's ramp; `t20` kept for the yard; the yard's turn window not centred; an unknown start taking the room profile; the room's `t20` place changed by 0.1 s; `error_after_end_m` at every place; `places.profile` for the room too; after the review `error_after_end_m` taken from the last estimate, and from the first estimate after the window start instead of the end (the test uses an error that grows with the stamp and a replay without the gap rule). All nine are killed by the tests.

## Open

- One recording, one speed ramp, one seed. The offsets and mapchange suites are not ported to the yard (mapchange needs yard variants and box positions); the mesh and `--geometry visual` half of #9 Step 2 is [#131](https://github.com/atinfinity/glim_localization/issues/131).
- `scripts/sim_scenarios.sh` was not run end to end (no compose network); its container command was.
