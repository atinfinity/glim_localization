# A map built by GLIM for the simulation benchmark ([#147](https://github.com/atinfinity/glim_localization/issues/147), PR 1)

- **Change**: `scripts/fit_map_frame.py` (fit of the frame of a GLIM map to the ground truth of its recording, gates, `--apply`), the world `sim_eval_yard_map` (the yard, a lap, a second lap that leaves the loop for an end point, a ramp, 20 s of rest; 205.4 s), its registration in `sim_world.sh`, tests for both, a section in `docs/sim_eval.md`. The benchmark scripts and `docs/benchmark.md` are untouched (other PRs).
- **Passed on the third yard recording**, not on the first: the first two failed the max gate (0.1021 m and 0.1215 m, limit 0.10 m). The owner overrode the one-fix rule for a third recording, and the end of the trajectory was changed after those numbers were seen (the gate values were not).
- **Mapping recordings** (yard, mapper config `config/mapping_cpu` with the rig's `T_lidar_imu`, one mapper run each):

| recording | trajectory | submaps | coverage | fit rmse / max (m) | \|t\| (m) / tilt (deg) | result |
|---|---|---|---|---|---|---|
| room (set aside) | 2 laps, 104 s | 2 | not kept here | 0.021 / not kept here | not kept here | 2 submaps cannot test the choice of submaps |
| yard 1 (`ymap`) | 2 laps, stop at the end, 182.4 s | 10 | 0.9824 | 0.0286 / 0.1021 | 26.414 / 0.154 | max gate FAILED |
| yard 2 (`ymap2`) | 2 laps and 8 s, ends at speed, 181.8 s | 10 | 0.9823 | 0.0250 / 0.1215 | 26.417 / 0.161 | max gate FAILED |
| yard 3 (`ymap3`) | lap, spur, ramp, 20 s rest, 205.4 s | 10 | 0.9844 | 0.0234 / 0.0696 | 26.415 / 0.179 | all gates passed |

  The yard 3 fit uses all 2019 poses of the mapper (2019 of 2019 matched), yaw -0.03 deg, rotation residual at most 0.386 deg. The largest residual (0.0696 m) is at 174.5 s, in the turn into the spur, 30 s before the end. Over the whole run the residual is at most 0.051 m from 177 s on and 0.005 m at rest. The room spike (kept, not committed) gave 2 submaps; a stored 60 s yard lap mapped once by the coordinator (5 submaps, coverage 0.947) was the reason to move to the yard.
- **Checks before the third recording** (stored `ymap2` data, mapper only): C1, an unchanged rerun, gives max 0.1246 m against 0.1215 m: repeatable within 0.01 m. C2, `--end` at 120 s and at 150 s, each fitted on its own: max 0.0543 and 0.0576 m, and the last 10 s are no worse than the same stamps of the full run (0.0543 against 0.0528, 0.0167 against 0.0307): no tail follows the end of a truncated run, outcome P. So the large end error belongs to the third pass over the start straight or to the long last submap of the full run; it does not come from stopping. The cause is not established beyond that. The third trajectory has no third pass; the rest at its end is harmless under P.
- **Predictions** (written before the checks / before the first yard run), hit or miss:
  - Y1 (12 to 20 submaps): miss, 10 (replaced by R1). Y2 (coverage at least 0.97): hit, 0.982 / 0.982 / 0.984. Y3 (5 selected submaps in some frame): hit, the `dump` replay used 5 tiles in all 600 frames. Y4 (all cells pass, ATE sdf < dump_pcd < dump, dump at most 30 mm): hit, see below. Y5 (fit rmse above the room's 0.021 m): hit, 0.0286, 0.0250, 0.0234.
  - R1 (10 to 13 submaps): hit, 10. R2 (coverage at least 0.98): hit, 0.9844. R3 (rmse 0.020 to 0.030 m): hit, 0.0234. R4 (max at most 0.08 m, not in the last 15 s): hit, 0.0696 m at 174.5 s. R5 (C1 repeatable within 0.01 m): hit. R6 (C2 gives E, the tail follows the end of the run): miss, P.
- **Replay gate** (the stored 60 s yard lap `i9_yard`, read only and copied; shipped config with the rig extrinsic and one thread; replay from the exact initial pose; `evaluate.py --settle 3 --max-trans 0.1 --max-rot-deg 1.0`; the maps in the layout of `bench_maps.py source` / `check` of `feat/bench-map-ref` (2052494, a read-only copy), which accepted all three and printed `no_ndt=dump`):

| map | points of the export | tiles loaded / used per frame | ATE translation rmse / max (m) | ATE rotation rmse / max (deg) | result |
|---|---|---|---|---|---|
| sdf (control) | 589532 | 6 / 1 to 3 | 0.0037 / 0.0080 | 0.028 / 0.070 | PASS |
| dump_pcd | 158085 | 6 / 1 to 4 | 0.0116 / 0.0252 | 0.101 / 0.151 | PASS |
| dump | 194691 | 10 / 5 in all 600 frames | 0.0139 / 0.0311 | 0.126 / 0.209 | PASS |

  571 poses evaluated each, tracking ratio 1.0. The order is sdf < dump_pcd < dump. The map built by GLIM is 3 to 4 times less accurate than the one made from the world's own cloud, and it has fewer points (the sdf export is 3 times larger than the dump's); that is what the benchmark is meant to see. 
- **Deviations from the design, to read with the numbers:** the ramp of 8 s is the plugin's smooth (cos) profile, not a straight line in speed; the turn into the spur is 135 degrees in 5.33 s, a peak of 0.88 rad/s, against 0.59 rad/s in the lap (a faster turn is a possible source of error for the mapper, not separated here); the spur leaves 2.5 m before the loop closes, within 10 m; the end point is 8.93 m from the 60 s lap but the start of the ramp is 4.68 m from it. The yard 3 recording was taken once, mapped once and fitted once. The yaw of the transform is about 0 (the rig cannot start with another yaw), so a wrong yaw is not exercised; the translation guard (at least 1 m) stays.
- **Verification**: `test_fit_map_frame.py` (17) and `test_sim_world.py` (43, host); mutants: 9 of 9 killed for `fit_map_frame.py`, 5 of 5 for the world (rest 10 s, smaller turn, start near the origin, longer west leg, shorter ramp). Not run: the GPU build, the full CI (it runs on the pull request), a replay of the compiled `dump` (the replay used the dump as GLIM wrote it), the benchmark scripts.
- **Open**: the benchmark session on the host (PR 3) with these three maps; the cause of the error at the end of the first two recordings.
