# Map sensitivity in the yard ([#9](https://github.com/atinfinity/glim_localization/issues/9), [#12](https://github.com/atinfinity/glim_localization/issues/12))

## Change

- `scripts/sim_map_sensitivity.sh` and `sim/scripts/map_sensitivity.py`: ten maps and configs (sdf2map density and voxel, tile grid size, `map_max_submaps`), one replay each on one stored yard recording. `scripts/tests/test_sim_map_sensitivity.py` (30 tests, no simulator). Part "Map sensitivity (yard)" of `docs/sim_eval.md`.
- Unchanged: `scenarios.py`, `drops.py`, `mapchange.py`, `world_variant.py`, `bench_*`, `docs/benchmark.md`, the core and every default. The tool uses `scenarios.one_thread_config` and `scenarios.compare_runs` as they are.

## Decisions

- **Checked before the tool was written.** (1) The stored yard run used one thread: `replay_args.json` has `num_threads` 1, every `num_threads` key of its config is 1, the map was compiled with `--num-threads 1`; so `base` is compared with it directly and no one-thread reference run was needed. (2) `sdf2map --seed 42` is reproducible: three outputs (two new, the stored one) have the same sha256 `df6b86fc...`; the compile of it with one thread equals the stored `map/` byte for byte. So the density and voxel cases are not marked "one sample" for sdf2map; they remain one recording and one seed. (3) `map_max_submaps` is a key of `config_odometry_localization_{cpu,gpu}.json`, read from `--config`; there is no command-line option, so the derived config sets the key (every file that has it; nothing else changes). (4) Tiles at the 60 m radius, recomputed from the compiled `map_index.json` the way `max_tiles_within` does: grid 50 gives 6 tiles with 6 within 60 m of a tile centre; grid 20 gives 20 tiles with 20 within 60 m. The expected values were written to a file before the first case.
- **Rules as in the brief, nothing added.** A case passes with replay exit 0, tracking ratio at least 0.9 and errors below 0.05 m and 1 deg from 3 s after the first estimate. A miss is written as `miss` with its reasons and never retried.
- **Order.** `base` first (identical to the stored run: `scenarios.compare_runs` returns no difference), then `grid20_k5`, then the other eight. After a fix of the config comparison in the tool (it looked at one file that a test config does not have) all ten were run again from scratch; after the review fixes (argument order, base gate, provenance) once more, with the argument order of the script (`run <out>`, then `run <out> --force grid20_k5`). The numbers of the three passes are equal in every field compared (verdict, errors, inlier ratios, map points, warning).
- **The tool decides little.** The verdict (a miss is never a pass), rule 5, the recording check (a room recording is refused; the rig start tells them apart), the derived config and the `base` stop are unit-tested; mutants were made and all killed: `map_max_submaps` not written, `--grid-size` ignored, the `base` comparison skipped, rows before 3 s read by rule 5, a miss recorded as a pass; after the review: `--force` before the cases (`parse_intermixed_args`), the base gate on a later call, rule 5 ignoring `base_vs_stored`, and the tool argv (derived config, map, PCD of the case, init pose, `--settle`, `--max-trans`, `--max-rot-deg`). A later call needs a recorded `base` that passes and equals the stored run; `results.json` records the core tree hash and the image id, and a later call with other values is refused without `--force`.

## Verification

Machine: Docker on a Mac, arm64, CPU only; images `glim_localization:sim` `sha256:fe4e62d00ed2746fd3f8bc25ae658c542d4813ad5b91622f4361fe055e6ef76b` and `glim_localization:main-4f81643` `sha256:636e17f1a514b0ec76856457c1b1cfd931b87d9f1e23e6f3c7e74140255c2fcd`; core built from `41e5b16` (the tile-count warning included). The recording is the one of [the second-world entry](2026-12-01-sim-second-world.md) (bag sha256 `6741d8fa...`, `map.pcd` `df6b86fc...`), copied and hash-checked, never written to. The steps were run by hand with `docker run --network none` (no compose network could be created), equal to what `scripts/sim_map_sensitivity.sh` runs; the script itself was only syntax-checked. All ten replays took about 2 minutes in total (sdf2map 1 s per map); no timing is published.

The table is in `docs/sim_eval.md`. All ten cases pass: replay exit 0, tracking ratio 1.0, `INITIALIZING` 4 then `TRACKING` 596 frames, no `DEGRADED` or `LOST` row. Difference from the expectations written before the runs:

| Expected | Found |
| --- | --- |
| `density_100`, `density_1600`, `voxel_0p1` pass | pass |
| `density_25`, `voxel_0p2`, `voxel_0p4` open (first miss in each row is the finding) | all pass, no miss to name; the largest maximum error of the six is 0.0113 m (`voxel_0p4`) |
| warning for `base`, `grid20_k5`, `grid20_k9` and every density and voxel case; not for `grid50_k9` | exactly so (up to 6, up to 20, none) |
| `grid20_k5`: no prediction (rule 5 decides) | passes, TRACKING only, max error 0.0204 m, inlier ratio min 0.285 (base 0.906), mean 0.718 (0.961): rule 5 gives "not confirmed" (the limits are kept; the maximum error is 0.0204 m against 0.0080 m and the rmse 0.0047 against 0.0037 m; 3 frames, at 36.4, 36.7 and 37.0 s, are below `degraded_inlier_ratio` 0.3 and stay `TRACKING` because `degraded_frames` 5 needs consecutive frames; bounds: LiDAR range 50 m, yard 60 x 40 m, one recording, one seed, so it does not show the trap is harmless in a larger world or with a longer range) |

The cause of "5 and 9 alike" (found in review, 4 extra replays on the `grid20` map with `map_min_overlap` 0.1 and 0.0, outputs in the scratch area, not in the tool): `num_tiles` and the inlier ratio count the tiles kept by the `map_min_overlap` filter (0.1; `map_factor_builder.cpp`), so `map_max_submaps` 9 is applied and largely hidden by the filter. Controls (0.1) reproduce the published trajectory bytes. At 0.0: `k` 5 gives 5 tiles in all 570 frames, inlier min / mean 0.556 / 0.782, ATE rmse / max 0.0045 / 0.0170 m; `k` 9 gives 9 tiles, 0.768 / 0.889, 0.0043 / 0.0086 m. An observation on one recording; no default change.

## Which code produced the stored results

The last full run (11:55:49 on 2026-12-01) ran the code committed as 95ed935. The later commits (43e8257 and the provenance fix after it) only remove fields and checks (the tile-in-radius column, `config_equals_recording`, the 2 h limit, bash checks), change the temporary name of the sdf2map PCD, `jobs` and the handling of the provenance (`--force` with another core or image drops the stored cases, so `base` is asked for again). No compiler, replay, evaluate or verdict path changed. The errors in the table are over the 571 poses from 3.0 s of the recording (`evaluate.py` counts from the first non-dropped row); the inlier ratio and states are over the 570 frames from 3 s after the first estimate.

## Open

- One world, one recording, one sdf2map seed, no timing: the cost per tile is a timing claim and stays for a quiet host. No default is changed (rule 5 and the brief).
- The other half of the #9 Step 2 box (meshes, `--geometry visual`) is not done.
- `scripts/sim_map_sensitivity.sh` was not run end to end (compose networks were not available); its two containers' commands were run by hand.
