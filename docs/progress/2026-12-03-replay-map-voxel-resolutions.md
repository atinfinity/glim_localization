# The replay honours `map_voxel_resolutions` ([#189](https://github.com/atinfinity/glim_localization/issues/189))

- **Change**: `glim_localization_replay` built its `MapManager` with default parameters, so `map_voxel_resolutions` of the odometry config was ignored (always 0.5 / 1.0 / 2.0 m). The module (`load_localization_map`) and the R2 node read the key. A new helper `localization_map_params(params)` beside `load_localization_map` fills `MapManagerParams` from the odometry params. The module, the R2 node and the replay all build their map with it now. `replay_args.json` records `effective.map_voxel_resolutions`, read back from the loaded map (the voxel maps of its first tile), so a run shows the resolutions it really used.
- **Decisions**:
  - `voxel_resolutions` is the only field of `MapManagerParams`, so the helper closes the whole gap. A field added later goes into the helper and reaches all three loaders.
  - The replay keeps its own load call instead of `load_localization_map`: the map path comes from `--map`, and a load failure stays a usage error (exit 2). Resolutions that the map rejects (for example descending) now fail the replay with exit 2. Before, the replay ignored them.
  - The R2 node takes the helper too. That is a two-line change and keeps the three paths on one definition.
- **Verification** (Docker on the Mac, arm64, image `glim_localization:main-4f81643`, CPU, the E0 inputs of [step 1 of #187](2026-12-03-control-drift-step1.md)):
  - Tests: `ReplayToolTest.BuildsTheMapWithTheConfiguredVoxelResolutions` (a config with `[1.0]` runs and records `[1.0]`; `[2.0, 1.0]` exits 2 with "strictly ascending"), `ReplayToolTest.RunsAndWritesOutputs` (records the default `[0.5, 1.0, 2.0]`), and `LocalizationMapParamsTest.CarryMapVoxelResolutionsToTheLoadedMap` (the helper and `load_localization_map` give tiles with `[1.0]` and `[0.25, 0.5, 1.0]`). The 33 tests of `test_replay_tool` and `test_localization_backend` pass. Mutant: the replay without the helper (the old default `MapManager`) fails the new replay test.
  - Byte identity: the default config gives the same `traj_localization.txt` before and after the fix, md5 `5a211d85` (1240 poses), as in step 1.
  - X2 of step 1 (`map_voxel_resolutions` `[0.25, 0.5, 1.0]` on E0), run once with the fixed binary. This is reported, not judged: one run on one dataset, no rule set before it.

    | Run | md5 | e_x end A [m] | max abs e_x B [m] | pre+odo median [ms] |
    |---|---|---|---|---|
    | E0, default | `5a211d85` | +1.115 | 1.75 | 12.25 |
    | X2, `[0.25, 0.5, 1.0]` | `7575b4b9` | +0.013 | 0.13 | 12.68 |

    Read with `ev.py` of step 1 (rule v1 of `corridor_readings.py`). Step 1 could not test X2 (deviation 1): its run used the default map (md5 `5a211d85`, the same as E0). This is the first X2 run with the key applied.
- **Open**: what X2 means for the corridor drift belongs to [#187](https://github.com/atinfinity/glim_localization/issues/187), with its own repeat runs. The optional e2e check (a different trajectory for a different `map_voxel_resolutions`) was not added: the replay test above checks the map directly.
