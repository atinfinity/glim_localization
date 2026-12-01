# A warning when the search radius needs more tiles than map_max_submaps ([#12](https://github.com/atinfinity/glim_localization/issues/12))

- **Change**: one warning per map load for a `pcd` or `ply` map (disjoint tiles) when more than `map_max_submaps` tiles are within `map_search_radius` of a tile's box centre. It names both numbers and the remedies: a larger `--grid-size`, or a larger `map_max_submaps` (more time per frame; on the GPU also `map_gpu_max_tiles`). A log line only: no selection, default or compiler output changes. The selection by box distance that #12 asks for is already in (1ba3ac9).
- **Decisions**:
  - `max_tiles_within` counts in the same way as `MapManager::query` (box distance, radius included) from the tile centres, and `MapManager::source` keeps what `load_map` reports. Above 2000 tiles, 2000 centres spread evenly are tested, so a small dense region of a large map can be missed.
  - Called where a map is loaded: `load_localization_map` (the module with its own map, so R1), the R2 node at configure and the replay tool. Not in the module constructor: the R2 node makes a new module at every activate with the map it loaded at configure, and the warning would repeat. A configure after a cleanup loads the map again and warns again. The yaw search and relocalize use the same loaded map and add nothing.
  - Not for `glim_dump` (overlapping submaps always exceed the limit) or `unknown`.
- **When it is mild or not needed** (ideal grids, computed): a full grid of 50 m tiles counts 9, so it warns with the default 5, which is right (the map is used only to 25 to 34 m). A corridor of one row of 20 m tiles counts 7: it warns, but the limit bites only beyond 40 m along the corridor. A 100 m grid with a 1 m strip of leftover cells counts 6 although the strip adds little; `map_max_submaps` 6 silences it. A full 100 m grid counts 5: no warning. With a LiDAR that sees less far than the tiles cover, the warning can be ignored; the message says what it depends on.
- **The table in DESIGN 5.1**: recomputed with a short script (not committed) over 97 x 97 robot positions in one cell of an unbounded ideal grid (2D, full cells): the covered radius is the box distance of the first tile left out, at most 60 m. The minima for K = 5 are the exact values of that rule (the sampling missed the middle of the tile: 10.1, 25.3 and 50.5 m); the other values depend on the sampling by up to about 0.4 m. It is a computation, not a measurement.
- **Verification** (Docker, arm64, `glim_localization:main-4f81643`, CPU; the expected values were written down before the first build):
  - 461 of 461 core tests pass, 9 of them new. `colcon build` of the three packages passes; the colcon and launch tests were not run, and the call in the R2 node was compiled and not executed. Nothing was run on a GPU.
  - Replay with the one-thread config of a simulated room recording (601 frames), base 4d3758c against this change: the trajectories are byte-identical in four cases.

    | Case | Tiles | Warnings before / after |
    |---|---|---|
    | the recording (base_a) with its 50 m map | 4 | 0 / 0 |
    | the same map compiled at 20 m | 9 | 0 / 1 (9 against 5) |
    | a changed map (`no_east_wall`) at 50 m | 4 | 0 / 0 |
    | an IMU drop case (`imu_turn_0p3`) | 4 | 0 / 0 |

    The `scenarios` suite of the benchmark was not run: these are direct replays of one case each.
  - Mutants, each with a changed library hash, restored and passing again: 7 of 7 caught (radius ignored, own tile not counted, `>=` for `>`, `glim_dump` too, origin distance, no call at the load, a call in every module constructor).
- **Open**: whether to raise `map_max_submaps` or the compiler's `--grid-size` default is not decided; it changes results or timings and needs a measurement ([#12](https://github.com/atinfinity/glim_localization/issues/12)).
