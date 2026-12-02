# Corridor world: diagnosis of the first look ([#145](https://github.com/atinfinity/glim_localization/issues/145), after [#168](https://github.com/atinfinity/glim_localization/pull/168))

> [!WARNING]
> These are diagnostics with a changed map or config, not results. Rule v1 and its thresholds in [2026-12-02-sim-corridor.md](2026-12-02-sim-corridor.md) are unchanged, and nothing here replaces the first look recorded there.

- **Change**: none to the product, the worlds or the rule. Four checks (C1 to C4), planned after the first look, ask where the 24 m drift of the corridor run and the failure of the control come from. Inputs are the two recordings of the first look (`corr`, `corr_feat`, seed 1). Every replay is the CPU offline replay on one machine (Docker, arm64, one thread, from the first ground-truth pose), which is deterministic: a replay of the shipped setup (`c0`) gives the same trajectory bytes as the first look for both worlds.

## Tile selection in the core (read before C1)

The map factors use the tiles that pass two steps (`glim_localization` at 260a994):

- `MapManager::query` ([map_manager.cpp](../../glim_localization/src/glim_localization/map/map_manager.cpp) lines 128-168): every tile whose bounding box is within `map_search_radius` (60 m) of the predicted position, ranked by box distance, cut to `map_max_submaps` (5).
- `select_map_tiles` ([map_factor_builder.cpp](../../glim_localization/src/glim_localization/odometry/map_factor_builder.cpp) lines 24-32): a tile is dropped when the overlap of the frame with the tile's coarsest voxel map (2 m) is below `map_min_overlap` (0.1):

  ```cpp
  for (const auto& tile : map.query(T_world_imu, params.search_radius, params.max_submaps)) {
    ...
    if (gtsam_points::overlap(tile->voxelmaps.back(), frame, T_origin_imu) < params.min_overlap) {
      continue;
    }
  ```

- `create_map_factors` (lines 50-61) adds one VGICP factor per selected tile and per resolution (0.5, 1, 2 m); `num_tiles` in `frames.csv` is the number of selected tiles.

With 50 m tiles split at y = 0 (12 tiles), the shipped run selects 2 to 4 tiles, never 5, so the gate does drop candidate tiles.

## Checks

Maps: `map_compiler --grid-size 500` gives the "one-tile" map: two tiles x 0..232.5 m split at y = 0 (the whole corridor, lobby and end wall in each), plus two small tiles of the lobby wall west of x = 0. `map12` is the shipped 50 m map. Columns as in rule v1 (e_x = estimate minus truth); onset is the first pose with |e_x| > 0.5 m.

| run | map, config | max \|e_x\| A / B / C [m] | last 5 s [m] | onset t, x | `num_tiles` in B | est x at rest (truth 206 m from 120 s), 120 → 124 s |
|---|---|---|---|---|---|---|
| corridor c0 | 50 m, shipped | 6.76 / 24.16 / 32.00 | 32.00 | 37.1 s, 56 m | 2 to 4 | 183.7 → 174.0 |
| corridor C1 | one tile, shipped | 0.07 / 22.16 / 23.31 | 7.60 | 71.7 s, 120 m | 2 | 213.1 → 213.4 |
| corridor C1b | 50 m, `map_min_overlap` 0 | 3.12 / 12.02 / 58.80 | 58.80 | 37.0 s, 56 m | 5 | 161.8 → 147.2 |
| corridor C3 | one tile, `map_factor_weight` 0.01 | 0.08 / 7.60 / 8.89 | 8.73 | 57.6 s, 97 m | 2 | 214.6 → 213.3 |
| control c0 | 50 m, shipped | 1.16 / 1.75 / 0.10 | 0.004 | 42.0 s, 66 m | 2 to 4 | 206.0 → 206.0 |
| control C1 | one tile, shipped | 0.32 / 0.39 / 0.10 | 0.004 | none | 2 | 206.0 → 206.0 |
| control C1b | 50 m, `map_min_overlap` 0 | 0.44 / 0.57 / 1.72 | 0.004 | 46.3 s, 75 m | 5 | 206.0 → 206.0 |
| control C3 | one tile, `map_factor_weight` 0.01 | 0.05 / 0.37 / 0.18 | 0.004 | none | 2 | 206.0 → 206.0 |

All runs are TRACKING for 100% of B, |e_y| ≤ 0.001 m and yaw error ≤ 0.02 deg in B.

- **C1 (tiles)**. Expected for "the tile gate": onset near x 72 m, recovery in C, control within 0.1 m. Measured: the onset moves from x 56 m to 120 m, the control improves from 1.75 m to 0.39 m (rule v1 "holds" in B, but not within 0.1 m), the backward motion at rest is gone, but the corridor still drifts 22 m in B and does not recover in C (7.6 m in the last 5 s). Tiles are not excluded, and they are not the whole cause.
- **C1b (gate against edges)**. With `map_min_overlap` 0 the run always uses 5 tiles, the lobby tiles included, yet the onset is the same as the shipped run (x 56 m) and C is worse (58.8 m). So the overlap gate that drops the neighbour tiles is **not** what C1 measured; the difference between C1 and c0 comes with the 50 m tiling itself (tile edges, or more tiles and factors per frame), not with the gate. The mechanism at the edges was not examined.
- **C2 (IMU)**, host Python: x dead-reckoned from `dataset/imu.csv` with the ground-truth position, velocity and yaw at 18 s. Error at the end (124 s): 0.21 m in the corridor, 1.99 m in the control; the signed acc-x residual against the ground truth is below 0.002 m/s^2 in every 10 s window (a constant bias giving the 24.16 m peak of B would need 0.015 to 0.055 m/s^2, counted from 18 s, the onset or the start of B). The IMU simulation is excluded.
- **C3 (map factor against odometry)**, one-tile map: the corridor drift falls from 22 m to 7.6 m in B, still far above the 0.2 m of C2. The map factors push x on the plain walls (they add about two thirds of the drift), and the rest stays with weak map factors: the scan-to-scan/odometry factors or the velocity and bias state also drift along the axis.
- **C4 (rest, 120-124 s, no run)**: the backward motion of the shipped run (9.7 m while the rig stands still) is gone in C1 and in C3 (no backward drift; C3 moves 214.6 → 213.3 m, C1 213.1 → 213.4 m); with `map_min_overlap` 0 it is larger (14.6 m). By the plan's reading this is a tile effect, again with the 50 m tiling rather than the gate.

## What this means

- The first look's control failure and the self-locking in C come largely with the 50 m tiling; the corridor drift itself is real estimator behaviour on plain walls: it stays at 22 m with one tile and at 7.6 m with map factors weakened 100-fold, while the IMU alone ends about 0.2 m off in the corridor (1.99 m in the control).
- The suspected mechanism, `map_min_overlap` dropping the only tiles with structure along the axis, is not confirmed: removing the gate does not help.
- Rule v1 and the first look stand as recorded. Whether the benchmark session runs on the shipped 50 m tiles, and whether the tiling effect gets its own issue, is left to the owner.

## Open

- The tile-edge mechanism (why 12 tiles drift earlier and move at rest while one tile does not) is not examined.
- The reading script (PR 2) may add the supplementary reading (onset x, `num_tiles` per phase) beside rule v1, marked as added after the first look.
