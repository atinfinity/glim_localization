# Map tiling in a plain corridor: degeneracy check stopped, recorded as a limitation ([#170](https://github.com/atinfinity/glim_localization/issues/170))

- **Change**: docs only. A bullet under "Limitations" in [status.md](../status.md#limitations) and a warning in [maps.md](../maps.md) say that in a long corridor with plain walls the result depends on the tile layout. No code or config change.
- **Decisions**:
  - The fix planned on #170 ([plan and acceptance](https://github.com/atinfinity/glim_localization/issues/170#issuecomment-7347299850)), degeneracy-aware map factors, is **not pursued**. Its step 0 gate needed a gap of at least 3x in `lambda_min / lambda_max` of the translation block of the summed map Hessian between the corridor band (ground-truth x 50-75 m) and the good frames (control world and room). The gap is **1.04x** ([result](https://github.com/atinfinity/glim_localization/issues/170#issuecomment-7347429191)). Per the stop rule, no second criterion was tried.
  - Why it fails: beyond x = 50 m the control world (pillars on the walls) is almost as weak along x as the plain corridor (median ratio 0.0051-0.0057 against 0.0044-0.0048), yet it stays accurate. The two worlds differ in how the map factors pull along the weak axis, not in how weak it is.
  - The owner chose to record the behaviour as a known limitation. Grid-phase averaging (the second candidate on #170) was not chosen: it is expected only to shrink the pull, and it doubles map build time and tile memory. #170 stays open, to be taken up again when real data shows the need.
- **Verification**: step 0 used an uncommitted probe that linearised all gated map factors at the IMU prediction. CPU offline replay, Docker on arm64, one thread, the recordings of [#168](https://github.com/atinfinity/glim_localization/pull/168) with the shipped 50 m map, and the room e2e dataset on its synthetic map and on a 20 m map from `map_compiler`. With the probe on, the trajectories were byte-identical to the earlier runs.

| Set | Frames | P5 | P50 | P95 |
|---|---|---|---|---|
| Corridor, x 50-75 m | 125 | 0.004363 | 0.004533 | 0.004868 |
| Control, all frames | 1240 | 0.005035 | 0.005526 | 0.555 |
| Room, synthetic map | 121 | 0.06179 | 0.08325 | 0.1128 |
| Room, 20 m map | 121 | 0.04386 | 0.07531 | 0.1201 |

  The figures in the docs (largest error along the corridor in phase B: 24 m with the shipped 50 m tiles and 22 m with one tile; control 1.75 m with 50 m tiles and 0.39 m with one tile) are from the [first look](2026-12-02-sim-corridor.md) and the [diagnosis](2026-12-02-sim-corridor-diagnosis.md).
- **Open**: [#170](https://github.com/atinfinity/glim_localization/issues/170) (a criterion that separates the pull, not the weakness; or a different fix), and real-data evidence. The GPU-host corridor session of [#145](https://github.com/atinfinity/glim_localization/issues/145) measures the shipped behaviour and is not affected.
