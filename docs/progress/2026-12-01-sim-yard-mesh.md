# A yard with one STL mesh piece ([#131](https://github.com/atinfinity/glim_localization/issues/131), mesh half)

- **Change**: `sim/worlds/sim_eval_yard_mesh.sdf` (the yard plus one mesh model), `sim/scripts/mesh_piece.py` (writes the STL under `out/sim_meshes/` from a polygon table, standard library, so the simulation image is unchanged and map2sdf is not pinned), `sim_world_prepare` in `sim/scripts/sim_world.sh` called by `record.sh`, tests in `scripts/tests/test_sim_world.py`, a section in `docs/sim_eval.md`.
- **Expectation, written before the try**: both `sdf2map` runs (collision, `--geometry visual`) give equal maps, or the collision run misses the mesh entirely; anything between would be the finding. Stop rule: `sdf2map` cannot read the mesh in either mode, or the baseline misses 0.05 m.
- **The try** (image `glim_localization:sim`, shipped arguments, density 400, voxel 0.05 m, seed 42, `--ascii` to read the PCDs):

  | Run | Sampled | Written | Points in the piece box above z 0.1 m |
  |---|---|---|---|
  | yard (no mesh) | 2 711 980 from 14 geometries | 1 622 366 | 0 |
  | mesh world, collision (default) | 2 855 571 from 15 | 1 693 999 | 60 434 |
  | mesh world, `--geometry visual` | 2 855 571 from 15 | 1 693 999 | 60 434 |

  The two mesh PCDs hold the same set of points (set difference 0 both ways). The piece points span x 46.5..56.0, y 10.0..26.0, z 0.1..3.99, the bounds of the STL; 29 281 lie within 0.05 m of the tilted top plane. So the result is "both equal", the first branch of the expectation. STL collision geometry is sampled by default; `--geometry visual` is not needed.
- **Baseline** (one recording of the mesh world, 60 s, seed 1, real-time factor 11.4; map from the collision run; one-thread compile and replay as for the yard, `glim_localization:main-4f81643`): `check_data.py` passes, 601 of 601 scans on the map (median 0.0308 m, p90 0.0507 m); two replays equal (`scenarios.compare_runs` returns no difference); tracking ratio 1.0 (INITIALIZING x5, TRACKING x596); ATE translation rmse 0.0035 m, max 0.0075 m (settle 3 s: 571 poses, same), ATE rotation max 0.082 deg. The plain yard: 0.0025 to 0.0040 m rmse, max 0.0072 to 0.0086 m. No world fix was needed.
- **Does the LiDAR hit the piece?** (added on review; script in the scratch directory, not committed). Each scan of the stored recording is put in the world with the ground-truth pose and the extrinsic as `check_data.py` does; points above z = 0.15 m (the ground is excluded) inside the piece box grown by 0.1 m are assigned to the nearest of the 16 triangles by exact point-to-triangle distance. The distance to the map is the `check_data.py` one (nearest map point), for those points only:

  | Recording | Scans (of 600) with points within 0.1 m | Side faces: points, map distance median / p90 | Tilted top: points, median / p90 |
  |---|---|---|---|
  | mesh world | 600 | 711 155, 0.031 / 0.051 m | 42 112, 0.046 / 0.079 m |
  | plain yard (read only, negative control) | 0 | 0 | 0 |

  So gz renders and the sensor sees both the vertical faces and the tilted top, and the points sit on the sampled surface (the top is looser: grazing incidence at 20 to 50 m). Control: in the plain yard no point lies in the piece's volume (the beams pass through and end on the east wall, outside the box); in the mesh world 725 points in 201 scans lie more than 0.1 m inside the faces (map distance median 0.111 m), that is, just beyond the threshold at the faces, not a second surface. Only the bounding box and the faces were used, the volume count is a margin check. The piece is hit, so no world change.
- **Limits**: the path stays more than 2 m from the piece, so the localization numbers show the chain works with a mesh in the map and are not a test of whether the piece helps or hurts the pose. Only a pentagonal prism with a sloped top was tried, in an ASCII STL; binary STL, several meshes, a pose or scale on the model and a mesh from `map2sdf` were not. The mesh is read at `file:///ws/out/...`, an absolute path in the container; a relative `model://` mesh was not tried. The `scenarios` suites were not run in this world. Nothing was run on a GPU, and nothing in CI.
- **Verification**: `scripts/tests/test_sim_world.py` 27 passed (the mesh footprint, closed and outward triangles, one slanted face, thickness above the 2 m voxel, path clearance, the STL file, `sim_world_prepare` only for the mesh world). Mutants of the script and the hook (bottom fan reversed, flat top, open side, footprint onto the path, low flat top, hook for the wrong world): 6 of 6 caught.
- **Picture** (synthetic, not committed): `out/i131/mesh_piece.png`, top view of the map with the rig path and the piece colored by height.
