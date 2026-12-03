# Map preparation

Localization takes either a GLIM dump directory (from a GLIM mapping run) or a compiled map. `map_compiler` writes a compiled map: a slimmed dump without frame data plus a `map_index.json` with the submap poses and bounding boxes. It is also the way to build a map from a PCD or PLY file, and it can export a 2D occupancy grid for Nav2.

Which input to keep as the master copy, a GLIM dump or a point cloud, and what each one costs, is in [Which map to keep](getting_started.md#which-map-to-keep).

The commands run inside the container (see [Build and test](build.md#build-and-test)). Put your input under the host directory `out/`, which the container sees as `/ws/out`.

```bash
# From a GLIM dump (or a compiled map)
/ws/build/core/tools/map_compiler /ws/out/glim_dump /ws/out/map

# From a PCD or PLY file (x, y, z in the map frame)
/ws/build/core/tools/map_compiler /ws/out/map.pcd /ws/out/map --grid-size 50 --voxel-size 0.1
/ws/build/core/tools/map_compiler /ws/out/map.ply /ws/out/map --grid-size 50 --voxel-size 0.1
```

## Point cloud options

Point cloud options (`.pcd` and `.ply`; rejected for dump input, except `--k-neighbors` and `--num-threads` with [`--recompute-covariances`](#recomputing-covariances-of-a-glim-dump)):

| Option | Meaning | Default |
| --- | --- | --- |
| `--grid-size <m>` | Tile edge along x and y, at least 1 | 20 |
| `--voxel-size <m>` | Voxel downsampling before tiling, 0 disables it, otherwise at least 0.01 | 0 |
| `--k-neighbors <n>` | Neighbours for covariance estimation, 5 to 1000 | 10 |
| `--num-threads <n>` | Threads for the voxel grid and the covariance estimation, 1 to 1000; the files do not depend on it, see [Compiling the same input again](#compiling-the-same-input-again) | the number of hardware threads |

PCD input reads `DATA ascii`, `binary` and `binary_compressed` (PCL's LZF format) with x, y, z as F4 or F8; other fields are ignored. PLY input reads `format ascii` and `binary_little_endian` with vertex x, y, z as `float` or `double`. Other properties (intensity, normals, colors, lists) and other elements (faces) are ignored, and big-endian PLY is rejected. The same points give the same map from either format. Localization uses up to `map_max_submaps` (default 5) tiles whose bounding box is within `map_search_radius` of the robot (nearest box first), so 20 m tiles cover only about 40 x 40 m. For long-range LiDAR use `--grid-size` 50 to 100, or raise `map_max_submaps`. A large map of 50 m tiles still needs `map_max_submaps` 9 to use most of the 60 m radius; a warning at load tells when the tiles within the radius can exceed `map_max_submaps`.

> [!WARNING]
> In a long corridor with plain walls the tile layout changes the result: each tile's voxel grid pulls the estimate along the corridor by a few mm per frame, and how these pulls add up sets the sign and size of the drift ([Status and limitations](status.md#limitations), [#170](https://github.com/atinfinity/glim_localization/issues/170)). In offline replays with one thread, features along the walls reduce it; neither 50 m tiles nor a single tile removes it. On the ROS node in the [benchmark](benchmark.md#results-degenerate-corridor) (50 m tiles) the features did not: the error along the corridor in phase B was 9.7 to 75.8 m with them, and with the GPU odometry it was larger than in the plain corridor (31.8 to 75.8 m against 21.3 to 22.8 m) ([results](progress/2026-12-03-sim-corridor-results.md)).

The whole cloud is held in memory (roughly 300 bytes per point), and a cloud with more than 2^31 - 1 points after downsampling is rejected; use `--voxel-size` or split the cloud ([#12](https://github.com/atinfinity/glim_localization/issues/12)). See [Status and limitations](status.md).

## Compiling the same input again

Compiling the same point cloud again with the same options gave the same files in every measured compile, whatever `--num-threads` was ([#106](https://github.com/atinfinity/glim_localization/issues/106)). The multi-threaded voxel grid of gtsam_points writes its points in the order in which the threads finish, so `map_compiler` uses a copy of it that places them by their sorted order instead; its output is byte for byte the one-thread output of gtsam_points at any thread count ([#148](https://github.com/atinfinity/glim_localization/issues/148)). Both the voxel grid and the covariance estimation use `--num-threads`.

Measured on one machine (arm64 Docker, 8 CPUs), every file of the map compared (`--grid-size 50 --voxel-size 0.1`):

| Point cloud | Compiles | Result |
| --- | --- | --- |
| Gazebo room, 664083 points | 20 with the default threads (8) | 20 of 20 identical |
| Gazebo yard, 1622366 points | 20 with the default threads (8) | 20 of 20 identical |
| both, and 6 edited versions of the room | 1 each at 1, 2, 8, 13 and default threads | identical at every thread count, and equal to the maps that the previous compiler had written with `--num-threads 1` |
| the same, with the previous compiler | 20 each of the room and the yard, default threads | 40 different trees |
| room, yard, and synthetic clouds of 15 and 20 million points, with the copy of the voxel grid ([#148](https://github.com/atinfinity/glim_localization/issues/148)) | 1 each at 1, 2, 8 and default threads | identical at every thread count, and equal to the compiles with the one-thread grid and to the stored maps of the room and the yard |

This is two scenes and two synthetic clouds, one machine and one build; other machines, compilers and libraries may round differently. Maps that an earlier `map_compiler` wrote with several threads and `--voxel-size` above 0 hold the same points in another order, with differences in the last bits, so compiling again gives other files; they stay valid and do not need to be compiled again. Maps written with `--num-threads 1` come out the same.

With the voxel grid on one thread ([#106](https://github.com/atinfinity/glim_localization/issues/106)), a compile with the default threads took 1.25 to 1.29 times as long as with the multi-threaded grid of gtsam_points. The copy takes that time back: on clouds of 15 and 20 million points a compile with the default threads took 0.95 to 0.96 times as long as with the multi-threaded grid of gtsam_points (for 20 million 4.5 s instead of 5.9 s with one thread for the grid, peak memory about the same, 5.3 GiB; rough numbers of Docker on a Mac). [Details](progress/2026-12-03-voxel-grid-threads.md), [one-thread grid](progress/2026-12-01-map-compiler-reproducible.md), [earlier measurements](progress/2026-11-30-map-compiler-threads.md).

## Recomputing covariances of a GLIM dump

By default, the per-point covariances of a GLIM dump or a compiled map are copied as they are. `--recompute-covariances` estimates them again from the k nearest neighbours, the same way as for PCD and PLY input:

```bash
/ws/build/core/tools/map_compiler /ws/out/glim_dump /ws/out/map --recompute-covariances --k-neighbors 20
```

| Option | Meaning | Default |
| --- | --- | --- |
| `--recompute-covariances` | Estimate the covariances again (GLIM dump or compiled map input only) | off |
| `--k-neighbors <n>` | Neighbours for covariance estimation, 5 to 1000; for map directory input only with `--recompute-covariances` | 10 |
| `--num-threads <n>` | Threads for the covariance estimation, 1 to 1000; for map directory input only with `--recompute-covariances` | the number of hardware threads |

- **Per submap:** neighbours are searched within each submap, not across submaps. GLIM submaps overlap and each covers the sensor range, so a search across submaps would mix slightly offset copies of the same surface. The default k = 10 matches GLIM's per-scan default (`k_correspondences`); GLIM itself estimates covariances per scan and merges the transformed scan covariances into the submap, so recomputed covariances come from a different neighbourhood than the ones in the dump.
- **Tile edges:** for a map compiled from a PCD or PLY file, the tiles do not overlap, so points near a tile edge then see only the neighbours in their own tile. To change k for such a map, compile it again from the point cloud.
- **Errors:** `--recompute-covariances` with `.pcd` or `.ply` input, and `--k-neighbors` with map directory input but without `--recompute-covariances`, are rejected. A submap with fewer than k points fails the run, and nothing is written.
- Points, poses and submap ids are unchanged, and `map_index.json` keeps the input's `source` (`glim_dump` for a dump, `pcd` for a map compiled from a PCD file, and so on).

## Map voxel resolutions

Localization builds the voxel maps of every tile when it loads the map, from `map_voxel_resolutions` in the odometry config (fine to coarse). A compiled map stores points and covariances only, so the same map works with any resolutions, and changing them needs no recompile. Every shipped config (CPU, GPU, and the ROS package's `config/r1`) uses [0.5, 1.0, 2.0].

**Option: [0.25, 0.5, 1.0]** for long corridors whose walls carry features ([#187](https://github.com/atinfinity/glim_localization/issues/187)). In the simulated corridor with features on the walls, the finer levels hold the position along the corridor where the shipped ones drift by tens of metres: over the 10 drop sets of [#183](https://github.com/atinfinity/glim_localization/issues/183), at one and at two preprocess threads, every replay recovers, with an error along the corridor of at most 0.13 m. In the yard and room simulated worlds (CPU replays on a Mac, arm64, same build), against the shipped values:

- **Accuracy:** no frame leaves TRACKING, no reset, ATE RMSE up by at most 0.4 mm and the max error by at most 0.8 mm.
- **Time:** the median preprocess plus odometry time per frame is 0.93x to 1.05x.
- **Memory:** peak RSS of the replay is 0.78x to 0.89x (the 2.0 m level is gone).

> [!WARNING]
> With the option, the [initial pose yaw search](ros2.md#initial-pose-yaw-search) can converge differently: in the synthetic replay test, a pose 4 m off that the shipped levels reject as out of range (a wrong match 2.98 m away) is rejected for a low score instead (best inlier ratio 0.58 against 0.7). This failed check is why the option is not the default. The search registers each candidate with every level, so its scores can still differ from those of the shipped levels.

The inlier ratio, which the quality monitor and the yaw search score read, is taken at the finest level of 0.5 m or coarser (the coarsest if every level is finer), so with the option it is the ratio of the 0.5 m level, and `degraded_inlier_ratio` and `init_yaw_search_min_inlier_ratio` keep their meaning ([#200](https://github.com/atinfinity/glim_localization/issues/200)). Before that it was read at the finest level, 0.25 m, and was lower for the same alignment: in the yard the median fell from 0.96 to 0.89, on the synthetic map with half its points removed the mean from 0.90 to 0.58, and with 90 % removed a replay with an accurate pose ended LOST (ratio 0.165 against 0.3); it now passes (ratio 0.486). The search case above scored 0.46 then ([entry](progress/2026-12-04-inlier-ratio-fixed-level.md)).

On the benchmark host (amd64), the option holds the control on the CPU odometry, replay and node: 10 of 10 replays count at one and at two preprocess threads (1.03x and 0.98x the time of the shipped levels), and in the node 5 of 5 runs with the shipped QoS and 3 of 3 reliable runs count, with an error along the corridor of at most 0.14 m ([benchmark](benchmark.md#map-voxel-resolutions-option)). In the plain corridor no X2 replay or node run counts (reported, not judged).

**GPU odometry:** the option is usable with the GPU config (set the same key in the GPU odometry config); its reliable node runs are not measured. In the control, 10 of 10 GPU replays count at one and at two preprocess threads (1.06x and 1.07x the time), and 5 of 5 node runs with the shipped QoS. The GPU map tiles take 1.20x the memory of the shipped levels (49.1 against 40.8 MB at their peak, about the same device memory); the node's GPU memory has a median peak of 254 MiB (251 to 257). The yard and room checks above were not run on the GPU.

Details: [step-2 entry](progress/2026-12-03-control-drift-step2.md), [host session entry](progress/2026-12-04-control-host-session.md).

## Exporting a point cloud

`--export-pcd <file>` also writes the points of the compiled map as one PCD file, from any input, for viewing or editing in other tools:

```bash
/ws/build/core/tools/map_compiler /ws/out/glim_dump /ws/out/map --export-pcd /ws/out/map_export.pcd
```

- **Format:** `DATA binary` with x, y, z as F8 (`double`) in the map frame, so UTM-sized coordinates keep their precision. Covariances, poses and other attributes are not written. The file is refused if it exists.
- **F8 and other tools:** a tool that loads the file with `pcl::loadPCDFile` into `pcl::PointXYZ` (float fields) gets no points: PCL does not convert F8 fields ("Failed to find match for field 'x'"). Convert it to F4 first, as the [benchmark](benchmark.md#overrides-of-the-baseline) does for lidar_localization_ros2. That is fine for map-local coordinates but loses precision for UTM-sized ones.
- **Overlap:** GLIM submaps overlap, and a point that several submaps hold appears once per submap, so the export holds near-duplicate copies of the overlapping surfaces. In the [synthetic measurement](progress/2026-11-28-map-source-measurement.md), whose copies are exact, compiling the export at the default k = 10 gave degenerate covariances and every run failed; `--voxel-size 0.05` (a quarter of the point spacing there) or `--k-neighbors 20` fixed it. For a real export, use a `--voxel-size` at least as large as the spacing between the near-duplicate copies. This was not measured on real data.
- An export is not a lossless copy: keep the GLIM dump as the master (see [Which map to keep](getting_started.md#which-map-to-keep)).

## 2D occupancy grid for Nav2

`--occupancy-grid <prefix>` also writes `<prefix>.pgm` and `<prefix>.yaml` in the `map_server` format, from any input. The obstacle band is required and is an absolute z in the map frame:

```bash
# A PLY map whose ground is at about z = 0: obstacles from 0.1 m to 2 m above it
/ws/build/core/tools/map_compiler /ws/out/map.ply /ws/out/map --voxel-size 0.1 \
  --occupancy-grid /ws/out/map_2d --occupancy-resolution 0.05 --occupancy-z-min 0.1 --occupancy-z-max 2.0
```

For a GLIM dump, z = 0 is the first sensor pose, not the ground: shift the band down by the sensor height (for example, with the LiDAR 1.8 m above the ground, `--occupancy-z-min -1.7 --occupancy-z-max 0.2`).

| Option | Meaning | Default |
| --- | --- | --- |
| `--occupancy-grid <prefix>` | Write `<prefix>.pgm` and `<prefix>.yaml`; refused if either exists or the prefix has no file name (`out/`) | off |
| `--occupancy-resolution <m>` | Cell edge, at least 0.01 | 0.05 |
| `--occupancy-z-min <m>` | Lower bound of the obstacle band (map-frame z) | required |
| `--occupancy-z-max <m>` | Upper bound of the obstacle band (map-frame z) | required |

- **Cells:** a cell is occupied if it holds a point with `z-min <= z < z-max`, free if it holds only points below `z-min` (the ground), and unknown otherwise. Points at or above `z-max` (ceilings, tree tops) are ignored.
- **No noise filter:** one point is enough for occupied. Voxel downsampling does not remove isolated outliers, so clean a noisy cloud first (for example with statistical outlier removal) and remove dynamic objects.
- **Flat ground:** the band is the same absolute z everywhere. It suits roughly flat sites with a gravity-aligned z axis; on slopes or several levels, one band cuts the ground in some places and misses obstacles in others. PCD and PLY input must be z-up.
- **Files:** the YAML uses `mode: trinary`, `negate: 0`, `occupied_thresh: 0.65` and `free_thresh: 0.1`, with `origin` at the lower-left corner of the grid and zero yaw. The grid is limited to 2^30 cells (about 1.6 x 1.6 km at 0.05 m).

Load it with `nav2_map_server` (`yaml_filename`). Details are in [DESIGN 5.1](DESIGN.md#51-mapmanager).
