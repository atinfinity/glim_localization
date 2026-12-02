// Derived from koide3/gtsam_points src/gtsam_points/types/point_cloud_cpu_funcs.cpp (voxelgrid_sampling) at commit 9d32e7dbecf6015560d84b4901d6b0a6f483ec46 (MIT License, Copyright (c) 2021 Kenji Koide; repository LICENSE: Copyright (c) 2024 koide3)
#pragma once

#include <glim_localization/map/pcd_map.hpp>

namespace glim_localization {

/// Voxel grid downsampling whose output does not depend on the thread count.
///
/// The output is byte for byte the output of `gtsam_points::voxelgrid_sampling(cloud, voxel_size, 1)` at any
/// `num_threads`, points only. Upstream places each block of 1024 sorted points in the output in the order the threads
/// reach it; this copy places the blocks by their position in the sorted order instead, and keeps every other step:
/// - the voxel key packs 21 bits per axis around 2^20; a point with a non-finite coordinate, or one more than 2^20 voxels
///   from the origin on any axis (w included), gets the largest key, so all such points are averaged together at the
///   end (per block, like the others); out-of-range points are counted in one warning;
/// - the points are sorted by key only with `gtsam_points::quick_sort_omp` (not stable; the order inside a voxel, and so
///   the last bits of each average, are those of upstream);
/// - each block of 1024 sorted points starts a new output point, so a voxel across a block edge gives two points.
///
/// `voxel_size` must be positive and finite. `num_threads` below 1 is taken as 1.
/// The copy always runs on OpenMP; upstream's TBB path is not copied. At any thread count the bytes equal
/// upstream's one-thread output on its default OpenMP path (the only path the tests compare).
PcdPoints voxel_grid_downsample(const PcdPoints& points, double voxel_size, int num_threads);

}  // namespace glim_localization
