// Derived from koide3/gtsam_points src/gtsam_points/types/point_cloud_cpu_funcs.cpp (voxelgrid_sampling) at commit 9d32e7dbecf6015560d84b4901d6b0a6f483ec46 (MIT License, Copyright (c) 2021 Kenji Koide; repository LICENSE: Copyright (c) 2024 koide3)
#include <glim_localization/map/voxel_grid.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <utility>
#include <vector>

#include <spdlog/spdlog.h>

#include <gtsam_points/util/fast_floor.hpp>
#include <gtsam_points/util/sort_omp.hpp>

namespace glim_localization {

namespace {

/// Sorted entries per block, as upstream. Fixed by index, so the block edges are a function of the sorted order only.
constexpr std::int64_t kBlockSize = 1024;

}  // namespace

PcdPoints voxel_grid_downsample(const PcdPoints& points, double voxel_size, int num_threads) {
  if (points.empty()) {
    return {};
  }
  num_threads = std::max(1, num_threads);

  // The key exactly as upstream (voxelgrid_sampling of gtsam_points 1.2.2).
  constexpr std::int64_t invalid_coord = std::numeric_limits<std::int64_t>::max();
  constexpr int coord_bit_size = 21;                       // Bits to represent each voxel coordinate (pack 21x3=63bits in 64bit int)
  constexpr size_t coord_bit_mask = (1 << 21) - 1;         // Bit mask
  constexpr int coord_offset = 1 << (coord_bit_size - 1);  // Coordinate offset to make values positive
  const double inv_resolution = 1.0 / voxel_size;

  const auto calc_coord = [&](std::int64_t i, bool& out_of_range) -> std::uint64_t {
    if (!points[i].array().isFinite().all()) {
      return invalid_coord;
    }

    const Eigen::Array4i coord = gtsam_points::fast_floor(points[i] * inv_resolution) + coord_offset;
    if ((coord < 0).any() || (coord > coord_bit_mask).any()) {
      out_of_range = true;
      return invalid_coord;
    }

    // Compute voxel coord bits (0|1bit, z|21bit, y|21bit, x|21bit)
    const std::uint64_t bits =                                                           //
      (static_cast<std::uint64_t>(coord[0] & coord_bit_mask) << (coord_bit_size * 0)) |  //
      (static_cast<std::uint64_t>(coord[1] & coord_bit_mask) << (coord_bit_size * 1)) |  //
      (static_cast<std::uint64_t>(coord[2] & coord_bit_mask) << (coord_bit_size * 2));
    return bits;
  };

  const auto size = static_cast<std::int64_t>(points.size());
  std::vector<std::pair<std::uint64_t, size_t>> coord_pt(points.size());
  std::int64_t num_out_of_range = 0;
#pragma omp parallel for num_threads(num_threads) schedule(guided, 32) reduction(+ : num_out_of_range)
  for (std::int64_t i = 0; i < size; i++) {
    bool out_of_range = false;
    coord_pt[i] = {calc_coord(i, out_of_range), i};
    num_out_of_range += out_of_range ? 1 : 0;
  }
  if (num_out_of_range > 0) {
    spdlog::warn("voxel grid: {} point(s) out of the voxel coordinate range", num_out_of_range);
  }

  // Sort by voxel coords. The same call as upstream: its order inside a voxel decides the last bits of the averages.
  gtsam_points::quick_sort_omp(
    coord_pt.begin(), coord_pt.end(), [](const auto& lhs, const auto& rhs) { return lhs.first < rhs.first; }, num_threads);

  // A run is a maximal range of equal keys inside one block; each run is one output point.
  const std::int64_t num_blocks = (size + kBlockSize - 1) / kBlockSize;
  std::vector<size_t> block_offsets(num_blocks + 1, 0);

  // Pass 1: the number of runs of each block.
#pragma omp parallel for num_threads(num_threads) schedule(guided, 4)
  for (std::int64_t b = 0; b < num_blocks; b++) {
    const std::int64_t block_begin = b * kBlockSize;
    const std::int64_t block_end = std::min(size, block_begin + kBlockSize);
    size_t runs = 1;
    for (std::int64_t i = block_begin + 1; i < block_end; i++) {
      if (coord_pt[i - 1].first != coord_pt[i].first) {
        runs++;
      }
    }
    block_offsets[b + 1] = runs;
  }

  // Exclusive prefix sum: block b writes from block_offsets[b], in the sorted order, whatever thread runs it.
  for (std::int64_t b = 0; b < num_blocks; b++) {
    block_offsets[b + 1] += block_offsets[b];
  }

  PcdPoints downsampled(block_offsets[num_blocks]);

  // Pass 2: the average of each run, summed in the sorted order and divided by the count, as upstream's Averager.
#pragma omp parallel for num_threads(num_threads) schedule(guided, 4)
  for (std::int64_t b = 0; b < num_blocks; b++) {
    const std::int64_t block_begin = b * kBlockSize;
    const std::int64_t block_end = std::min(size, block_begin + kBlockSize);
    size_t out = block_offsets[b];
    std::int64_t run_begin = block_begin;
    while (run_begin < block_end) {
      std::int64_t run_end = run_begin + 1;
      while (run_end < block_end && coord_pt[run_end].first == coord_pt[run_begin].first) {
        run_end++;
      }

      Eigen::Vector4d sum = Eigen::Vector4d::Zero();
      size_t num = 0;
      for (std::int64_t i = run_begin; i < run_end; i++) {
        sum += points[coord_pt[i].second];
        num++;
      }
      downsampled[out++] = sum / num;
      run_begin = run_end;
    }
  }

  // The thread count actually used, so that a test sees what the caller passed.
  spdlog::info("voxel grid: {} points to {} with {} thread(s)", points.size(), downsampled.size(), num_threads);
  return downsampled;
}

}  // namespace glim_localization
