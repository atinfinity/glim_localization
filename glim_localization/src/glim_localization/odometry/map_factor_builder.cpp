#include <glim_localization/odometry/map_factor_builder.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>

#include <Eigen/Eigenvalues>

#include <gtsam/geometry/Pose3.h>
#include <gtsam/linear/GaussianFactor.h>
#include <gtsam/nonlinear/Values.h>

#include <gtsam_points/factors/integrated_vgicp_factor.hpp>
#include <gtsam_points/types/gaussian_voxelmap.hpp>
#include <gtsam_points/types/gaussian_voxelmap_cpu.hpp>

#include <glim_localization/odometry/weighted_factor.hpp>

namespace glim_localization {

namespace {

// The inlier ratio is a voxel occupancy test, so its value depends on the voxel size. The thresholds that use it
// (degraded_inlier_ratio, the yaw search score) were set with 0.5 m levels, so it is read at the finest level of
// at least this size, or at the coarsest level if every level is finer (#200).
constexpr double kInlierRatioMinResolution = 0.5;

/// The level map_inlier_ratio reads. Levels ascend (MapManager::load enforces it).
gtsam_points::GaussianVoxelMap::ConstPtr inlier_ratio_level(const MapTile& tile) {
  for (const auto& voxelmap : tile.voxelmaps) {
    if (voxelmap->voxel_resolution() >= kInlierRatioMinResolution - 1e-9) {
      return voxelmap;
    }
  }
  return tile.voxelmaps.back();
}

/// The voxel occupancy test of gtsam_points::overlap for one tile and level, with an integer box test before the hash
/// lookup. Tiles are mostly disjoint, so most points of a frame fall outside the box of all but one tile. The result is
/// the same as the lookup alone: a point outside the box of occupied voxel coordinates is in no occupied voxel.
struct VoxelLookup {
  const gtsam_points::GaussianVoxelMapCPU* voxelmap = nullptr;
  const VoxelBounds* bounds = nullptr;  ///< Null: no prefilter

  bool contains(const Eigen::Vector4d& p) const {
    const Eigen::Vector3i coord = voxelmap->voxel_coord(p);
    if (bounds && ((coord.array() < bounds->min.array()).any() || (coord.array() > bounds->max.array()).any())) {
      return false;
    }
    return voxelmap->lookup_voxel_index(coord) >= 0;
  }
};

/// The lookup of a level, or false if the voxelmap is not a CPU one (the caller then uses gtsam_points::overlap)
bool make_lookup(const MapTile& tile, size_t level, VoxelLookup& lookup) {
  lookup.voxelmap = dynamic_cast<const gtsam_points::GaussianVoxelMapCPU*>(tile.voxelmaps[level].get());
  lookup.bounds = level < tile.voxel_bounds.size() ? &tile.voxel_bounds[level] : nullptr;
  return lookup.voxelmap != nullptr;
}

}  // namespace

std::vector<MapTile::ConstPtr> select_map_tiles(
  const MapManager& map,
  const gtsam_points::PointCloud::ConstPtr& frame,
  const Eigen::Isometry3d& T_world_imu,
  const MapFactorParams& params) {
  std::vector<MapTile::ConstPtr> selected;
  if (!frame || frame->size() == 0) {
    return selected;
  }

  for (const auto& tile : map.query(T_world_imu, params.search_radius, params.max_submaps)) {
    if (tile->voxelmaps.empty()) {
      continue;
    }
    // The coarsest level keeps tiles alive under a large initial pose error.
    const Eigen::Isometry3d T_origin_imu = tile->T_world_origin.inverse() * T_world_imu;
    double overlap;
    VoxelLookup lookup;
    if (make_lookup(*tile, tile->voxelmaps.size() - 1, lookup)) {
      size_t count = 0;
      for (size_t i = 0; i < frame->size(); i++) {
        count += lookup.contains(T_origin_imu * frame->points[i]);
      }
      overlap = static_cast<double>(count) / frame->size();
    } else {
      overlap = gtsam_points::overlap(tile->voxelmaps.back(), frame, T_origin_imu);
    }
    if (overlap < params.min_overlap) {
      continue;
    }
    selected.push_back(tile);
  }
  return selected;
}

MapFactors create_map_factors(
  const MapManager& map,
  gtsam::Key key,
  const gtsam_points::PointCloud::ConstPtr& frame,
  const Eigen::Isometry3d& T_world_imu,
  const MapFactorParams& params,
  double weight) {
  MapFactors result;
  if (!(weight > 0.0) || !frame || frame->size() == 0) {
    return result;
  }

  for (const auto& tile : select_map_tiles(map, frame, T_world_imu, params)) {
    const gtsam::Pose3 T_world_origin(tile->T_world_origin.matrix());
    for (const auto& voxelmap : tile->voxelmaps) {
      auto factor = std::make_shared<gtsam_points::IntegratedVGICPFactor>(T_world_origin, key, voxelmap, frame);
      factor->set_num_threads(params.num_threads);
      if (weight == 1.0) {
        result.factors.add(factor);
      } else {
        result.factors.add(std::make_shared<WeightedFactor>(factor, weight));
      }
    }
    result.tiles.push_back(tile);
  }
  return result;
}

MapResidualSums map_residual_sums(
  const std::vector<MapTile::ConstPtr>& tiles,
  const gtsam_points::PointCloud::ConstPtr& frame,
  const Eigen::Isometry3d& T_world_imu,
  gtsam::Key key,
  int num_threads) {
  MapResidualSums sums;
  gtsam::Values values;
  values.insert(key, gtsam::Pose3(T_world_imu.matrix()));
  for (const auto& tile : tiles) {
    gtsam_points::IntegratedVGICPFactor factor(gtsam::Pose3(tile->T_world_origin.matrix()), key, tile->voxelmaps.front(), frame);
    factor.set_num_threads(num_threads);
    // The same steps as linearize() up to the evaluation, which then skips the Jacobians and the HessianFactor. The
    // base-class calls are public; the VGICP overrides are not.
    const gtsam_points::IntegratedMatchingCostFactor& base = factor;
    const Eigen::Isometry3d delta = base.calc_delta(values);
    base.update_correspondences(delta);
    sums.error += base.evaluate(delta);
    sums.num_inliers += factor.num_inliers();
  }
  return sums;
}

double map_inlier_ratio(
  const std::vector<MapTile::ConstPtr>& tiles,
  const gtsam_points::PointCloud::ConstPtr& frame,
  const Eigen::Isometry3d& T_world_imu) {
  std::vector<gtsam_points::GaussianVoxelMap::ConstPtr> voxelmaps;
  std::vector<VoxelLookup> lookups;
  std::vector<Eigen::Isometry3d> transforms;
  bool all_cpu = true;
  for (const auto& tile : tiles) {
    if (!tile->voxelmaps.empty()) {
      const auto level = inlier_ratio_level(*tile);
      voxelmaps.push_back(level);
      transforms.push_back(tile->T_world_origin.inverse() * T_world_imu);
      VoxelLookup lookup;
      for (size_t i = 0; i < tile->voxelmaps.size(); i++) {
        if (tile->voxelmaps[i] == level) {
          all_cpu = make_lookup(*tile, i, lookup) && all_cpu;
          break;
        }
      }
      lookups.push_back(lookup);
    }
  }
  if (voxelmaps.empty() || !frame || frame->size() == 0) {
    return 0.0;
  }
  if (!all_cpu) {
    return gtsam_points::overlap(voxelmaps, frame, transforms);
  }

  // A point counts once, at the first tile that holds it.
  size_t count = 0;
  for (size_t i = 0; i < frame->size(); i++) {
    for (size_t j = 0; j < lookups.size(); j++) {
      if (lookups[j].contains(transforms[j] * frame->points[i])) {
        count++;
        break;
      }
    }
  }
  return static_cast<double>(count) / frame->size();
}

double map_conditioning_ratio(
  const std::vector<MapTile::ConstPtr>& tiles,
  const gtsam_points::PointCloud::ConstPtr& frame,
  const Eigen::Isometry3d& T_world_imu,
  int num_threads) {
  constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
  if (tiles.empty() || !frame || frame->size() == 0) {
    return kNaN;
  }

  const gtsam::Key key = 0;
  gtsam::Values values;
  values.insert(key, gtsam::Pose3(T_world_imu.matrix()));
  Eigen::Matrix<double, 6, 6> H = Eigen::Matrix<double, 6, 6>::Zero();
  for (const auto& tile : tiles) {
    const gtsam::Pose3 T_world_origin(tile->T_world_origin.matrix());
    for (const auto& voxelmap : tile->voxelmaps) {
      // Fresh factors: those in the smoother keep the correspondences of their last linearization.
      gtsam_points::IntegratedVGICPFactor factor(T_world_origin, key, voxelmap, frame);
      factor.set_num_threads(num_threads);
      H += factor.linearize(values)->augmentedInformation().topLeftCorner<6, 6>();
    }
  }

  // Pose3 tangent order is rotation, then translation. The eigenvalues of the block do not depend on the frame it is
  // expressed in.
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(H.block<3, 3>(3, 3), Eigen::EigenvaluesOnly);
  const Eigen::Vector3d eigenvalues = solver.eigenvalues();  // Ascending
  if (solver.info() != Eigen::Success || !eigenvalues.allFinite() || !(eigenvalues(2) > 0.0)) {
    return kNaN;
  }
  return std::max(eigenvalues(0), 0.0) / eigenvalues(2);
}

}  // namespace glim_localization
