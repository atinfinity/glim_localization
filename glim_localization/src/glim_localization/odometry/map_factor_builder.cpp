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
    if (gtsam_points::overlap(tile->voxelmaps.back(), frame, T_origin_imu) < params.min_overlap) {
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

double map_inlier_ratio(
  const std::vector<MapTile::ConstPtr>& tiles,
  const gtsam_points::PointCloud::ConstPtr& frame,
  const Eigen::Isometry3d& T_world_imu) {
  std::vector<gtsam_points::GaussianVoxelMap::ConstPtr> voxelmaps;
  std::vector<Eigen::Isometry3d> transforms;
  for (const auto& tile : tiles) {
    if (!tile->voxelmaps.empty()) {
      voxelmaps.push_back(inlier_ratio_level(*tile));
      transforms.push_back(tile->T_world_origin.inverse() * T_world_imu);
    }
  }
  if (voxelmaps.empty() || !frame || frame->size() == 0) {
    return 0.0;
  }
  return gtsam_points::overlap(voxelmaps, frame, transforms);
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
