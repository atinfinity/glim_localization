#pragma once

#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <gtsam/inference/Key.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>

#include <gtsam_points/types/point_cloud.hpp>

#include <glim_localization/map/map_manager.hpp>

namespace glim_localization {

struct MapFactorParams {
  double search_radius = 60.0;  ///< Tile search radius around the predicted pose [m]
  int max_submaps = 5;          ///< Maximum number of tiles
  double min_overlap = 0.1;     ///< Minimum overlap with the coarsest voxelmap of a tile
  int num_threads = 2;          ///< Threads per factor
};

struct MapFactors {
  gtsam::NonlinearFactorGraph factors;    ///< Unary VGICP factors on the pose key
  std::vector<MapTile::ConstPtr> tiles;   ///< Tiles that passed the overlap filter
};

/// The tiles near the predicted pose whose coarsest voxelmap overlaps the frame by at least params.min_overlap
/// (CPU voxelmaps; the GPU module uploads only these).
std::vector<MapTile::ConstPtr> select_map_tiles(
  const MapManager& map,
  const gtsam_points::PointCloud::ConstPtr& frame,
  const Eigen::Isometry3d& T_world_imu,
  const MapFactorParams& params);

/// Create unary VGICP factors against fixed map tiles. Holds no state.
/// @param map          Map to query
/// @param key          Pose key of the frame
/// @param frame        Frame in the IMU frame, with covariances
/// @param T_world_imu  Predicted pose, used for tile search and overlap filtering
/// @param params       Search parameters
/// @param weight       Factor weight. No factors are created if it is not positive
MapFactors create_map_factors(
  const MapManager& map,
  gtsam::Key key,
  const gtsam_points::PointCloud::ConstPtr& frame,
  const Eigen::Isometry3d& T_world_imu,
  const MapFactorParams& params,
  double weight = 1.0);

/// Sum of the VGICP errors of the frame against the finest level of every tile at one pose, and the number of inlier
/// points. Fresh factors: those in the smoother keep the correspondences of their last linearization.
struct MapResidualSums {
  double error = 0.0;
  int num_inliers = 0;
};

/// Reads the error without the Jacobians: the same steps as linearize() up to the evaluation, which skips the Hessian.
/// The correspondences are updated explicitly. In gtsam_points 1.2.2 the VGICP evaluation also updates them when the
/// factor has none, which is always the case for these fresh factors, but this does not rely on that check.
MapResidualSums map_residual_sums(
  const std::vector<MapTile::ConstPtr>& tiles,
  const gtsam_points::PointCloud::ConstPtr& frame,
  const Eigen::Isometry3d& T_world_imu,
  gtsam::Key key,
  int num_threads);

/// Fraction of frame points that fall in a voxel of any tile, read at one level per tile: the finest level of 0.5 m
/// or coarser, or the coarsest level if every level is finer. The ratio depends on the voxel size, so a fixed level
/// keeps its thresholds meaning the same for any map_voxel_resolutions that contains 0.5 m.
/// @return Overlap in [0, 1], or 0 if there are no tiles
double map_inlier_ratio(
  const std::vector<MapTile::ConstPtr>& tiles,
  const gtsam_points::PointCloud::ConstPtr& frame,
  const Eigen::Isometry3d& T_world_imu);

/// How evenly the map holds the translation: lambda_min / lambda_max of the translation block of the summed Hessian of
/// fresh VGICP factors against every level of every tile, linearized at T_world_imu. The map weight is left out: it
/// scales every factor alike. Near 0 when the map holds the pose weakly along one direction (a plain corridor), near 1
/// when it holds every direction alike. Recorded only (#205): nothing reads it.
/// @return The ratio in [0, 1], or NaN if there are no tiles, no frame or no information
double map_conditioning_ratio(
  const std::vector<MapTile::ConstPtr>& tiles,
  const gtsam_points::PointCloud::ConstPtr& frame,
  const Eigen::Isometry3d& T_world_imu,
  int num_threads = 1);

}  // namespace glim_localization
