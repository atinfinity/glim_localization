#pragma once

#include <optional>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <glim_localization/odometry/pose_covariance.hpp>

namespace glim_localization {

/// A scan point (IMU frame) with the unit normal of its map plane (world frame).
struct PlanarPoint {
  Eigen::Vector3d point;
  Eigen::Vector3d normal;
};

struct MapObservability {
  /// sum a^T a over the points, in the Pose3 tangent order [rot, trans] (right perturbation)
  Matrix6d H = Matrix6d::Zero();
  /// Translation information with the rotation marginalized, in the map frame
  Eigen::Matrix3d schur_map = Eigen::Matrix3d::Zero();
  /// Eigenvalues of schur_map, ascending: effective point counts (each point adds at most 1)
  Eigen::Vector3d effective_points = Eigen::Vector3d::Zero();
  /// Unit eigenvectors of schur_map in the map frame, one per column, in the order of effective_points
  Eigen::Matrix3d axes = Eigen::Matrix3d::Identity();
  int num_points = 0;
};

/// Point-to-plane information of a scan at T_world_imu. Rows a = n^T R [-[p]x, I].
/// The Schur complement S = H_tt - H_tr H_rr^+ H_rt uses a pseudo inverse, so a rotation that the
/// points do not constrain does not make it blow up.
MapObservability compute_map_observability(const Eigen::Isometry3d& T_world_imu, const std::vector<PlanarPoint>& points);

/// Unit directions (map frame) whose effective point count is below min_points, weakest first.
std::vector<Eigen::Vector3d> degenerate_directions(const MapObservability& observability, double min_points);

/// The plane normal (smallest eigenvector) of a voxel covariance, or none when the voxel is not
/// planar: l0 > planarity_ratio * l1 for the ascending eigenvalues l0 <= l1 <= l2.
std::optional<Eigen::Vector3d> planar_normal(const Eigen::Matrix3d& covariance, double planarity_ratio = 0.1);

}  // namespace glim_localization
