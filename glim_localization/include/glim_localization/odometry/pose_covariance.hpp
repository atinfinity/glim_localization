#pragma once

#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace glim_localization {

using Matrix6d = Eigen::Matrix<double, 6, 6>;
using Vector6d = Eigen::Matrix<double, 6, 1>;

/// Jacobian from the gtsam Pose3 tangent of T_world_imu ([rot, trans], right perturbation, both in
/// the IMU frame) to the ROS pose order of T_map_base ([position in map, rotation about map axes]).
///
/// With T_map_imu = T_world_imu, a right perturbation Exp(xi_i) of the IMU pose is the right
/// perturbation Exp(Ad(T_base_imu) xi_i) of the base pose, and J = [[0, R_mb], [R_mb, 0]] Ad(T_base_imu)
/// with R_mb = R_world_imu R_base_imu^T.
/// @param T_world_imu  IMU pose in the map (world) frame
/// @param T_base_imu   Pose of the IMU in the base frame (maps IMU coordinates to base coordinates)
Matrix6d pose_covariance_jacobian(const Eigen::Isometry3d& T_world_imu, const Eigen::Isometry3d& T_base_imu);

/// Linear twist covariance in the base frame from the world-frame velocity covariance and the
/// rotation covariance (right perturbation, IMU frame):
/// R_bi R^T Sigma_V R R_bi^T + [v_b]x Sigma_theta_b [v_b]x^T.
/// An approximation: the velocity-orientation cross term and the w x p term are dropped.
/// @param R_world_imu   IMU orientation in the world frame
/// @param R_base_imu    Rotation of the IMU in the base frame
/// @param v_world       Velocity in the world frame
/// @param sigma_v_world Covariance of the world-frame velocity
/// @param sigma_theta_imu Covariance of the rotation tangent (IMU frame)
Eigen::Matrix3d twist_linear_covariance(
  const Eigen::Matrix3d& R_world_imu,
  const Eigen::Matrix3d& R_base_imu,
  const Eigen::Vector3d& v_world,
  const Eigen::Matrix3d& sigma_v_world,
  const Eigen::Matrix3d& sigma_theta_imu);

/// P = scale * J Sigma J^T + diag(floor) + sum over u of degenerate_variance * u u^T.
/// The degenerate unit directions are in the map frame and inflate the position block only.
Matrix6d combine_pose_covariance(
  const Matrix6d& J,
  const Matrix6d& sigma,
  double scale,
  const Vector6d& floor_diagonal,
  const std::vector<Eigen::Vector3d>& degenerate_directions,
  double degenerate_variance);

/// e^T P^-1 e. NaN when P is not finite, not symmetric positive definite (smallest eigenvalue
/// at most 1e-12 times the largest, or not positive), or e is not finite.
double nees(const Vector6d& e, const Matrix6d& P);

}  // namespace glim_localization
