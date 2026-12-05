#include <glim_localization/odometry/pose_covariance.hpp>

#include <cmath>
#include <limits>

#include <Eigen/Eigenvalues>

namespace glim_localization {

namespace {

Eigen::Matrix3d skew(const Eigen::Vector3d& v) {
  Eigen::Matrix3d m;
  m << 0.0, -v.z(), v.y(), v.z(), 0.0, -v.x(), -v.y(), v.x(), 0.0;
  return m;
}

}  // namespace

Matrix6d pose_covariance_jacobian(const Eigen::Isometry3d& T_world_imu, const Eigen::Isometry3d& T_base_imu) {
  const Eigen::Matrix3d R_bi = T_base_imu.linear();
  const Eigen::Vector3d t_bi = T_base_imu.translation();
  const Eigen::Matrix3d R_mb = T_world_imu.linear() * R_bi.transpose();

  // Ad(T_base_imu) in the [rot, trans] tangent order
  Matrix6d adjoint = Matrix6d::Zero();
  adjoint.topLeftCorner<3, 3>() = R_bi;
  adjoint.bottomLeftCorner<3, 3>() = skew(t_bi) * R_bi;
  adjoint.bottomRightCorner<3, 3>() = R_bi;

  // [rot, trans] in the base frame -> [position in map, rotation about map axes]
  Matrix6d to_ros = Matrix6d::Zero();
  to_ros.topRightCorner<3, 3>() = R_mb;
  to_ros.bottomLeftCorner<3, 3>() = R_mb;
  return to_ros * adjoint;
}

Eigen::Matrix3d twist_linear_covariance(
  const Eigen::Matrix3d& R_world_imu,
  const Eigen::Matrix3d& R_base_imu,
  const Eigen::Vector3d& v_world,
  const Eigen::Matrix3d& sigma_v_world,
  const Eigen::Matrix3d& sigma_theta_imu) {
  const Eigen::Matrix3d R_base_world = R_base_imu * R_world_imu.transpose();
  const Eigen::Vector3d v_base = R_base_world * v_world;
  const Eigen::Matrix3d sigma_theta_base = R_base_imu * sigma_theta_imu * R_base_imu.transpose();
  const Eigen::Matrix3d vx = skew(v_base);
  const Eigen::Matrix3d result = R_base_world * sigma_v_world * R_base_world.transpose() + vx * sigma_theta_base * vx.transpose();
  return 0.5 * (result + result.transpose());
}

Matrix6d combine_pose_covariance(
  const Matrix6d& J,
  const Matrix6d& sigma,
  double scale,
  const Vector6d& floor_diagonal,
  const std::vector<Eigen::Vector3d>& degenerate_directions,
  double degenerate_variance) {
  Matrix6d P = scale * J * sigma * J.transpose();
  P.diagonal() += floor_diagonal;
  for (const auto& u : degenerate_directions) {
    P.topLeftCorner<3, 3>() += degenerate_variance * u * u.transpose();
  }
  return 0.5 * (P + P.transpose());
}

double nees(const Vector6d& e, const Matrix6d& P) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  if (!e.allFinite() || !P.allFinite()) {
    return nan;
  }
  const Matrix6d sym = 0.5 * (P + P.transpose());
  const Eigen::SelfAdjointEigenSolver<Matrix6d> solver(sym);
  if (solver.info() != Eigen::Success) {
    return nan;
  }
  const auto& values = solver.eigenvalues();
  const double largest = values(5);
  if (!(values(0) > 0.0) || values(0) <= 1e-12 * largest) {
    return nan;
  }
  const Vector6d projected = solver.eigenvectors().transpose() * e;
  return (projected.array().square() / values.array()).sum();
}

}  // namespace glim_localization
