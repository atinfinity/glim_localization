#include <glim_localization/odometry/map_observability.hpp>

#include <algorithm>

#include <Eigen/Eigenvalues>

namespace glim_localization {

namespace {

Eigen::Matrix3d skew(const Eigen::Vector3d& v) {
  Eigen::Matrix3d m;
  m << 0.0, -v.z(), v.y(), v.z(), 0.0, -v.x(), -v.y(), v.x(), 0.0;
  return m;
}

Eigen::Matrix3d pseudo_inverse(const Eigen::Matrix3d& m) {
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(m);
  const Eigen::Vector3d& values = solver.eigenvalues();
  const double tolerance = 1e-9 * std::max(values.cwiseAbs().maxCoeff(), 1e-300);
  Eigen::Vector3d inverse = Eigen::Vector3d::Zero();
  for (int i = 0; i < 3; i++) {
    if (values(i) > tolerance) {
      inverse(i) = 1.0 / values(i);
    }
  }
  return solver.eigenvectors() * inverse.asDiagonal() * solver.eigenvectors().transpose();
}

}  // namespace

MapObservability compute_map_observability(const Eigen::Isometry3d& T_world_imu, const std::vector<PlanarPoint>& points) {
  const Eigen::Matrix3d R = T_world_imu.linear();
  MapObservability result;
  result.num_points = static_cast<int>(points.size());

  for (const auto& p : points) {
    Eigen::Matrix<double, 1, 6> a;
    a.head<3>() = p.normal.transpose() * R * -skew(p.point);
    a.tail<3>() = p.normal.transpose() * R;
    result.H += a.transpose() * a;
  }

  const Eigen::Matrix3d H_rr = result.H.topLeftCorner<3, 3>();
  const Eigen::Matrix3d H_rt = result.H.topRightCorner<3, 3>();
  const Eigen::Matrix3d H_tt = result.H.bottomRightCorner<3, 3>();
  const Eigen::Matrix3d S_imu = H_tt - H_rt.transpose() * pseudo_inverse(H_rr) * H_rt;
  const Eigen::Matrix3d S = R * (0.5 * (S_imu + S_imu.transpose())) * R.transpose();
  result.schur_map = 0.5 * (S + S.transpose());

  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(result.schur_map);
  result.effective_points = solver.eigenvalues().cwiseMax(0.0);
  result.axes = solver.eigenvectors();
  return result;
}

std::vector<Eigen::Vector3d> degenerate_directions(const MapObservability& observability, double min_points) {
  std::vector<Eigen::Vector3d> directions;
  for (int i = 0; i < 3; i++) {
    if (observability.effective_points(i) < min_points) {
      directions.emplace_back(observability.axes.col(i));
    }
  }
  return directions;
}

std::optional<Eigen::Vector3d> planar_normal(const Eigen::Matrix3d& covariance, double planarity_ratio) {
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(covariance);
  if (solver.info() != Eigen::Success) {
    return std::nullopt;
  }
  const double l0 = solver.eigenvalues()(0);
  const double l1 = solver.eigenvalues()(1);
  if (!(l1 > 0.0) || l0 > planarity_ratio * l1) {
    return std::nullopt;
  }
  return Eigen::Vector3d(solver.eigenvectors().col(0));
}

}  // namespace glim_localization
