#include <cmath>
#include <limits>
#include <random>
#include <vector>

#include <gtest/gtest.h>

#include <gtsam/geometry/Pose3.h>

#include <glim_localization/odometry/pose_covariance.hpp>

using namespace glim_localization;

namespace {

Eigen::Isometry3d random_pose(std::mt19937& rng, double translation_range) {
  std::uniform_real_distribution<double> uniform(-1.0, 1.0);
  // One draw per statement, so that every compiler draws in the same order
  const double ax = uniform(rng);
  const double ay = uniform(rng);
  const double az = uniform(rng);
  const double angle = 3.0 * uniform(rng);
  const double tx = uniform(rng);
  const double ty = uniform(rng);
  const double tz = uniform(rng);
  const Eigen::Vector3d axis = Eigen::Vector3d(ax, ay, az).normalized();
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.linear() = Eigen::AngleAxisd(angle, axis).toRotationMatrix();
  T.translation() = translation_range * Eigen::Vector3d(tx, ty, tz);
  return T;
}

gtsam::Pose3 to_gtsam(const Eigen::Isometry3d& T) {
  return gtsam::Pose3(T.matrix());
}

/// Base pose after a right perturbation of the IMU pose, as [position in map, rotation about map axes]
/// relative to the unperturbed base pose.
Vector6d perturbed_base(const gtsam::Pose3& T_world_imu, const gtsam::Pose3& T_base_imu, const Vector6d& xi) {
  const gtsam::Pose3 T_mb0 = T_world_imu * T_base_imu.inverse();
  const gtsam::Pose3 T_mb = T_world_imu.compose(gtsam::Pose3::Expmap(xi)) * T_base_imu.inverse();
  Vector6d out;
  out.head<3>() = T_mb.translation() - T_mb0.translation();
  out.tail<3>() = gtsam::Rot3::Logmap(T_mb.rotation() * T_mb0.rotation().inverse());
  return out;
}

Matrix6d numeric_jacobian(const Eigen::Isometry3d& T_world_imu, const Eigen::Isometry3d& T_base_imu) {
  const double eps = 1e-6;
  Matrix6d J;
  for (int i = 0; i < 6; i++) {
    Vector6d d = Vector6d::Zero();
    d(i) = eps;
    J.col(i) = (perturbed_base(to_gtsam(T_world_imu), to_gtsam(T_base_imu), d) - perturbed_base(to_gtsam(T_world_imu), to_gtsam(T_base_imu), -d)) / (2.0 * eps);
  }
  return J;
}

Eigen::Matrix3d skew(const Eigen::Vector3d& v) {
  Eigen::Matrix3d m;
  m << 0.0, -v.z(), v.y(), v.z(), 0.0, -v.x(), -v.y(), v.x(), 0.0;
  return m;
}

Eigen::Matrix3d random_spd(std::mt19937& rng) {
  std::uniform_real_distribution<double> uniform(-1.0, 1.0);
  Eigen::Matrix3d a;
  for (int i = 0; i < 9; i++) {
    a(i / 3, i % 3) = uniform(rng);
  }
  return a * a.transpose() + 0.1 * Eigen::Matrix3d::Identity();
}

}  // namespace

// Kills: tangent rot/trans swapped, Ad without the [t]x R block, R_mb transposed.
TEST(PoseCovariance, JacobianMatchesNumericPerturbation) {
  std::mt19937 rng(7);
  for (int trial = 0; trial < 20; trial++) {
    const Eigen::Isometry3d T_world_imu = random_pose(rng, 50.0);
    const Eigen::Isometry3d T_base_imu = random_pose(rng, 1.5);
    const Matrix6d J = pose_covariance_jacobian(T_world_imu, T_base_imu);
    const Matrix6d J_numeric = numeric_jacobian(T_world_imu, T_base_imu);
    EXPECT_LT((J - J_numeric).cwiseAbs().maxCoeff(), 1e-6) << "trial " << trial;
  }
}

// Kills: tangent order swapped (the blocks are not symmetric once the pose is rotated).
TEST(PoseCovariance, IdentityExtrinsicSwapsToRosOrder) {
  std::mt19937 rng(11);
  const Eigen::Isometry3d T_world_imu = random_pose(rng, 10.0);
  const Matrix6d J = pose_covariance_jacobian(T_world_imu, Eigen::Isometry3d::Identity());
  const Eigen::Matrix3d R = T_world_imu.linear();
  EXPECT_TRUE((J.topLeftCorner<3, 3>().isZero(1e-12)));
  EXPECT_TRUE((J.bottomRightCorner<3, 3>().isZero(1e-12)));
  EXPECT_TRUE((J.topRightCorner<3, 3>().isApprox(R, 1e-12)));
  EXPECT_TRUE((J.bottomLeftCorner<3, 3>().isApprox(R, 1e-12)));

  // A pure rotation in the map frame: the covariance of the IMU yaw about its own z axis shows up in the
  // map frame along R z, in the rotation block.
  Matrix6d sigma = Matrix6d::Zero();
  sigma(2, 2) = 0.04;
  const Matrix6d P = J * sigma * J.transpose();
  const Eigen::Vector3d z_map = R.col(2);
  EXPECT_TRUE((P.bottomRightCorner<3, 3>().isApprox(0.04 * z_map * z_map.transpose(), 1e-12)));
  EXPECT_TRUE((P.topLeftCorner<3, 3>().isZero(1e-12)));
}

// Kills: Ad without the [t]x R block.
TEST(PoseCovariance, LeverArmCouplesRotationIntoPosition) {
  Eigen::Isometry3d T_base_imu = Eigen::Isometry3d::Identity();
  T_base_imu.translation() = Eigen::Vector3d(0.5, -0.2, 1.0);
  const Matrix6d J = pose_covariance_jacobian(Eigen::Isometry3d::Identity(), T_base_imu);
  EXPECT_TRUE((J.topLeftCorner<3, 3>().isApprox(skew(T_base_imu.translation()), 1e-12)));
  EXPECT_TRUE((J.topRightCorner<3, 3>().isApprox(Eigen::Matrix3d::Identity(), 1e-12)));
}

// Kills: R_mb transposed (the extrinsic and the pose both rotate).
TEST(PoseCovariance, BaseRotationUsesBaseToMap) {
  Eigen::Isometry3d T_world_imu = Eigen::Isometry3d::Identity();
  T_world_imu.linear() = Eigen::AngleAxisd(M_PI / 3.0, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  const Matrix6d J = pose_covariance_jacobian(T_world_imu, Eigen::Isometry3d::Identity());
  // a unit translation along the IMU x axis moves the map position along (cos 60, sin 60, 0)
  const Eigen::Vector3d dp = J.block<3, 1>(0, 3);
  EXPECT_NEAR(dp.x(), 0.5, 1e-12);
  EXPECT_NEAR(dp.y(), std::sqrt(3.0) / 2.0, 1e-12);
}

// Kills: tangent rot/trans swapped (a pure translation uncertainty must land in the position block).
TEST(PoseCovariance, TranslationUncertaintyStaysInPositionBlock) {
  std::mt19937 rng(3);
  const Eigen::Isometry3d T_world_imu = random_pose(rng, 5.0);
  Matrix6d sigma = Matrix6d::Zero();
  sigma.bottomRightCorner<3, 3>() = Eigen::Matrix3d::Identity();
  const Matrix6d P = pose_covariance_jacobian(T_world_imu, Eigen::Isometry3d::Identity()) * sigma * pose_covariance_jacobian(T_world_imu, Eigen::Isometry3d::Identity()).transpose();
  EXPECT_TRUE((P.topLeftCorner<3, 3>().isApprox(Eigen::Matrix3d::Identity(), 1e-12)));
  EXPECT_TRUE((P.bottomRightCorner<3, 3>().isZero(1e-12)));
}

TEST(PoseCovariance, TwistLinearBlockMatchesNumericPropagation) {
  std::mt19937 rng(5);
  for (int trial = 0; trial < 10; trial++) {
    const Eigen::Isometry3d T_world_imu = random_pose(rng, 1.0);
    const Eigen::Isometry3d T_base_imu = random_pose(rng, 1.0);
    const Eigen::Matrix3d R = T_world_imu.linear();
    const Eigen::Matrix3d R_bi = T_base_imu.linear();
    const Eigen::Vector3d v_world(1.5, -0.7, 0.3);
    const Eigen::Matrix3d sigma_v = random_spd(rng);
    const Eigen::Matrix3d sigma_theta_imu = 0.01 * random_spd(rng);

    // Base-frame velocity as a function of the world velocity error and the right rotation error of the
    // IMU, which is the right rotation error R_bi * dtheta of the base: v_b = (R_wb Exp(dtheta_b))^T v_w
    const Eigen::Matrix3d R_wb = R * R_bi.transpose();
    auto velocity = [&](const Eigen::Vector3d& dv, const Eigen::Vector3d& dtheta_imu) {
      const Eigen::Vector3d dtheta_base = R_bi * dtheta_imu;
      const Eigen::Matrix3d R_perturbed = R_wb * Eigen::AngleAxisd(dtheta_base.norm(), dtheta_base.norm() > 0 ? Eigen::Vector3d(dtheta_base.normalized()) : Eigen::Vector3d::UnitX()).toRotationMatrix();
      return Eigen::Vector3d(R_perturbed.transpose() * (v_world + dv));
    };
    const double eps = 1e-6;
    Eigen::Matrix3d J_v, J_theta;
    for (int i = 0; i < 3; i++) {
      Eigen::Vector3d d = Eigen::Vector3d::Zero();
      d(i) = eps;
      J_v.col(i) = (velocity(d, Eigen::Vector3d::Zero()) - velocity(-d, Eigen::Vector3d::Zero())) / (2.0 * eps);
      J_theta.col(i) = (velocity(Eigen::Vector3d::Zero(), d) - velocity(Eigen::Vector3d::Zero(), -d)) / (2.0 * eps);
    }
    const Eigen::Matrix3d expected = J_v * sigma_v * J_v.transpose() + J_theta * sigma_theta_imu * J_theta.transpose();
    const Eigen::Matrix3d actual = twist_linear_covariance(R, R_bi, v_world, sigma_v, sigma_theta_imu);
    EXPECT_LT((actual - expected).cwiseAbs().maxCoeff(), 1e-6) << "trial " << trial;
  }
}

TEST(PoseCovariance, TwistLinearBlockIdentityCases) {
  const Eigen::Matrix3d I = Eigen::Matrix3d::Identity();
  // Zero velocity: only the rotated velocity covariance remains
  const Eigen::Matrix3d R = Eigen::AngleAxisd(0.5, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  const Eigen::Matrix3d sigma_v = Eigen::Vector3d(1.0, 2.0, 3.0).asDiagonal();
  const Eigen::Matrix3d a = twist_linear_covariance(R, I, Eigen::Vector3d::Zero(), sigma_v, I);
  EXPECT_TRUE(a.isApprox(R.transpose() * sigma_v * R, 1e-12));
  // No velocity covariance: the rotation error rotates the velocity, orthogonally to it
  const Eigen::Matrix3d b = twist_linear_covariance(I, I, Eigen::Vector3d(2.0, 0.0, 0.0), Eigen::Matrix3d::Zero(), 0.01 * I);
  EXPECT_NEAR(b(0, 0), 0.0, 1e-12);
  EXPECT_NEAR(b(1, 1), 0.04, 1e-12);
  EXPECT_NEAR(b(2, 2), 0.04, 1e-12);
}

// Kills: s not applied.
TEST(PoseCovariance, CombineAppliesScaleAndFloor) {
  const Matrix6d J = Matrix6d::Identity();
  const Matrix6d sigma = Matrix6d::Identity();
  Vector6d floor_diagonal;
  floor_diagonal << 0.5, 0.5, 0.5, 0.1, 0.1, 0.1;
  const Matrix6d P = combine_pose_covariance(J, sigma, 4.0, floor_diagonal, {}, 1e4);
  EXPECT_NEAR(P(0, 0), 4.5, 1e-12);
  EXPECT_NEAR(P(5, 5), 4.1, 1e-12);
  EXPECT_NEAR(P(0, 1), 0.0, 1e-12);
}

TEST(PoseCovariance, CombineInflatesAlongTheDegenerateAxisOnly) {
  const Eigen::Vector3d u = Eigen::Vector3d(1.0, 1.0, 0.0).normalized();
  const Eigen::Vector3d v(0.0, 0.0, 1.0);
  const Eigen::Vector3d w = Eigen::Vector3d(1.0, -1.0, 0.0).normalized();
  const Matrix6d base = combine_pose_covariance(Matrix6d::Identity(), Matrix6d::Identity(), 1.0, Vector6d::Zero(), {}, 1e4);
  const Matrix6d P = combine_pose_covariance(Matrix6d::Identity(), Matrix6d::Identity(), 1.0, Vector6d::Zero(), {u}, 100.0);
  EXPECT_NEAR(u.dot(P.topLeftCorner<3, 3>() * u) - u.dot(base.topLeftCorner<3, 3>() * u), 100.0, 1e-9);
  EXPECT_NEAR(v.dot(P.topLeftCorner<3, 3>() * v), 1.0, 1e-12);
  EXPECT_NEAR(w.dot(P.topLeftCorner<3, 3>() * w), 1.0, 1e-12);
  EXPECT_TRUE((P.bottomRightCorner<3, 3>().isApprox(base.bottomRightCorner<3, 3>(), 1e-12)));
  EXPECT_TRUE(P.isApprox(P.transpose(), 1e-12));
}

TEST(PoseCovariance, NeesKnownValues) {
  Vector6d diag;
  diag << 1, 4, 9, 16, 25, 36;
  const Matrix6d P = diag.asDiagonal();
  Vector6d e;
  e << 1, 2, 3, 4, 5, 6;
  EXPECT_NEAR(nees(e, P), 6.0, 1e-12);
  EXPECT_NEAR(nees(Vector6d::Zero(), P), 0.0, 1e-12);

  // A rotated covariance gives the same value for the rotated error
  std::mt19937 rng(1);
  const Eigen::Isometry3d T = random_pose(rng, 0.0);
  Matrix6d Q = Matrix6d::Identity();
  Q.topLeftCorner<3, 3>() = T.linear();
  Q.bottomRightCorner<3, 3>() = T.linear();
  EXPECT_NEAR(nees(Q * e, Q * P * Q.transpose()), 6.0, 1e-9);
}

TEST(PoseCovariance, NeesSingularIsNan) {
  Vector6d e = Vector6d::Ones();
  Matrix6d P = Matrix6d::Identity();
  P(3, 3) = 0.0;
  EXPECT_TRUE(std::isnan(nees(e, P)));
  P = Matrix6d::Identity();
  P(2, 2) = -1.0;
  EXPECT_TRUE(std::isnan(nees(e, P)));
  P = Matrix6d::Identity();
  P(0, 0) = std::numeric_limits<double>::quiet_NaN();
  EXPECT_TRUE(std::isnan(nees(e, P)));
  e(1) = std::numeric_limits<double>::infinity();
  EXPECT_TRUE(std::isnan(nees(e, Matrix6d::Identity())));
}
