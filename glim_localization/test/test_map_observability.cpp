#include <cmath>
#include <vector>

#include <gtest/gtest.h>

#include <glim_localization/odometry/map_observability.hpp>

using namespace glim_localization;

namespace {

struct Wall {
  Eigen::Vector3d origin;  ///< a point on the plane (world)
  Eigen::Vector3d normal;  ///< unit normal (world)
  Eigen::Vector3d u;       ///< in-plane axis
  Eigen::Vector3d v;       ///< in-plane axis
  double u_min, u_max, v_min, v_max;
};

/// Grid of points on the wall (steps x steps), expressed in the IMU frame of the pose
void add_wall(const Eigen::Isometry3d& T_world_imu, const Wall& wall, int steps, std::vector<PlanarPoint>& points) {
  for (int i = 0; i < steps; i++) {
    for (int j = 0; j < steps; j++) {
      const double a = wall.u_min + (wall.u_max - wall.u_min) * (i + 0.5) / steps;
      const double b = wall.v_min + (wall.v_max - wall.v_min) * (j + 0.5) / steps;
      const Eigen::Vector3d world = wall.origin + a * wall.u + b * wall.v;
      points.push_back({T_world_imu.inverse() * world, wall.normal});
    }
  }
}

Wall wall_x(double x, double extent) {
  return {{x, 0, 0}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1}, -extent, extent, -extent, extent};
}
Wall wall_y(double y, double extent) {
  return {{0, y, 0}, {0, 1, 0}, {1, 0, 0}, {0, 0, 1}, -extent, extent, -extent, extent};
}
Wall wall_z(double z, double extent) {
  return {{0, 0, z}, {0, 0, 1}, {1, 0, 0}, {0, 1, 0}, -extent, extent, -extent, extent};
}

constexpr int kSteps = 20;  // 400 points per wall

}  // namespace

TEST(MapObservability, SinglePlaneConstrainsOneDirection) {
  const Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  std::vector<PlanarPoint> points;
  add_wall(T, wall_z(-1.0, 8.0), kSteps, points);
  const auto obs = compute_map_observability(T, points);
  EXPECT_EQ(obs.num_points, 400);
  EXPECT_NEAR(obs.effective_points(0), 0.0, 1e-6);
  EXPECT_NEAR(obs.effective_points(1), 0.0, 1e-6);
  EXPECT_NEAR(obs.effective_points(2), 400.0, 1e-3);
  EXPECT_NEAR(std::abs(obs.axes.col(2).dot(Eigen::Vector3d::UnitZ())), 1.0, 1e-9);
  const auto degenerate = degenerate_directions(obs, 20.0);
  EXPECT_EQ(degenerate.size(), 2u);
  for (const auto& u : degenerate) {
    EXPECT_NEAR(u.z(), 0.0, 1e-9);
  }
}

// Kills: inflation along the strongest instead of the weakest axis.
TEST(MapObservability, CorridorLeavesTheAlongAxisDegenerate) {
  const Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  std::vector<PlanarPoint> points;
  add_wall(T, {{0, 2, 0}, {0, -1, 0}, {1, 0, 0}, {0, 0, 1}, -10, 10, -1, 3}, kSteps, points);
  add_wall(T, {{0, -2, 0}, {0, 1, 0}, {1, 0, 0}, {0, 0, 1}, -10, 10, -1, 3}, kSteps, points);
  add_wall(T, {{0, 0, -1}, {0, 0, 1}, {1, 0, 0}, {0, 1, 0}, -10, 10, -2, 2}, kSteps, points);
  const auto obs = compute_map_observability(T, points);
  EXPECT_LT(obs.effective_points(0), 1e-6);
  EXPECT_GT(obs.effective_points(1), 100.0);
  const auto degenerate = degenerate_directions(obs, 50.0);
  ASSERT_EQ(degenerate.size(), 1u);
  EXPECT_NEAR(std::abs(degenerate[0].x()), 1.0, 1e-9);
}

TEST(MapObservability, ClosedCorridorAndBoxHaveNoDegenerateDirection) {
  const Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  std::vector<PlanarPoint> points;
  add_wall(T, wall_x(10.0, 4.0), kSteps, points);
  add_wall(T, wall_x(-10.0, 4.0), kSteps, points);
  add_wall(T, wall_y(2.0, 4.0), kSteps, points);
  add_wall(T, wall_y(-2.0, 4.0), kSteps, points);
  add_wall(T, wall_z(-1.0, 4.0), kSteps, points);
  const auto closed = compute_map_observability(T, points);
  EXPECT_TRUE(degenerate_directions(closed, 50.0).empty());
  EXPECT_GT(closed.effective_points(0), 100.0);

  add_wall(T, wall_z(3.0, 4.0), kSteps, points);
  const auto box = compute_map_observability(T, points);
  EXPECT_TRUE(degenerate_directions(box, 50.0).empty());
  EXPECT_GT(box.effective_points(0), 100.0);
}

// Kills: the direction left in the IMU frame instead of rotated to the map frame.
TEST(MapObservability, RotatedPoseReportsTheDirectionInTheMapFrame) {
  // Corridor along the world axis d (30 degrees from x); the IMU is rotated 70 degrees about z and tilted
  const double corridor_yaw = M_PI / 6.0;
  const Eigen::Matrix3d Rc = Eigen::AngleAxisd(corridor_yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  const Eigen::Vector3d d = Rc.col(0);
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.linear() = (Eigen::AngleAxisd(70.0 * M_PI / 180.0, Eigen::Vector3d::UnitZ()) * Eigen::AngleAxisd(0.2, Eigen::Vector3d::UnitX())).toRotationMatrix();
  T.translation() = Eigen::Vector3d(3.0, -1.0, 0.5);

  auto wall = [&](const Eigen::Vector3d& origin, const Eigen::Vector3d& normal, const Eigen::Vector3d& v, double v_min, double v_max) {
    return Wall{origin, normal, d, v, -10, 10, v_min, v_max};
  };
  const Eigen::Vector3d side = Rc.col(1);
  std::vector<PlanarPoint> points;
  add_wall(T, wall(T.translation() + 2.0 * side, side, Eigen::Vector3d::UnitZ(), -2, 2), kSteps, points);
  add_wall(T, wall(T.translation() - 2.0 * side, side, Eigen::Vector3d::UnitZ(), -2, 2), kSteps, points);
  add_wall(T, wall(T.translation() - Eigen::Vector3d(0, 0, 1.5), Eigen::Vector3d::UnitZ(), side, -2, 2), kSteps, points);

  const auto obs = compute_map_observability(T, points);
  const auto degenerate = degenerate_directions(obs, 50.0);
  ASSERT_EQ(degenerate.size(), 1u);
  EXPECT_NEAR(std::abs(degenerate[0].dot(d)), 1.0, 1e-6);
  // not the IMU x axis
  EXPECT_LT(std::abs(degenerate[0].dot(Eigen::Vector3d(T.linear().col(0)))), 0.9);
}

// Kills: the Schur complement replaced by H_tt.
TEST(MapObservability, SchurComplementDiffersFromTranslationBlockWhenRotationCouples) {
  // A floor seen only on one side: the points are at x in [1, 5], y in [0, 4] and 2 m below the sensor, so a
  // pitch and a vertical shift look alike.
  const Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  Wall floor{{0, 0, -2.0}, {0, 0, 1}, {1, 0, 0}, {0, 1, 0}, 1.0, 5.0, 0.0, 4.0};
  std::vector<PlanarPoint> points;
  add_wall(T, floor, kSteps, points);
  const auto obs = compute_map_observability(T, points);

  const Eigen::Matrix3d H_tt = obs.H.bottomRightCorner<3, 3>();
  EXPECT_NEAR(H_tt(2, 2), 400.0, 1e-9);

  // independent value: N - c^T (A^T A)^-1 c with the roll and pitch columns of the rows, a_rot = p x n
  Eigen::MatrixXd A(points.size(), 2);
  for (size_t i = 0; i < points.size(); i++) {
    const Eigen::Vector3d r = points[i].point.cross(points[i].normal);
    A(i, 0) = r.x();
    A(i, 1) = r.y();
  }
  const Eigen::VectorXd ones = Eigen::VectorXd::Ones(points.size());
  const Eigen::VectorXd c = A.transpose() * ones;
  const double expected = 400.0 - c.dot((A.transpose() * A).ldlt().solve(c));
  EXPECT_GT(expected, 1.0);
  EXPECT_LT(expected, 0.5 * 400.0);

  const double along = obs.effective_points(2);
  EXPECT_NEAR(along, expected, 1e-6);
  EXPECT_LT(along, 0.5 * H_tt(2, 2));
}

TEST(MapObservability, EmptyScanHasNoInformation) {
  const auto obs = compute_map_observability(Eigen::Isometry3d::Identity(), {});
  EXPECT_EQ(obs.num_points, 0);
  EXPECT_TRUE(obs.effective_points.isZero());
  EXPECT_EQ(degenerate_directions(obs, 1.0).size(), 3u);
}

// Kills: the planarity test inverted.
TEST(MapObservability, PlanarNormalFromVoxelCovariance) {
  const Eigen::Matrix3d R = Eigen::AngleAxisd(0.7, Eigen::Vector3d(1, 2, 3).normalized()).toRotationMatrix();
  const Eigen::Matrix3d planar = R * Eigen::Vector3d(1e-4, 0.5, 0.6).asDiagonal() * R.transpose();
  const auto normal = planar_normal(planar);
  ASSERT_TRUE(normal.has_value());
  EXPECT_NEAR(std::abs(normal->dot(R.col(0))), 1.0, 1e-9);
  EXPECT_NEAR(normal->norm(), 1.0, 1e-12);

  const Eigen::Matrix3d blob = R * Eigen::Vector3d(0.4, 0.5, 0.6).asDiagonal() * R.transpose();
  EXPECT_FALSE(planar_normal(blob).has_value());

  const Eigen::Matrix3d line = R * Eigen::Vector3d(1e-4, 1e-4, 0.6).asDiagonal() * R.transpose();
  EXPECT_FALSE(planar_normal(line).has_value());
}

TEST(MapObservability, PlanarityRatioIsTheThreshold) {
  const Eigen::Matrix3d cov = Eigen::Vector3d(0.05, 1.0, 1.0).asDiagonal();
  EXPECT_TRUE(planar_normal(cov, 0.1).has_value());
  EXPECT_FALSE(planar_normal(cov, 0.04).has_value());
  EXPECT_FALSE(planar_normal(Eigen::Matrix3d::Zero()).has_value());
}
