#include <cmath>
#include <functional>
#include <limits>
#include <vector>

#include <gtest/gtest.h>

#include <glim_localization/odometry/gyro_bridge.hpp>

using namespace glim_localization;

namespace {

constexpr double kDeg = M_PI / 180.0;

using Rate = std::function<Eigen::Vector3d(double)>;

/// 200 Hz samples over [begin, end], none in (hole_begin, hole_end)
std::vector<GyroSample> make_samples(const Rate& rate, double begin, double end, double hole_begin = 0.0, double hole_end = 0.0) {
  std::vector<GyroSample> samples;
  for (int i = 0; begin + i * 0.005 <= end + 1e-9; i++) {
    const double t = begin + i * 0.005;
    if (t <= hole_begin + 1e-9 || t >= hole_end - 1e-9) {
      samples.push_back({t, rate(t)});
    }
  }
  return samples;
}

Eigen::Isometry3d start_pose() {
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.linear() = (Eigen::AngleAxisd(0.7, Eigen::Vector3d::UnitZ()) * Eigen::AngleAxisd(0.2, Eigen::Vector3d::UnitX())).toRotationMatrix();
  T.translation() << 1.0, -2.0, 0.5;
  return T;
}

const Eigen::Vector3d kBodyVel(1.5, 0.2, -0.1);

std::optional<GyroBridgeState> bridge(const std::vector<GyroSample>& samples, double t0, double t1, const Eigen::Vector3d& bias = Eigen::Vector3d::Zero(), double max_leading_hole = 0.0) {
  const Eigen::Isometry3d T = start_pose();
  return bridge_with_gyro(samples.size(), [&](size_t k) { return samples[k]; }, bias, t0, t1, T, T.linear() * kBodyVel, max_leading_hole);
}

/// The pose, orientation and velocity of a body that turns by angle about axis (body frame) at a constant rate
void expect_turn(const std::optional<GyroBridgeState>& state, const Eigen::Vector3d& axis, double angle, double dt) {
  ASSERT_TRUE(state);
  const Eigen::Isometry3d T0 = start_pose();
  const Eigen::Matrix3d R1 = T0.linear() * Eigen::AngleAxisd(angle, axis).toRotationMatrix();
  EXPECT_LT(Eigen::AngleAxisd(R1.transpose() * state->T_world_imu.linear()).angle(), 1e-6);
  EXPECT_LT((state->v_world_imu - R1 * kBodyVel).norm(), 1e-5);
  Eigen::Vector3d p = T0.translation();
  constexpr int kSteps = 20000;
  for (int i = 0; i < kSteps; i++) {
    p += T0.linear() * (Eigen::AngleAxisd(angle * (i + 0.5) / kSteps, axis) * kBodyVel) * (dt / kSteps);
  }
  EXPECT_LT((state->T_world_imu.translation() - p).norm(), 2e-3);
}

}  // namespace

TEST(GyroBridge, ConstantRate) {
  const Eigen::Vector3d axis = Eigen::Vector3d(0.2, -0.1, 1.0).normalized();
  expect_turn(bridge(make_samples([&](double) { return Eigen::Vector3d(0.6 * axis); }, 0.0, 2.0), 0.5, 1.5), axis, 0.6, 1.0);
}

// Ends between samples: the parts of the first and the last step count
TEST(GyroBridge, EndsBetweenSamples) {
  const Eigen::Vector3d axis = Eigen::Vector3d::UnitZ();
  expect_turn(bridge(make_samples([&](double) { return Eigen::Vector3d(0.6 * axis); }, 0.0, 2.0), 0.5012, 1.4987), axis, 0.6 * 0.9975, 0.9975);
}

TEST(GyroBridge, SineRate) {
  const auto state = bridge(make_samples([](double t) { return Eigen::Vector3d(0.0, 0.0, std::sin(3.0 * t)); }, 0.0, 2.0), 0.3, 1.7);
  ASSERT_TRUE(state);
  const double angle = (std::cos(0.9) - std::cos(5.1)) / 3.0;
  const Eigen::Matrix3d R1 = start_pose().linear() * Eigen::AngleAxisd(angle, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  EXPECT_LT(Eigen::AngleAxisd(R1.transpose() * state->T_world_imu.linear()).angle(), 0.01 * kDeg);
}

TEST(GyroBridge, HoleInAConstantRate) {
  const Eigen::Vector3d axis = Eigen::Vector3d::UnitZ();
  const auto samples = make_samples([&](double) { return Eigen::Vector3d(0.6 * axis); }, 0.0, 2.0, 0.8, 1.1);
  expect_turn(bridge(samples, 0.75, 1.25), axis, 0.3, 0.5);
}

TEST(GyroBridge, RemovesTheBias) {
  const Eigen::Vector3d axis = Eigen::Vector3d::UnitZ();
  const Eigen::Vector3d bias(0.05, -0.03, 0.1);
  expect_turn(bridge(make_samples([&](double) { return Eigen::Vector3d(0.6 * axis + bias); }, 0.0, 2.0), 0.5, 1.5, bias), axis, 0.6, 1.0);
}

TEST(GyroBridge, NotValid) {
  const auto samples = make_samples([](double) { return Eigen::Vector3d(0.0, 0.0, 0.6); }, 0.5, 1.5);
  const double nan = std::numeric_limits<double>::quiet_NaN();
  ASSERT_TRUE(bridge(samples, 0.5, 1.5));
  EXPECT_FALSE(bridge({}, 0.5, 1.5));
  EXPECT_FALSE(bridge(samples, 0.49, 1.5));
  EXPECT_FALSE(bridge(samples, 0.5, 1.51));
  EXPECT_FALSE(bridge(samples, 1.0, 0.9));
  EXPECT_FALSE(bridge(samples, nan, 1.5));
  EXPECT_FALSE(bridge(samples, 0.5, nan));
  EXPECT_FALSE(bridge(samples, 0.5, 1.5, Eigen::Vector3d(0.0, nan, 0.0)));
  auto broken = samples;
  broken[100].angular_vel.x() = nan;
  EXPECT_FALSE(bridge(broken, 0.5, 1.5));
  EXPECT_TRUE(bridge(broken, 0.5, 0.9));  // Not used
  const Eigen::Isometry3d T = start_pose();
  EXPECT_FALSE(bridge_with_gyro(samples.size(), [&](size_t k) { return samples[k]; }, Eigen::Vector3d::Zero(), 0.5, 1.5, T, Eigen::Vector3d(nan, 0.0, 0.0), 0.0));
}

// The first sample after t0 holds its rate back to t0 up to the limit, and not above it
TEST(GyroBridge, LeadingHole) {
  const Eigen::Vector3d axis = Eigen::Vector3d::UnitZ();
  const Eigen::Vector3d bias(0.05, -0.03, 0.1);
  const double limit = 0.0625;  // Exact in binary, as the stamps below
  for (const double hole : {0.03125, limit}) {
    auto samples = make_samples([&](double) { return Eigen::Vector3d(0.6 * axis + bias); }, 0.5, 1.5);
    expect_turn(bridge(samples, 0.5 - hole, 1.5, bias, limit), axis, 0.6 * (1.0 + hole), 1.0 + hole);
    samples[0].angular_vel.x() = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(bridge(samples, 0.5 - hole, 1.5, bias, limit));
  }
  const auto samples = make_samples([&](double t) { return Eigen::Vector3d(0.0, 0.0, t < 0.503 ? 0.8 : 0.6); }, 0.5, 1.5);
  EXPECT_FALSE(bridge(samples, 0.5 - limit - 1.0 / 1024, 1.5, Eigen::Vector3d::Zero(), limit));
  EXPECT_FALSE(bridge(samples, 0.5 - 1.0 / 1024, 1.5, Eigen::Vector3d::Zero(), 0.0));
  EXPECT_FALSE(bridge(samples, 0.5, 1.51, Eigen::Vector3d::Zero(), limit));  // A trailing hole is not bridged
  // The rate of the first sample, and no longer than to t1
  expect_turn(bridge(samples, 0.46875, 0.5, Eigen::Vector3d::Zero(), limit), axis, 0.8 / 32.0, 1.0 / 32.0);
  expect_turn(bridge(samples, 0.46875, 0.484375, Eigen::Vector3d::Zero(), limit), axis, 0.8 / 64.0, 1.0 / 64.0);
}

TEST(GyroBridge, IdentityWithoutTime) {
  const auto samples = make_samples([](double) { return Eigen::Vector3d(0.0, 0.0, 0.6); }, 0.0, 1.0);
  const auto state = bridge(samples, 0.5, 0.5);
  ASSERT_TRUE(state);
  EXPECT_TRUE(state->T_world_imu.isApprox(start_pose(), 1e-12));
  EXPECT_TRUE(state->v_world_imu.isApprox(start_pose().linear() * kBodyVel, 1e-12));
}
