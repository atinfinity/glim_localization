#include <cmath>
#include <functional>
#include <limits>
#include <stdexcept>

#include <gtest/gtest.h>

#include <glim_localization/odometry/imu_propagator.hpp>

using namespace glim_localization;
using gtsam::imuBias::ConstantBias;

namespace {

constexpr double kDt = 0.005;  // 200 Hz
const ImuPropagatorParams kParams;
const Eigen::Vector3d kGravityReading(0.0, 0.0, kParams.gravity);  // specific force of a body at rest

/// Default parameters, but with a propagation duration that does not end the 30 s runs
ImuPropagatorParams long_params() {
  ImuPropagatorParams params;
  params.max_propagation_duration = 100.0;
  return params;
}

using Reading = std::function<std::pair<Eigen::Vector3d, Eigen::Vector3d>(double)>;  // (acc, gyro) at t

Reading constant(const Eigen::Vector3d& acc, const Eigen::Vector3d& gyro) {
  return [=](double) { return std::make_pair(acc, gyro); };
}

/// Feed 200 Hz samples with stamps t_begin + k * kDt up to t_end (k from 1 when skip_first)
void feed(ImuPropagator& prop, double t_begin, double t_end, const Reading& reading, bool skip_first = true) {
  for (int k = skip_first ? 1 : 0; t_begin + k * kDt <= t_end + 1e-9; k++) {
    const double t = t_begin + k * kDt;
    const auto [acc, gyro] = reading(t);
    prop.add_imu(t, acc, gyro);
  }
}

Eigen::Isometry3d pose(double yaw, const Eigen::Vector3d& p) {
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.linear() = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  T.translation() = p;
  return T;
}

ImuPropagatorState run(const Reading& reading, double duration, const Eigen::Isometry3d& T0, const Eigen::Vector3d& v0, const ConstantBias& bias = ConstantBias()) {
  ImuPropagator prop(long_params());
  prop.set_state(0.0, T0, v0, bias);
  feed(prop, 0.0, duration, reading);
  const auto state = prop.latest();
  EXPECT_TRUE(state.has_value());
  return state.value_or(ImuPropagatorState());
}

}  // namespace

TEST(ImuPropagator, NothingBeforeTheFirstState) {
  ImuPropagator prop(long_params());
  EXPECT_FALSE(prop.latest().has_value());
  prop.add_imu(0.0, kGravityReading, Eigen::Vector3d::Zero());
  prop.add_imu(0.005, kGravityReading, Eigen::Vector3d::Zero());
  EXPECT_FALSE(prop.latest().has_value());
  // The buffered samples are used by the first state (stamp before them)
  prop.set_state(0.0, Eigen::Isometry3d::Identity(), Eigen::Vector3d(1.0, 0.0, 0.0), ConstantBias());
  ASSERT_TRUE(prop.latest().has_value());
  EXPECT_NEAR(prop.latest()->stamp, 0.005, 1e-12);
  EXPECT_NEAR(prop.latest()->T_world_imu.translation().x(), 0.005, 1e-12);
}

TEST(ImuPropagator, StateWithoutSamplesIsReturnedAsIs) {
  ImuPropagator prop(long_params());
  prop.set_state(3.0, pose(0.3, Eigen::Vector3d(1, 2, 3)), Eigen::Vector3d(0.1, 0.2, 0.3), ConstantBias());
  const auto s = prop.latest();
  ASSERT_TRUE(s.has_value());
  EXPECT_EQ(s->stamp, 3.0);
  EXPECT_TRUE(s->T_world_imu.matrix().isApprox(pose(0.3, Eigen::Vector3d(1, 2, 3)).matrix(), 1e-15));
  EXPECT_TRUE(s->v_world_imu.isApprox(Eigen::Vector3d(0.1, 0.2, 0.3), 1e-15));
}

TEST(ImuPropagator, RestStaysAtRest) {
  // Gravity-compensated reading, nonzero start pose: pose and velocity unchanged, bound 1e-9
  const Eigen::Isometry3d T0 = pose(0.7, Eigen::Vector3d(1, 2, 3));
  const auto s = run(constant(kGravityReading, Eigen::Vector3d::Zero()), 1.0, T0, Eigen::Vector3d::Zero());
  EXPECT_NEAR(s.stamp, 1.0, 1e-9);
  EXPECT_LT((s.T_world_imu.translation() - T0.translation()).norm(), 1e-9);
  EXPECT_LT(Eigen::Quaterniond(s.T_world_imu.linear()).angularDistance(Eigen::Quaterniond(T0.linear())), 1e-9);
  EXPECT_LT(s.v_world_imu.norm(), 1e-9);
}

TEST(ImuPropagator, GravitySignIsZUp) {
  // Free fall (reading 0) accelerates along -z at the configured gravity
  const auto s = run(constant(Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()), 0.2, Eigen::Isometry3d::Identity(), Eigen::Vector3d::Zero());
  EXPECT_NEAR(s.v_world_imu.z(), -kParams.gravity * 0.2, 1e-9);
  EXPECT_NEAR(s.T_world_imu.translation().z(), -0.5 * kParams.gravity * 0.04, 1e-9);
}

TEST(ImuPropagator, ConstantAcceleration) {
  // p = p0 + v0 t + a t^2 / 2 for a body frame that is turned by 0.5 rad about z (bound 1e-9, exact)
  const double yaw0 = 0.5;
  const Eigen::Vector3d a_body(0.8, -0.3, 0.2);  // in the body frame
  const Eigen::Vector3d p0(1, 2, 3);
  const Eigen::Vector3d v0(0.4, -0.2, 0.1);
  const Eigen::Matrix3d R0 = pose(yaw0, p0).linear();
  const Eigen::Vector3d a_world = R0 * a_body;
  // Reading = R0^T (a_world + g_up) so that the world acceleration is a_world
  const Eigen::Vector3d reading = R0.transpose() * (a_world + kGravityReading);
  for (const double t : {0.2, 1.0}) {
    const auto s = run(constant(reading, Eigen::Vector3d::Zero()), t, pose(yaw0, p0), v0);
    EXPECT_LT((s.T_world_imu.translation() - (p0 + v0 * t + 0.5 * a_world * t * t)).norm(), 1e-9) << "t=" << t;
    EXPECT_LT((s.v_world_imu - (v0 + a_world * t)).norm(), 1e-9) << "t=" << t;
  }
}

TEST(ImuPropagator, ConstantYawRate) {
  // Rest (reading = gravity) while turning at 0.8 rad/s: the yaw is yaw0 + w t, the position stays (bound 1e-9)
  const double w = 0.8;
  for (const double t : {0.2, 1.0}) {
    const auto s = run(constant(kGravityReading, Eigen::Vector3d(0, 0, w)), t, pose(0.3, Eigen::Vector3d(1, 2, 3)), Eigen::Vector3d::Zero());
    const Eigen::Matrix3d expected = pose(0.3 + w * t, Eigen::Vector3d::Zero()).linear();
    EXPECT_LT(Eigen::Quaterniond(s.T_world_imu.linear()).angularDistance(Eigen::Quaterniond(expected)), 1e-9) << "t=" << t;
    EXPECT_LT((s.T_world_imu.translation() - Eigen::Vector3d(1, 2, 3)).norm(), 1e-9) << "t=" << t;
  }
}

TEST(ImuPropagator, ConstantBodyAccelerationWhileTurning) {
  // Body acceleration (a, 0, 0) with a constant yaw rate w: world acceleration a (cos wt, sin wt),
  // v = a / w (sin wt, 1 - cos wt), p = a / w^2 (1 - cos wt, wt - sin wt). Second order scheme at 200 Hz: bound 1e-4
  const double a = 1.0;
  const double w = 1.0;
  for (const double t : {0.2, 1.0}) {
    const auto s = run(constant(Eigen::Vector3d(a, 0, kParams.gravity), Eigen::Vector3d(0, 0, w)), t, Eigen::Isometry3d::Identity(), Eigen::Vector3d::Zero());
    const Eigen::Vector3d v(a / w * std::sin(w * t), a / w * (1 - std::cos(w * t)), 0.0);
    const Eigen::Vector3d p(a / (w * w) * (1 - std::cos(w * t)), a / (w * w) * (w * t - std::sin(w * t)), 0.0);
    EXPECT_LT((s.v_world_imu - v).norm(), 1e-4) << "t=" << t;
    EXPECT_LT((s.T_world_imu.translation() - p).norm(), 1e-4) << "t=" << t;
  }
}

TEST(ImuPropagator, BiasIsSubtracted) {
  const Eigen::Vector3d ba(0.2, -0.1, 0.05);
  const Eigen::Vector3d bg(0.01, 0.02, -0.03);
  const Eigen::Vector3d acc(0.5, 0.1, kParams.gravity + 0.2);
  const Eigen::Vector3d gyro(0.1, -0.2, 0.3);
  const Eigen::Isometry3d T0 = pose(0.2, Eigen::Vector3d::Zero());
  const auto plain = run(constant(acc, gyro), 1.0, T0, Eigen::Vector3d::Zero());
  const auto biased = run(constant(acc + ba, gyro + bg), 1.0, T0, Eigen::Vector3d::Zero(), ConstantBias(ba, bg));
  EXPECT_LT((plain.T_world_imu.matrix() - biased.T_world_imu.matrix()).norm(), 1e-9);
  EXPECT_LT((plain.v_world_imu - biased.v_world_imu).norm(), 1e-9);
  // and the bias does matter
  const auto ignored = run(constant(acc + ba, gyro + bg), 1.0, T0, Eigen::Vector3d::Zero());
  EXPECT_GT((plain.v_world_imu - ignored.v_world_imu).norm(), 0.05);
}

TEST(ImuPropagator, LateCorrectionEqualsFeedingInOrder) {
  const Reading reading = [](double t) { return std::make_pair(Eigen::Vector3d(0.5 * std::sin(3 * t), 0.2, kParams.gravity + 0.3 * t), Eigen::Vector3d(0.1, 0.2 * std::cos(t), 0.5)); };
  const Eigen::Isometry3d T_a = pose(0.1, Eigen::Vector3d(1, 0, 0));
  const Eigen::Vector3d v_a(0.3, 0.1, 0.0);
  const ConstantBias bias(Eigen::Vector3d(0.01, 0.02, 0.0), Eigen::Vector3d(0.0, 0.01, 0.0));

  ImuPropagator in_order(long_params());
  in_order.set_state(0.5, T_a, v_a, bias);
  feed(in_order, 0.0, 1.0, reading, false);

  ImuPropagator late(long_params());
  feed(late, 0.0, 1.0, reading, false);
  EXPECT_FALSE(late.latest().has_value());
  late.set_state(0.5, T_a, v_a, bias);

  ASSERT_TRUE(in_order.latest().has_value());
  ASSERT_TRUE(late.latest().has_value());
  EXPECT_NEAR(late.latest()->stamp, in_order.latest()->stamp, 1e-12);
  EXPECT_LT((late.latest()->T_world_imu.matrix() - in_order.latest()->T_world_imu.matrix()).norm(), 1e-12);
  EXPECT_LT((late.latest()->v_world_imu - in_order.latest()->v_world_imu).norm(), 1e-12);

  // A second correction replaces the first: the same as a fresh propagator given only the second state
  late.set_state(0.8, T_a, v_a, ConstantBias());
  ImuPropagator fresh(long_params());
  fresh.set_state(0.8, T_a, v_a, ConstantBias());
  feed(fresh, 0.8, 1.0, reading);
  // fresh holds the sample at 0.805 alone in its first interval, late averages it with the one at 0.8: they differ
  // by half a sample interval of the change of the reading, well below 1e-5
  ASSERT_TRUE(late.latest().has_value());
  ASSERT_TRUE(fresh.latest().has_value());
  EXPECT_NEAR(late.latest()->stamp, fresh.latest()->stamp, 1e-12);
  EXPECT_LT((late.latest()->T_world_imu.translation() - fresh.latest()->T_world_imu.translation()).norm(), 1e-5);
}

TEST(ImuPropagator, SampleOlderThanStateDoesNotMoveLatest) {
  ImuPropagator prop(long_params());
  prop.add_imu(0.96, kGravityReading, Eigen::Vector3d::Zero());
  prop.set_state(1.0, Eigen::Isometry3d::Identity(), Eigen::Vector3d::Zero(), ConstantBias());
  EXPECT_TRUE(prop.add_imu(0.98, kGravityReading, Eigen::Vector3d::Zero()));  // buffered, but before the state
  EXPECT_EQ(prop.buffer_size(), 2u);
  EXPECT_EQ(prop.latest()->stamp, 1.0);
  prop.add_imu(1.005, kGravityReading, Eigen::Vector3d::Zero());
  EXPECT_NEAR(prop.latest()->stamp, 1.005, 1e-12);
  // A correction back to 0.95 uses the samples at 0.96 and 0.98: 0.055 s at 1 m/s
  prop.set_state(0.95, Eigen::Isometry3d::Identity(), Eigen::Vector3d(1, 0, 0), ConstantBias());
  EXPECT_NEAR(prop.latest()->stamp, 1.005, 1e-12);
  EXPECT_NEAR(prop.latest()->T_world_imu.translation().x(), 0.055, 1e-9);
}

TEST(ImuPropagator, DuplicateAndOutOfOrderSamplesAreDropped) {
  ImuPropagator prop(long_params());
  prop.set_state(0.0, Eigen::Isometry3d::Identity(), Eigen::Vector3d::Zero(), ConstantBias());
  EXPECT_TRUE(prop.add_imu(0.01, kGravityReading, Eigen::Vector3d::Zero()));
  EXPECT_TRUE(prop.add_imu(0.02, kGravityReading, Eigen::Vector3d::Zero()));
  EXPECT_FALSE(prop.add_imu(0.02, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()));
  EXPECT_FALSE(prop.add_imu(0.015, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()));
  EXPECT_FALSE(prop.add_imu(std::nan(""), kGravityReading, Eigen::Vector3d::Zero()));
  EXPECT_FALSE(prop.add_imu(0.03, Eigen::Vector3d(std::nan(""), 0, 0), Eigen::Vector3d::Zero()));
  EXPECT_EQ(prop.buffer_size(), 2u);
  EXPECT_NEAR(prop.latest()->stamp, 0.02, 1e-12);
  EXPECT_LT(prop.latest()->v_world_imu.norm(), 1e-12);  // the dropped zero readings had no effect
}

TEST(ImuPropagator, NonFiniteStateIsRejected) {
  ImuPropagator prop(long_params());
  EXPECT_FALSE(prop.set_state(std::nan(""), Eigen::Isometry3d::Identity(), Eigen::Vector3d::Zero(), ConstantBias()));
  EXPECT_FALSE(prop.set_state(0.0, Eigen::Isometry3d::Identity(), Eigen::Vector3d(0, std::nan(""), 0), ConstantBias()));
  EXPECT_FALSE(prop.latest().has_value());
}

TEST(ImuPropagator, ClearForgetsEverything) {
  ImuPropagator prop(long_params());
  prop.set_state(0.0, Eigen::Isometry3d::Identity(), Eigen::Vector3d::Zero(), ConstantBias());
  feed(prop, 0.0, 0.1, constant(kGravityReading, Eigen::Vector3d::Zero()));
  ASSERT_TRUE(prop.latest().has_value());
  prop.clear();
  EXPECT_FALSE(prop.latest().has_value());
  EXPECT_EQ(prop.buffer_size(), 0u);
  prop.add_imu(0.2, kGravityReading, Eigen::Vector3d::Zero());
  EXPECT_FALSE(prop.latest().has_value());
  // Without clear() an older stamp is dropped (0.0 <= 0.2); after clear() it is accepted
  EXPECT_FALSE(prop.add_imu(0.0, kGravityReading, Eigen::Vector3d::Zero()));
  prop.clear();
  EXPECT_TRUE(prop.add_imu(0.0, kGravityReading, Eigen::Vector3d::Zero()));
}

TEST(ImuPropagator, NoOutputAcrossAGap) {
  ImuPropagator prop(long_params());
  prop.set_state(0.0, Eigen::Isometry3d::Identity(), Eigen::Vector3d::Zero(), ConstantBias());
  feed(prop, 0.0, 0.1, constant(kGravityReading, Eigen::Vector3d::Zero()));
  ASSERT_TRUE(prop.latest().has_value());
  // A hole of 0.1 s (max_sample_gap is 0.05 s)
  prop.add_imu(0.2, kGravityReading, Eigen::Vector3d::Zero());
  EXPECT_FALSE(prop.latest().has_value());
  feed(prop, 0.2, 0.3, constant(kGravityReading, Eigen::Vector3d::Zero()));
  EXPECT_FALSE(prop.latest().has_value());
  // A state before the gap is still blocked by it, a state after the gap resumes
  prop.set_state(0.05, Eigen::Isometry3d::Identity(), Eigen::Vector3d::Zero(), ConstantBias());
  EXPECT_FALSE(prop.latest().has_value());
  prop.set_state(0.25, Eigen::Isometry3d::Identity(), Eigen::Vector3d(1, 0, 0), ConstantBias());
  ASSERT_TRUE(prop.latest().has_value());
  EXPECT_NEAR(prop.latest()->stamp, 0.3, 1e-12);
  EXPECT_NEAR(prop.latest()->T_world_imu.translation().x(), 0.05, 1e-9);
  feed(prop, 0.3, 0.4, constant(kGravityReading, Eigen::Vector3d::Zero()));
  EXPECT_NEAR(prop.latest()->stamp, 0.4, 1e-12);
}

TEST(ImuPropagator, GapBetweenStateAndFirstSample) {
  ImuPropagator prop(long_params());
  prop.set_state(0.0, Eigen::Isometry3d::Identity(), Eigen::Vector3d::Zero(), ConstantBias());
  prop.add_imu(0.06, kGravityReading, Eigen::Vector3d::Zero());  // 0.06 s after the state: a gap
  EXPECT_FALSE(prop.latest().has_value());
  prop.set_state(0.06, Eigen::Isometry3d::Identity(), Eigen::Vector3d::Zero(), ConstantBias());
  EXPECT_TRUE(prop.latest().has_value());
}

TEST(ImuPropagator, BufferStaysBounded) {
  ImuPropagator prop(long_params());
  prop.set_state(0.0, Eigen::Isometry3d::Identity(), Eigen::Vector3d::Zero(), ConstantBias());
  feed(prop, 0.0, 30.0, constant(kGravityReading, Eigen::Vector3d::Zero()));
  // 2 s at 200 Hz, plus the sample at the edge
  EXPECT_LE(prop.buffer_size(), 402u);
  EXPECT_GE(prop.buffer_size(), 400u);
  ASSERT_TRUE(prop.latest().has_value());
  EXPECT_NEAR(prop.latest()->stamp, 30.0, 1e-9);
  EXPECT_LT(prop.latest()->v_world_imu.norm(), 1e-9);
}

TEST(ImuPropagator, LinearlyChangingAcceleration) {
  // a(t) = j t (world, no rotation): v = j t^2 / 2 and p = j t^3 / 6 within 1e-4 at 200 Hz (the mean of two samples; only the first
  // interval holds one sample, which costs j dt^2 / 2 = 2.5e-5 in v). Using the newest sample alone is off by j dt t / 2 = 5e-3
  const double j = 2.0;
  const Reading reading = [j](double t) { return std::make_pair(Eigen::Vector3d(j * t, 0.0, kParams.gravity), Eigen::Vector3d::Zero()); };
  for (const double t : {0.2, 1.0}) {
    const auto s = run(reading, t, Eigen::Isometry3d::Identity(), Eigen::Vector3d::Zero());
    EXPECT_NEAR(s.v_world_imu.x(), j * t * t / 2, 1e-4) << "t=" << t;
    EXPECT_NEAR(s.T_world_imu.translation().x(), j * t * t * t / 6, 1e-4) << "t=" << t;
  }
}

TEST(ImuPropagator, SetStateOlderThanTheTrimmedBufferGivesNothing) {
  ImuPropagatorParams params = long_params();
  params.max_buffer_duration = 0.1;
  ImuPropagator prop(params);
  prop.set_state(0.0, Eigen::Isometry3d::Identity(), Eigen::Vector3d::Zero(), ConstantBias());
  feed(prop, 0.0, 1.0, constant(kGravityReading, Eigen::Vector3d::Zero()));
  ASSERT_TRUE(prop.latest().has_value());
  // The samples around 0.5 are gone: the first buffered sample is 0.4 s after the state, a gap
  prop.set_state(0.5, Eigen::Isometry3d::Identity(), Eigen::Vector3d::Zero(), ConstantBias());
  EXPECT_FALSE(prop.latest().has_value());
  prop.set_state(0.95, Eigen::Isometry3d::Identity(), Eigen::Vector3d::Zero(), ConstantBias());
  EXPECT_TRUE(prop.latest().has_value());
}

TEST(ImuPropagator, FirstIntervalAveragesWithTheSampleBeforeTheState) {
  // Samples 0.98 (acc x 0) and then 1.01 and 1.02 (acc x 2) around the state at 1.0. Interval [1.0, 1.01] holds
  // the mean 1, interval [1.01, 1.02] holds 2: v = 1 * 0.01 + 2 * 0.01 = 0.03, p = 0.5 * 1e-4 + 0.01 * 0.01 + 1e-4
  ImuPropagator prop(long_params());
  prop.add_imu(0.98, kGravityReading, Eigen::Vector3d::Zero());
  prop.set_state(1.0, Eigen::Isometry3d::Identity(), Eigen::Vector3d::Zero(), ConstantBias());
  prop.add_imu(1.01, kGravityReading + Eigen::Vector3d(2, 0, 0), Eigen::Vector3d::Zero());
  ASSERT_TRUE(prop.latest().has_value());
  EXPECT_NEAR(prop.latest()->v_world_imu.x(), 0.01, 1e-12);
  EXPECT_NEAR(prop.latest()->T_world_imu.translation().x(), 5e-5, 1e-12);
  prop.add_imu(1.02, kGravityReading + Eigen::Vector3d(2, 0, 0), Eigen::Vector3d::Zero());
  EXPECT_NEAR(prop.latest()->v_world_imu.x(), 0.03, 1e-12);
  EXPECT_NEAR(prop.latest()->T_world_imu.translation().x(), 2.5e-4, 1e-12);
}

TEST(ImuPropagator, NoOutputBeyondTheMaxPropagationDuration) {
  ImuPropagator prop;  // 0.5 s
  prop.set_state(0.0, Eigen::Isometry3d::Identity(), Eigen::Vector3d::Zero(), ConstantBias());
  feed(prop, 0.0, 0.5, constant(kGravityReading, Eigen::Vector3d::Zero()));
  ASSERT_TRUE(prop.latest().has_value());
  EXPECT_NEAR(prop.latest()->stamp, 0.5, 1e-9);
  feed(prop, 0.5, 0.6, constant(kGravityReading, Eigen::Vector3d::Zero()));
  EXPECT_FALSE(prop.latest().has_value());
  // A new state resumes; one that is still within the duration of the newest sample also re-propagates
  prop.set_state(0.55, Eigen::Isometry3d::Identity(), Eigen::Vector3d::Zero(), ConstantBias());
  ASSERT_TRUE(prop.latest().has_value());
  EXPECT_NEAR(prop.latest()->stamp, 0.6, 1e-9);
  prop.set_state(0.05, Eigen::Isometry3d::Identity(), Eigen::Vector3d::Zero(), ConstantBias());
  EXPECT_FALSE(prop.latest().has_value());
}

TEST(ImuPropagator, DefaultGravityIsGlimsAndTheSyntheticSensors) {
  // GLIM calls PreintegrationParams::MakeSharedU() without an argument: 9.81
  EXPECT_EQ(ImuPropagatorParams().gravity, 9.81);
}

TEST(ImuPropagator, InvalidParamsAreRejected) {
  const double bad_values[] = {0.0, -1.0, std::nan(""), std::numeric_limits<double>::infinity()};
  EXPECT_NO_THROW(ImuPropagator{ImuPropagatorParams()});
  for (const double bad : bad_values) {
    ImuPropagatorParams p;
    p.gravity = bad;
    EXPECT_THROW(ImuPropagator{p}, std::invalid_argument) << bad;
    p = ImuPropagatorParams();
    p.max_buffer_duration = bad;
    EXPECT_THROW(ImuPropagator{p}, std::invalid_argument) << bad;
    p = ImuPropagatorParams();
    p.max_sample_gap = bad;
    EXPECT_THROW(ImuPropagator{p}, std::invalid_argument) << bad;
    p = ImuPropagatorParams();
    p.max_propagation_duration = bad;
    EXPECT_THROW(ImuPropagator{p}, std::invalid_argument) << bad;
  }
}
