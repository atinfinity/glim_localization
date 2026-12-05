// Copyright (c) 2026 atinfinity
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

// In-process test of ImuRateOdometry with synthetic samples and frames, closed forms. No bag.
#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "glim_localization_msgs/msg/localization_status.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "tf2_msgs/msg/tf_message.hpp"

#include "glim_localization_ros2/imu_rate_odometry.hpp"

namespace
{

using glim_localization_ros2::ImuRateOdometry;
using glim_localization_ros2::ImuRateOdometryParams;
using StatusMsg = glim_localization_msgs::msg::LocalizationStatus;
using namespace std::chrono_literals;

constexpr double kG = 9.81;
constexpr double kDt = 0.01;  // 100 Hz
constexpr double kTol = 1e-9;
using Vector6 = Eigen::Matrix<double, 6, 1>;

int64_t key(const builtin_interfaces::msg::Time & t)
{
  return static_cast<int64_t>(t.sec) * 1000000000LL + t.nanosec;
}

// Same conversion as the class's, so that a test can name the stamp of a sample
int64_t stamp_key(double stamp)
{
  const double sec = std::floor(stamp);
  return static_cast<int64_t>(sec) * 1000000000LL +
         static_cast<int64_t>(std::min(std::round((stamp - sec) * 1e9), 999999999.0));
}

Eigen::Isometry3d to_eigen(const geometry_msgs::msg::Pose & p)
{
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.linear() = Eigen::Quaterniond(p.orientation.w, p.orientation.x, p.orientation.y,
      p.orientation.z).normalized().toRotationMatrix();
  T.translation() = Eigen::Vector3d(p.position.x, p.position.y, p.position.z);
  return T;
}

Eigen::Isometry3d to_eigen(const geometry_msgs::msg::Transform & t)
{
  geometry_msgs::msg::Pose p;
  p.position.x = t.translation.x;
  p.position.y = t.translation.y;
  p.position.z = t.translation.z;
  p.orientation = t.rotation;
  return to_eigen(p);
}

Eigen::Isometry3d make_pose(const Eigen::Vector3d & p, double yaw)
{
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.linear() = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  T.translation() = p;
  return T;
}

/// Rotated base frame with a lever arm: the IMU is 0.3 m ahead of and 0.2 m above the base
Eigen::Isometry3d make_T_base_imu()
{
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.linear() = (Eigen::AngleAxisd(0.4, Eigen::Vector3d::UnitZ()) *
    Eigen::AngleAxisd(-0.2, Eigen::Vector3d::UnitY()) *
    Eigen::AngleAxisd(0.1, Eigen::Vector3d::UnitX())).toRotationMatrix();
  T.translation() = Eigen::Vector3d(0.3, -0.1, 0.2);
  return T;
}

double pose_step(const Eigen::Isometry3d & a, const Eigen::Isometry3d & b)
{
  const Eigen::Isometry3d d = a.inverse() * b;
  return std::max(d.translation().norm(), Eigen::AngleAxisd(d.rotation()).angle());
}

const Vector6 kNoBias = Vector6::Zero();
const Eigen::Vector3d kRestAcc(0.0, 0.0, kG);

/// Hosts the class under test plus an observer, in one executor.
class Fixture {
public:
  explicit Fixture(
    const ImuRateOdometryParams & params, const std::string & name = "imu_rate_test")
  {
    node_ = std::make_shared<rclcpp::Node>(name);
    observer_ = std::make_shared<rclcpp::Node>(name + "_observer");
    executor_.add_node(node_);
    executor_.add_node(observer_);
    tf_sub_ = observer_->create_subscription<tf2_msgs::msg::TFMessage>("/tf", rclcpp::QoS(1000),
        [this](tf2_msgs::msg::TFMessage::ConstSharedPtr msg) {
          for (const auto & t : msg->transforms) {
            transforms.push_back(t);
          }
    });
    odometry_sub_ = observer_->create_subscription<nav_msgs::msg::Odometry>(
      "/" + name + "/odometry_imu", rclcpp::QoS(1000),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {odometries.push_back(*msg);});
    odom = std::make_unique<ImuRateOdometry>(*node_, params);
    EXPECT_TRUE(spin_until([&] {
        return node_->count_subscribers("/" + name + "/odometry_imu") >= 1 &&
               (!params.publish_odom_base || node_->count_subscribers("/tf") >= 1);
    })) << "discovery timed out";
    spin_for(200ms);
  }

  ~Fixture()
  {
    executor_.remove_node(node_);
    executor_.remove_node(observer_);
  }

  template<typename Predicate>
  bool spin_until(Predicate done, std::chrono::milliseconds timeout = 10s)
  {
    const auto end = std::chrono::steady_clock::now() + timeout;
    while (!done()) {
      if (std::chrono::steady_clock::now() > end) {
        return false;
      }
      executor_.spin_some(10ms);
    }
    return true;
  }

  void spin_for(std::chrono::milliseconds duration)
  {
    const auto end = std::chrono::steady_clock::now() + duration;
    while (std::chrono::steady_clock::now() < end) {
      executor_.spin_some(10ms);
    }
  }

  /// Let everything published so far arrive: a marker transform (a frame pair that is not ours)
  /// travels the same /tf path, but odometries use another topic, so wait for the counts
  bool wait_odometries(size_t n) {return spin_until([&] {return odometries.size() >= n;});}
  bool wait_odom_base(size_t n) {return spin_until([&] {return count_odom_base() >= n;});}

  size_t count_odom_base() const
  {
    size_t n = 0;
    for (const auto & t : transforms) {
      n += t.header.frame_id == "odom" && t.child_frame_id == "base_link";
    }
    return n;
  }

  /// odom->base transforms in the order received
  std::vector<geometry_msgs::msg::TransformStamped> odom_base() const
  {
    std::vector<geometry_msgs::msg::TransformStamped> out;
    for (const auto & t : transforms) {
      if (t.header.frame_id == "odom" && t.child_frame_id == "base_link") {
        out.push_back(t);
      }
    }
    return out;
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp::Node::SharedPtr observer_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::unique_ptr<ImuRateOdometry> odom;
  std::vector<geometry_msgs::msg::TransformStamped> transforms;
  std::vector<nav_msgs::msg::Odometry> odometries;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_sub_;
};

ImuRateOdometryParams base_params()
{
  ImuRateOdometryParams p;
  p.T_base_imu = make_T_base_imu();
  p.pose_covariance_diagonal = {0.1, 0.2, 0.3, 0.01, 0.02, 0.03};
  p.twist_covariance_diagonal = {0.4, 0.5, 0.6, 0.04, 0.05, 0.06};
  p.degraded_covariance_scale = 4.0;
  return p;
}

/// Samples at 100 Hz from `first` to `last` (inclusive, by index k: stamp = origin + k * kDt) that
/// all read the same acc and gyro. Returns the number that were published.
size_t feed(
  ImuRateOdometry & odom, double origin, int first, int last, const Eigen::Vector3d & acc,
  const Eigen::Vector3d & gyro = Eigen::Vector3d::Zero())
{
  size_t published = 0;
  for (int k = first; k <= last; ++k) {
    published += odom.on_imu(origin + k * kDt, acc, gyro) ? 1 : 0;
  }
  return published;
}

constexpr double kT0 = 100.0;

}  // namespace

// 1. At rest: N samples give N messages and N odom->base at the sample stamps, with the pose of
// the frame; none at the frame stamp
TEST(ImuRateOdometry, RestPublishesPerSampleAtSampleStamps)
{
  Fixture f(base_params());
  const Eigen::Isometry3d T_map_imu = make_pose(Eigen::Vector3d(1.0, 2.0, 0.5), 0.7);
  const Eigen::Isometry3d T_map_base = T_map_imu * make_T_base_imu().inverse();
  // The IMU z axis is the map z axis, so the specific force at rest is (0, 0, g)
  EXPECT_TRUE(f.odom->on_correction(kT0, T_map_imu, Eigen::Vector3d::Zero(), kNoBias,
    StatusMsg::TRACKING, false).isApprox(Eigen::Isometry3d::Identity(), 0.0));
  f.spin_for(100ms);
  EXPECT_TRUE(f.odometries.empty());
  EXPECT_EQ(f.count_odom_base(), 0u);

  // Samples before and at the frame stamp are buffered, not published
  EXPECT_EQ(feed(*f.odom, kT0, -5, 0, kRestAcc), 0u);
  constexpr int kN = 40;
  EXPECT_EQ(feed(*f.odom, kT0, 1, kN, kRestAcc), static_cast<size_t>(kN));
  ASSERT_TRUE(f.wait_odometries(kN));
  ASSERT_TRUE(f.wait_odom_base(kN));
  f.spin_for(100ms);
  ASSERT_EQ(f.odometries.size(), static_cast<size_t>(kN));
  ASSERT_EQ(f.count_odom_base(), static_cast<size_t>(kN));

  const auto tfs = f.odom_base();
  for (int k = 1; k <= kN; ++k) {
    const auto & msg = f.odometries[k - 1];
    EXPECT_EQ(key(msg.header.stamp), stamp_key(kT0 + k * kDt));
    EXPECT_EQ(key(tfs[k - 1].header.stamp), stamp_key(kT0 + k * kDt));
    EXPECT_EQ(msg.header.frame_id, "map");
    EXPECT_EQ(msg.child_frame_id, "base_link");
    EXPECT_LT(pose_step(to_eigen(msg.pose.pose), T_map_base), kTol) << k;
    EXPECT_LT(pose_step(to_eigen(tfs[k - 1].transform), T_map_base), kTol) << k;
    EXPECT_NEAR(msg.twist.twist.linear.x, 0.0, kTol);
    EXPECT_NEAR(msg.twist.twist.angular.z, 0.0, kTol);
  }
  for (const auto & msg : f.odometries) {
    EXPECT_NE(key(msg.header.stamp), stamp_key(kT0));
  }
  // map->odom is not ours
  for (const auto & t : f.transforms) {
    EXPECT_NE(t.header.frame_id, "map");
  }
}

// 2. Constant acceleration, rotated T_base_imu and a lever arm: the pose and the twist are the
// closed form
TEST(ImuRateOdometry, ConstantAccelerationPoseAndTwist)
{
  Fixture f(base_params());
  const Eigen::Isometry3d T_base_imu = make_T_base_imu();
  const double yaw0 = 0.7;
  const Eigen::Isometry3d T0 = make_pose(Eigen::Vector3d(1.0, 2.0, 0.5), yaw0);
  const Eigen::Vector3d v0(0.5, -0.3, 0.1);
  const Eigen::Vector3d a_map(0.8, -0.4, 0.2);  // acceleration over gravity compensation
  f.odom->on_correction(kT0, T0, v0, kNoBias, StatusMsg::TRACKING, false);
  // No rotation: specific force in the IMU frame = R^T (a + (0, 0, g))
  const Eigen::Vector3d acc = T0.rotation().transpose() * (a_map + Eigen::Vector3d(0, 0, kG));
  constexpr int kN = 30;
  EXPECT_EQ(feed(*f.odom, kT0, 1, kN, acc), static_cast<size_t>(kN));
  ASSERT_TRUE(f.wait_odometries(kN));
  for (int k = 1; k <= kN; ++k) {
    const double t = k * kDt;
    Eigen::Isometry3d T_map_imu = T0;
    T_map_imu.translation() = T0.translation() + v0 * t + 0.5 * a_map * t * t;
    const Eigen::Vector3d v = v0 + a_map * t;
    const auto & msg = f.odometries[k - 1];
    EXPECT_LT(pose_step(to_eigen(msg.pose.pose), T_map_imu * T_base_imu.inverse()), kTol) << k;
    const Eigen::Vector3d v_base = T_base_imu.rotation() * (T0.rotation().transpose() * v);
    EXPECT_NEAR(msg.twist.twist.linear.x, v_base.x(), kTol);
    EXPECT_NEAR(msg.twist.twist.linear.y, v_base.y(), kTol);
    EXPECT_NEAR(msg.twist.twist.linear.z, v_base.z(), kTol);
    EXPECT_NEAR(msg.twist.twist.angular.x, 0.0, kTol);
  }
}

// 2b. A constant yaw rate (about the vertical axis, so gravity compensation is exact) with a bias
// on the gyro: orientation and twist, whose linear part has the lever arm w x p
TEST(ImuRateOdometry, YawRateTwistWithLeverArmAndBias)
{
  Fixture f(base_params());
  const Eigen::Isometry3d T_base_imu = make_T_base_imu();
  const Eigen::Isometry3d T0 = make_pose(Eigen::Vector3d(1.0, 2.0, 0.5), 0.7);
  const Eigen::Vector3d v0(0.5, -0.3, 0.0);
  const double rate = 0.6;
  Vector6 bias = Vector6::Zero();
  bias << 0.05, -0.02, 0.01, 0.0, 0.0, 0.04;  // acc, gyro
  f.odom->on_correction(kT0, T0, v0, bias, StatusMsg::TRACKING, false);
  // The sensor reads the true value plus the bias
  const Eigen::Vector3d gyro = Eigen::Vector3d(0, 0, rate) + bias.tail<3>();
  const Eigen::Vector3d acc = kRestAcc + bias.head<3>();
  constexpr int kN = 30;
  EXPECT_EQ(feed(*f.odom, kT0, 1, kN, acc, gyro), static_cast<size_t>(kN));
  ASSERT_TRUE(f.wait_odometries(kN));
  for (int k = 1; k <= kN; ++k) {
    const double t = k * kDt;
    Eigen::Isometry3d T = T0;
    T.linear() = Eigen::AngleAxisd(rate * t, Eigen::Vector3d::UnitZ()).toRotationMatrix() *
      T0.rotation();
    T.translation() = T0.translation() + v0 * t;
    const auto & msg = f.odometries[k - 1];
    EXPECT_LT(pose_step(to_eigen(msg.pose.pose), T * T_base_imu.inverse()), kTol) << k;
    const Eigen::Vector3d w(0, 0, rate);
    const Eigen::Vector3d p = T_base_imu.inverse().translation();
    const Eigen::Vector3d v_base = T_base_imu.rotation() *
      (T.rotation().transpose() * v0 + w.cross(p));
    const Eigen::Vector3d w_base = T_base_imu.rotation() * w;
    EXPECT_NEAR(msg.twist.twist.linear.x, v_base.x(), kTol);
    EXPECT_NEAR(msg.twist.twist.linear.y, v_base.y(), kTol);
    EXPECT_NEAR(msg.twist.twist.linear.z, v_base.z(), kTol);
    EXPECT_NEAR(msg.twist.twist.angular.x, w_base.x(), kTol);
    EXPECT_NEAR(msg.twist.twist.angular.y, w_base.y(), kTol);
    EXPECT_NEAR(msg.twist.twist.angular.z, w_base.z(), kTol);
  }
  // Independent of the formula above: the central difference of the published base positions,
  // in the base frame, pins the sign and frame of the lever arm
  for (int k = 2; k < kN; ++k) {
    const Eigen::Isometry3d prev = to_eigen(f.odometries[k - 2].pose.pose);
    const Eigen::Isometry3d cur = to_eigen(f.odometries[k - 1].pose.pose);
    const Eigen::Isometry3d next = to_eigen(f.odometries[k].pose.pose);
    const Eigen::Vector3d fd =
      cur.rotation().transpose() * (next.translation() - prev.translation()) / (2.0 * kDt);
    const auto & linear = f.odometries[k - 1].twist.twist.linear;
    EXPECT_NEAR(linear.x, fd.x(), 1e-5) << k;
    EXPECT_NEAR(linear.y, fd.y(), 1e-5) << k;
    EXPECT_NEAR(linear.z, fd.z(), 1e-5) << k;
  }
}

/// A moving state: 1 m/s along map x at constant velocity (the IMU z axis is the map z axis)
void correct_moving(ImuRateOdometry & odom, double stamp, double x, uint8_t state, bool reanchor)
{
  // Overwritten in the caller's variable by the return value when it needs A
  odom.on_correction(stamp, make_pose(Eigen::Vector3d(x, 0.0, 0.5), 0.0),
    Eigen::Vector3d(1.0, 0.0, 0.0), kNoBias, state, reanchor);
}

// 3. inverse(A) * odom->base = ~/odometry_imu for every sample, also after an external reset
TEST(ImuRateOdometry, ComposesToOdometryAlsoAfterExternalReset)
{
  Fixture f(base_params());
  f.odom->on_correction(kT0, make_pose(Eigen::Vector3d(0, 0, 0.5), 0.0),
    Eigen::Vector3d(1, 0, 0), kNoBias, StatusMsg::TRACKING, false);
  EXPECT_EQ(feed(*f.odom, kT0, 1, 20, kRestAcc), 20u);
  // Reset: the new pose is far away and turned
  f.odom->suspend();
  const Eigen::Isometry3d A = f.odom->on_correction(kT0 + 0.15,
      make_pose(Eigen::Vector3d(-30.0, 8.0, 0.5), 1.2), Eigen::Vector3d(0.8, 0.2, 0.0), kNoBias,
      StatusMsg::TRACKING, true);
  EXPECT_GT(pose_step(A, Eigen::Isometry3d::Identity()), 1.0);
  EXPECT_EQ(feed(*f.odom, kT0, 21, 40, kRestAcc), 20u);
  ASSERT_TRUE(f.wait_odometries(40));
  ASSERT_TRUE(f.wait_odom_base(40));
  const auto tfs = f.odom_base();
  ASSERT_EQ(tfs.size(), 40u);
  for (size_t i = 0; i < 40; ++i) {
    const Eigen::Isometry3d a = i < 20 ? Eigen::Isometry3d::Identity() : A;
    EXPECT_LT(pose_step(a.inverse() * to_eigen(tfs[i].transform),
      to_eigen(f.odometries[i].pose.pose)), kTol) << i;
    EXPECT_EQ(key(tfs[i].header.stamp), key(f.odometries[i].header.stamp));
  }
}

// 4. External reset while moving at 1 m/s with the frame 0.15 s late, the new pose 5 m and 90 deg
// away: odom->base steps by at most one sample of motion, and nothing is sent between the reset and
// the next frame
TEST(ImuRateOdometry, ExternalResetStepIsOneSampleOfMotion)
{
  Fixture f(base_params());
  f.odom->on_correction(kT0, make_pose(Eigen::Vector3d(0, 0, 0.5), 0.0),
    Eigen::Vector3d(1, 0, 0), kNoBias, StatusMsg::TRACKING, false);
  EXPECT_EQ(feed(*f.odom, kT0, 1, 30, kRestAcc), 30u);
  f.odom->suspend();
  // Samples while suspended: nothing is published
  EXPECT_EQ(feed(*f.odom, kT0, 31, 35, kRestAcc), 0u);
  // The frame is 0.15 s late: it is from the stamp of sample 20, the samples run to 35
  const double frame_stamp = kT0 + 0.20;
  const Eigen::Isometry3d new_pose = make_pose(Eigen::Vector3d(0, 5.0, 0.5), M_PI / 2);
  const Eigen::Vector3d new_v(0.0, 1.0, 0.0);  // 1 m/s along the new x axis: map y
  f.odom->on_correction(frame_stamp, new_pose, new_v, kNoBias, StatusMsg::TRACKING, true);
  EXPECT_EQ(feed(*f.odom, kT0, 36, 50, kRestAcc), 15u);
  ASSERT_TRUE(f.wait_odom_base(45));
  f.spin_for(100ms);
  const auto tfs = f.odom_base();
  ASSERT_EQ(tfs.size(), 45u);
  // Nothing at the stamps of samples 31..35 (suspended)
  for (const auto & t : tfs) {
    for (int k = 31; k <= 35; ++k) {
      EXPECT_NE(key(t.header.stamp), stamp_key(kT0 + k * kDt));
    }
  }
  // The last sample before the reset (30) to the first after (36). The new state is propagated to
  // the newest sample (35) and A is set against it, so sample 36 is one interval of 1 m/s after
  // the held value: 0.01 m, not the speed times the latency
  const Eigen::Isometry3d before = to_eigen(tfs[29].transform);
  EXPECT_EQ(key(tfs[29].header.stamp), stamp_key(kT0 + 0.30));
  EXPECT_EQ(key(tfs[30].header.stamp), stamp_key(kT0 + 0.36));
  const Eigen::Isometry3d after = to_eigen(tfs[30].transform);
  EXPECT_LE(pose_step(before, after), 0.01 + kTol);
  // The sample after the first one is exactly one interval later (no step)
  EXPECT_NEAR(pose_step(to_eigen(tfs[30].transform), to_eigen(tfs[31].transform)), 0.01, 1e-9);
}

// 5. A correction that moves the pose by 0.1 m: the next sample steps by 0.1 m (not smoothed), and
// nothing is published at the correction itself
TEST(ImuRateOdometry, CorrectionOffsetShowsAtNextSampleNotSmoothed)
{
  Fixture f(base_params());
  const Eigen::Isometry3d T_base_imu = make_T_base_imu();
  correct_moving(*f.odom, kT0, 0.0, StatusMsg::TRACKING, false);
  EXPECT_EQ(feed(*f.odom, kT0, 1, 50, kRestAcc), 50u);
  ASSERT_TRUE(f.wait_odometries(50));
  f.spin_for(100ms);
  const size_t before = f.odometries.size();
  // The frame of 0.30 s arrives at 0.50 s and is 0.1 m ahead of the prediction (x = 0.3)
  const Eigen::Isometry3d A = f.odom->on_correction(kT0 + 0.30,
      make_pose(Eigen::Vector3d(0.4, 0.0, 0.5), 0.0), Eigen::Vector3d(1, 0, 0), kNoBias,
      StatusMsg::TRACKING, false);
  EXPECT_TRUE(A.isApprox(Eigen::Isometry3d::Identity(), 0.0));
  f.spin_for(200ms);
  EXPECT_EQ(f.odometries.size(), before);  // nothing at the correction
  EXPECT_EQ(feed(*f.odom, kT0, 51, 52, kRestAcc), 2u);
  ASSERT_TRUE(f.wait_odometries(52));
  const Eigen::Isometry3d R = T_base_imu.inverse();
  const auto x_of = [&](size_t i) {
      return (to_eigen(f.odometries[i].pose.pose) * R.inverse()).translation().x();
    };
  // Prediction at 0.50 was 0.50, at 0.51 the corrected line is 0.4 + 0.21 = 0.61 (a step of 0.1)
  EXPECT_NEAR(x_of(49), 0.50, kTol);
  EXPECT_NEAR(x_of(50), 0.61, kTol);
  EXPECT_NEAR(x_of(51), 0.62, kTol);
  EXPECT_NEAR(x_of(50) - x_of(49) - 0.01, 0.1, kTol);
}

// 6. LOST: TF only. INITIALIZING and DEGRADED: both, covariance scaled
TEST(ImuRateOdometry, StateGateAndCovariance)
{
  Fixture f(base_params());
  int k = 0;
  const auto run = [&](uint8_t state) {
      correct_moving(*f.odom, kT0 + k * kDt, 0.0, state, false);
      const int first = k + 1;
      EXPECT_EQ(feed(*f.odom, kT0, first, first + 4, kRestAcc), 5u);
      k += 5;
    };
  run(StatusMsg::TRACKING);
  run(StatusMsg::INITIALIZING);
  run(StatusMsg::DEGRADED);
  run(StatusMsg::LOST);
  run(StatusMsg::TRACKING);
  ASSERT_TRUE(f.wait_odom_base(25));
  ASSERT_TRUE(f.wait_odometries(20));
  f.spin_for(100ms);
  EXPECT_EQ(f.count_odom_base(), 25u);
  ASSERT_EQ(f.odometries.size(), 20u);
  const auto check = [&](size_t first, double scale) {
      for (size_t i = first; i < first + 5; ++i) {
        const auto & c = f.odometries[i];
        EXPECT_NEAR(c.pose.covariance[0], 0.1 * scale, 1e-12);
        EXPECT_NEAR(c.pose.covariance[35], 0.03 * scale, 1e-12);
        EXPECT_NEAR(c.twist.covariance[0], 0.4 * scale, 1e-12);
        EXPECT_NEAR(c.twist.covariance[35], 0.06 * scale, 1e-12);
        EXPECT_EQ(c.pose.covariance[1], 0.0);
      }
    };
  check(0, 1.0);    // TRACKING
  check(5, 4.0);    // INITIALIZING
  check(10, 4.0);   // DEGRADED
  check(15, 1.0);   // TRACKING again; the LOST samples published nothing
  // The 5 LOST samples (stamps of k = 16..20) are in the TF but not in the topic
  for (int s = 16; s <= 20; ++s) {
    for (const auto & msg : f.odometries) {
      EXPECT_NE(key(msg.header.stamp), stamp_key(kT0 + s * kDt));
    }
  }
}

// 7. A gap of 0.06 s and the expiry beyond 0.5 s are silent until the next frame, and a late frame
// gives the in-order result
TEST(ImuRateOdometry, GapAndExpiryAreSilentUntilNextFrame)
{
  auto params = base_params();
  Fixture f(params);
  const Eigen::Isometry3d R = make_T_base_imu().inverse();
  const auto x_of = [&](size_t i) {
      return (to_eigen(f.odometries[i].pose.pose) * R.inverse()).translation().x();
    };
  correct_moving(*f.odom, kT0, 0.0, StatusMsg::TRACKING, false);
  EXPECT_EQ(feed(*f.odom, kT0, 1, 10, kRestAcc), 10u);
  // Gap: the sample at 0.16 is 0.06 s after the one at 0.10
  EXPECT_FALSE(f.odom->on_imu(kT0 + 0.16, kRestAcc, Eigen::Vector3d::Zero()));
  EXPECT_EQ(feed(*f.odom, kT0, 17, 30, kRestAcc), 0u);
  // The frame after the gap (stamp 0.25, x = 0.25) resumes at the next sample
  correct_moving(*f.odom, kT0 + 0.25, 0.25, StatusMsg::TRACKING, false);
  EXPECT_EQ(feed(*f.odom, kT0, 31, 32, kRestAcc), 2u);
  // Expiry: samples up to 0.74, then 0.76 is more than 0.5 s after the state (0.25)
  EXPECT_EQ(feed(*f.odom, kT0, 33, 74, kRestAcc), 42u);
  EXPECT_EQ(feed(*f.odom, kT0, 76, 80, kRestAcc), 0u);
  // A late frame (stamp 0.55, 0.25 s old) restarts the output: the next sample is the in-order one
  correct_moving(*f.odom, kT0 + 0.55, 0.55, StatusMsg::TRACKING, false);
  EXPECT_EQ(feed(*f.odom, kT0, 81, 82, kRestAcc), 2u);
  const size_t expected = 10 + 2 + 42 + 2;
  ASSERT_TRUE(f.wait_odometries(expected));
  f.spin_for(100ms);
  ASSERT_EQ(f.odometries.size(), expected);
  // After the gap: the sample at 0.31 is 0.25 + 0.06 away from x = 0.25
  EXPECT_NEAR(x_of(10), 0.25 + 0.06, kTol);
  EXPECT_EQ(key(f.odometries[10].header.stamp), stamp_key(kT0 + 0.31));
  // After the late frame: x = 0.55 + (0.81 - 0.55) = 0.81, as if it had arrived in order
  EXPECT_NEAR(x_of(expected - 2), 0.81, kTol);
  EXPECT_NEAR(x_of(expected - 1), 0.82, kTol);
  EXPECT_EQ(key(f.odometries[expected - 3].header.stamp), stamp_key(kT0 + 0.74));
}

// 7b. max_propagation is the configured value, not the propagator default
TEST(ImuRateOdometry, MaxPropagationIsConfigurable)
{
  auto params = base_params();
  params.max_propagation = 0.2;
  Fixture f(params);
  correct_moving(*f.odom, kT0, 0.0, StatusMsg::TRACKING, false);
  EXPECT_EQ(feed(*f.odom, kT0, 1, 19, kRestAcc), 19u);
  EXPECT_EQ(feed(*f.odom, kT0, 22, 30, kRestAcc), 0u);
}

// 7c. A clock that steps back (a bag replayed): the sample more than 2 s older than the newest is
// accepted and clears the propagation; nothing is published until the next correction, then the
// stamps increase from the new time base
TEST(ImuRateOdometry, ClockStepBackClearsUntilNextCorrection)
{
  Fixture f(base_params());
  correct_moving(*f.odom, kT0, 0.0, StatusMsg::TRACKING, false);
  EXPECT_EQ(feed(*f.odom, kT0, 1, 10, kRestAcc), 10u);
  const double t1 = kT0 - 50.0;
  EXPECT_FALSE(f.odom->on_imu(t1, kRestAcc, Eigen::Vector3d::Zero()));
  EXPECT_EQ(feed(*f.odom, t1, 1, 5, kRestAcc), 0u);
  correct_moving(*f.odom, t1 + 0.05, 0.0, StatusMsg::TRACKING, false);
  EXPECT_EQ(feed(*f.odom, t1, 6, 10, kRestAcc), 5u);
  ASSERT_TRUE(f.wait_odometries(15));
  f.spin_for(100ms);
  ASSERT_EQ(f.odometries.size(), 15u);
  EXPECT_EQ(key(f.odometries[9].header.stamp), stamp_key(kT0 + 0.10));
  EXPECT_EQ(key(f.odometries[10].header.stamp), stamp_key(t1 + 0.06));
  for (size_t i = 11; i < 15; ++i) {
    EXPECT_GT(key(f.odometries[i].header.stamp), key(f.odometries[i - 1].header.stamp));
  }
}

// 8. An IMU_GAP reset (suspend, no re-anchor) leaves A bit-identical. With publish_odom_base off
// (none, external_odom) the topic is published and no odom->base is sent
TEST(ImuRateOdometry, ImuGapResetKeepsAnchor)
{
  Fixture f(base_params());
  const Eigen::Isometry3d A1 = f.odom->on_correction(kT0,
      make_pose(Eigen::Vector3d(0, 0, 0.5), 0.3), Eigen::Vector3d(1, 0, 0), kNoBias,
      StatusMsg::TRACKING, false);
  feed(*f.odom, kT0, 1, 10, kRestAcc);
  // An external reset first, so that A is not the identity
  f.odom->suspend();
  const Eigen::Isometry3d A2 = f.odom->on_correction(kT0 + 0.1,
      make_pose(Eigen::Vector3d(7, 3, 0.5), 1.1), Eigen::Vector3d(1, 0, 0), kNoBias,
      StatusMsg::TRACKING, true);
  EXPECT_NE(A2.matrix(), A1.matrix());
  feed(*f.odom, kT0, 11, 20, kRestAcc);
  f.odom->suspend();  // IMU_GAP
  const Eigen::Isometry3d A3 = f.odom->on_correction(kT0 + 0.2,
      make_pose(Eigen::Vector3d(9, 1, 0.5), 2.0), Eigen::Vector3d(1, 0, 0), kNoBias,
      StatusMsg::TRACKING, false);
  EXPECT_EQ(A3.matrix(), A2.matrix());
  EXPECT_EQ(f.odom->anchor().matrix(), A2.matrix());
}

TEST(ImuRateOdometry, NoOdomBaseWhenNotRequested)
{
  auto params = base_params();
  params.publish_odom_base = false;
  Fixture f(params);
  correct_moving(*f.odom, kT0, 0.0, StatusMsg::TRACKING, false);
  EXPECT_EQ(feed(*f.odom, kT0, 1, 10, kRestAcc), 10u);
  ASSERT_TRUE(f.wait_odometries(10));
  f.spin_for(200ms);
  EXPECT_TRUE(f.transforms.empty());
}

TEST(ImuRateOdometry, InvalidParametersAreRejected)
{
  auto node = std::make_shared<rclcpp::Node>("imu_rate_invalid");
  const auto make = [&](const std::function<void(ImuRateOdometryParams &)> & edit) {
      auto p = base_params();
      edit(p);
      ImuRateOdometry odom(*node, p);
    };
  EXPECT_NO_THROW(make([](auto &) {}));
  EXPECT_THROW(make([](auto & p) {p.max_propagation = 0.0;}), std::invalid_argument);
  EXPECT_THROW(make([](auto & p) {p.max_propagation = 2.5;}), std::invalid_argument);
  EXPECT_THROW(make([](auto & p) {p.max_propagation = std::nan("");}), std::invalid_argument);
  EXPECT_THROW(make([](auto & p) {p.base_frame = "";}), std::invalid_argument);
  EXPECT_THROW(make([](auto & p) {p.degraded_covariance_scale = 0.5;}), std::invalid_argument);
  EXPECT_THROW(make([](auto & p) {p.twist_covariance_diagonal[2] = -1.0;}), std::invalid_argument);
}

// 11. Samples from one thread, frames and suspensions from another: stamps strictly increase, no
// deadlock (smoke)
TEST(ImuRateOdometry, TwoThreadsKeepStampsIncreasing)
{
  Fixture f(base_params());
  constexpr int kN = 600;
  std::atomic<int> sample_index{0};
  std::atomic<bool> done{false};
  std::thread samples([&] {
      for (int k = 1; k <= kN; ++k) {
        f.odom->on_imu(kT0 + k * kDt, kRestAcc, Eigen::Vector3d::Zero());
        sample_index = k;
        if (k % 20 == 0) {
          std::this_thread::sleep_for(1ms);
        }
      }
      done = true;
    });
  std::thread frames([&] {
      int n = 0;
      while (!done) {
        const int k = sample_index.load();
        // A frame a few samples old; every 7th is an external reset
        const double stamp = kT0 + std::max(k - 8, 1) * kDt;
        const bool reset = ++n % 7 == 0;
        if (reset) {
          f.odom->suspend();
        }
        f.odom->on_correction(stamp, make_pose(Eigen::Vector3d(0.01 * k, 0, 0.5), 0.0),
          Eigen::Vector3d(1, 0, 0), kNoBias, StatusMsg::TRACKING, reset);
        std::this_thread::sleep_for(2ms);
      }
    });
  samples.join();
  frames.join();
  f.spin_for(500ms);
  ASSERT_GT(f.odometries.size(), 10u);
  for (size_t i = 1; i < f.odometries.size(); ++i) {
    EXPECT_GT(key(f.odometries[i].header.stamp), key(f.odometries[i - 1].header.stamp)) << i;
  }
  const auto tfs = f.odom_base();
  ASSERT_GT(tfs.size(), 10u);
  for (size_t i = 1; i < tfs.size(); ++i) {
    EXPECT_GT(key(tfs[i].header.stamp), key(tfs[i - 1].header.stamp)) << i;
  }
}

// 12. Cost of one on_imu call that publishes (the topic and odom->base), printed, not asserted.
// 100 blocks of 40 samples, each after a correction (so that the output stays on); the observer
// is spun between the blocks, outside the timing
TEST(ImuRateOdometry, PerSampleCostIsPrinted)
{
  Fixture f(base_params());
  std::vector<double> ns;
  for (int block = 0; block < 100; ++block) {
    const double origin = kT0 + block * 0.4;
    correct_moving(*f.odom, origin, 0.0, StatusMsg::TRACKING, false);
    for (int k = 1; k <= 40; ++k) {
      const auto t0 = std::chrono::steady_clock::now();
      const bool published = f.odom->on_imu(origin + k * kDt, kRestAcc, Eigen::Vector3d::Zero());
      const auto t1 = std::chrono::steady_clock::now();
      EXPECT_TRUE(published);
      ns.push_back(std::chrono::duration<double, std::nano>(t1 - t0).count());
    }
    f.spin_for(20ms);
  }
  std::sort(ns.begin(), ns.end());
  double sum = 0.0;
  for (const double v : ns) {
    sum += v;
  }
  std::printf(
    "IMU_RATE_COST: on_imu with publishing, %zu calls: mean %.1f us, median %.1f us, p95 %.1f us, "
    "p99 %.1f us, max %.1f us\n", ns.size(), sum / ns.size() / 1e3, ns[ns.size() / 2] / 1e3,
    ns[ns.size() * 95 / 100] / 1e3, ns[ns.size() * 99 / 100] / 1e3, ns.back() / 1e3);
}

namespace
{

class RclcppEnvironment : public ::testing::Environment {
public:
  void SetUp() override {rclcpp::init(0, nullptr);}
  void TearDown() override {rclcpp::shutdown();}
};
const auto * const environment = ::testing::AddGlobalTestEnvironment(new RclcppEnvironment);

}  // namespace
