// Copyright (c) 2026 atinfinity
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

// In-process test of LocalizationPublisher with synthetic frames and one map jump. No bag, no
// display.
#include <gtest/gtest.h>

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstring>
#include <fstream>
#include <functional>
#include <limits>
#include <map>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "gtsam_points/types/point_cloud_cpu.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rosgraph_msgs/msg/clock.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "tf2_msgs/msg/tf_message.hpp"
#include "tf2_ros/transform_broadcaster.h"

#include "glim/util/config.hpp"
#include "glim_localization_ros2/estimate_bridge.hpp"
#include "glim_localization_ros2/localization_publisher.hpp"
#include "glim_localization_ros2/receive_times.hpp"

namespace
{

using glim_localization_ros2::FrameEstimate;
using glim_localization_ros2::LocalizationPublisher;
using glim_localization_ros2::LocalizationPublisherParams;
using glim_localization_ros2::ReceiveTimes;
using glim_localization_ros2::TfMode;
using StatusMsg = glim_localization_msgs::msg::LocalizationStatus;
using glim_localization::LocalizationState;
using glim_localization::ResetReason;
using namespace std::chrono_literals;

constexpr int kFrames = 20;
constexpr int kJumpAt = 10;
constexpr double kDt = 0.1;
constexpr double kStart = 100.0;

int64_t key(const builtin_interfaces::msg::Time & t)
{
  return static_cast<int64_t>(t.sec) * 1000000000LL + t.nanosec;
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

Eigen::Isometry3d make_pose(double x, double y, double yaw)
{
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.linear() = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  T.translation() = Eigen::Vector3d(x, y, 0.5);
  return T;
}

/// Moves at 1 m/s along x while turning. The map pose jumps by `jump` along x and y at frame
/// kJumpAt.
FrameEstimate make_frame(int k, double jump)
{
  FrameEstimate frame;
  frame.stamp = kStart + k * kDt;
  const double offset = k >= kJumpAt ? jump : 0.0;
  frame.T_map_imu = make_pose(k * kDt + offset, 2.0 * offset, 0.05 * k);
  frame.v_map_imu = Eigen::Vector3d(1.0, 0.0, 0.0);
  return frame;
}

FrameEstimate make_frame_at(
  double stamp, const Eigen::Isometry3d & T_map_imu,
  const Eigen::Vector3d & v = Eigen::Vector3d::Zero(),
  const Eigen::Vector3d & w = Eigen::Vector3d::Zero())
{
  FrameEstimate frame;
  frame.stamp = stamp;
  frame.T_map_imu = T_map_imu;
  frame.v_map_imu = v;
  frame.w_imu = w;
  return frame;
}

// Same conversion as the publisher's, so that a test can stamp a message at exactly a frame's stamp
builtin_interfaces::msg::Time to_msg(double stamp)
{
  builtin_interfaces::msg::Time msg;
  const double sec = std::floor(stamp);
  msg.sec = static_cast<int32_t>(sec);
  msg.nanosec = static_cast<uint32_t>(std::min(std::round((stamp - sec) * 1e9), 999999999.0));
  return msg;
}

/// Translation difference and rotation angle between two poses, whichever is larger
double pose_step(const Eigen::Isometry3d & a, const Eigen::Isometry3d & b)
{
  const Eigen::Isometry3d d = a.inverse() * b;
  return std::max(d.translation().norm(), Eigen::AngleAxisd(d.rotation()).angle());
}

/// The state of the frame of a status, as the core hands it out before the status (#325)
glim_localization::LocalizationFrameState state_of(
  const glim_localization::LocalizationStatus & status)
{
  glim_localization::LocalizationFrameState state;
  state.state = status.state;
  state.stamp = status.stamp;
  state.frame_id = status.frame_id;
  state.processing_time = status.processing_time;
  state.state_time = status.processing_time;
  return state;
}

/// What the core hands out for a status: the state of the frame first (an estimated frame only),
/// then the status
void deliver(
  LocalizationPublisher & publisher,
  const glim_localization::LocalizationStatus & status)
{
  if (status.frame_id >= 0) {
    publisher.on_frame_state(state_of(status));
  }
  publisher.on_status(status);
}

/// Hosts the publisher under test plus an observer, in one executor.
class Fixture {
public:
  explicit Fixture(
    const LocalizationPublisherParams & params,
    const std::string & name = "publisher_test",
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  {
    node_ = std::make_shared<rclcpp::Node>(name, options);
    // The node's receipt table, as the R2 node gives it: a test records a frame's receipt with
    // receive() (feed_received() does it)
    LocalizationPublisherParams with_receipts = params;
    if (!with_receipts.receive_time_ns) {
      with_receipts.receive_time_ns = [this](double stamp) {return receive_times.take(stamp);};
    }
    observer_ = std::make_shared<rclcpp::Node>(name + "_observer");
    executor_.add_node(node_);
    executor_.add_node(observer_);
    tf_sub_ = observer_->create_subscription<tf2_msgs::msg::TFMessage>("/tf", rclcpp::QoS(100),
        [this](tf2_msgs::msg::TFMessage::ConstSharedPtr msg) {
          for (const auto & t : msg->transforms) {
            transforms.push_back(t);
          }
    });
    pose_sub_ = observer_->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/" + name + "/pose", rclcpp::QoS(100),
      [this](geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr msg) {
        poses.push_back(*msg);
      });
    odometry_sub_ = observer_->create_subscription<nav_msgs::msg::Odometry>(
      "/" + name + "/odometry", rclcpp::QoS(100),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {odometries.push_back(*msg);});
    imu_odometry_sub_ = observer_->create_subscription<nav_msgs::msg::Odometry>(
      "/" + name + "/odometry_imu", rclcpp::QoS(1000),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {imu_odometries.push_back(*msg);});
    status_sub_ = observer_->create_subscription<StatusMsg>("/" + name + "/status",
        rclcpp::QoS(100), [this](StatusMsg::ConstSharedPtr msg) {statuses.push_back(*msg);});
    diag_sub_ = observer_->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
      "/diagnostics", rclcpp::QoS(100),
      [this](diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr msg) {
        diagnostics.push_back(*msg);
      });
    publisher = std::make_unique<LocalizationPublisher>(*node_, with_receipts);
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

  /// Wait until the publisher's endpoints are matched with the observer, so that no message is lost
  void wait_for_discovery(size_t tf_subscribers)
  {
    const std::string base = std::string("/") + node_->get_name();
    ASSERT_TRUE(spin_until([&] {
        return node_->count_subscribers(base + "/pose") >= 1 &&
               node_->count_subscribers(base + "/status") >= 1 &&
               node_->count_subscribers(base + "/odometry") >= 1 &&
               node_->count_subscribers("/diagnostics") >= 1 &&
               node_->count_subscribers("/tf") >= tf_subscribers;
    })) << "discovery timed out";
    spin_for(200ms);
  }

  /// Subscribe to ~/aligned_points (not by default: the cloud is built only for a subscriber) and,
  /// with wait, wait until the publisher sees the subscription
  void subscribe_aligned_points(bool wait = true)
  {
    const std::string topic = std::string("/") + node_->get_name() + "/aligned_points";
    const auto on_cloud = [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
        aligned_points.push_back(*msg);
      };
    aligned_points_sub_ = observer_->create_subscription<sensor_msgs::msg::PointCloud2>(topic,
        rclcpp::SensorDataQoS(), on_cloud);
    if (!wait) {
      return;
    }
    ASSERT_TRUE(spin_until([&] {return node_->count_subscribers(topic) >= 1;}))
      << "discovery timed out";
    spin_for(200ms);
  }

  /// Find the transform for a frame pair at a stamp
  std::optional<Eigen::Isometry3d> find(
    const std::string & parent, const std::string & child,
    int64_t stamp) const
  {
    for (const auto & t : transforms) {
      if (t.header.frame_id == parent && t.child_frame_id == child &&
        key(t.header.stamp) == stamp)
      {
        return to_eigen(t.transform);
      }
    }
    return std::nullopt;
  }

  size_t count(const std::string & parent, const std::string & child) const
  {
    size_t n = 0;
    for (const auto & t : transforms) {
      n += t.header.frame_id == parent && t.child_frame_id == child;
    }
    return n;
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp::Node::SharedPtr observer_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::unique_ptr<LocalizationPublisher> publisher;
  std::vector<geometry_msgs::msg::TransformStamped> transforms;
  std::vector<geometry_msgs::msg::PoseWithCovarianceStamped> poses;
  std::vector<nav_msgs::msg::Odometry> odometries;
  std::vector<nav_msgs::msg::Odometry> imu_odometries;
  std::vector<StatusMsg> statuses;
  std::vector<sensor_msgs::msg::PointCloud2> aligned_points;
  int reset_count = 0;
  ResetReason reset_reason = ResetReason::NONE;
  int next_frame_id = 0;
  ReceiveTimes receive_times;

  /// The node clock [s] at which the cloud of the frame with this stamp was received
  void receive(double stamp, double clock_seconds)
  {
    receive_times.record(stamp, rclcpp::Time(to_msg(clock_seconds), RCL_ROS_TIME).nanoseconds());
  }

  /// feed() of a frame whose cloud was received at clock_seconds
  void feed_received(
    const FrameEstimate & frame, double clock_seconds,
    LocalizationState state = LocalizationState::TRACKING)
  {
    receive(frame.stamp, clock_seconds);
    feed(frame, state);
  }

  /// What the core does for a frame: the frame arrives first, then its state, then its status
  void feed(const FrameEstimate & frame, LocalizationState state = LocalizationState::TRACKING)
  {
    publisher->on_frame(frame);
    glim_localization::LocalizationStatus status;
    status.state = state;
    status.stamp = frame.stamp;
    status.frame_id = next_frame_id++;
    status.reset_count = reset_count;
    status.last_reset_reason = reset_reason;
    publisher->on_frame_state(state_of(status));
    publisher->on_status(status);
  }

  /// A reset as the core emits it: no frame, stamp = min_stamp = 0
  void reset(ResetReason reason)
  {
    ++reset_count;
    reset_reason = reason;
    glim_localization::LocalizationStatus status;
    status.reset_count = reset_count;
    status.last_reset_reason = reason;
    publisher->on_status(status);
  }
  std::vector<diagnostic_msgs::msg::DiagnosticArray> diagnostics;

private:
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr imu_odometry_sub_;
  rclcpp::Subscription<StatusMsg>::SharedPtr status_sub_;
  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr aligned_points_sub_;
};

/// A frame of make_frame with a few points in the IMU frame
FrameEstimate make_frame_with_points(int k)
{
  FrameEstimate frame = make_frame(k, 0.0);
  const std::vector<Eigen::Vector4d> points = {
    {1.0, 0.0, 0.0, 1.0}, {0.0, 2.0, 0.0, 1.0}, {0.0, 0.0, 3.0, 1.0}, {1.1, 0.1, 0.1, 1.0}};
  frame.points_imu = std::make_shared<gtsam_points::PointCloudCPU>(points);
  return frame;
}

/// The x, y, z of point i of a float32 x, y, z cloud
Eigen::Vector3d cloud_point(const sensor_msgs::msg::PointCloud2 & cloud, size_t i)
{
  Eigen::Vector3f p;
  std::memcpy(p.data(), &cloud.data[i * cloud.point_step], 3 * sizeof(float));
  return p.cast<double>();
}

glim_localization::LocalizationStatus frame_status(
  int k,
  glim_localization::LocalizationState state, int reset_count = 0)
{
  glim_localization::LocalizationStatus status;
  status.state = state;
  status.stamp = kStart + k * kDt;
  status.frame_id = k;
  status.reset_count = reset_count;
  return status;
}

LocalizationPublisherParams imu_params(TfMode mode = TfMode::INTERNAL_ODOM)
{
  LocalizationPublisherParams p;
  p.tf_mode = mode;
  p.publish_odometry_imu = true;
  p.pose_covariance_diagonal = {0.1, 0.2, 0.3, 0.01, 0.02, 0.03};
  p.twist_covariance_diagonal = {0.4, 0.5, 0.6, 0.04, 0.05, 0.06};
  p.degraded_covariance_scale = 4.0;
  return p;
}

/// The stamp of IMU sample k after the frame origin kStart
double imu_stamp(int k) {return kStart + k * 0.01;}

/// Discovery for a publisher with the IMU-rate output on
void prepare_imu(Fixture & f, size_t tf_subscribers = 1)
{
  f.wait_for_discovery(tf_subscribers);
  const std::string topic = std::string("/") + f.node_->get_name() + "/odometry_imu";
  ASSERT_TRUE(f.spin_until([&] {return f.node_->count_subscribers(topic) >= 1;}))
    << "discovery timed out";
  f.spin_for(200ms);
}

/// A raw sample at rest (specific force against gravity, no rotation)
bool feed_rest_sample(Fixture & f, int k)
{
  return f.publisher->imu_rate()->on_imu(imu_stamp(k), Eigen::Vector3d(0.0, 0.0, 9.81),
           Eigen::Vector3d::Zero());
}

std::vector<geometry_msgs::msg::TransformStamped> odom_base_of(const Fixture & f)
{
  std::vector<geometry_msgs::msg::TransformStamped> out;
  for (const auto & t : f.transforms) {
    if (t.header.frame_id == "odom" && t.child_frame_id == "base_link") {
      out.push_back(t);
    }
  }
  return out;
}

class RclcppEnvironment : public ::testing::Environment {
public:
  void SetUp() override {rclcpp::init(0, nullptr);}
  void TearDown() override {rclcpp::shutdown();}
};
const auto * const environment = ::testing::AddGlobalTestEnvironment(new RclcppEnvironment);

}  // namespace

TEST(TfMode, ParsesNames) {
  EXPECT_EQ(glim_localization_ros2::parse_tf_mode("internal_odom"), TfMode::INTERNAL_ODOM);
  EXPECT_EQ(glim_localization_ros2::parse_tf_mode("external_odom"), TfMode::EXTERNAL_ODOM);
  EXPECT_EQ(glim_localization_ros2::parse_tf_mode("none"), TfMode::NONE);
  EXPECT_THROW(glim_localization_ros2::parse_tf_mode("odom"), std::invalid_argument);
}

// odom->base has no jump across an external reset, and map->odom * odom->base is the pose at every
// frame.
TEST(LocalizationPublisher, InternalOdomHasNoOdomJumpAtAnExternalResetAndComposesToPose) {
  LocalizationPublisherParams params;
  params.tf_mode = TfMode::INTERNAL_ODOM;
  Fixture fixture(params);
  fixture.wait_for_discovery(1);

  for (int k = 0; k < kFrames; ++k) {
    if (k == kJumpAt) {
      fixture.reset(ResetReason::EXTERNAL);
    }
    fixture.feed(make_frame(k, 3.0));
  }
  ASSERT_TRUE(fixture.spin_until([&] {
      return fixture.poses.size() >= kFrames &&
             fixture.count("odom", "base_link") >= kFrames &&
             fixture.count("map", "odom") >= kFrames;
    }));
  ASSERT_EQ(fixture.poses.size(), static_cast<size_t>(kFrames));

  std::optional<Eigen::Isometry3d> previous_odom;
  double largest_odom_step = 0.0;
  double map_odom_step_at_jump = 0.0;
  std::optional<Eigen::Isometry3d> previous_map_odom;
  for (int k = 0; k < kFrames; ++k) {
    const auto stamp = key(fixture.poses[k].header.stamp);
    const auto map_odom = fixture.find("map", "odom", stamp);
    const auto odom_base = fixture.find("odom", "base_link", stamp);
    ASSERT_TRUE(map_odom && odom_base) << "frame " << k;
    const Eigen::Isometry3d composed = *map_odom * *odom_base;
    const Eigen::Isometry3d pose = to_eigen(fixture.poses[k].pose.pose);
    EXPECT_LT((composed.translation() - pose.translation()).norm(), 1e-6) << "frame " << k;
    EXPECT_LT(Eigen::Quaterniond(composed.rotation()).angularDistance(Eigen::Quaterniond(
      pose.rotation())), 1e-6) << "frame " << k;
    if (previous_odom) {
      largest_odom_step = std::max(largest_odom_step,
          (odom_base->translation() - previous_odom->translation()).norm());
    }
    if (previous_map_odom && k == kJumpAt) {
      map_odom_step_at_jump = (map_odom->translation() - previous_map_odom->translation()).norm();
    }
    previous_odom = odom_base;
    previous_map_odom = map_odom;
  }
  // 1 m/s at 10 Hz is 0.1 m per frame. The map pose jumps by 3 m x and 6 m y
  EXPECT_LT(largest_odom_step, 0.15);
  EXPECT_GT(map_odom_step_at_jump, 6.0);
}

// A small jump of an external reset is absorbed by map->odom too.
TEST(LocalizationPublisher, InternalOdomAbsorbsSmallJumpOfAnExternalReset) {
  LocalizationPublisherParams params;
  Fixture fixture(params);
  fixture.wait_for_discovery(1);

  for (int k = 0; k < kFrames; ++k) {
    if (k == kJumpAt) {
      fixture.reset(ResetReason::EXTERNAL);
    }
    fixture.feed(make_frame(k, 0.3));
  }
  ASSERT_TRUE(fixture.spin_until([&] {
      return fixture.poses.size() >= kFrames && fixture.count("odom", "base_link") >= kFrames;
    }));

  std::optional<Eigen::Isometry3d> previous;
  double largest_step = 0.0;
  for (int k = 0; k < kFrames; ++k) {
    const auto odom_base = fixture.find("odom", "base_link", key(fixture.poses[k].header.stamp));
    ASSERT_TRUE(odom_base);
    if (previous) {
      largest_step = std::max(largest_step,
          (odom_base->translation() - previous->translation()).norm());
    }
    previous = odom_base;
  }
  EXPECT_LT(largest_step, 0.15);
}

// map->odom = T_map_base * inv(T_odom_base) with an odom->base from someone else.
TEST(LocalizationPublisher, ExternalOdomUsesTheGivenOdomBase) {
  LocalizationPublisherParams params;
  params.tf_mode = TfMode::EXTERNAL_ODOM;
  Fixture fixture(params);
  auto fake_node = std::make_shared<rclcpp::Node>("fake_odom");
  fixture.executor_.add_node(fake_node);
  tf2_ros::TransformBroadcaster fake(fake_node);
  // The observer and the publisher's listener
  ASSERT_TRUE(fixture.spin_until([&] {return fake_node->count_subscribers("/tf") >= 2;}));
  fixture.wait_for_discovery(2);

  std::map<int, Eigen::Isometry3d> odom_base;
  for (int k = 0; k < kFrames; ++k) {
    const auto frame = make_frame(k, 3.0);
    // A wheel odometry that drifts from the map pose and never jumps
    odom_base[k] = make_pose(0.9 * k * kDt - 7.0, 0.01 * k, 0.04 * k - 1.0);
    geometry_msgs::msg::TransformStamped t;
    t.header.frame_id = "odom";
    t.child_frame_id = "base_link";
    t.header.stamp.sec = static_cast<int32_t>(std::floor(frame.stamp));
    t.header.stamp.nanosec = static_cast<uint32_t>(std::round((frame.stamp -
      std::floor(frame.stamp)) * 1e9));
    const Eigen::Quaterniond q(odom_base[k].rotation());
    t.transform.translation.x = odom_base[k].translation().x();
    t.transform.translation.y = odom_base[k].translation().y();
    t.transform.translation.z = odom_base[k].translation().z();
    t.transform.rotation.x = q.x();
    t.transform.rotation.y = q.y();
    t.transform.rotation.z = q.z();
    t.transform.rotation.w = q.w();
    fake.sendTransform(t);
    const tf2::TimePoint tp(std::chrono::nanoseconds(key(t.header.stamp)));
    ASSERT_TRUE(fixture.spin_until([&] {
        return fixture.publisher->tf_buffer()->canTransform("odom", "base_link", tp);
      }))
      << "frame " << k;
    fixture.feed(frame);
  }
  ASSERT_TRUE(fixture.spin_until([&] {
      return fixture.poses.size() >= kFrames && fixture.count("map", "odom") >= kFrames;
    }));
  EXPECT_EQ(fixture.publisher->tf_lookup_failures(), 0u);
  // Only the fake publishes odom->base
  EXPECT_EQ(fixture.count("odom", "base_link"), static_cast<size_t>(kFrames));

  for (int k = 0; k < kFrames; ++k) {
    const Eigen::Isometry3d expected = to_eigen(fixture.poses[k].pose.pose) *
      odom_base[k].inverse();
    const auto map_odom = fixture.find("map", "odom", key(fixture.poses[k].header.stamp));
    ASSERT_TRUE(map_odom) << "frame " << k;
    EXPECT_LT((map_odom->translation() - expected.translation()).norm(), 1e-6) << "frame " << k;
    EXPECT_LT(Eigen::Quaterniond(map_odom->rotation()).angularDistance(Eigen::Quaterniond(
      expected.rotation())), 1e-6) << "frame " << k;
  }
  fixture.executor_.remove_node(fake_node);
}

TEST(LocalizationPublisher, ExternalOdomWithoutOdomBasePublishesPoseButNoTf) {
  LocalizationPublisherParams params;
  params.tf_mode = TfMode::EXTERNAL_ODOM;
  Fixture fixture(params, "publisher_external_missing");
  fixture.wait_for_discovery(1);
  for (int k = 0; k < 3; ++k) {
    fixture.feed(make_frame(k, 0.0));
  }
  ASSERT_TRUE(fixture.spin_until([&] {return fixture.poses.size() >= 3;}));
  fixture.spin_for(200ms);
  EXPECT_EQ(fixture.publisher->tf_lookup_failures(), 3u);
  EXPECT_TRUE(fixture.transforms.empty());
}

TEST(LocalizationPublisher, NoneModePublishesNothingOnTf) {
  LocalizationPublisherParams params;
  params.tf_mode = TfMode::NONE;
  Fixture fixture(params);
  // The observer's /tf subscription must be up, so that silence means something
  fixture.wait_for_discovery(1);
  for (int k = 0; k < kFrames; ++k) {
    fixture.feed(make_frame(k, 3.0));
  }
  ASSERT_TRUE(fixture.spin_until([&] {return fixture.poses.size() >= kFrames;}));
  fixture.spin_for(300ms);
  EXPECT_TRUE(fixture.transforms.empty());
  EXPECT_EQ(fixture.node_->count_publishers("/tf"), 0u);
}

// A reset status carries stamp = min_stamp = 0. It must not become a pose or a status time.
TEST(LocalizationPublisher, ResetStatusWithZeroStampIsNotAFrameTime) {
  LocalizationPublisherParams params;
  Fixture fixture(params);
  fixture.wait_for_discovery(1);

  fixture.reset(ResetReason::IMU_GAP);
  deliver(*fixture.publisher, frame_status(3, glim_localization::LocalizationState::TRACKING, 1));
  ASSERT_TRUE(fixture.spin_until([&] {return fixture.statuses.size() >= 2;}));

  EXPECT_TRUE(fixture.poses.empty());
  EXPECT_TRUE(fixture.transforms.empty());
  const auto & reset_msg = fixture.statuses[0];
  EXPECT_NE(key(reset_msg.header.stamp), 0);
  EXPECT_EQ(reset_msg.reset_count, 1);
  EXPECT_EQ(reset_msg.last_reset_reason, StatusMsg::RESET_IMU_GAP);
  EXPECT_EQ(reset_msg.state, StatusMsg::INITIALIZING);
  // A frame status keeps its frame stamp
  EXPECT_NEAR(rclcpp::Time(fixture.statuses[1].header.stamp).seconds(), kStart + 3 * kDt, 1e-6);
  EXPECT_EQ(fixture.statuses[1].state, StatusMsg::TRACKING);
}

TEST(LocalizationPublisher, DiagnosticsWarnOnDegradedAndErrorOnLost) {
  LocalizationPublisherParams params;
  params.diagnostics_period = 0.0;
  Fixture fixture(params);
  fixture.wait_for_discovery(1);

  const std::vector<std::pair<LocalizationState, uint8_t>> cases = {
    {LocalizationState::INITIALIZING, diagnostic_msgs::msg::DiagnosticStatus::OK},
    {LocalizationState::TRACKING, diagnostic_msgs::msg::DiagnosticStatus::OK},
    {LocalizationState::DEGRADED, diagnostic_msgs::msg::DiagnosticStatus::WARN},
    {LocalizationState::LOST, diagnostic_msgs::msg::DiagnosticStatus::ERROR}};
  int k = 0;
  for (const auto & c : cases) {
    deliver(*fixture.publisher, frame_status(k++, c.first));
  }
  ASSERT_TRUE(fixture.spin_until([&] {return fixture.diagnostics.size() >= cases.size();}));
  for (size_t i = 0; i < cases.size(); ++i) {
    ASSERT_EQ(fixture.diagnostics[i].status.size(), 1u);
    EXPECT_EQ(fixture.diagnostics[i].status[0].level, cases[i].second) << "case " << i;
  }
}

// Same-level diagnostics wait for diagnostics_period, a change of level is published at once, and a
// sim clock that steps back restarts the period.
TEST(LocalizationPublisher, DiagnosticsAreRateLimitedAndRestartWhenTheClockStepsBack) {
  LocalizationPublisherParams params;
  params.diagnostics_period = 1.0;
  Fixture fixture(params, "publisher_diag_rate",
    rclcpp::NodeOptions().parameter_overrides({rclcpp::Parameter("use_sim_time", true)}));
  const auto clock_pub = fixture.observer_->create_publisher<rosgraph_msgs::msg::Clock>("/clock",
      rclcpp::QoS(10));
  ASSERT_TRUE(fixture.spin_until([&] {return clock_pub->get_subscription_count() >= 1;}));
  fixture.wait_for_discovery(1);
  // Publish /clock until the publisher's node sees it
  const auto set_clock = [&](double seconds) {
      rosgraph_msgs::msg::Clock msg;
      msg.clock = to_msg(seconds);
      const rclcpp::Time expected(msg.clock, RCL_ROS_TIME);
      const auto publish_and_check = [&] {
          clock_pub->publish(msg);
          return fixture.node_->now() == expected;
        };
      return fixture.spin_until(publish_and_check);
    };
  const auto settle = [&](size_t expected) {
      fixture.spin_until([&] {return fixture.diagnostics.size() >= expected;}, 2s);
      fixture.spin_for(200ms);
      return fixture.diagnostics.size();
    };

  ASSERT_TRUE(set_clock(10.0));
  deliver(*fixture.publisher, frame_status(0, LocalizationState::TRACKING));
  deliver(*fixture.publisher, frame_status(1, LocalizationState::TRACKING));
  EXPECT_EQ(settle(1), 1u) << "the same level within the period is not published";
  deliver(*fixture.publisher, frame_status(2, LocalizationState::DEGRADED));
  deliver(*fixture.publisher, frame_status(3, LocalizationState::DEGRADED));
  EXPECT_EQ(settle(2), 2u) << "a change of level is published at once";
  ASSERT_TRUE(set_clock(11.5));
  deliver(*fixture.publisher, frame_status(4, LocalizationState::DEGRADED));
  EXPECT_EQ(settle(3), 3u) << "the same level after the period is published";
  ASSERT_TRUE(set_clock(5.0));
  deliver(*fixture.publisher, frame_status(5, LocalizationState::DEGRADED));
  deliver(*fixture.publisher, frame_status(6, LocalizationState::DEGRADED));
  ASSERT_EQ(settle(4), 4u) << "a clock that steps back restarts the period";
  EXPECT_EQ(rclcpp::Time(fixture.diagnostics[3].header.stamp).nanoseconds(), 5000000000LL);
  EXPECT_EQ(fixture.diagnostics[3].status.at(0).level,
    diagnostic_msgs::msg::DiagnosticStatus::WARN);
}

/// Drives /clock of a use_sim_time fixture: the test holds the time, so every age is exact
class SimClock {
public:
  explicit SimClock(Fixture & fixture)
  : fixture_(fixture),
    pub_(fixture.observer_->create_publisher<rosgraph_msgs::msg::Clock>("/clock", rclcpp::QoS(10)))
  {
  }

  bool wait_for_subscriber()
  {
    return fixture_.spin_until([&] {return pub_->get_subscription_count() >= 1;});
  }

  /// Publish /clock until the publisher's node sees it
  bool set(double seconds)
  {
    rosgraph_msgs::msg::Clock msg;
    msg.clock = to_msg(seconds);
    const rclcpp::Time expected(msg.clock, RCL_ROS_TIME);
    return fixture_.spin_until([&] {
               pub_->publish(msg);
               return fixture_.node_->now() == expected;
    });
  }

private:
  Fixture & fixture_;
  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr pub_;
};

rclcpp::NodeOptions sim_time_options()
{
  return rclcpp::NodeOptions().parameter_overrides({rclcpp::Parameter("use_sim_time", true)});
}

std::map<std::string, std::string> diagnostic_values(
  const diagnostic_msgs::msg::DiagnosticArray & array)
{
  std::map<std::string, std::string> values;
  for (const auto & kv : array.status.at(0).values) {
    values[kv.key] = kv.value;
  }
  return values;
}

// pose_age is the node clock minus the node clock at the receipt of the cloud, whatever the header
// stamp is (here 1000 s off the clock), and NaN for every status without a published frame and for
// a negative age.
TEST(LocalizationPublisher, PoseAgeIsTheNodeClockMinusTheReceiptOfTheCloud) {
  LocalizationPublisherParams params;
  params.diagnostics_period = 0.0;
  Fixture fixture(params, "publisher_pose_age", sim_time_options());
  SimClock clock(fixture);
  ASSERT_TRUE(clock.wait_for_subscriber());
  fixture.wait_for_discovery(1);
  constexpr double kNow = 50.0;
  constexpr double kOff = 1000.0;  // header stamp minus the clock of the receipt
  ASSERT_TRUE(clock.set(kNow));

  fixture.feed_received(make_frame_at(kNow - 0.25 + kOff, make_pose(0.0, 0.0, 0.0)), kNow - 0.25);
  ASSERT_TRUE(fixture.spin_until([&] {
      return fixture.statuses.size() >= 1 && fixture.poses.size() >= 1 &&
             fixture.diagnostics.size() >= 1;
    }));
  EXPECT_NEAR(fixture.statuses[0].pose_age, 0.25, 1e-6);
  const int64_t now_ns = rclcpp::Time(to_msg(kNow), RCL_ROS_TIME).nanoseconds();
  EXPECT_DOUBLE_EQ(fixture.statuses[0].pose_age,
    static_cast<double>(now_ns - rclcpp::Time(to_msg(kNow - 0.25), RCL_ROS_TIME).nanoseconds()) *
    1e-9);
  EXPECT_NEAR(rclcpp::Time(fixture.poses[0].header.stamp).seconds(), kNow - 0.25 + kOff, 1e-6);
  auto values = diagnostic_values(fixture.diagnostics[0]);
  EXPECT_NEAR(std::stod(values.at("pose_age")), 0.25, 1e-6);
  EXPECT_NEAR(std::stod(values.at("pose_age_max")), 0.25, 1e-6);

  // A receipt ahead of the clock (the clock stepped back) gives NaN, not a negative age
  fixture.feed_received(make_frame_at(kNow + 0.5 + kOff, make_pose(0.1, 0.0, 0.0)), kNow + 0.5);
  ASSERT_TRUE(fixture.spin_until([&] {return fixture.statuses.size() >= 2;}));
  constexpr double kLater = 52.0;
  ASSERT_TRUE(clock.set(kLater));
  // The status of another frame at the stamp of the pending frame: not paired, no age
  FrameEstimate other = make_frame_at(kLater - 1.0 + kOff, make_pose(0.2, 0.0, 0.0));
  fixture.receive(other.stamp, kLater - 1.0);
  other.frame_id = 7;
  fixture.publisher->on_frame(other);
  glim_localization::LocalizationStatus other_status;
  other_status.stamp = other.stamp;
  other_status.frame_id = 8;
  deliver(*fixture.publisher, other_status);
  // A paired LOST frame has an age, whatever the publisher sends for it
  fixture.feed_received(
    make_frame_at(kLater - 0.8 + kOff, make_pose(0.3, 0.0, 0.0)), kLater - 0.8,
    LocalizationState::LOST);
  // A status without its frame, a reset, and a frame dropped while waiting for the first pose
  deliver(*fixture.publisher, frame_status(1000, LocalizationState::TRACKING));
  fixture.reset(ResetReason::EXTERNAL);
  glim_localization::LocalizationStatus wait;
  wait.stamp = kNow + 1.0;
  wait.reset_count = fixture.reset_count;
  wait.last_reset_reason = ResetReason::EXTERNAL;
  wait.first_pose_wait_drops = 1;
  deliver(*fixture.publisher, wait);
  ASSERT_TRUE(fixture.spin_until([&] {return fixture.statuses.size() >= 7;}));
  EXPECT_TRUE(std::isnan(fixture.statuses[1].pose_age)) << "negative age";
  EXPECT_TRUE(std::isnan(fixture.statuses[2].pose_age)) << "status of another frame";
  EXPECT_EQ(fixture.publisher->unpaired_frames(), 1u);
  ASSERT_EQ(fixture.statuses[3].state, StatusMsg::LOST);
  const int64_t later_ns = rclcpp::Time(to_msg(kLater), RCL_ROS_TIME).nanoseconds();
  EXPECT_DOUBLE_EQ(fixture.statuses[3].pose_age,
    static_cast<double>(later_ns - rclcpp::Time(to_msg(kLater - 0.8), RCL_ROS_TIME).nanoseconds()) *
    1e-9);
  EXPECT_NEAR(fixture.statuses[3].pose_age, 0.8, 1e-6);
  EXPECT_EQ(fixture.poses.size(), 2u);  // Not in LOST
  for (size_t i = 4; i < 7; ++i) {
    EXPECT_TRUE(std::isnan(fixture.statuses[i].pose_age)) << "status " << i;
  }
  EXPECT_EQ(fixture.statuses[5].reset_count, 1);
  EXPECT_EQ(fixture.statuses[6].first_pose_wait_drops, 1);
}

// Under use_sim_time before any /clock, the node clock reads 0: there is no age to report.
TEST(LocalizationPublisher, PoseAgeIsNanWhileTheSimClockReadsZero) {
  LocalizationPublisherParams params;
  params.diagnostics_period = 0.0;
  Fixture fixture(params, "publisher_pose_age_zero", sim_time_options());
  fixture.wait_for_discovery(1);
  ASSERT_EQ(fixture.node_->now().nanoseconds(), 0);
  // The cloud was received while the clock read 0 as well: the age 0 would be no age at all
  fixture.feed_received(make_frame(0, 0.0), 0.0);
  ASSERT_TRUE(fixture.spin_until([&] {
      return fixture.statuses.size() >= 1 && fixture.poses.size() >= 1 &&
             fixture.diagnostics.size() >= 1;
    }));
  EXPECT_TRUE(std::isnan(fixture.statuses[0].pose_age));
  const auto values = diagnostic_values(fixture.diagnostics[0]);
  EXPECT_TRUE(std::isnan(std::stod(values.at("pose_age"))));
  EXPECT_TRUE(std::isnan(std::stod(values.at("pose_age_max"))));
}

// A cloud received while the sim clock still read 0 and published once it is set: the age would be
// the whole sim time, so there is none.
TEST(LocalizationPublisher, PoseAgeIsNanForAReceiptWhileTheSimClockReadZero) {
  LocalizationPublisherParams params;
  params.diagnostics_period = 0.0;
  Fixture fixture(params, "publisher_pose_age_zero_receipt", sim_time_options());
  SimClock clock(fixture);
  ASSERT_TRUE(clock.wait_for_subscriber());
  fixture.wait_for_discovery(1);
  ASSERT_TRUE(clock.set(50.0));
  fixture.feed_received(make_frame(0, 0.0), 0.0);
  ASSERT_TRUE(fixture.spin_until([&] {
      return fixture.statuses.size() >= 1 && fixture.diagnostics.size() >= 1;
    }));
  EXPECT_TRUE(std::isnan(fixture.statuses[0].pose_age));
  const auto values = diagnostic_values(fixture.diagnostics[0]);
  EXPECT_TRUE(std::isnan(std::stod(values.at("pose_age_max"))));
}

// /diagnostics is throttled: pose_age_max is the largest age since the previous message, this frame
// included, NaN if none, and every message starts afresh.
TEST(LocalizationPublisher, PoseAgeMaxCoversTheFramesSinceThePreviousDiagnostics) {
  LocalizationPublisherParams params;
  params.diagnostics_period = 1.0;
  Fixture fixture(params, "publisher_pose_age_max", sim_time_options());
  SimClock clock(fixture);
  ASSERT_TRUE(clock.wait_for_subscriber());
  fixture.wait_for_discovery(1);
  const auto settle = [&](size_t expected) {
      fixture.spin_until([&] {return fixture.diagnostics.size() >= expected;}, 2s);
      fixture.spin_for(200ms);
      return fixture.diagnostics.size();
    };
  // clock, then a frame stamped age earlier
  const auto feed_aged = [&](double now, double age) {
      if (!clock.set(now)) {
        return false;
      }
      fixture.feed_received(make_frame_at(now - age + 1000.0, make_pose(now, 0.0, 0.0)), now - age);
      return true;
    };

  // A reset opens the period (the first message): no frame, so both are NaN
  ASSERT_TRUE(clock.set(10.0));
  fixture.reset(ResetReason::EXTERNAL);
  ASSERT_EQ(settle(1), 1u);
  auto values = diagnostic_values(fixture.diagnostics[0]);
  EXPECT_TRUE(std::isnan(std::stod(values.at("pose_age"))));
  EXPECT_TRUE(std::isnan(std::stod(values.at("pose_age_max"))));

  // Ages 0.1 and 0.4 within the period, then 0.2 after it: one message with the maximum 0.4
  ASSERT_TRUE(feed_aged(10.2, 0.1));
  ASSERT_TRUE(feed_aged(10.6, 0.4));
  EXPECT_EQ(settle(1), 1u) << "the same level within the period is not published";
  ASSERT_TRUE(feed_aged(11.5, 0.2));
  ASSERT_EQ(settle(2), 2u);
  values = diagnostic_values(fixture.diagnostics[1]);
  EXPECT_NEAR(std::stod(values.at("pose_age")), 0.2, 1e-6);
  EXPECT_NEAR(std::stod(values.at("pose_age_max")), 0.4, 1e-6);

  // The next period starts afresh, and its maximum is the current frame
  ASSERT_TRUE(feed_aged(12.6, 0.1));
  ASSERT_EQ(settle(3), 3u);
  values = diagnostic_values(fixture.diagnostics[2]);
  EXPECT_NEAR(std::stod(values.at("pose_age")), 0.1, 1e-6);
  EXPECT_NEAR(std::stod(values.at("pose_age_max")), 0.1, 1e-6);
  ASSERT_EQ(fixture.statuses.size(), 5u);
  EXPECT_NEAR(fixture.statuses[2].pose_age, 0.4, 1e-6);
}

// No receipt, no source (R1): NaN, and the lookup is made once per paired frame, with the stamp.
TEST(LocalizationPublisher, PoseAgeIsNanWithoutAReceiptOfTheFrame) {
  LocalizationPublisherParams params;
  params.diagnostics_period = 0.0;
  Fixture fixture(params, "publisher_pose_age_no_receipt", sim_time_options());
  SimClock clock(fixture);
  ASSERT_TRUE(clock.wait_for_subscriber());
  fixture.wait_for_discovery(1);
  ASSERT_TRUE(clock.set(50.0));
  fixture.feed(make_frame_at(49.0, make_pose(0.0, 0.0, 0.0)));  // no entry
  fixture.receive(49.5, 49.0);
  fixture.feed(make_frame_at(49.6, make_pose(0.1, 0.0, 0.0)));  // an entry of another stamp
  ASSERT_TRUE(fixture.spin_until([&] {return fixture.statuses.size() >= 2;}));
  EXPECT_TRUE(std::isnan(fixture.statuses[0].pose_age));
  EXPECT_TRUE(std::isnan(fixture.statuses[1].pose_age));

  std::vector<double> asked;
  LocalizationPublisherParams with_source;
  with_source.diagnostics_period = 0.0;
  with_source.receive_time_ns = [&](double stamp) -> std::optional<int64_t> {
      asked.push_back(stamp);
      return 49'000'000'000;
    };
  Fixture sourced(with_source, "publisher_pose_age_source", sim_time_options());
  SimClock clock2(sourced);
  ASSERT_TRUE(clock2.wait_for_subscriber());
  sourced.wait_for_discovery(1);
  ASSERT_TRUE(clock2.set(50.0));
  sourced.feed(make_frame_at(7.25, make_pose(0.0, 0.0, 0.0)));
  sourced.reset(ResetReason::EXTERNAL);  // not a paired frame: no lookup
  ASSERT_TRUE(sourced.spin_until([&] {return sourced.statuses.size() >= 2;}));
  EXPECT_EQ(asked, std::vector<double>({7.25}));
  EXPECT_NEAR(sourced.statuses[0].pose_age, 1.0, 1e-6);
  EXPECT_TRUE(std::isnan(sourced.statuses[1].pose_age));
}

// The count of frames the node's input queue dropped is read at each status: it reaches
// ~/status and /diagnostics as it grows, and is 0 when the node gives no source (R1).
TEST(LocalizationPublisher, InputBacklogDropsFollowTheCounterOfTheNode) {
  std::atomic<size_t> drops{0};
  LocalizationPublisherParams params;
  params.diagnostics_period = 0.0;
  params.input_backlog_drops = [&drops] {return drops.load();};
  Fixture fixture(params, "publisher_input_drops");
  fixture.wait_for_discovery(1);

  const std::vector<size_t> counts = {0, 1, 4};
  for (size_t i = 0; i < counts.size(); ++i) {
    drops = counts[i];
    deliver(*fixture.publisher, frame_status(static_cast<int>(i), LocalizationState::TRACKING));
    ASSERT_TRUE(fixture.spin_until([&] {
        return fixture.statuses.size() > i && fixture.diagnostics.size() > i;
      }));
  }
  for (size_t i = 0; i < counts.size(); ++i) {
    EXPECT_EQ(fixture.statuses[i].input_backlog_drops, static_cast<int32_t>(counts[i])) << i;
    EXPECT_EQ(diagnostic_values(fixture.diagnostics[i]).at("input_backlog_drops"),
      std::to_string(counts[i])) << i;
  }
}

TEST(LocalizationPublisher, InputBacklogDropsAreZeroWithoutASource) {
  LocalizationPublisherParams params;
  params.diagnostics_period = 0.0;
  Fixture fixture(params, "publisher_no_input_drops");
  fixture.wait_for_discovery(1);
  deliver(*fixture.publisher, frame_status(0, LocalizationState::TRACKING));
  ASSERT_TRUE(fixture.spin_until([&] {
      return fixture.statuses.size() >= 1 && fixture.diagnostics.size() >= 1;
    }));
  EXPECT_EQ(fixture.statuses[0].input_backlog_drops, 0);
  EXPECT_EQ(diagnostic_values(fixture.diagnostics[0]).at("input_backlog_drops"), "0");
}

/// A paired, an unpaired, a reset and a LOST status, in this order. Returns when all four and
/// their /diagnostics are received.
void feed_four_kinds(Fixture & fixture)
{
  using glim_localization::LocalizationState;
  fixture.feed(make_frame(0, 0.0));  // paired
  deliver(*fixture.publisher, frame_status(7, LocalizationState::TRACKING));  // no frame: unpaired
  fixture.reset(ResetReason::EXTERNAL);
  deliver(*fixture.publisher, frame_status(9, LocalizationState::LOST, 1));
  ASSERT_TRUE(fixture.spin_until([&] {
      return fixture.statuses.size() >= 4 && fixture.diagnostics.size() >= 4;
    }));
}

// Frames the bridge refused for lack of a gyro sample: with no note every status has 0, after k
// notes the next status of any kind has k, in ~/status and in /diagnostics.
TEST(LocalizationPublisher, FramesWithoutGyroAreZeroUntilNotedThenInEveryStatus) {
  LocalizationPublisherParams params;
  params.diagnostics_period = 0.0;
  {
    Fixture fixture(params, "publisher_no_gyro_none");
    fixture.wait_for_discovery(1);
    feed_four_kinds(fixture);
    for (size_t i = 0; i < 4; ++i) {
      EXPECT_EQ(fixture.statuses[i].frames_without_gyro, 0) << i;
      EXPECT_EQ(diagnostic_values(fixture.diagnostics[i]).at("frames_without_gyro"), "0") << i;
    }
  }
  Fixture fixture(params, "publisher_no_gyro_noted");
  fixture.wait_for_discovery(1);
  for (int i = 0; i < 3; ++i) {
    fixture.publisher->note_frame_without_gyro();
  }
  feed_four_kinds(fixture);
  for (size_t i = 0; i < 4; ++i) {
    EXPECT_EQ(fixture.statuses[i].frames_without_gyro, 3) << i;
    EXPECT_EQ(diagnostic_values(fixture.diagnostics[i]).at("frames_without_gyro"), "3") << i;
  }
  // The count keeps growing with the next notes
  fixture.publisher->note_frame_without_gyro();
  deliver(*fixture.publisher, frame_status(11, glim_localization::LocalizationState::TRACKING));
  ASSERT_TRUE(fixture.spin_until([&] {return fixture.statuses.size() >= 5;}));
  EXPECT_EQ(fixture.statuses[4].frames_without_gyro, 4);
}

// Like input_backlog_drops, the count saturates at INT32_MAX instead of wrapping to a negative
// number.
TEST(LocalizationPublisher, FramesWithoutGyroSaturateAtInt32Max) {
  LocalizationPublisherParams params;
  params.diagnostics_period = 0.0;
  Fixture fixture(params, "publisher_no_gyro_saturate");
  fixture.wait_for_discovery(1);
  const int64_t limit = std::numeric_limits<int32_t>::max();
  for (int64_t i = 0; i < limit - 1; ++i) {
    fixture.publisher->note_frame_without_gyro();
  }
  deliver(*fixture.publisher, frame_status(0, glim_localization::LocalizationState::TRACKING));
  fixture.publisher->note_frame_without_gyro();  // INT32_MAX
  deliver(*fixture.publisher, frame_status(1, glim_localization::LocalizationState::TRACKING));
  fixture.publisher->note_frame_without_gyro();  // one above
  fixture.publisher->note_frame_without_gyro();
  deliver(*fixture.publisher, frame_status(2, glim_localization::LocalizationState::TRACKING));
  ASSERT_TRUE(fixture.spin_until([&] {
      return fixture.statuses.size() >= 3 && fixture.diagnostics.size() >= 3;
    }));
  EXPECT_EQ(fixture.statuses[0].frames_without_gyro, std::numeric_limits<int32_t>::max() - 1);
  EXPECT_EQ(fixture.statuses[1].frames_without_gyro, std::numeric_limits<int32_t>::max());
  EXPECT_EQ(fixture.statuses[2].frames_without_gyro, std::numeric_limits<int32_t>::max());
  EXPECT_EQ(diagnostic_values(fixture.diagnostics[2]).at("frames_without_gyro"),
    std::to_string(std::numeric_limits<int32_t>::max()));
}

// The count has no level of its own: the level and the message are those of the state, with 0
// notes and with 7.
TEST(LocalizationPublisher, FramesWithoutGyroDoNotChangeTheDiagnosticsLevelOrMessage) {
  using glim_localization::LocalizationState;
  const auto run = [](int notes, const std::string & name) {
      LocalizationPublisherParams params;
      params.diagnostics_period = 0.0;
      Fixture fixture(params, name);
      fixture.wait_for_discovery(1);
      for (int i = 0; i < notes; ++i) {
        fixture.publisher->note_frame_without_gyro();
      }
      const std::vector<LocalizationState> states = {
        LocalizationState::TRACKING, LocalizationState::DEGRADED, LocalizationState::LOST};
      for (size_t k = 0; k < states.size(); ++k) {
        deliver(*fixture.publisher, frame_status(static_cast<int>(k), states[k]));
      }
      EXPECT_TRUE(fixture.spin_until([&] {return fixture.diagnostics.size() >= states.size();}));
      std::vector<std::pair<uint8_t, std::string>> seen;
      for (const auto & d : fixture.diagnostics) {
        seen.emplace_back(d.status.at(0).level, d.status.at(0).message);
      }
      return seen;
    };
  const auto none = run(0, "publisher_gyro_level_0");
  const auto seven = run(7, "publisher_gyro_level_7");
  ASSERT_EQ(none.size(), 3u);
  EXPECT_EQ(none, seven);
  EXPECT_EQ(none[0].first, diagnostic_msgs::msg::DiagnosticStatus::OK);
  EXPECT_EQ(none[2].first, diagnostic_msgs::msg::DiagnosticStatus::ERROR);
}

// pose_age_warn: with a threshold, a pose age above it makes /diagnostics WARN (also when the age
// is only in pose_age_max of a throttled period: see the test after this one); the level of the
// state is never lowered. With 0 (the default) the age has no level.
TEST(LocalizationPublisher, PoseAgeWarnRaisesTheDiagnosticsLevelOnlyWhenSet) {
  using diagnostic_msgs::msg::DiagnosticStatus;
  LocalizationPublisherParams params;
  params.diagnostics_period = 0.0;
  params.pose_age_warn = 0.5;
  Fixture fixture(params, "publisher_pose_age_warn", sim_time_options());
  SimClock clock(fixture);
  ASSERT_TRUE(clock.wait_for_subscriber());
  fixture.wait_for_discovery(1);

  // age, state, expected level
  struct Case {double age; LocalizationState state; uint8_t level;};
  const std::vector<Case> cases = {
    {0.3, LocalizationState::TRACKING, DiagnosticStatus::OK},
    {0.7, LocalizationState::TRACKING, DiagnosticStatus::WARN},
    {0.2, LocalizationState::TRACKING, DiagnosticStatus::OK},
    {0.7, LocalizationState::DEGRADED, DiagnosticStatus::WARN},
    {0.7, LocalizationState::LOST, DiagnosticStatus::ERROR}};
  for (size_t i = 0; i < cases.size(); ++i) {
    const double now = 100.0 + static_cast<double>(i);
    ASSERT_TRUE(clock.set(now));
    fixture.feed_received(make_frame_at(now - cases[i].age + 1000.0, make_pose(now, 0.0, 0.0)),
      now - cases[i].age, cases[i].state);
    ASSERT_TRUE(fixture.spin_until([&] {return fixture.diagnostics.size() > i;})) << i;
  }
  for (size_t i = 0; i < cases.size(); ++i) {
    EXPECT_EQ(fixture.diagnostics[i].status.at(0).level, cases[i].level) << "case " << i;
  }
  EXPECT_NE(fixture.diagnostics[1].status[0].message.find("pose_age_warn"), std::string::npos);
  EXPECT_EQ(fixture.diagnostics[0].status[0].message.find("pose_age_warn"), std::string::npos);
}

// With a period, the age is judged on pose_age_max (the largest since the last message), not on the
// current frame: a spike on a frame whose message is throttled still decides the level of the next
// frames, so a following frame with a small age does not lower the level.
TEST(LocalizationPublisher, PoseAgeWarnUsesTheMaximumOfAThrottledPeriod) {
  using diagnostic_msgs::msg::DiagnosticStatus;
  LocalizationPublisherParams params;
  params.diagnostics_period = 1.0;
  params.pose_age_warn = 0.5;
  Fixture fixture(params, "publisher_pose_age_warn_max", sim_time_options());
  SimClock clock(fixture);
  ASSERT_TRUE(clock.wait_for_subscriber());
  fixture.wait_for_discovery(1);
  const auto settle = [&](size_t expected) {
      fixture.spin_until([&] {return fixture.diagnostics.size() >= expected;}, 2s);
      fixture.spin_for(200ms);
      return fixture.diagnostics.size();
    };
  // The frame stamped `stamp` is handed to the publisher at clock `stamp + age`
  const auto feed = [&](double stamp, double age, LocalizationState state) {
      if (!clock.set(stamp + age)) {
        return false;
      }
      fixture.feed_received(make_frame_at(stamp, make_pose(stamp, 0.0, 0.0)), stamp, state);
      return true;
    };

  ASSERT_TRUE(feed(9.9, 0.1, LocalizationState::TRACKING));
  ASSERT_EQ(settle(1), 1u);
  EXPECT_EQ(fixture.diagnostics[0].status.at(0).level, DiagnosticStatus::OK);
  // DEGRADED is WARN by its state: a change of level, published at once
  ASSERT_TRUE(feed(10.1, 0.1, LocalizationState::DEGRADED));
  ASSERT_EQ(settle(2), 2u);
  EXPECT_EQ(fixture.diagnostics[1].status.at(0).level, DiagnosticStatus::WARN);
  // The spike (age 0.7) is on a frame of the same level, within the period: throttled
  ASSERT_TRUE(feed(10.3, 0.7, LocalizationState::DEGRADED));
  EXPECT_EQ(settle(2), 2u) << "the same level within the period is not published";
  // TRACKING with a small age: the maximum 0.7 still holds the level at WARN, so there is no change
  // of level and nothing is published
  ASSERT_TRUE(feed(11.0, 0.1, LocalizationState::TRACKING));
  EXPECT_EQ(settle(2), 2u) << "the level stays WARN on the maximum, so nothing is published";
  // After the period the message is WARN and carries the maximum
  ASSERT_TRUE(feed(11.9, 0.1, LocalizationState::TRACKING));
  ASSERT_EQ(settle(3), 3u);
  EXPECT_EQ(fixture.diagnostics[2].status.at(0).level, DiagnosticStatus::WARN);
  EXPECT_NEAR(std::stod(diagnostic_values(fixture.diagnostics[2]).at("pose_age_max")), 0.7, 1e-6);
}

TEST(LocalizationPublisher, PoseAgeHasNoLevelByDefault) {
  using diagnostic_msgs::msg::DiagnosticStatus;
  LocalizationPublisherParams params;
  EXPECT_EQ(params.pose_age_warn, 0.0);
  params.diagnostics_period = 0.0;
  Fixture fixture(params, "publisher_pose_age_no_level", sim_time_options());
  SimClock clock(fixture);
  ASSERT_TRUE(clock.wait_for_subscriber());
  fixture.wait_for_discovery(1);
  ASSERT_TRUE(clock.set(500.0));
  fixture.feed_received(make_frame_at(100.0, make_pose(0.0, 0.0, 0.0)), 100.0);  // 400 s old
  ASSERT_TRUE(fixture.spin_until([&] {return fixture.diagnostics.size() >= 1;}));
  EXPECT_NEAR(fixture.statuses[0].pose_age, 400.0, 1e-6);
  EXPECT_EQ(fixture.diagnostics[0].status.at(0).level, DiagnosticStatus::OK);
  EXPECT_EQ(fixture.diagnostics[0].status[0].message.find("pose_age_warn"), std::string::npos);
}

// The result of the initial pose search reaches the status message and the diagnostics.
TEST(LocalizationPublisher, InitSearchResultIsReported) {
  LocalizationPublisherParams params;
  params.diagnostics_period = 0.0;
  Fixture fixture(params, "publisher_init_search");
  fixture.wait_for_discovery(1);

  auto accepted = frame_status(0, LocalizationState::INITIALIZING, 1);
  accepted.init_search = glim_localization::InitSearchResult::ACCEPTED;
  accepted.init_search_candidates = 24;
  accepted.init_search_candidates_total = 24;
  accepted.init_search_score = 0.95;
  accepted.init_search_yaw_offset = -M_PI / 2.0;
  accepted.init_search_runner_up_score = 0.8;
  accepted.init_search_runner_up_yaw_offset = M_PI / 2.0;
  accepted.init_search_time = 0.8;
  deliver(*fixture.publisher, accepted);
  auto truncated = frame_status(1, LocalizationState::LOST, 2);
  truncated.init_search = glim_localization::InitSearchResult::REJECTED;
  truncated.init_search_reason = glim_localization::InitSearchReason::TRUNCATED;
  truncated.init_search_candidates = 1;
  truncated.init_search_candidates_total = 24;
  truncated.init_search_score = 0.6;
  deliver(*fixture.publisher, truncated);
  auto ambiguous = frame_status(2, LocalizationState::LOST, 3);
  ambiguous.init_search = glim_localization::InitSearchResult::REJECTED;
  ambiguous.init_search_reason = glim_localization::InitSearchReason::AMBIGUOUS;
  ambiguous.init_search_candidates = 24;
  ambiguous.init_search_candidates_total = 24;
  ambiguous.init_search_score = 0.93;
  ambiguous.init_search_runner_up_score = 0.92;
  deliver(*fixture.publisher, ambiguous);
  auto low_score = frame_status(3, LocalizationState::LOST, 4);
  low_score.init_search = glim_localization::InitSearchResult::REJECTED;
  low_score.init_search_reason = glim_localization::InitSearchReason::LOW_SCORE;
  low_score.init_search_candidates = 24;
  low_score.init_search_candidates_total = 24;
  low_score.init_search_score = 0.41;
  deliver(*fixture.publisher, low_score);
  auto no_candidate = frame_status(4, LocalizationState::LOST, 5);
  no_candidate.init_search = glim_localization::InitSearchResult::REJECTED;
  no_candidate.init_search_reason = glim_localization::InitSearchReason::NO_CANDIDATE;
  deliver(*fixture.publisher, no_candidate);
  auto out_of_range = frame_status(5, LocalizationState::LOST, 6);
  out_of_range.init_search = glim_localization::InitSearchResult::REJECTED;
  out_of_range.init_search_reason = glim_localization::InitSearchReason::OUT_OF_RANGE;
  out_of_range.init_search_score = 0.959;
  out_of_range.init_search_runner_up_score = 0.63;
  deliver(*fixture.publisher, out_of_range);
  ASSERT_TRUE(fixture.spin_until([&] {
      return fixture.statuses.size() >= 6 && fixture.diagnostics.size() >= 6;
    }));

  const auto & msg = fixture.statuses[0];
  EXPECT_EQ(msg.init_search, StatusMsg::INIT_SEARCH_ACCEPTED);
  EXPECT_EQ(msg.init_search_candidates, 24);
  EXPECT_EQ(msg.init_search_candidates_total, 24);
  EXPECT_DOUBLE_EQ(msg.init_search_score, 0.95);
  EXPECT_DOUBLE_EQ(msg.init_search_yaw_offset, -M_PI / 2.0);
  EXPECT_DOUBLE_EQ(msg.init_search_runner_up_score, 0.8);
  EXPECT_DOUBLE_EQ(msg.init_search_runner_up_yaw_offset, M_PI / 2.0);
  EXPECT_DOUBLE_EQ(msg.init_search_time, 0.8);
  EXPECT_EQ(fixture.statuses[1].init_search, StatusMsg::INIT_SEARCH_REJECTED);
  EXPECT_EQ(fixture.statuses[1].init_search_candidates, 1);
  EXPECT_EQ(msg.init_search_reason, StatusMsg::INIT_SEARCH_REASON_NONE);
  EXPECT_EQ(fixture.statuses[1].init_search_reason, StatusMsg::INIT_SEARCH_REASON_TRUNCATED);
  EXPECT_EQ(fixture.statuses[2].init_search_reason, StatusMsg::INIT_SEARCH_REASON_AMBIGUOUS);
  EXPECT_EQ(fixture.statuses[3].init_search_reason, StatusMsg::INIT_SEARCH_REASON_LOW_SCORE);
  EXPECT_EQ(fixture.statuses[4].init_search_reason, StatusMsg::INIT_SEARCH_REASON_NO_CANDIDATE);
  EXPECT_EQ(fixture.statuses[5].init_search_reason, StatusMsg::INIT_SEARCH_REASON_OUT_OF_RANGE);
  EXPECT_EQ(fixture.statuses[1].init_search_candidates_total, 24);

  const auto value_of = [](const diagnostic_msgs::msg::DiagnosticStatus & status,
    const std::string & key) {
      for (const auto & kv : status.values) {
        if (kv.key == key) {
          return kv.value;
        }
      }
      return std::string("<missing>");
    };
  const auto & first = fixture.diagnostics[0].status.at(0);
  EXPECT_EQ(value_of(first, "init_search"), "ACCEPTED");
  EXPECT_EQ(value_of(first, "init_search_reason"), "NONE");
  EXPECT_EQ(value_of(first, "init_search_candidates"), "24");
  EXPECT_EQ(value_of(first, "init_search_candidates_total"), "24");
  EXPECT_NEAR(std::stod(value_of(first, "init_search_yaw_offset_deg")), -90.0, 1e-3);
  EXPECT_NEAR(std::stod(value_of(first, "init_search_runner_up_score")), 0.8, 1e-6);
  EXPECT_NEAR(std::stod(value_of(first, "init_search_runner_up_yaw_offset_deg")), 90.0, 1e-3);
  const auto & second = fixture.diagnostics[1].status.at(0);
  EXPECT_EQ(second.level, diagnostic_msgs::msg::DiagnosticStatus::ERROR);
  EXPECT_EQ(value_of(second, "init_search"), "REJECTED");
  EXPECT_NE(second.message.find("rejected"), std::string::npos) << second.message;
  EXPECT_NE(second.message.find("time budget ran out after 1 of 24 candidates"),
    std::string::npos) << second.message;
  EXPECT_EQ(value_of(second, "init_search_reason"), "TRUNCATED");
  const auto & third = fixture.diagnostics[2].status.at(0);
  EXPECT_NE(third.message.find("best inlier ratio 0.930, runner-up 0.920"),
    std::string::npos) << third.message;
  EXPECT_EQ(value_of(third, "init_search_reason"), "AMBIGUOUS");
  const auto & fourth = fixture.diagnostics[3].status.at(0);
  EXPECT_NE(fourth.message.find("best inlier ratio 0.410 is below the minimum"),
    std::string::npos) << fourth.message;
  EXPECT_EQ(fourth.message.find("runner-up"), std::string::npos) << fourth.message;
  EXPECT_EQ(value_of(fourth, "init_search_reason"), "LOW_SCORE");
  const auto & fifth = fixture.diagnostics[4].status.at(0);
  EXPECT_NE(fifth.message.find("no candidate to score"), std::string::npos) << fifth.message;
  EXPECT_EQ(fifth.message.find("0.000"), std::string::npos) << fifth.message;
  EXPECT_EQ(fifth.message.find("runner-up"), std::string::npos) << fifth.message;
  EXPECT_EQ(value_of(fifth, "init_search_reason"), "NO_CANDIDATE");
  const auto & sixth = fixture.diagnostics[5].status.at(0);
  EXPECT_NE(sixth.message.find(
    "out of range: inlier ratio 0.959 beyond the maximum translation, best within 0.630"),
    std::string::npos) << sixth.message;
  EXPECT_EQ(value_of(sixth, "init_search_reason"), "OUT_OF_RANGE");
}

// The wheel odometry counters reach the status message and the diagnostics.
TEST(LocalizationPublisher, WheelCountersAreReported) {
  LocalizationPublisherParams params;
  params.diagnostics_period = 0.0;
  Fixture fixture(params, "publisher_wheel");
  fixture.wait_for_discovery(1);

  auto status = frame_status(0, LocalizationState::TRACKING, 1);
  status.wheel_factors = 7;
  status.wheel_gated = 3;
  status.wheel_readmitted = 2;
  status.wheel_missing = 5;
  deliver(*fixture.publisher, status);
  ASSERT_TRUE(fixture.spin_until([&] {
      return fixture.statuses.size() >= 1 && fixture.diagnostics.size() >= 1;
    }));

  const auto & msg = fixture.statuses[0];
  EXPECT_EQ(msg.wheel_factors, 7);
  EXPECT_EQ(msg.wheel_gated, 3);
  EXPECT_EQ(msg.wheel_readmitted, 2);
  EXPECT_EQ(msg.wheel_missing, 5);
  auto values = diagnostic_values(fixture.diagnostics[0]);
  EXPECT_EQ(values["wheel_factors"], "7");
  EXPECT_EQ(values["wheel_gated"], "3");
  EXPECT_EQ(values["wheel_readmitted"], "2");
  EXPECT_EQ(values["wheel_missing"], "5");
}

// A status of a frame dropped while waiting for the first pose keeps its stamp and its counter, and
// gives no pose, odometry or TF. It does not move the stamp that a later frame must be newer than,
// and the state and so the diagnostics level are those of the core.
TEST(LocalizationPublisher, WaitStatusIsPublishedAloneWithTheStampOfTheDroppedFrame) {
  LocalizationPublisherParams params;
  params.diagnostics_period = 1000.0;
  Fixture fixture(params, "publisher_wait");
  fixture.wait_for_discovery(1);
  for (int k = 1; k <= 3; ++k) {
    glim_localization::LocalizationStatus status;
    status.stamp = kStart + k * kDt;
    status.first_pose_wait_drops = k;
    deliver(*fixture.publisher, status);
  }
  ASSERT_TRUE(fixture.spin_until([&] {
      return fixture.statuses.size() >= 3 && fixture.diagnostics.size() >= 1;
    }));
  fixture.spin_for(300ms);
  for (int k = 1; k <= 3; ++k) {
    const auto & msg = fixture.statuses[k - 1];
    EXPECT_EQ(msg.first_pose_wait_drops, k);
    EXPECT_EQ(key(msg.header.stamp), key(to_msg(kStart + k * kDt)));
    EXPECT_EQ(msg.state, StatusMsg::INITIALIZING);
  }
  EXPECT_TRUE(fixture.poses.empty());
  EXPECT_TRUE(fixture.odometries.empty());
  EXPECT_TRUE(fixture.transforms.empty());
  ASSERT_EQ(fixture.diagnostics.size(), 1u);  // No change of the level, so no new message
  EXPECT_EQ(
    fixture.diagnostics[0].status.at(0).level, diagnostic_msgs::msg::DiagnosticStatus::OK);

  // A frame older than the dropped ones is still accepted: they were never frames of the publisher
  fixture.feed(make_frame(0, 0.0));
  ASSERT_TRUE(fixture.spin_until([&] {return fixture.poses.size() >= 1;}));
  EXPECT_EQ(fixture.publisher->stale_frames(), 0u);
  EXPECT_EQ(fixture.publisher->unpaired_frames(), 0u);
  EXPECT_EQ(fixture.statuses.back().first_pose_wait_drops, 0);
}

// The pose of a frame is published only with the status of the same frame.
TEST(LocalizationPublisher, FrameAloneIsNotPublished) {
  Fixture fixture(LocalizationPublisherParams(), "publisher_pairing");
  fixture.wait_for_discovery(1);
  fixture.publisher->on_frame(make_frame(0, 0.0));
  fixture.spin_for(300ms);
  EXPECT_TRUE(fixture.poses.empty());
  EXPECT_TRUE(fixture.odometries.empty());
  EXPECT_TRUE(fixture.transforms.empty());
}

TEST(LocalizationPublisher, StatusWithoutMatchingFramePublishesStatusOnly) {
  Fixture fixture(LocalizationPublisherParams(), "publisher_unmatched");
  fixture.wait_for_discovery(1);
  fixture.publisher->on_frame(make_frame(0, 0.0));
  deliver(*fixture.publisher, frame_status(5, LocalizationState::TRACKING));
  ASSERT_TRUE(fixture.spin_until([&] {return fixture.statuses.size() >= 1;}));
  fixture.spin_for(300ms);
  EXPECT_TRUE(fixture.poses.empty());
  EXPECT_TRUE(fixture.transforms.empty());
  // The pending frame is still paired with its own status
  deliver(*fixture.publisher, frame_status(0, LocalizationState::TRACKING));
  ASSERT_TRUE(fixture.spin_until([&] {return fixture.poses.size() >= 1;}));
}

TEST(LocalizationPublisher, FrameReplacedBeforeItsStatusIsDroppedAndCounted) {
  Fixture fixture(LocalizationPublisherParams(), "publisher_replaced");
  fixture.wait_for_discovery(1);
  fixture.publisher->on_frame(make_frame(0, 0.0));
  fixture.publisher->on_frame(make_frame(1, 0.0));
  deliver(*fixture.publisher, frame_status(1, LocalizationState::TRACKING));
  ASSERT_TRUE(fixture.spin_until([&] {return fixture.poses.size() >= 1;}));
  fixture.spin_for(200ms);
  ASSERT_EQ(fixture.poses.size(), 1u);
  EXPECT_EQ(key(fixture.poses[0].header.stamp), key(to_msg(kStart + kDt)));
  EXPECT_EQ(fixture.publisher->unpaired_frames(), 1u);
}

// Two frames at one stamp: the second is dropped as stale, so the pending frame is the first. The
// status of the second must not publish it with a state that is not its own.
TEST(LocalizationPublisher, StatusOfAnotherFrameAtTheSameStampDoesNotPublishThePendingFrame) {
  Fixture fixture(LocalizationPublisherParams(), "publisher_other_frame");
  fixture.wait_for_discovery(1);
  FrameEstimate first = make_frame(0, 0.0);
  first.frame_id = 5;
  FrameEstimate second = make_frame(0, 0.0);
  second.frame_id = 6;
  fixture.publisher->on_frame(first);
  fixture.publisher->on_frame(second);
  glim_localization::LocalizationStatus status = frame_status(0, LocalizationState::DEGRADED);
  status.frame_id = 6;
  deliver(*fixture.publisher, status);
  ASSERT_TRUE(fixture.spin_until([&] {return fixture.statuses.size() >= 1;}));
  fixture.spin_for(300ms);
  EXPECT_TRUE(fixture.poses.empty());
  EXPECT_TRUE(fixture.odometries.empty());
  EXPECT_TRUE(fixture.transforms.empty());
  EXPECT_EQ(fixture.publisher->unpaired_frames(), 1u);
  EXPECT_EQ(fixture.publisher->stale_frames(), 1u);
  ASSERT_EQ(fixture.statuses.size(), 1u);
  EXPECT_EQ(fixture.statuses[0].state, StatusMsg::DEGRADED);
}

// A frame without an id (-1) pairs by stamp only, whatever the id of the status
TEST(LocalizationPublisher, FrameWithoutAnIdPairsByStamp) {
  Fixture fixture(LocalizationPublisherParams(), "publisher_no_frame_id");
  fixture.wait_for_discovery(1);
  const FrameEstimate frame = make_frame(0, 0.0);
  ASSERT_EQ(frame.frame_id, -1);
  fixture.publisher->on_frame(frame);
  glim_localization::LocalizationStatus status = frame_status(0, LocalizationState::TRACKING);
  status.frame_id = 3;
  deliver(*fixture.publisher, status);
  ASSERT_TRUE(fixture.spin_until([&] {return fixture.poses.size() >= 1;}));
  EXPECT_EQ(fixture.publisher->unpaired_frames(), 0u);
}

// #325: the pose of a frame goes out on its state, before the core has evaluated its status. The
// status that follows carries the pose age taken at the pose.
TEST(LocalizationPublisher, PoseIsPublishedOnTheFrameStateBeforeItsStatus) {
  LocalizationPublisherParams params;
  params.diagnostics_period = 0.0;
  Fixture fixture(params, "publisher_early_state", sim_time_options());
  SimClock clock(fixture);
  ASSERT_TRUE(clock.wait_for_subscriber());
  fixture.wait_for_discovery(1);
  constexpr double kNow = 30.0;
  ASSERT_TRUE(clock.set(kNow));
  const FrameEstimate frame = make_frame_at(kNow - 0.2, make_pose(0.0, 0.0, 0.0));
  fixture.receive(frame.stamp, kNow - 0.2);
  fixture.publisher->on_frame(frame);
  glim_localization::LocalizationStatus status;
  status.state = LocalizationState::TRACKING;
  status.stamp = frame.stamp;
  status.frame_id = 0;
  fixture.publisher->on_frame_state(state_of(status));
  ASSERT_TRUE(fixture.spin_until([&] {
      return fixture.poses.size() >= 1 && fixture.odometries.size() >= 1;
    }));
  fixture.spin_for(200ms);
  EXPECT_TRUE(fixture.statuses.empty()) << "no status before on_status";
  // The clock moves on during the status evaluation: the age is the one at the pose
  ASSERT_TRUE(clock.set(kNow + 1.0));
  fixture.publisher->on_status(status);
  ASSERT_TRUE(fixture.spin_until([&] {return fixture.statuses.size() >= 1;}));
  EXPECT_NEAR(fixture.statuses[0].pose_age, 0.2, 1e-6);
  EXPECT_EQ(fixture.poses.size(), 1u);
  // publish_lost repeats the stamp and id of the last frame: no second age
  status.state = LocalizationState::LOST;
  fixture.publisher->on_status(status);
  ASSERT_TRUE(fixture.spin_until([&] {return fixture.statuses.size() >= 2;}));
  EXPECT_TRUE(std::isnan(fixture.statuses[1].pose_age));
  EXPECT_EQ(fixture.publisher->unpaired_frames(), 0u);
}

// The state of the frame decides its outputs, not the status: a LOST state gives no pose, a
// DEGRADED state widens the covariance, whatever the status says.
TEST(LocalizationPublisher, TheFrameStateDecidesThePoseAndItsCovariance) {
  LocalizationPublisherParams params;
  params.pose_covariance_diagonal = {0.1, 0.2, 0.3, 0.01, 0.02, 0.03};
  params.degraded_covariance_scale = 4.0;
  Fixture fixture(params, "publisher_state_decides");
  fixture.wait_for_discovery(1);
  const auto send = [&](int k, LocalizationState state, LocalizationState status_state) {
      fixture.publisher->on_frame(make_frame(k, 0.0));
      glim_localization::LocalizationStatus status = frame_status(k, state);
      fixture.publisher->on_frame_state(state_of(status));
      status.state = status_state;
      fixture.publisher->on_status(status);
    };
  send(0, LocalizationState::LOST, LocalizationState::TRACKING);
  send(1, LocalizationState::DEGRADED, LocalizationState::TRACKING);
  ASSERT_TRUE(fixture.spin_until([&] {
      return fixture.statuses.size() >= 2 && fixture.poses.size() >= 1;
    }));
  fixture.spin_for(200ms);
  ASSERT_EQ(fixture.poses.size(), 1u);
  EXPECT_EQ(key(fixture.poses[0].header.stamp), key(to_msg(kStart + kDt)));
  EXPECT_DOUBLE_EQ(fixture.poses[0].pose.covariance[0], 0.4);
  EXPECT_EQ(fixture.publisher->unpaired_frames(), 0u);
}

// A status of a frame whose state did not come does not publish the frame: the next frame replaces
// it and counts it as unpaired. The core always hands out the state first.
TEST(LocalizationPublisher, StatusWithoutTheFrameStateDoesNotPublishTheFrame) {
  Fixture fixture(LocalizationPublisherParams(), "publisher_no_state");
  fixture.wait_for_discovery(1);
  fixture.publisher->on_frame(make_frame(0, 0.0));
  fixture.publisher->on_status(frame_status(0, LocalizationState::TRACKING));
  fixture.feed(make_frame(1, 0.0));
  ASSERT_TRUE(fixture.spin_until([&] {
      return fixture.statuses.size() >= 2 && fixture.poses.size() >= 1;
    }));
  fixture.spin_for(200ms);
  ASSERT_EQ(fixture.poses.size(), 1u);
  EXPECT_EQ(key(fixture.poses[0].header.stamp), key(to_msg(kStart + kDt)));
  EXPECT_EQ(fixture.publisher->unpaired_frames(), 1u);
}

// A reset status carries stamp = min_stamp, which is not a time of the clock. With no frame and no
// clock yet (use_sim_time without /clock) it is published with stamp 0: that is the time we know.
TEST(LocalizationPublisher, ResetStatusBeforeAnyTimeIsKnownIsStampedZero) {
  Fixture fixture(LocalizationPublisherParams(), "publisher_reset_no_time",
    rclcpp::NodeOptions().parameter_overrides({rclcpp::Parameter("use_sim_time", true)}));
  fixture.wait_for_discovery(1);
  glim_localization::LocalizationStatus status;
  status.stamp = 12.5;
  status.reset_count = 1;
  status.last_reset_reason = ResetReason::EXTERNAL;
  deliver(*fixture.publisher, status);
  ASSERT_TRUE(fixture.spin_until([&] {return fixture.statuses.size() >= 1;}));
  ASSERT_EQ(fixture.statuses.size(), 1u);
  EXPECT_EQ(key(fixture.statuses[0].header.stamp), 0);
  EXPECT_EQ(fixture.statuses[0].reset_count, 1);
}

// A frame whose status comes after an external reset status is from before the reset. It is
// dropped, so odom->base is re-anchored at the first frame after the reset and does not step.
TEST(LocalizationPublisher, PendingFrameIsDroppedAtAResetStatus) {
  Fixture fixture(LocalizationPublisherParams(), "publisher_reset_pending");
  fixture.wait_for_discovery(1);
  for (int k = 0; k < 3; ++k) {
    fixture.feed(make_frame(k, 0.0));
  }
  fixture.publisher->on_frame(make_frame(3, 0.0));
  fixture.reset(ResetReason::EXTERNAL);
  deliver(*fixture.publisher, frame_status(3, LocalizationState::TRACKING, fixture.reset_count));
  // The first frame after the reset is 30 m away
  fixture.feed(make_frame_at(kStart + 4 * kDt, make_pose(30.0, 0.0, 0.0)));
  ASSERT_TRUE(fixture.spin_until([&] {
      return fixture.statuses.size() >= 6 && fixture.count("odom", "base_link") >= 4;
    }));
  fixture.spin_for(200ms);
  EXPECT_EQ(fixture.poses.size(), 4u);
  EXPECT_FALSE(fixture.find("odom", "base_link", key(to_msg(kStart + 3 * kDt))));
  EXPECT_EQ(fixture.publisher->unpaired_frames(), 1u);
  const auto before = fixture.find("odom", "base_link", key(to_msg(kStart + 2 * kDt)));
  const auto after = fixture.find("odom", "base_link", key(to_msg(kStart + 4 * kDt)));
  ASSERT_TRUE(before && after);
  EXPECT_LT(pose_step(*before, *after), 1e-9);
}

// internal_odom: a LOST frame gives no pose, odometry or map->odom, only odom->base. The first LOST
// frame is already suppressed, and the frame after it is published again.
TEST(LocalizationPublisher, LostFrameIsSuppressedExceptOdomBase) {
  Fixture fixture(LocalizationPublisherParams(), "publisher_lost");
  fixture.wait_for_discovery(1);
  fixture.feed(make_frame(0, 0.0));
  fixture.feed(make_frame(1, 0.0), LocalizationState::LOST);
  fixture.feed(make_frame(2, 0.0));
  ASSERT_TRUE(fixture.spin_until([&] {
      return fixture.statuses.size() >= 3 && fixture.count("odom", "base_link") >= 3 &&
             fixture.odometries.size() >= 2;
    }));
  fixture.spin_for(200ms);
  ASSERT_EQ(fixture.poses.size(), 2u);
  EXPECT_EQ(key(fixture.poses[0].header.stamp), key(to_msg(kStart)));
  EXPECT_EQ(key(fixture.poses[1].header.stamp), key(to_msg(kStart + 2 * kDt)));
  EXPECT_EQ(fixture.odometries.size(), 2u);
  EXPECT_EQ(fixture.count("map", "odom"), 2u);
  EXPECT_EQ(fixture.count("odom", "base_link"), 3u);
  EXPECT_TRUE(fixture.find("odom", "base_link", key(to_msg(kStart + kDt))));
  EXPECT_FALSE(fixture.find("map", "odom", key(to_msg(kStart + kDt))));
  // ~/status still reports the lost state
  EXPECT_EQ(fixture.statuses[1].state, StatusMsg::LOST);
}

// Only LOST is suppressed: INITIALIZING and DEGRADED publish the pose, odometry and TF.
TEST(LocalizationPublisher, InitializingAndDegradedPublishPoseAndTf) {
  Fixture fixture(LocalizationPublisherParams(), "publisher_states");
  fixture.wait_for_discovery(1);
  fixture.feed(make_frame(0, 0.0), LocalizationState::INITIALIZING);
  fixture.feed(make_frame(1, 0.0), LocalizationState::DEGRADED);
  ASSERT_TRUE(fixture.spin_until([&] {
      return fixture.statuses.size() >= 2 && fixture.poses.size() >= 2 &&
             fixture.odometries.size() >= 2 && fixture.count("map", "odom") >= 2 &&
             fixture.count("odom", "base_link") >= 2;
    }));
  for (int k = 0; k < 2; ++k) {
    const auto stamp = key(to_msg(kStart + k * kDt));
    EXPECT_EQ(key(fixture.poses[k].header.stamp), stamp) << "frame " << k;
    EXPECT_EQ(key(fixture.odometries[k].header.stamp), stamp) << "frame " << k;
    EXPECT_TRUE(fixture.find("map", "odom", stamp)) << "frame " << k;
    EXPECT_TRUE(fixture.find("odom", "base_link", stamp)) << "frame " << k;
  }
  EXPECT_EQ(fixture.statuses.at(0).state, StatusMsg::INITIALIZING);
  EXPECT_EQ(fixture.statuses.at(1).state, StatusMsg::DEGRADED);
}

TEST(LocalizationPublisher, ExternalOdomPublishesNothingInLost) {
  LocalizationPublisherParams params;
  params.tf_mode = TfMode::EXTERNAL_ODOM;
  Fixture fixture(params, "publisher_external_lost");
  fixture.wait_for_discovery(1);
  fixture.feed(make_frame(0, 0.0), LocalizationState::LOST);
  ASSERT_TRUE(fixture.spin_until([&] {return fixture.statuses.size() >= 1;}));
  fixture.spin_for(300ms);
  EXPECT_TRUE(fixture.poses.empty());
  EXPECT_TRUE(fixture.transforms.empty());
  EXPECT_EQ(fixture.publisher->tf_lookup_failures(), 0u);
}

// TRACKING, LOST, then an external reset: odom->base resumes where the last one was.
TEST(LocalizationPublisher, ResumesAfterLostAndExternalResetWithoutOdomBaseStep) {
  Fixture fixture(LocalizationPublisherParams(), "publisher_resume");
  fixture.wait_for_discovery(1);
  for (int k = 0; k < 3; ++k) {
    fixture.feed(make_frame(k, 0.0));
  }
  fixture.feed(make_frame_at(kStart + 3 * kDt, make_pose(1.0, 0.0, 0.0)), LocalizationState::LOST);
  fixture.feed(make_frame_at(kStart + 4 * kDt, make_pose(5.0, 0.0, 0.0)), LocalizationState::LOST);
  fixture.reset(ResetReason::EXTERNAL);
  fixture.feed(make_frame_at(kStart + 5 * kDt, make_pose(40.0, 0.0, 0.0)));
  ASSERT_TRUE(fixture.spin_until([&] {
      return fixture.count("odom", "base_link") >= 6 && fixture.count("map", "odom") >= 4;
    }));
  const auto last_lost = fixture.find("odom", "base_link", key(to_msg(kStart + 4 * kDt)));
  const auto resumed = fixture.find("odom", "base_link", key(to_msg(kStart + 5 * kDt)));
  ASSERT_TRUE(last_lost && resumed);
  EXPECT_LT(pose_step(*last_lost, *resumed), 1e-9);
  const auto map_odom = fixture.find("map", "odom", key(to_msg(kStart + 5 * kDt)));
  ASSERT_TRUE(map_odom);
  EXPECT_NEAR(map_odom->translation().x(), 35.0, 1e-6);
}

// M1: an external reset after a long pause does not move odom->base, wherever the new pose is.
TEST(LocalizationPublisher, ExternalResetAfterALongPauseDoesNotStepOdomBase) {
  const std::vector<std::pair<std::string, Eigen::Isometry3d>> cases = {{"publisher_pause_same",
    make_pose(0.5, 0.0, 0.0)}, {"publisher_pause_far", make_pose(20.0, 5.0, 0.3)}};
  for (const auto & [name, after] : cases) {
    Fixture fixture(LocalizationPublisherParams(), name);
    fixture.wait_for_discovery(1);
    fixture.feed(make_frame_at(100.0, make_pose(0.0, 0.0, 0.0), Eigen::Vector3d(5.0, 0.0, 0.0)));
    fixture.feed(make_frame_at(100.1, make_pose(0.5, 0.0, 0.0), Eigen::Vector3d(5.0, 0.0, 0.0)));
    fixture.reset(ResetReason::EXTERNAL);
    fixture.feed(make_frame_at(160.1, after));
    ASSERT_TRUE(fixture.spin_until([&] {
        return fixture.count("odom", "base_link") >= 3 && fixture.count("map", "odom") >= 3;
      }))
      << name;
    const auto before_odom = fixture.find("odom", "base_link", key(to_msg(100.1)));
    const auto after_odom = fixture.find("odom", "base_link", key(to_msg(160.1)));
    const auto before_map = fixture.find("map", "odom", key(to_msg(100.1)));
    const auto after_map = fixture.find("map", "odom", key(to_msg(160.1)));
    ASSERT_TRUE(before_odom && after_odom && before_map && after_map) << name;
    EXPECT_LT(pose_step(*before_odom, *after_odom), 1e-9) << name;
    const Eigen::Isometry3d composed = *after_map * *after_odom;
    EXPECT_LT(pose_step(composed, after), 1e-6) << name;
    if (name == "publisher_pause_far") {
      EXPECT_GT(pose_step(*before_map, *after_map), 1.0);
    }
  }
}

// M3: the motion between two frames is the pose's, however long the interval is.
TEST(LocalizationPublisher, OdomBaseMotionAfterDroppedFramesEqualsThePoseMotion) {
  Fixture fixture(LocalizationPublisherParams(), "publisher_dropped");
  fixture.wait_for_discovery(1);
  // 10 m/s and 1 rad/s over 1 s: an arc of radius 10 m
  const Eigen::Isometry3d end = make_pose(10.0 * std::sin(1.0), 10.0 * (1.0 - std::cos(1.0)), 1.0);
  fixture.feed(make_frame_at(100.0, make_pose(0.0, 0.0, 0.0), Eigen::Vector3d(10.0, 0.0, 0.0),
    Eigen::Vector3d(0.0, 0.0, 1.0)));
  fixture.feed(make_frame_at(101.0, end,
    Eigen::Vector3d(10.0 * std::cos(1.0), 10.0 * std::sin(1.0), 0.0),
    Eigen::Vector3d(0.0, 0.0, 1.0)));
  ASSERT_TRUE(fixture.spin_until([&] {return fixture.count("odom", "base_link") >= 2;}));
  const auto first = fixture.find("odom", "base_link", key(to_msg(100.0)));
  const auto second = fixture.find("odom", "base_link", key(to_msg(101.0)));
  ASSERT_TRUE(first && second);
  const Eigen::Isometry3d relative = first->inverse() * *second;
  EXPECT_NEAR(relative.translation().norm(), 9.589, 1e-3);
  EXPECT_NEAR(Eigen::AngleAxisd(relative.rotation()).angle(), 1.0, 1e-9);
}

// M2/M3: without a reset the map->odom anchor is bit-identical over many frames.
TEST(LocalizationPublisher, MapOdomIsConstantWithoutAReset) {
  Fixture fixture(LocalizationPublisherParams(), "publisher_anchor");
  fixture.wait_for_discovery(1);
  for (int k = 0; k < 100; ++k) {
    fixture.feed(make_frame_at(100.0 + 0.1 * k,
      make_pose(0.37 * k, 0.11 * k * k * 0.01, 0.013 * k)));
  }
  ASSERT_TRUE(fixture.spin_until([&] {return fixture.count("map", "odom") >= 100;}));
  std::vector<geometry_msgs::msg::Transform> map_odom;
  for (const auto & t : fixture.transforms) {
    if (t.header.frame_id == "map" && t.child_frame_id == "odom") {
      map_odom.push_back(t.transform);
    }
  }
  ASSERT_EQ(map_odom.size(), 100u);
  for (const auto & t : map_odom) {
    EXPECT_EQ(t.translation.x, map_odom[0].translation.x);
    EXPECT_EQ(t.translation.y, map_odom[0].translation.y);
    EXPECT_EQ(t.translation.z, map_odom[0].translation.z);
    EXPECT_EQ(t.rotation.x, map_odom[0].rotation.x);
    EXPECT_EQ(t.rotation.y, map_odom[0].rotation.y);
    EXPECT_EQ(t.rotation.z, map_odom[0].rotation.z);
    EXPECT_EQ(t.rotation.w, map_odom[0].rotation.w);
  }
}

// An IMU gap reset does not re-anchor: map->odom stays and the new pose goes to odom->base.
TEST(LocalizationPublisher, ImuGapResetDoesNotChangeMapOdom) {
  Fixture fixture(LocalizationPublisherParams(), "publisher_imu_gap");
  fixture.wait_for_discovery(1);
  for (int k = 0; k < 5; ++k) {
    fixture.feed(make_frame(k, 0.0));
  }
  fixture.reset(ResetReason::IMU_GAP);
  for (int k = 5; k < 10; ++k) {
    fixture.feed(make_frame(k, 0.0));
  }
  fixture.reset(ResetReason::IMU_GAP);
  fixture.feed(make_frame_at(kStart + 1.0, make_pose(2.0, 0.0, 0.0)));
  ASSERT_TRUE(fixture.spin_until([&] {return fixture.count("map", "odom") >= 11;}));
  const auto first = fixture.find("map", "odom", key(to_msg(kStart)));
  const auto last = fixture.find("map", "odom", key(to_msg(kStart + 1.0)));
  ASSERT_TRUE(first && last);
  EXPECT_EQ(pose_step(*first, *last), 0.0);
}

// Pins the definition: a change of the estimate without a reset, such as a 90 deg correction, is in
// odom->base.
TEST(LocalizationPublisher, YawChangeWithoutResetGoesToOdomBase) {
  Fixture fixture(LocalizationPublisherParams(), "publisher_yaw");
  fixture.wait_for_discovery(1);
  fixture.feed(make_frame_at(100.0, make_pose(0.0, 0.0, 0.0)));
  fixture.feed(make_frame_at(100.1, make_pose(0.0, 0.0, M_PI / 2)));
  ASSERT_TRUE(fixture.spin_until([&] {return fixture.count("odom", "base_link") >= 2;}));
  const auto a = fixture.find("odom", "base_link", key(to_msg(100.0)));
  const auto b = fixture.find("odom", "base_link", key(to_msg(100.1)));
  const auto map_a = fixture.find("map", "odom", key(to_msg(100.0)));
  const auto map_b = fixture.find("map", "odom", key(to_msg(100.1)));
  ASSERT_TRUE(a && b && map_a && map_b);
  EXPECT_NEAR(pose_step(*a, *b), M_PI / 2, 1e-9);
  EXPECT_EQ(pose_step(*map_a, *map_b), 0.0);
}

// M4, N2: the twist of the base from the IMU's velocity and angular velocity, with a lever arm and
// a rotated T_base_imu.
TEST(LocalizationPublisher, TwistOfASpinInPlaceHasNoLinearPartWithALeverArm) {
  LocalizationPublisherParams params;
  params.tf_mode = TfMode::NONE;
  // the IMU is 1 m ahead of the base
  params.T_base_imu.translation() = Eigen::Vector3d(1.0, 0.0, 0.0);
  Fixture fixture(params, "publisher_spin");
  fixture.wait_for_discovery(1);
  // The base spins at the origin at 1 rad/s, so the IMU moves along y at 1 m/s
  fixture.feed(make_frame_at(100.0, Eigen::Isometry3d(Eigen::Translation3d(1.0, 0.0, 0.0)),
    Eigen::Vector3d(0.0, 1.0, 0.0), Eigen::Vector3d(0.0, 0.0, 1.0)));
  ASSERT_TRUE(fixture.spin_until([&] {return fixture.odometries.size() >= 1;}));
  const auto & twist = fixture.odometries[0].twist.twist;
  EXPECT_NEAR(twist.linear.x, 0.0, 1e-12);
  EXPECT_NEAR(twist.linear.y, 0.0, 1e-12);
  EXPECT_NEAR(twist.linear.z, 0.0, 1e-12);
  EXPECT_NEAR(twist.angular.z, 1.0, 1e-12);
}

TEST(LocalizationPublisher, TwistMatchesTheBaseMotionWithARotatedBaseImu) {
  LocalizationPublisherParams params;
  params.tf_mode = TfMode::NONE;
  params.T_base_imu = Eigen::Isometry3d::Identity();
  params.T_base_imu.linear() = (Eigen::AngleAxisd(M_PI / 2,
    Eigen::Vector3d::UnitZ()) * Eigen::AngleAxisd(0.3,
    Eigen::Vector3d::UnitX())).toRotationMatrix();
  params.T_base_imu.translation() = Eigen::Vector3d(1.0, 0.5, 0.2);
  Fixture fixture(params, "publisher_twist");
  fixture.wait_for_discovery(1);

  // A rigid body: the base moves with v and rotates with omega (both in the map frame)
  Eigen::Isometry3d T_map_base = Eigen::Isometry3d::Identity();
  T_map_base.linear() = (Eigen::AngleAxisd(0.7, Eigen::Vector3d::UnitZ()) * Eigen::AngleAxisd(0.1,
    Eigen::Vector3d::UnitY())).toRotationMatrix();
  T_map_base.translation() = Eigen::Vector3d(3.0, -2.0, 0.5);
  const Eigen::Vector3d v_base_map(1.0, 2.0, 0.5);
  const Eigen::Vector3d omega_map(0.1, -0.2, 0.8);
  const Eigen::Isometry3d T_map_imu = T_map_base * params.T_base_imu;
  const Eigen::Vector3d v_imu_map = v_base_map +
    omega_map.cross(T_map_base.rotation() * params.T_base_imu.translation());
  const Eigen::Vector3d w_imu = T_map_imu.rotation().transpose() * omega_map;

  fixture.feed(make_frame_at(100.0, T_map_imu, v_imu_map, w_imu));
  ASSERT_TRUE(fixture.spin_until([&] {return fixture.odometries.size() >= 1;}));
  const Eigen::Vector3d linear = T_map_base.rotation().transpose() * v_base_map;
  const Eigen::Vector3d angular = T_map_base.rotation().transpose() * omega_map;
  const auto & twist = fixture.odometries[0].twist.twist;
  EXPECT_NEAR(twist.linear.x, linear.x(), 1e-9);
  EXPECT_NEAR(twist.linear.y, linear.y(), 1e-9);
  EXPECT_NEAR(twist.linear.z, linear.z(), 1e-9);
  EXPECT_NEAR(twist.angular.x, angular.x(), 1e-9);
  EXPECT_NEAR(twist.angular.y, angular.y(), 1e-9);
  EXPECT_NEAR(twist.angular.z, angular.z(), 1e-9);
  // The pose is the base's, not the IMU's
  EXPECT_LT(pose_step(to_eigen(fixture.poses[0].pose.pose), T_map_base), 1e-9);
}

TEST(LocalizationPublisher, FrameWithNonFiniteAngularVelocityIsDropped) {
  Fixture fixture(LocalizationPublisherParams(), "publisher_nan_w");
  fixture.wait_for_discovery(1);
  fixture.feed(make_frame_at(100.0, make_pose(0, 0, 0), Eigen::Vector3d::Zero(),
    Eigen::Vector3d(std::nan(""), 0.0, 0.0)));
  ASSERT_TRUE(fixture.spin_until([&] {return fixture.statuses.size() >= 1;}));
  fixture.spin_for(200ms);
  EXPECT_TRUE(fixture.poses.empty());
}

// N6: an older frame publishes nothing, unless an external reset came since.
TEST(LocalizationPublisher, OlderFrameIsDroppedUnlessAnExternalResetCameFirst) {
  Fixture fixture(LocalizationPublisherParams(), "publisher_stale");
  fixture.wait_for_discovery(1);
  for (int k = 0; k < 3; ++k) {
    fixture.feed(make_frame(k, 0.0));
  }
  fixture.feed(make_frame(1, 0.0));  // older
  fixture.feed(make_frame(2, 0.0));  // same stamp
  ASSERT_TRUE(fixture.spin_until([&] {return fixture.statuses.size() >= 5;}));
  fixture.spin_for(200ms);
  EXPECT_EQ(fixture.poses.size(), 3u);
  EXPECT_EQ(fixture.count("odom", "base_link"), 3u);
  EXPECT_EQ(fixture.publisher->stale_frames(), 2u);

  fixture.reset(ResetReason::IMU_GAP);
  fixture.feed(make_frame(0, 0.0));
  fixture.spin_for(200ms);
  EXPECT_EQ(fixture.poses.size(), 3u) << "an IMU gap reset does not allow an older stamp";

  fixture.reset(ResetReason::EXTERNAL);
  fixture.feed(make_frame(0, 0.0));
  ASSERT_TRUE(fixture.spin_until([&] {return fixture.poses.size() >= 4;}));
  EXPECT_EQ(key(fixture.poses[3].header.stamp), key(to_msg(kStart)));
}

// N4: a status that is not for a frame is stamped with the last frame stamp.
TEST(LocalizationPublisher, ResetStatusIsStampedWithTheLastFrameStamp) {
  Fixture fixture(LocalizationPublisherParams(), "publisher_reset_stamp");
  fixture.wait_for_discovery(1);
  fixture.feed(make_frame(2, 0.0));
  fixture.reset(ResetReason::EXTERNAL);
  ASSERT_TRUE(fixture.spin_until([&] {return fixture.statuses.size() >= 2;}));
  EXPECT_EQ(key(fixture.statuses[1].header.stamp), key(to_msg(kStart + 2 * kDt)));
}

// N1: the stamp loses ns at epoch scale; an odom sample at exactly the frame stamp must still be
// found.
TEST(LocalizationPublisher, ExternalOdomFindsSamplesAtEpochScaleStamps) {
  LocalizationPublisherParams params;
  params.tf_mode = TfMode::EXTERNAL_ODOM;
  Fixture fixture(params, "publisher_epoch");
  auto fake_node = std::make_shared<rclcpp::Node>("fake_odom_epoch");
  fixture.executor_.add_node(fake_node);
  tf2_ros::TransformBroadcaster fake(fake_node);
  ASSERT_TRUE(fixture.spin_until([&] {return fake_node->count_subscribers("/tf") >= 2;}));
  fixture.wait_for_discovery(2);

  constexpr int kEpochFrames = 200;
  constexpr int64_t kBaseNs = 1700000000123456789LL;
  // 73 100 937 ns: the residues modulo 1 us spread over the whole range, so several stamps are 1 to
  // 120 ns below a microsecond boundary, where the double of the stamp can be after the sample
  constexpr int64_t kStepNs = 73100937LL;
  auto odom_stamp_ns = [&](int k) {return kBaseNs + k * kStepNs;};
  // The frame stamp: the double of the integer nanoseconds, as a stamp that went through a double
  auto frame_stamp = [](int64_t ns) {
      return static_cast<double>(ns / 1000000000LL) +
             static_cast<double>(ns % 1000000000LL) * 1e-9;
    };
  auto send = [&](int64_t ns, double x) {
      geometry_msgs::msg::TransformStamped t;
      t.header.frame_id = "odom";
      t.child_frame_id = "base_link";
      t.header.stamp.sec = static_cast<int32_t>(ns / 1000000000LL);
      t.header.stamp.nanosec = static_cast<uint32_t>(ns % 1000000000LL);
      t.transform.translation.x = x;
      t.transform.rotation.w = 1.0;
      fake.sendTransform(t);
      const tf2::TimePoint tp{std::chrono::nanoseconds(ns)};
      ASSERT_TRUE(fixture.spin_until([&] {
          return fixture.publisher->tf_buffer()->canTransform("odom", "base_link", tp);
        }));
    };
  // The sample before the first frame, so that no lookup needs extrapolation
  send(kBaseNs - 100000000LL, -0.1);
  int near_boundary = 0;
  for (int k = 0; k < kEpochFrames; ++k) {
    const int64_t ns = odom_stamp_ns(k);
    near_boundary += (ns % 1000 >= 880) ? 1 : 0;
    // The newest odom sample is the one at the frame stamp
    send(ns, 0.1 * k);
    fixture.feed(make_frame_at(frame_stamp(ns), make_pose(0.1 * k, 0.0, 0.0)));
  }
  ASSERT_GE(near_boundary, 10);
  // Each frame ends as a published map->odom or as a counted lookup failure
  ASSERT_TRUE(fixture.spin_until([&] {
      return fixture.count("map", "odom") + fixture.publisher->tf_lookup_failures() >=
             static_cast<size_t>(kEpochFrames);
    }));
  EXPECT_EQ(fixture.count("map", "odom"), static_cast<size_t>(kEpochFrames));
  EXPECT_EQ(fixture.publisher->tf_lookup_failures(), 0u);
  // The odom moves 0.1 m per 73 ms, and the pose follows it, so map->odom is (0, 0, 0.5) (the z of
  // make_pose) only when the lookup is at the frame stamp: a lookup 1 ms earlier is 1.4 mm off, and
  // 50 ms earlier 68 mm
  for (int k = 0; k < kEpochFrames; ++k) {
    const auto map_odom = fixture.find("map", "odom", key(to_msg(frame_stamp(odom_stamp_ns(k)))));
    ASSERT_TRUE(map_odom) << "frame " << k;
    EXPECT_LT((map_odom->translation() - Eigen::Vector3d(0.0, 0.0, 0.5)).norm(), 1e-5)
      << "frame " << k;
  }
  fixture.executor_.remove_node(fake_node);
}

// ~/aligned_points is the scan of the published frame in the map frame, at the frame stamp.
TEST(LocalizationPublisher, AlignedPointsAreTheScanInTheMapFrame) {
  Fixture fixture(LocalizationPublisherParams(), "publisher_aligned");
  fixture.wait_for_discovery(1);
  fixture.subscribe_aligned_points();
  const FrameEstimate frame = make_frame_with_points(3);
  fixture.feed(frame);
  ASSERT_TRUE(fixture.spin_until([&] {return fixture.aligned_points.size() >= 1;}));

  const auto & cloud = fixture.aligned_points[0];
  EXPECT_EQ(cloud.header.frame_id, "map");
  EXPECT_EQ(key(cloud.header.stamp), key(to_msg(frame.stamp)));
  ASSERT_EQ(cloud.fields.size(), 3u);
  for (size_t k = 0; k < 3; ++k) {
    EXPECT_EQ(cloud.fields[k].name, std::string(1, "xyz"[k]));
    EXPECT_EQ(cloud.fields[k].datatype, sensor_msgs::msg::PointField::FLOAT32);
  }
  ASSERT_EQ(cloud.width * cloud.height, frame.points_imu->size());
  for (size_t i = 0; i < frame.points_imu->size(); ++i) {
    const Eigen::Vector3d expected = frame.T_map_imu * frame.points_imu->points[i].head<3>();
    EXPECT_LT((cloud_point(cloud, i) - expected).norm(), 1e-5) << "point " << i;
  }
  EXPECT_EQ(fixture.publisher->aligned_clouds(), 1u);
}

// aligned_points_voxel keeps one point, the centroid, per voxel: the first and the last point share
// a 1 m voxel (identity pose).
TEST(LocalizationPublisher, AlignedPointsAreDownsampledByTheVoxel) {
  LocalizationPublisherParams params;
  params.aligned_points_voxel = 1.0;
  Fixture fixture(params, "publisher_aligned_voxel");
  fixture.wait_for_discovery(1);
  fixture.subscribe_aligned_points();
  FrameEstimate frame = make_frame_with_points(0);
  frame.T_map_imu = Eigen::Isometry3d::Identity();
  fixture.feed(frame);
  ASSERT_TRUE(fixture.spin_until([&] {return fixture.aligned_points.size() >= 1;}));
  const auto & cloud = fixture.aligned_points[0];
  ASSERT_EQ(cloud.width, 3u);
  EXPECT_LT((cloud_point(cloud, 0) - Eigen::Vector3d(1.05, 0.05, 0.05)).norm(), 1e-5);
}

// LOST publishes no aligned points, as no pose; the frame after it is published again.
TEST(LocalizationPublisher, AlignedPointsAreNotPublishedInLost) {
  Fixture fixture(LocalizationPublisherParams(), "publisher_aligned_lost");
  fixture.wait_for_discovery(1);
  fixture.subscribe_aligned_points();
  fixture.feed(make_frame_with_points(0));
  ASSERT_TRUE(fixture.spin_until([&] {return fixture.aligned_points.size() >= 1;}));
  fixture.feed(make_frame_with_points(1), LocalizationState::LOST);
  fixture.feed(make_frame_with_points(2));
  ASSERT_TRUE(fixture.spin_until([&] {
      return fixture.statuses.size() >= 3 && fixture.aligned_points.size() >= 2;
    }));
  fixture.spin_for(200ms);
  EXPECT_EQ(fixture.publisher->aligned_clouds(), 2u);
  ASSERT_EQ(fixture.aligned_points.size(), 2u);
  EXPECT_EQ(key(fixture.aligned_points[0].header.stamp), key(to_msg(kStart)));
  EXPECT_EQ(key(fixture.aligned_points[1].header.stamp), key(to_msg(kStart + 2 * kDt)));
}

// Without a subscriber no cloud is built; with publish_aligned_points false there is no topic.
TEST(LocalizationPublisher, AlignedPointsAreBuiltOnlyForASubscriber) {
  {
    Fixture fixture(LocalizationPublisherParams(), "publisher_aligned_none");
    fixture.wait_for_discovery(1);
    fixture.feed(make_frame_with_points(0));
    ASSERT_TRUE(fixture.spin_until([&] {return fixture.poses.size() >= 1;}));
    EXPECT_EQ(fixture.publisher->aligned_clouds(), 0u);
  }
  {
    LocalizationPublisherParams params;
    params.publish_aligned_points = false;
    Fixture fixture(params, "publisher_aligned_off");
    fixture.wait_for_discovery(1);
    EXPECT_EQ(fixture.node_->count_publishers("/publisher_aligned_off/aligned_points"), 0u);
    // A listener gets nothing, while ~/pose is published
    fixture.subscribe_aligned_points(false);
    fixture.spin_for(200ms);
    fixture.feed(make_frame_with_points(0));
    ASSERT_TRUE(fixture.spin_until([&] {return fixture.poses.size() >= 1;}));
    fixture.spin_for(300ms);
    EXPECT_TRUE(fixture.aligned_points.empty());
    EXPECT_EQ(fixture.publisher->aligned_clouds(), 0u);
  }
}

// read_publisher_params reads both keys from localization_ros and rejects a negative voxel
TEST(LocalizationPublisher, AlignedPointsKeysAreReadFromTheConfig) {
  const auto config_for = [](const std::string & name, const std::string & section) {
      const std::string path = testing::TempDir() + name;
      std::ofstream(path) << "{\"localization_ros\": {" << section << "}}";
      return glim::Config(path);
    };
  const auto defaults = glim_localization_ros2::read_publisher_params(
    config_for("aligned_points_default.json", ""));
  EXPECT_TRUE(defaults.publish_aligned_points);
  EXPECT_EQ(defaults.aligned_points_voxel, 0.0);

  const auto params = glim_localization_ros2::read_publisher_params(
    config_for("aligned_points_set.json",
    "\"publish_aligned_points\": false, \"aligned_points_voxel\": 0.3"));
  EXPECT_FALSE(params.publish_aligned_points);
  EXPECT_DOUBLE_EQ(params.aligned_points_voxel, 0.3);

  EXPECT_THROW(
    glim_localization_ros2::read_publisher_params(
      config_for("aligned_points_negative.json", "\"aligned_points_voxel\": -1")),
    std::invalid_argument);
}

TEST(LocalizationPublisher, NegativeOrNonFinitePoseAgeWarnIsRejected) {
  for (const double bad : {-0.1, std::numeric_limits<double>::infinity(),
      std::numeric_limits<double>::quiet_NaN()})
  {
    LocalizationPublisherParams params;
    params.pose_age_warn = bad;
    auto node = std::make_shared<rclcpp::Node>("publisher_bad_pose_age_warn");
    EXPECT_THROW(LocalizationPublisher(*node, params), std::invalid_argument) << bad;
  }
}

TEST(LocalizationPublisher, PoseAgeWarnIsReadFromTheConfigAndOffByDefault) {
  const auto config_for = [](const std::string & name, const std::string & section) {
      const std::string path = testing::TempDir() + name;
      std::ofstream(path) << "{\"localization_ros\": {" << section << "}}";
      return glim::Config(path);
    };
  EXPECT_EQ(
    glim_localization_ros2::read_publisher_params(
      config_for("pose_age_warn_default.json", "\"diagnostics_period\": 1.0")).pose_age_warn,
    0.0);
  EXPECT_DOUBLE_EQ(
    glim_localization_ros2::read_publisher_params(
      config_for("pose_age_warn_set.json", "\"pose_age_warn\": 0.4")).pose_age_warn, 0.4);
  EXPECT_THROW(
    glim_localization_ros2::read_publisher_params(
      config_for("pose_age_warn_negative.json", "\"pose_age_warn\": -1")),
    std::invalid_argument);
}

TEST(LocalizationPublisher, NegativeAlignedPointsVoxelIsRejected) {
  LocalizationPublisherParams params;
  params.aligned_points_voxel = -0.1;
  auto node = std::make_shared<rclcpp::Node>("publisher_aligned_bad_voxel");
  EXPECT_THROW(LocalizationPublisher(*node, params), std::invalid_argument);
}

namespace
{

constexpr std::array<double, 6> kPoseDiagonal = {0.01, 0.02, 0.03, 0.004, 0.005, 0.006};
constexpr std::array<double, 6> kTwistDiagonal = {0.1, 0.2, 0.3, 0.04, 0.05, 0.06};

/// Publishes one frame per state and waits for the pose and odometry of each (LOST gives none)
void feed_states(Fixture & fixture, const std::vector<LocalizationState> & states)
{
  fixture.wait_for_discovery(1);
  int k = 0;
  size_t published = 0;
  for (const auto state : states) {
    fixture.feed(make_frame(k++, 0.0), state);
    published += state == LocalizationState::LOST ? 0 : 1;
  }
  ASSERT_TRUE(fixture.spin_until([&] {
      return fixture.statuses.size() >= states.size() && fixture.poses.size() >= published &&
             fixture.odometries.size() >= published;
    }));
  fixture.spin_for(200ms);
}

/// Every element of a 6x6 covariance: `diagonal` * scale on the diagonal and 0 elsewhere
template<typename Covariance>
void expect_diagonal(
  const Covariance & covariance, const std::array<double, 6> & diagonal, double scale,
  const std::string & what)
{
  for (size_t i = 0; i < 36; ++i) {
    const double expected = i % 7 == 0 ? diagonal[i / 7] * scale : 0.0;
    EXPECT_DOUBLE_EQ(covariance[i], expected) << what << " index " << i;
  }
}

}  // namespace

// Default: all three matrices are the message default (36 zeros), as before the keys existed.
TEST(LocalizationPublisher, CovarianceIsZeroByDefault) {
  Fixture fixture(LocalizationPublisherParams(), "publisher_cov_default");
  feed_states(fixture, {LocalizationState::TRACKING, LocalizationState::DEGRADED});
  ASSERT_EQ(fixture.poses.size(), 2u);
  ASSERT_EQ(fixture.odometries.size(), 2u);
  for (size_t k = 0; k < 2; ++k) {
    for (size_t i = 0; i < 36; ++i) {
      EXPECT_EQ(fixture.poses[k].pose.covariance[i], 0.0) << "pose " << k << " index " << i;
      EXPECT_EQ(fixture.odometries[k].pose.covariance[i], 0.0) << "odom pose " << k;
      EXPECT_EQ(fixture.odometries[k].twist.covariance[i], 0.0) << "odom twist " << k;
    }
  }
}

// A configured diagonal lands at indices 0, 7, 14, 21, 28, 35 of the pose and of the twist, and
// nowhere else; the twist diagonal is not mixed up with the pose diagonal. TRACKING is not scaled.
TEST(LocalizationPublisher, ConfiguredDiagonalsAreWrittenToPoseAndTwist) {
  LocalizationPublisherParams params;
  params.pose_covariance_diagonal = kPoseDiagonal;
  params.twist_covariance_diagonal = kTwistDiagonal;
  params.degraded_covariance_scale = 4.0;
  Fixture fixture(params, "publisher_cov_diagonal");
  feed_states(fixture, {LocalizationState::TRACKING});
  ASSERT_EQ(fixture.poses.size(), 1u);
  ASSERT_EQ(fixture.odometries.size(), 1u);
  expect_diagonal(fixture.poses[0].pose.covariance, kPoseDiagonal, 1.0, "pose");
  expect_diagonal(fixture.odometries[0].pose.covariance, kPoseDiagonal, 1.0, "odometry pose");
  expect_diagonal(fixture.odometries[0].twist.covariance, kTwistDiagonal, 1.0, "odometry twist");
}

// INITIALIZING and DEGRADED are scaled, TRACKING is not, and LOST publishes no pose at all.
TEST(LocalizationPublisher, DegradedAndInitializingAreScaledTrackingIsNot) {
  LocalizationPublisherParams params;
  params.pose_covariance_diagonal = kPoseDiagonal;
  params.twist_covariance_diagonal = kTwistDiagonal;
  params.degraded_covariance_scale = 4.0;
  Fixture fixture(params, "publisher_cov_scale");
  feed_states(fixture, {LocalizationState::INITIALIZING, LocalizationState::TRACKING,
      LocalizationState::DEGRADED, LocalizationState::LOST, LocalizationState::TRACKING});
  ASSERT_EQ(fixture.poses.size(), 4u);
  ASSERT_EQ(fixture.odometries.size(), 4u);
  const double scales[] = {4.0, 1.0, 4.0, 1.0};
  for (size_t k = 0; k < 4; ++k) {
    expect_diagonal(fixture.poses[k].pose.covariance, kPoseDiagonal, scales[k],
        "pose " + std::to_string(k));
    expect_diagonal(fixture.odometries[k].pose.covariance, kPoseDiagonal, scales[k],
        "odometry pose " + std::to_string(k));
    expect_diagonal(fixture.odometries[k].twist.covariance, kTwistDiagonal, scales[k],
        "odometry twist " + std::to_string(k));
  }
  // The frame of the LOST state (k = 3) has no pose: the stamps skip it
  EXPECT_EQ(key(fixture.poses[2].header.stamp), key(to_msg(kStart + 2 * kDt)));
  EXPECT_EQ(key(fixture.poses[3].header.stamp), key(to_msg(kStart + 4 * kDt)));
}

TEST(LocalizationPublisher, InvalidCovarianceParamsAreRejected) {
  auto node = std::make_shared<rclcpp::Node>("publisher_cov_invalid");
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  const auto rejects = [&](const std::function<void(LocalizationPublisherParams &)> & edit) {
      LocalizationPublisherParams params;
      edit(params);
      EXPECT_THROW(LocalizationPublisher(*node, params), std::invalid_argument);
    };
  rejects([](auto & p) {p.pose_covariance_diagonal[3] = -0.1;});
  rejects([&](auto & p) {p.pose_covariance_diagonal[5] = nan;});
  rejects([&](auto & p) {p.twist_covariance_diagonal[0] = inf;});
  rejects([](auto & p) {p.twist_covariance_diagonal[4] = -1e-9;});
  rejects([](auto & p) {p.degraded_covariance_scale = 0.99;});
  rejects([&](auto & p) {p.degraded_covariance_scale = nan;});
  rejects([&](auto & p) {p.degraded_covariance_scale = inf;});
  // The edge values are accepted
  LocalizationPublisherParams edge;
  edge.pose_covariance_diagonal[0] = 1e-12;
  edge.degraded_covariance_scale = 1.0;
  EXPECT_NO_THROW(LocalizationPublisher(*node, edge));
}

// read_publisher_params: the three keys, the defaults, and a wrong size
TEST(LocalizationPublisher, CovarianceKeysAreReadFromTheConfig) {
  const auto config_for = [](const std::string & name, const std::string & section) {
      const std::string path = testing::TempDir() + name;
      std::ofstream(path) << "{\"localization_ros\": {" << section << "}}";
      return glim::Config(path);
    };
  const auto defaults = glim_localization_ros2::read_publisher_params(
    config_for("covariance_default.json", ""));
  EXPECT_EQ(defaults.pose_covariance_diagonal, (std::array<double, 6>{}));
  EXPECT_EQ(defaults.twist_covariance_diagonal, (std::array<double, 6>{}));
  EXPECT_EQ(defaults.degraded_covariance_scale, 1.0);

  const auto params = glim_localization_ros2::read_publisher_params(
    config_for("covariance_set.json",
    "\"pose_covariance_diagonal\": [0.01, 0.02, 0.03, 0.004, 0.005, 0.006], "
    "\"twist_covariance_diagonal\": [0.1, 0.2, 0.3, 0.04, 0.05, 0.06], "
    "\"degraded_covariance_scale\": 4"));
  EXPECT_EQ(params.pose_covariance_diagonal, kPoseDiagonal);
  EXPECT_EQ(params.twist_covariance_diagonal, kTwistDiagonal);
  EXPECT_EQ(params.degraded_covariance_scale, 4.0);

  EXPECT_THROW(
    glim_localization_ros2::read_publisher_params(
      config_for("covariance_pose_size.json", "\"pose_covariance_diagonal\": [0.1, 0.1, 0.1]")),
    std::invalid_argument);
  EXPECT_THROW(
    glim_localization_ros2::read_publisher_params(
      config_for("covariance_twist_size.json",
      "\"twist_covariance_diagonal\": [1, 1, 1, 1, 1, 1, 1]")),
    std::invalid_argument);
  // The range is checked when the config is read (R2 configure), not only in the constructor
  EXPECT_THROW(
    glim_localization_ros2::read_publisher_params(
      config_for("covariance_pose_negative.json",
      "\"pose_covariance_diagonal\": [0.1, 0.1, -0.1, 0.1, 0.1, 0.1]")),
    std::invalid_argument);
  EXPECT_THROW(
    glim_localization_ros2::read_publisher_params(
      config_for("covariance_scale.json", "\"degraded_covariance_scale\": 0.5")),
    std::invalid_argument);
}

// read_publisher_params: the IMU-rate keys, off by default, and the range checked at configure
TEST(LocalizationPublisher, OdometryImuKeysAreReadFromTheConfig) {
  const auto config_for = [](const std::string & name, const std::string & section) {
      const std::string path = testing::TempDir() + name;
      std::ofstream(path) << "{\"localization_ros\": {" << section << "}}";
      return glim::Config(path);
    };
  const auto defaults = glim_localization_ros2::read_publisher_params(
    config_for("odometry_imu_default.json", ""));
  EXPECT_FALSE(defaults.publish_odometry_imu);
  EXPECT_EQ(defaults.odometry_imu_max_propagation, 0.5);

  const auto params = glim_localization_ros2::read_publisher_params(
    config_for("odometry_imu_set.json",
    "\"publish_odometry_imu\": true, \"odometry_imu_max_propagation\": 1.5"));
  EXPECT_TRUE(params.publish_odometry_imu);
  EXPECT_EQ(params.odometry_imu_max_propagation, 1.5);
  // 2.0 is the upper end of the accepted range
  EXPECT_EQ(
    glim_localization_ros2::read_publisher_params(
      config_for("odometry_imu_edge.json",
      "\"publish_odometry_imu\": true, \"odometry_imu_max_propagation\": 2.0")
    ).odometry_imu_max_propagation, 2.0);

  for (const char * value : {"0", "-1", "2.5"}) {
    EXPECT_THROW(
      glim_localization_ros2::read_publisher_params(
        config_for("odometry_imu_bad.json",
        std::string("\"publish_odometry_imu\": true, \"odometry_imu_max_propagation\": ") +
        value)),
      std::invalid_argument) << value;
  }
  // Read only while the output is on
  EXPECT_NO_THROW(
    glim_localization_ros2::read_publisher_params(
      config_for("odometry_imu_bad_off.json", "\"odometry_imu_max_propagation\": 9")));
}

namespace
{

constexpr double kTolerance = 0.75;
constexpr int64_t kToleranceNs = 750000000;

}  // namespace

// The tolerance is added to the stamp of map->odom only: odom->base, ~/pose, ~/odometry and
// ~/status keep the frame stamp.
TEST(LocalizationPublisher, MapOdomIsPostDatedInInternalOdomAndNothingElse) {
  LocalizationPublisherParams params;
  params.tf_mode = TfMode::INTERNAL_ODOM;
  params.map_odom_transform_tolerance = kTolerance;
  Fixture fixture(params, "publisher_tol_internal");
  fixture.wait_for_discovery(1);
  constexpr int kN = 5;
  for (int k = 0; k < kN; ++k) {
    fixture.feed(make_frame(k, 0.0));
  }
  ASSERT_TRUE(fixture.spin_until([&] {
      return fixture.poses.size() >= kN && fixture.odometries.size() >= kN &&
             fixture.statuses.size() >= kN && fixture.count("map", "odom") >= kN &&
             fixture.count("odom", "base_link") >= kN;
    }));
  for (int k = 0; k < kN; ++k) {
    const int64_t frame_stamp = key(to_msg(kStart + k * kDt));
    EXPECT_EQ(key(fixture.poses[k].header.stamp), frame_stamp) << k;
    EXPECT_EQ(key(fixture.odometries[k].header.stamp), frame_stamp) << k;
    EXPECT_EQ(key(fixture.statuses[k].header.stamp), frame_stamp) << k;
    const auto map_odom = fixture.find("map", "odom", frame_stamp + kToleranceNs);
    const auto odom_base = fixture.find("odom", "base_link", frame_stamp);
    ASSERT_TRUE(map_odom && odom_base) << k;
    // Only the stamp moves: map->odom * odom->base is still the pose of the frame
    const Eigen::Vector3d p = (*map_odom * *odom_base).translation();
    EXPECT_NEAR(p.x(), fixture.poses[k].pose.pose.position.x, 1e-9) << k;
    EXPECT_NEAR(p.y(), fixture.poses[k].pose.pose.position.y, 1e-9) << k;
    EXPECT_FALSE(fixture.find("map", "odom", frame_stamp)) << k;
    EXPECT_FALSE(fixture.find("odom", "base_link", frame_stamp + kToleranceNs)) << k;
  }
  EXPECT_EQ(fixture.count("map", "odom"), static_cast<size_t>(kN));
  EXPECT_EQ(fixture.count("odom", "base_link"), static_cast<size_t>(kN));
}

TEST(LocalizationPublisher, MapOdomIsPostDatedInExternalOdom) {
  LocalizationPublisherParams params;
  params.tf_mode = TfMode::EXTERNAL_ODOM;
  params.map_odom_transform_tolerance = kTolerance;
  Fixture fixture(params, "publisher_tol_external");
  auto fake_node = std::make_shared<rclcpp::Node>("fake_odom_tol");
  fixture.executor_.add_node(fake_node);
  tf2_ros::TransformBroadcaster fake(fake_node);
  ASSERT_TRUE(fixture.spin_until([&] {return fake_node->count_subscribers("/tf") >= 2;}));
  fixture.wait_for_discovery(2);
  constexpr int kN = 3;
  for (int k = 0; k < kN; ++k) {
    const auto frame = make_frame(k, 0.0);
    geometry_msgs::msg::TransformStamped t;
    t.header.frame_id = "odom";
    t.child_frame_id = "base_link";
    t.header.stamp = to_msg(frame.stamp);
    t.transform.rotation.w = 1.0;
    fake.sendTransform(t);
    const tf2::TimePoint tp(std::chrono::nanoseconds(key(t.header.stamp)));
    ASSERT_TRUE(fixture.spin_until([&] {
        return fixture.publisher->tf_buffer()->canTransform("odom", "base_link", tp);
      }))
      << "frame " << k;
    fixture.feed(frame);
  }
  ASSERT_TRUE(fixture.spin_until([&] {
      return fixture.poses.size() >= kN && fixture.odometries.size() >= kN &&
             fixture.statuses.size() >= kN && fixture.count("map", "odom") >= kN;
    }));
  for (int k = 0; k < kN; ++k) {
    const int64_t frame_stamp = key(to_msg(kStart + k * kDt));
    EXPECT_EQ(key(fixture.poses[k].header.stamp), frame_stamp) << k;
    EXPECT_EQ(key(fixture.odometries[k].header.stamp), frame_stamp) << k;
    EXPECT_EQ(key(fixture.statuses[k].header.stamp), frame_stamp) << k;
    const auto map_odom = fixture.find("map", "odom", frame_stamp + kToleranceNs);
    ASSERT_TRUE(map_odom) << k;
    // The other publisher's odom->base is the identity, so map->odom is the pose of the frame
    EXPECT_NEAR(map_odom->translation().x(), fixture.poses[k].pose.pose.position.x, 1e-9) << k;
    EXPECT_NEAR(map_odom->translation().y(), fixture.poses[k].pose.pose.position.y, 1e-9) << k;
    EXPECT_GT(map_odom->translation().norm(), 0.1) << k;
    EXPECT_FALSE(fixture.find("map", "odom", frame_stamp)) << k;
    // The odom->base of the other publisher is not touched
    EXPECT_TRUE(fixture.find("odom", "base_link", frame_stamp)) << k;
  }
  EXPECT_EQ(fixture.count("odom", "base_link"), static_cast<size_t>(kN));
  fixture.executor_.remove_node(fake_node);
}

// A shift past the end of the stamp range saturates at the largest stamp: seconds and nanoseconds,
// so the stamp never wraps or decreases.
TEST(LocalizationPublisher, MapOdomStampSaturates) {
  LocalizationPublisherParams params;
  params.map_odom_transform_tolerance = 1e9;
  Fixture fixture(params, "publisher_tol_saturate");
  fixture.wait_for_discovery(1);
  for (int k = 0; k < 2; ++k) {
    // 1.2e9 s + 1e9 s is past the largest int32 second
    fixture.feed(make_frame_at(1.2e9 + k * kDt, make_pose(k * kDt, 0.0, 0.0)));
  }
  ASSERT_TRUE(fixture.spin_until([&] {return fixture.count("map", "odom") >= 2;}));
  const int64_t kMax =
    static_cast<int64_t>(std::numeric_limits<int32_t>::max()) * 1000000000LL + 999999999LL;
  for (const auto & t : fixture.transforms) {
    if (t.child_frame_id == "odom") {
      EXPECT_EQ(key(t.header.stamp), kMax);
    }
  }
}

// Default 0: map->odom has the frame stamp, as before the key existed.
TEST(LocalizationPublisher, MapOdomHasTheFrameStampByDefault) {
  Fixture fixture(LocalizationPublisherParams(), "publisher_tol_default");
  fixture.wait_for_discovery(1);
  for (int k = 0; k < 3; ++k) {
    fixture.feed(make_frame(k, 0.0));
  }
  ASSERT_TRUE(fixture.spin_until([&] {
      return fixture.poses.size() >= 3 && fixture.count("map", "odom") >= 3 &&
             fixture.count("odom", "base_link") >= 3;
    }));
  for (int k = 0; k < 3; ++k) {
    const int64_t frame_stamp = key(to_msg(kStart + k * kDt));
    EXPECT_TRUE(fixture.find("map", "odom", frame_stamp)) << k;
    EXPECT_TRUE(fixture.find("odom", "base_link", frame_stamp)) << k;
  }
}

TEST(LocalizationPublisher, InvalidMapOdomToleranceIsRejected) {
  auto node = std::make_shared<rclcpp::Node>("publisher_tol_invalid");
  for (const double bad : {-0.1, -1e-9, std::numeric_limits<double>::quiet_NaN(),
      std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity()})
  {
    LocalizationPublisherParams params;
    params.map_odom_transform_tolerance = bad;
    EXPECT_THROW(LocalizationPublisher(*node, params), std::invalid_argument) << bad;
  }
  LocalizationPublisherParams edge;
  edge.map_odom_transform_tolerance = 0.0;
  EXPECT_NO_THROW(LocalizationPublisher(*node, edge));
  edge.map_odom_transform_tolerance = 1e-9;
  EXPECT_NO_THROW(LocalizationPublisher(*node, edge));
}

TEST(LocalizationPublisher, MapOdomToleranceIsReadFromTheConfig) {
  const auto config_for = [](const std::string & name, const std::string & section) {
      const std::string path = testing::TempDir() + name;
      std::ofstream(path) << "{\"localization_ros\": {" << section << "}}";
      return glim::Config(path);
    };
  EXPECT_EQ(glim_localization_ros2::read_publisher_params(
      config_for("tolerance_default.json", "")).map_odom_transform_tolerance, 0.0);
  EXPECT_EQ(glim_localization_ros2::read_publisher_params(
      config_for("tolerance_set.json", "\"map_odom_transform_tolerance\": 1.5"))
    .map_odom_transform_tolerance, 1.5);
  // The range is checked when the config is read (R2 configure), not only in the constructor
  EXPECT_THROW(
    glim_localization_ros2::read_publisher_params(
      config_for("tolerance_negative.json", "\"map_odom_transform_tolerance\": -0.5")),
    std::invalid_argument);
}

// ---- IMU-rate odom->base (publish_odometry_imu) ----

TEST(LocalizationPublisherImuRate, ExternalResetKeepsCompositionAndStepsByOneSample) {
  Fixture f(imu_params());
  prepare_imu(f);
  ASSERT_TRUE(f.publisher->imu_rate());
  f.feed(make_frame_at(kStart, make_pose(0.0, 0.0, 0.0), Eigen::Vector3d(1.0, 0.0, 0.0)));
  for (int k = 1; k <= 20; ++k) {
    ASSERT_TRUE(feed_rest_sample(f, k));
  }
  // An external reset: no output until the next paired frame, and the samples in between are kept
  f.reset(ResetReason::EXTERNAL);
  EXPECT_FALSE(feed_rest_sample(f, 21));
  EXPECT_FALSE(feed_rest_sample(f, 22));
  // 5 m and 90 deg away, moving at 1 m/s along y, 0.065 s before the newest sample
  const double late_stamp = kStart + 0.155;
  f.feed(make_frame_at(late_stamp, make_pose(5.0, 5.0, M_PI / 2), Eigen::Vector3d(0.0, 1.0, 0.0)));
  for (int k = 23; k <= 30; ++k) {
    ASSERT_TRUE(feed_rest_sample(f, k));
  }
  const auto all_arrived = [&] {
      return f.imu_odometries.size() >= 28 && odom_base_of(f).size() >= 28;
    };
  ASSERT_TRUE(f.spin_until(all_arrived));
  f.spin_for(300ms);

  // One odom->base per accepted sample, none at a frame stamp, strictly increasing stamps
  const auto base = odom_base_of(f);
  ASSERT_EQ(base.size(), 28u);
  ASSERT_EQ(f.imu_odometries.size(), 28u);
  EXPECT_FALSE(f.find("odom", "base_link", key(to_msg(kStart))));
  EXPECT_FALSE(f.find("odom", "base_link", key(to_msg(late_stamp))));
  for (size_t i = 1; i < base.size(); ++i) {
    EXPECT_GT(key(base[i].header.stamp), key(base[i - 1].header.stamp));
  }

  // inverse(A) * odom->base = the pose of ~/odometry_imu, before and after the reset
  const auto map_odom_before = f.find("map", "odom", key(to_msg(kStart)));
  const auto map_odom_after = f.find("map", "odom", key(to_msg(late_stamp)));
  ASSERT_TRUE(map_odom_before);
  ASSERT_TRUE(map_odom_after);
  for (const auto & odom : f.imu_odometries) {
    const auto odom_base = f.find("odom", "base_link", key(odom.header.stamp));
    ASSERT_TRUE(odom_base);
    const bool after = key(odom.header.stamp) > key(to_msg(imu_stamp(20)));
    const Eigen::Isometry3d composed = (after ? *map_odom_after : *map_odom_before) * *odom_base;
    EXPECT_LT(pose_step(composed, to_eigen(odom.pose.pose)), 1e-9) << odom.header.stamp.nanosec;
  }
  // map->odom steps at the reset (the map pose is 5 m away), odom->base does not: the first sample
  // after it is one interval of the new motion (0.01 m at 1 m/s) from the last one before. Against
  // the frame pose, it would be 0.075 m
  const auto last_before = to_eigen(base[19].transform);
  const auto first_after = to_eigen(base[20].transform);
  EXPECT_LE((last_before.inverse() * first_after).translation().norm(), 0.01 + 1e-9);
  EXPECT_LT(Eigen::AngleAxisd((last_before.inverse() * first_after).rotation()).angle(), 1e-9);
  EXPECT_GT(pose_step(*map_odom_before, *map_odom_after), 1.0);
}

// A frame with a non-finite bias is dropped while the output is on, so the re-anchor of an external
// reset waits for the next good frame instead of being consumed by a rejected correction
TEST(LocalizationPublisherImuRate, NonFiniteBiasFrameKeepsThePendingReanchor) {
  Fixture f(imu_params(), "publisher_imu_nan_bias");
  prepare_imu(f);
  f.feed(make_frame_at(kStart, make_pose(0.0, 0.0, 0.0)));
  for (int k = 1; k <= 5; ++k) {
    ASSERT_TRUE(feed_rest_sample(f, k));
  }
  f.reset(ResetReason::EXTERNAL);
  FrameEstimate bad = make_frame_at(kStart + 0.055, make_pose(5.0, 5.0, M_PI / 2));
  bad.imu_bias(0) = std::numeric_limits<double>::quiet_NaN();
  f.feed(bad);
  EXPECT_FALSE(feed_rest_sample(f, 6));
  f.feed(make_frame_at(kStart + 0.065, make_pose(5.0, 5.0, M_PI / 2)));
  ASSERT_TRUE(feed_rest_sample(f, 7));
  ASSERT_TRUE(f.spin_until([&] {return odom_base_of(f).size() >= 6;}));
  f.spin_for(300ms);
  EXPECT_FALSE(f.find("map", "odom", key(to_msg(kStart + 0.055))));
  const auto base = odom_base_of(f);
  ASSERT_EQ(base.size(), 6u);
  // At rest, odom->base does not move across the reset
  EXPECT_LT(pose_step(to_eigen(base[4].transform), to_eigen(base[5].transform)), 1e-9);
}

TEST(LocalizationPublisherImuRate, StateTableAndNoLidarRateOdomBase) {
  Fixture f(imu_params());
  prepare_imu(f);
  f.feed(make_frame_at(kStart, make_pose(1.0, 2.0, 0.3)), LocalizationState::INITIALIZING);
  for (int k = 1; k <= 3; ++k) {
    ASSERT_TRUE(feed_rest_sample(f, k));
  }
  // LOST: odom->base only
  const double lost_stamp = kStart + 0.055;
  f.feed(make_frame_at(lost_stamp, make_pose(1.0, 2.0, 0.3)), LocalizationState::LOST);
  for (int k = 6; k <= 8; ++k) {
    ASSERT_TRUE(feed_rest_sample(f, k));
  }
  f.feed(make_frame_at(kStart + 0.105, make_pose(1.0, 2.0, 0.3)), LocalizationState::DEGRADED);
  for (int k = 11; k <= 12; ++k) {
    ASSERT_TRUE(feed_rest_sample(f, k));
  }
  const auto all_arrived = [&] {
      return f.imu_odometries.size() >= 5 && odom_base_of(f).size() >= 8;
    };
  ASSERT_TRUE(f.spin_until(all_arrived));
  f.spin_for(300ms);

  // Messages: INITIALIZING and DEGRADED samples, not the LOST ones; covariance scaled
  ASSERT_EQ(f.imu_odometries.size(), 5u);
  EXPECT_EQ(key(f.imu_odometries[3].header.stamp), key(to_msg(imu_stamp(11))));
  for (const auto & odom : f.imu_odometries) {
    EXPECT_NEAR(odom.pose.covariance[0], 0.1 * 4.0, 1e-12);
    EXPECT_NEAR(odom.twist.covariance[0], 0.4 * 4.0, 1e-12);
  }
  // TF: every sample, nothing at a frame stamp
  EXPECT_EQ(odom_base_of(f).size(), 8u);
  for (const double stamp : {kStart, lost_stamp, kStart + 0.105}) {
    EXPECT_FALSE(f.find("odom", "base_link", key(to_msg(stamp))));
  }
  // map->odom is the LiDAR path's, per frame in the states that publish it
  EXPECT_TRUE(f.find("map", "odom", key(to_msg(kStart))));
  EXPECT_FALSE(f.find("map", "odom", key(to_msg(lost_stamp))));
  EXPECT_TRUE(f.find("map", "odom", key(to_msg(kStart + 0.105))));
}

TEST(LocalizationPublisherImuRate, ImuGapResetAndDeactivateSuspendUntilTheNextFrame) {
  Fixture f(imu_params());
  prepare_imu(f);
  f.feed(make_frame_at(kStart, make_pose(1.0, 2.0, 0.3)));
  EXPECT_TRUE(feed_rest_sample(f, 1));
  // Not an external reset: A stays, the output still pauses
  f.reset(ResetReason::IMU_GAP);
  EXPECT_FALSE(feed_rest_sample(f, 2));
  f.feed(make_frame_at(kStart + 0.025, make_pose(1.0, 2.0, 0.3)));
  EXPECT_TRUE(feed_rest_sample(f, 3));
  f.publisher->suspend_imu_rate();
  EXPECT_FALSE(feed_rest_sample(f, 4));
  f.feed(make_frame_at(kStart + 0.045, make_pose(1.0, 2.0, 0.3)));
  EXPECT_TRUE(feed_rest_sample(f, 5));
  ASSERT_TRUE(f.spin_until([&] {return f.imu_odometries.size() >= 3;}));
  f.spin_for(300ms);
  EXPECT_EQ(f.imu_odometries.size(), 3u);
  // map->odom is bit-identical (identity) at all three frames
  for (const double stamp : {kStart, kStart + 0.025, kStart + 0.045}) {
    const auto map_odom = f.find("map", "odom", key(to_msg(stamp)));
    ASSERT_TRUE(map_odom);
    EXPECT_TRUE(map_odom->matrix().isIdentity(0.0));
  }
}

TEST(LocalizationPublisherImuRate, OtherTfModesPublishTheTopicButNoOdomBaseOfTheirOwn) {
  for (const TfMode mode : {TfMode::NONE, TfMode::EXTERNAL_ODOM}) {
    Fixture f(imu_params(mode), "publisher_imu_other");
    prepare_imu(f);
    f.feed(make_frame_at(kStart, make_pose(1.0, 2.0, 0.3)));
    for (int k = 1; k <= 3; ++k) {
      ASSERT_TRUE(feed_rest_sample(f, k));
    }
    ASSERT_TRUE(f.spin_until([&] {return f.imu_odometries.size() >= 3;}));
    f.spin_for(300ms);
    EXPECT_EQ(f.imu_odometries.size(), 3u) << to_string(mode);
    EXPECT_EQ(odom_base_of(f).size(), 0u) << to_string(mode);
  }
}

TEST(LocalizationPublisherImuRate, OffByDefaultAndInvalidMaxPropagationIsRejected) {
  {
    Fixture f(LocalizationPublisherParams{});
    EXPECT_FALSE(f.publisher->imu_rate());
    f.publisher->suspend_imu_rate();  // no-op
    EXPECT_EQ(f.node_->count_publishers("/publisher_test/odometry_imu"), 0u);
  }
  auto node = std::make_shared<rclcpp::Node>("imu_rate_params");
  for (const double bad : {0.0, -1.0, 2.5, std::numeric_limits<double>::quiet_NaN()}) {
    auto p = imu_params();
    p.odometry_imu_max_propagation = bad;
    EXPECT_THROW(LocalizationPublisher(*node, p), std::invalid_argument) << bad;
    // Not checked while the key is off
    p.publish_odometry_imu = false;
    EXPECT_NO_THROW(LocalizationPublisher(*node, p)) << bad;
  }
}
