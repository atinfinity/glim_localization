// Copyright (c) 2026 atinfinity
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

// One localization per process: EstimateBridge::connect() takes the process claim and
// disconnect() removes the callbacks from GLIM's static slots. No odometry thread, no bag: the test
// calls the slots itself, as the odometry thread would.
#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "glim_localization_msgs/msg/localization_status.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"

#include "glim/odometry/callbacks.hpp"
#include "glim/odometry/estimation_frame.hpp"
#include "glim_localization/util/process_claim.hpp"
#include "glim_localization_ros2/estimate_bridge.hpp"
#include "glim_localization_ros2/local_map_publisher.hpp"
#include "glim_localization_ros2/localization_publisher.hpp"

namespace
{

using glim_localization::ProcessClaim;
using glim_localization_ros2::EstimateBridge;
using glim_localization_ros2::LocalizationPublisher;
using glim_localization_ros2::LocalizationPublisherParams;

class EstimateBridgeTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    rclcpp::init(0, nullptr);
    node_ = std::make_shared<rclcpp::Node>("estimate_bridge_test");
  }

  void TearDown() override
  {
    node_.reset();
    rclcpp::shutdown();
    // A failed test must not leave the claim to the next one
    ASSERT_EQ(ProcessClaim::holder(), "");
  }

  /// A bridge attached to a publisher, so that its frame counters move
  std::shared_ptr<EstimateBridge> make_attached_bridge()
  {
    auto bridge = std::make_shared<EstimateBridge>();
    const LocalizationPublisherParams params;
    bridge->attach(std::make_unique<LocalizationPublisher>(*node_, params), params);
    return bridge;
  }

  /// What the odometry thread does with a corrected frame. No IMU sample was given, so a bridge
  /// that receives it counts one frame without gyro.
  static void dispatch_frame(double stamp, int64_t id = 0)
  {
    auto frame = std::make_shared<glim::EstimationFrame>();
    frame->stamp = stamp;
    frame->id = id;
    frame->T_world_imu.setIdentity();
    frame->v_world_imu.setZero();
    frame->imu_bias.setZero();
    frame->frame_id = glim::FrameID::IMU;
    glim::OdometryEstimationCallbacks::on_update_new_frame(
      glim::EstimationFrame::ConstPtr(frame));
  }

  rclcpp::Node::SharedPtr node_;
};

/// What the odometry thread hands out for a status of an estimated frame: the state of the frame
/// (through the slot, as the core fires it), then the status
void add_state_and_status(
  EstimateBridge & bridge,
  const glim_localization::LocalizationStatus & status)
{
  glim_localization::LocalizationFrameState state;
  state.state = status.state;
  state.stamp = status.stamp;
  state.frame_id = status.frame_id;
  glim_localization::LocalizationCallbacks::on_frame_state(state);
  bridge.add_status(status);
}

}  // namespace

TEST_F(EstimateBridgeTest, SecondConnectThrowsAndNamesTheFirst) {
  auto first = make_attached_bridge();
  EstimateBridge::connect(first, "first bridge");
  EXPECT_TRUE(first->connected());

  auto second = make_attached_bridge();
  try {
    EstimateBridge::connect(second, "second bridge");
    FAIL() << "the second connect did not throw";
  } catch (const std::runtime_error & e) {
    EXPECT_STREQ(e.what(), "one localization per process: already held by first bridge");
  }
  EXPECT_FALSE(second->connected());

  // The refused bridge did not reach the slots
  dispatch_frame(1.0);
  EXPECT_EQ(first->frames_without_gyro(), 1u);
  EXPECT_EQ(second->frames_without_gyro(), 0u);

  // The same bridge twice is a programming error, and keeps its connection
  EXPECT_THROW(EstimateBridge::connect(first, "first bridge again"), std::logic_error);
  EXPECT_EQ(ProcessClaim::holder(), "first bridge");

  first->disconnect();
}

TEST_F(EstimateBridgeTest, DisconnectRemovesTheCallbacksAndAllowsANewConnect) {
  auto first = make_attached_bridge();
  EstimateBridge::connect(first, "first bridge");
  dispatch_frame(1.0);
  ASSERT_EQ(first->frames_without_gyro(), 1u);

  first->disconnect();
  first->disconnect();  // idempotent
  EXPECT_FALSE(first->connected());
  EXPECT_EQ(ProcessClaim::holder(), "");
  // The slots no longer reach the bridge, although it is still attached
  dispatch_frame(2.0);
  glim::OdometryEstimationCallbacks::on_insert_imu(2.0, Eigen::Vector3d::Zero(),
    Eigen::Vector3d::Zero());
  EXPECT_TRUE(first->attached());
  EXPECT_EQ(first->frames_without_gyro(), 1u);

  // An unload followed by a load: a new bridge connects and receives the callbacks
  auto second = make_attached_bridge();
  EXPECT_NO_THROW(EstimateBridge::connect(second, "second bridge"));
  EXPECT_EQ(ProcessClaim::holder(), "second bridge");
  dispatch_frame(3.0);
  EXPECT_EQ(second->frames_without_gyro(), 1u);
  EXPECT_EQ(first->frames_without_gyro(), 1u);
  second->disconnect();
}

TEST_F(EstimateBridgeTest, FrameCarriesItsIdSoThatTheStateOfAnotherFrameDoesNotPairWithIt) {
  auto bridge = make_attached_bridge();
  EstimateBridge::connect(bridge, "bridge");
  // The pairing needs a gyro sample near the frame
  bridge->add_imu(1.0, Eigen::Vector3d::Zero());

  dispatch_frame(1.0, 5);
  glim_localization::LocalizationStatus other;
  other.stamp = 1.0;
  other.frame_id = 6;
  add_state_and_status(*bridge, other);
  // Dropped by the state of the other frame, only because the frame carries its id
  EXPECT_EQ(bridge->drop_counts().unpaired_frames, 1u);

  bridge->add_imu(2.0, Eigen::Vector3d::Zero());
  dispatch_frame(2.0, 7);
  glim_localization::LocalizationStatus same;
  same.stamp = 2.0;
  same.frame_id = 7;
  add_state_and_status(*bridge, same);
  // The state of the same frame pairs: no new drop
  EXPECT_EQ(bridge->drop_counts().unpaired_frames, 1u);
  EXPECT_EQ(bridge->frames_without_gyro(), 0u);

  bridge->disconnect();
}

// The bias of a frame reaches the IMU-rate output (acc first, then gyro): raw samples that carry
// exactly that bias at rest leave the pose where it is. A zero bias, or the two halves swapped,
// would drift.
TEST_F(EstimateBridgeTest, FrameBiasReachesTheImuRateOutput) {
  LocalizationPublisherParams params;
  params.publish_odometry_imu = true;
  auto publisher = std::make_unique<LocalizationPublisher>(*node_, params);
  const auto imu_rate = publisher->imu_rate();
  ASSERT_TRUE(imu_rate);
  auto bridge = std::make_shared<EstimateBridge>();
  bridge->attach(std::move(publisher), params);
  EstimateBridge::connect(bridge, "bridge");

  auto observer = std::make_shared<rclcpp::Node>("estimate_bridge_observer");
  std::vector<nav_msgs::msg::Odometry> odometries;
  auto sub = observer->create_subscription<nav_msgs::msg::Odometry>(
    "/estimate_bridge_test/odometry_imu", rclcpp::QoS(100),
    [&](nav_msgs::msg::Odometry::ConstSharedPtr msg) {odometries.push_back(*msg);});
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node_);
  executor.add_node(observer);
  const auto spin_until = [&](const std::function<bool()> & done) {
      const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(10);
      while (!done() && std::chrono::steady_clock::now() < end) {
        executor.spin_some(std::chrono::milliseconds(10));
      }
      return done();
    };
  const std::string topic = "/estimate_bridge_test/odometry_imu";
  ASSERT_TRUE(spin_until([&] {return node_->count_subscribers(topic) >= 1;}));

  Eigen::Matrix<double, 6, 1> bias;
  bias << 0.1, -0.2, 0.3, 0.01, 0.02, -0.03;
  const Eigen::Vector3d acc = Eigen::Vector3d(0.0, 0.0, 9.81) + bias.head<3>();
  const Eigen::Vector3d gyro = bias.tail<3>();

  bridge->add_imu(1.0, gyro);
  auto frame = std::make_shared<glim::EstimationFrame>();
  frame->stamp = 1.0;
  frame->id = 0;
  frame->T_world_imu.setIdentity();
  frame->v_world_imu.setZero();
  frame->imu_bias = bias;
  frame->frame_id = glim::FrameID::IMU;
  glim::OdometryEstimationCallbacks::on_update_new_frame(glim::EstimationFrame::ConstPtr(frame));
  glim_localization::LocalizationStatus status;
  status.stamp = 1.0;
  status.frame_id = 0;
  add_state_and_status(*bridge, status);
  ASSERT_EQ(bridge->frames_without_gyro(), 0u);

  for (int k = 1; k <= 40; ++k) {
    ASSERT_TRUE(imu_rate->on_imu(1.0 + 0.01 * k, acc, gyro)) << k;
  }
  ASSERT_TRUE(spin_until([&] {return odometries.size() >= 40;}));
  for (const auto & odom : odometries) {
    const auto & p = odom.pose.pose;
    EXPECT_NEAR(Eigen::Vector3d(p.position.x, p.position.y, p.position.z).norm(), 0.0, 1e-9);
    EXPECT_NEAR(Eigen::Quaterniond(p.orientation.w, p.orientation.x, p.orientation.y,
      p.orientation.z).angularDistance(Eigen::Quaterniond::Identity()), 0.0, 1e-9);
  }
  executor.remove_node(node_);
  executor.remove_node(observer);
  bridge->disconnect();
}

// A frame that the odometry handles late: with an unbounded input queue it is served seconds after
// its IMU data arrived. The gyro buffer keeps 30 s behind the newest sample for that.
TEST_F(EstimateBridgeTest, FramesHandledSecondsLateStillGetTheirGyro) {
  auto bridge = make_attached_bridge();
  EstimateBridge::connect(bridge, "bridge");
  for (int i = 0; i <= 300; ++i) {  // 100 Hz, 0.0 to 3.0 s
    bridge->add_imu(i / 100.0, Eigen::Vector3d::Zero());
  }
  int id = 0;
  for (const double stamp : {0.5, 1.5, 1.99, 2.5}) {
    dispatch_frame(stamp, id++);
  }
  EXPECT_EQ(bridge->frames_without_gyro(), 0u);
  // All 4 reached the publisher: each one after the first found its predecessor still waiting for
  // a status, and counted it as unpaired
  EXPECT_EQ(bridge->drop_counts().unpaired_frames, 3u);
  bridge->disconnect();
}

// Beyond the 30 s horizon a frame is still refused, and counted.
TEST_F(EstimateBridgeTest, AFrameBeyondTheGyroHorizonIsCountedAndNotPublished) {
  auto bridge = make_attached_bridge();
  EstimateBridge::connect(bridge, "bridge");
  for (int i = 0; i <= 3500; ++i) {  // 100 Hz, 0.0 to 35.0 s
    bridge->add_imu(i / 100.0, Eigen::Vector3d::Zero());
  }
  dispatch_frame(1.0, 0);
  EXPECT_EQ(bridge->frames_without_gyro(), 1u);
  // The refused frame was never handed over: the 5.5 s frame finds none waiting for a status
  dispatch_frame(5.5, 1);
  EXPECT_EQ(bridge->frames_without_gyro(), 1u);
  EXPECT_EQ(bridge->drop_counts().unpaired_frames, 0u);
  // The 5.5 s frame did reach the publisher: the same stamp again is not newer than the last one
  EXPECT_EQ(bridge->drop_counts().stale_frames, 0u);
  dispatch_frame(5.5, 2);
  EXPECT_EQ(bridge->drop_counts().stale_frames, 1u);
  bridge->disconnect();
}

// Real publisher, observed: the refused frame is counted in the next ~/status and gets no pose;
// the frame after it is published and the count stays. A new attach starts again from 0.
TEST_F(EstimateBridgeTest, FramesWithoutGyroReachTheStatusAndAFreshAttachStartsAtZero) {
  auto observer = std::make_shared<rclcpp::Node>("estimate_bridge_status_observer");
  std::vector<glim_localization_msgs::msg::LocalizationStatus> statuses;
  std::vector<geometry_msgs::msg::PoseWithCovarianceStamped> poses;
  auto status_sub = observer->create_subscription<glim_localization_msgs::msg::LocalizationStatus>(
    "/estimate_bridge_test/status", rclcpp::QoS(100),
    [&](glim_localization_msgs::msg::LocalizationStatus::ConstSharedPtr msg) {
      statuses.push_back(*msg);
    });
  auto pose_sub = observer->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
    "/estimate_bridge_test/pose", rclcpp::QoS(100),
    [&](geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr msg) {
      poses.push_back(*msg);
    });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node_);
  executor.add_node(observer);
  const auto spin_until = [&](const std::function<bool()> & done) {
      const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(10);
      while (!done() && std::chrono::steady_clock::now() < end) {
        executor.spin_some(std::chrono::milliseconds(10));
      }
      return done();
    };

  auto bridge = make_attached_bridge();
  EstimateBridge::connect(bridge, "bridge");
  ASSERT_TRUE(spin_until([&] {
      return node_->count_subscribers("/estimate_bridge_test/status") >= 1;
    }));
  ASSERT_TRUE(spin_until([&] {
      return node_->count_subscribers("/estimate_bridge_test/pose") >= 1;
    }));
  for (int i = 0; i <= 3500; ++i) {  // 100 Hz, 0.0 to 35.0 s
    bridge->add_imu(i / 100.0, Eigen::Vector3d::Zero());
  }
  const auto status_of = [](double stamp, int id) {
      glim_localization::LocalizationStatus status;
      status.stamp = stamp;
      status.frame_id = id;
      return status;
    };
  dispatch_frame(1.0, 0);  // 34 s behind the newest sample: refused
  add_state_and_status(*bridge, status_of(1.0, 0));
  ASSERT_TRUE(spin_until([&] {return statuses.size() >= 1;}));
  EXPECT_EQ(statuses[0].frames_without_gyro, 1);
  executor.spin_some(std::chrono::milliseconds(100));
  EXPECT_TRUE(poses.empty());

  dispatch_frame(5.5, 1);
  add_state_and_status(*bridge, status_of(5.5, 1));
  ASSERT_TRUE(spin_until([&] {return statuses.size() >= 2 && poses.size() >= 1;}));
  EXPECT_EQ(statuses[1].frames_without_gyro, 1);
  EXPECT_EQ(poses.size(), 1u);
  EXPECT_EQ(bridge->frames_without_gyro(), 1u);

  // Detach and attach again: a new publisher, a new count
  bridge->disconnect();
  bridge->detach();
  const LocalizationPublisherParams params;
  bridge->attach(std::make_unique<LocalizationPublisher>(*node_, params), params);
  EstimateBridge::connect(bridge, "bridge");
  ASSERT_TRUE(spin_until([&] {
      return node_->count_subscribers("/estimate_bridge_test/status") >= 1;
    }));
  bridge->add_imu(40.0, Eigen::Vector3d::Zero());
  add_state_and_status(*bridge, status_of(40.0, 2));
  ASSERT_TRUE(spin_until([&] {return statuses.size() >= 3;}));
  EXPECT_EQ(statuses[2].frames_without_gyro, 0);
  executor.remove_node(node_);
  executor.remove_node(observer);
  bridge->disconnect();
}

// The poses of the published frames reach the local map publisher. A pose that stands still queries
// once; the first pose after a change of reset_count queries again (force), and a status with the
// same count does not. Detach drops the publisher.
TEST_F(EstimateBridgeTest, LocalMapGetsEachPoseAndAForcedQueryAfterAReset) {
  using glim_localization_ros2::LocalMapParams;
  using glim_localization_ros2::LocalMapPublisher;
  auto bridge = make_attached_bridge();
  EstimateBridge::connect(bridge, "bridge");
  std::atomic<int> queries{0};
  LocalMapParams params;
  params.update_distance = 1e6;  // only the first pose and a force query
  params.min_period = 0.0;
  auto local_map = std::make_shared<LocalMapPublisher>(
    [&queries](const Eigen::Isometry3d &, double, int) {
      ++queries;
      return std::vector<glim_localization::MapTile::ConstPtr>();
    },
    LocalMapPublisher::Sink{[] {return size_t(1);}, [](sensor_msgs::msg::PointCloud2 &&) {}},
    "map", params);
  local_map->start();
  bridge->set_local_map(local_map);
  const auto wait_for = [&queries](int n) {
      for (int i = 0; i < 400 && queries < n; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
      return queries.load();
    };
  const auto settle = [] {std::this_thread::sleep_for(std::chrono::milliseconds(300));};
  for (int i = 0; i <= 600; ++i) {
    bridge->add_imu(i / 100.0, Eigen::Vector3d::Zero());
  }

  dispatch_frame(1.0, 0);
  EXPECT_EQ(wait_for(1), 1);  // the first pose
  glim_localization::LocalizationStatus status;
  status.stamp = 1.0;
  status.frame_id = 0;
  add_state_and_status(*bridge, status);
  dispatch_frame(2.0, 1);
  settle();
  EXPECT_EQ(queries.load(), 1);  // same place, no reset

  status.stamp = 2.0;
  status.frame_id = 1;
  add_state_and_status(*bridge, status);
  dispatch_frame(2.5, 2);
  settle();
  EXPECT_EQ(queries.load(), 1);  // a status with the same count is no reset
  glim_localization::LocalizationStatus reset;
  reset.stamp = -1.0;
  reset.frame_id = -1;
  reset.reset_count = 1;
  bridge->add_status(reset);
  dispatch_frame(3.0, 3);
  EXPECT_EQ(wait_for(2), 2);  // forced by the reset

  dispatch_frame(4.0, 4);
  settle();
  EXPECT_EQ(queries.load(), 2);  // the force was spent on one pose

  // Detach releases the publisher: the test holds the only reference left
  glim_localization::LocalizationStatus reset2;
  reset2.stamp = -1.0;
  reset2.frame_id = -1;
  reset2.reset_count = 2;
  bridge->add_status(reset2);  // a force is pending
  EXPECT_GT(local_map.use_count(), 1);
  bridge->detach();
  EXPECT_EQ(local_map.use_count(), 1);
  dispatch_frame(5.0, 5);
  settle();
  EXPECT_EQ(queries.load(), 2);
  local_map->stop();
  bridge->disconnect();
}

// A frame the publisher drops (a stale stamp, a non-finite pose) is not handed over: a NaN pose
// would freeze the trigger. A force that was pending waits for the next frame that is kept.
TEST_F(EstimateBridgeTest, LocalMapIgnoresDroppedFramesAndKeepsAPendingForce) {
  using glim_localization_ros2::LocalMapParams;
  using glim_localization_ros2::LocalMapPublisher;
  auto bridge = make_attached_bridge();
  EstimateBridge::connect(bridge, "bridge");
  std::atomic<int> queries{0};
  std::atomic<bool> finite{true};
  LocalMapParams params;
  params.update_distance = 1e6;
  params.min_period = 0.0;
  auto local_map = std::make_shared<LocalMapPublisher>(
    [&](const Eigen::Isometry3d & pose, double, int) {
      ++queries;
      if (!pose.matrix().allFinite()) {
        finite = false;
      }
      return std::vector<glim_localization::MapTile::ConstPtr>();
    },
    LocalMapPublisher::Sink{[] {return size_t(1);}, [](sensor_msgs::msg::PointCloud2 &&) {}},
    "map", params);
  local_map->start();
  bridge->set_local_map(local_map);
  const auto wait_for = [&queries](int n) {
      for (int i = 0; i < 400 && queries < n; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
      return queries.load();
    };
  const auto settle = [] {std::this_thread::sleep_for(std::chrono::milliseconds(300));};
  for (int i = 0; i <= 600; ++i) {
    bridge->add_imu(i / 100.0, Eigen::Vector3d::Zero());
  }
  const auto dispatch_nan = [](double stamp, int64_t id) {
      auto frame = std::make_shared<glim::EstimationFrame>();
      frame->stamp = stamp;
      frame->id = id;
      frame->T_world_imu.setIdentity();
      frame->T_world_imu.translation().x() = std::nan("");
      frame->v_world_imu.setZero();
      frame->imu_bias.setZero();
      frame->frame_id = glim::FrameID::IMU;
      glim::OdometryEstimationCallbacks::on_update_new_frame(
        glim::EstimationFrame::ConstPtr(frame));
    };

  dispatch_frame(2.0, 0);
  EXPECT_EQ(wait_for(1), 1);
  glim_localization::LocalizationStatus reset;
  reset.stamp = -1.0;
  reset.frame_id = -1;
  reset.reset_count = 1;
  glim_localization::LocalizationStatus first;
  first.stamp = 2.0;
  first.frame_id = 0;
  add_state_and_status(*bridge, first);  // the count is 0 here; the reset comes next
  bridge->add_status(reset);  // force is pending

  dispatch_nan(3.0, 1);   // dropped: non-finite pose
  dispatch_frame(1.0, 2);  // dropped: older than the last accepted stamp
  settle();
  EXPECT_EQ(queries.load(), 1);
  EXPECT_TRUE(finite.load());

  dispatch_frame(4.0, 3);  // kept: carries the pending force
  EXPECT_EQ(wait_for(2), 2);
  EXPECT_TRUE(finite.load());
  dispatch_frame(5.0, 4);
  settle();
  EXPECT_EQ(queries.load(), 2);  // spent

  local_map->stop();
  bridge->disconnect();
}
