// Copyright (c) 2026 atinfinity
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

// ~/local_map: the trigger rules without ROS, the worker with a fake query and sink, and one rclcpp
// test of the QoS and of a late subscriber. Synthetic tiles only.
#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <fstream>
#include <future>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "gtsam_points/types/point_cloud_cpu.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

#include "glim/util/config.hpp"
#include "glim_localization_ros2/local_map_publisher.hpp"

namespace
{

using glim_localization::MapTile;
using glim_localization_ros2::LocalMapParams;
using glim_localization_ros2::LocalMapPublisher;
using glim_localization_ros2::local_map_qos;
using glim_localization_ros2::LocalMapTrigger;
using glim_localization_ros2::read_local_map_settings;
using sensor_msgs::msg::PointCloud2;
using namespace std::chrono_literals;

const Eigen::Vector3d kOrigin = Eigen::Vector3d::Zero();

// Tile i holds one point at x = 100 i, so the tiles within a radius of x are the ones near it
std::vector<MapTile::ConstPtr> make_tiles(int n)
{
  std::vector<MapTile::ConstPtr> tiles;
  for (int i = 0; i < n; i++) {
    auto tile = std::make_shared<MapTile>();
    tile->id = i;
    tile->T_world_origin.translation() = Eigen::Vector3d(100.0 * i, 0.0, 0.0);
    tile->points = std::make_shared<gtsam_points::PointCloudCPU>(
      std::vector<Eigen::Vector4d>{Eigen::Vector4d(0.0, 0.0, 0.0, 1.0)});
    tiles.push_back(tile);
  }
  return tiles;
}

LocalMapPublisher::QueryFn fake_query(
  int n, std::atomic<int> * calls = nullptr, std::atomic<bool> * reversed = nullptr)
{
  const auto tiles = make_tiles(n);
  return [tiles, calls, reversed](const Eigen::Isometry3d & T, double radius, int) {
           if (calls) {
             (*calls)++;
           }
           std::vector<MapTile::ConstPtr> near;
           for (const auto & tile : tiles) {
             if (std::abs(tile->T_world_origin.translation().x() - T.translation().x()) <= radius) {
               near.push_back(tile);
             }
           }
           if (reversed && *reversed) {
             std::reverse(near.begin(), near.end());
           }
           return near;
         };
}

Eigen::Isometry3d at(double x)
{
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.translation().x() = x;
  return T;
}

template<typename Pred>
bool wait_for(Pred pred, std::chrono::seconds timeout = 10s)
{
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (!pred() && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(5ms);
  }
  return pred();
}

LocalMapParams fast_params()
{
  LocalMapParams p;
  p.update_distance = 5.0;
  p.min_period = 0.0;
  return p;
}

}  // namespace

TEST(LocalMapTrigger, FirstPoseQueriesAndLaterPosesNeedDistance) {
  LocalMapTrigger t(5.0, 0.0);
  EXPECT_TRUE(t.should_query(kOrigin, 0.0, 1));
  t.on_query(kOrigin, 0.0);
  t.on_publish({0}, 1);
  EXPECT_FALSE(t.should_query(kOrigin, 10.0, 1));
}

TEST(LocalMapTrigger, DistanceGate) {
  LocalMapTrigger t(5.0, 0.0);
  t.on_query(kOrigin, 0.0);
  t.on_publish({0}, 1);
  EXPECT_FALSE(t.should_query(Eigen::Vector3d(4.9, 0, 0), 10.0, 1));
  EXPECT_TRUE(t.should_query(Eigen::Vector3d(0, 5.0, 0), 10.0, 1));
  // The reference is the last query, not the last pose
  t.on_query(Eigen::Vector3d(0, 5.0, 0), 10.0);
  EXPECT_FALSE(t.should_query(Eigen::Vector3d(0, 8.0, 0), 20.0, 1));
}

TEST(LocalMapTrigger, TileSetChangePublishesAndTheSameSetDoesNot) {
  LocalMapTrigger t(5.0, 0.0);
  EXPECT_TRUE(t.should_publish({0, 1}));  // nothing published yet
  t.on_publish({0, 1}, 1);
  EXPECT_FALSE(t.should_publish({0, 1}));
  EXPECT_TRUE(t.should_publish({0, 2}));
  EXPECT_TRUE(t.should_publish({0}));
}

TEST(LocalMapTrigger, PeriodCapHoldsBackAQueryEvenFarAway) {
  LocalMapTrigger t(5.0, 1.0);
  t.on_query(kOrigin, 100.0);
  t.on_publish({0}, 1);
  EXPECT_FALSE(t.should_query(Eigen::Vector3d(500, 0, 0), 100.9, 1));
  EXPECT_TRUE(t.should_query(Eigen::Vector3d(500, 0, 0), 101.0, 1));
}

TEST(LocalMapTrigger, ForceQueriesWithoutMotionOnce) {
  LocalMapTrigger t(5.0, 0.0);
  t.on_query(kOrigin, 0.0);
  t.on_publish({0}, 1);
  EXPECT_FALSE(t.should_query(kOrigin, 1.0, 1));
  t.force();
  EXPECT_TRUE(t.should_query(kOrigin, 2.0, 1));
  t.on_query(kOrigin, 2.0);
  EXPECT_FALSE(t.should_query(kOrigin, 3.0, 1));
}

TEST(LocalMapTrigger, NewSubscriberRepublishesTheSameSetWithoutMotion) {
  LocalMapTrigger t(5.0, 0.0);
  EXPECT_TRUE(t.should_query(kOrigin, 0.0, 1));
  t.on_query(kOrigin, 0.0);
  t.on_publish({0}, 1);
  EXPECT_FALSE(t.should_query(kOrigin, 1.0, 1));
  EXPECT_TRUE(t.should_query(kOrigin, 2.0, 2));  // one more subscriber
  EXPECT_TRUE(t.should_publish({0}));            // same ids
  t.on_query(kOrigin, 2.0);
  t.on_publish({0}, 2);
  EXPECT_FALSE(t.should_query(kOrigin, 3.0, 2));
  // A subscriber that left and came back is new again
  EXPECT_FALSE(t.should_query(kOrigin, 4.0, 0));
  EXPECT_TRUE(t.should_query(kOrigin, 5.0, 1));
}

TEST(LocalMapTrigger, NoSubscriberNeverQueries) {
  LocalMapTrigger t(5.0, 0.0);
  EXPECT_FALSE(t.should_query(kOrigin, 0.0, 0));
  EXPECT_FALSE(t.should_query(Eigen::Vector3d(1000, 0, 0), 100.0, 0));
  EXPECT_TRUE(t.should_query(Eigen::Vector3d(1000, 0, 0), 101.0, 1));  // it still counts as first
}

TEST(LocalMapParams, AreValidatedAtConstruction) {
  EXPECT_THROW(LocalMapTrigger(0.0, 1.0), std::invalid_argument);
  EXPECT_THROW(LocalMapTrigger(5.0, -1.0), std::invalid_argument);
  EXPECT_THROW(LocalMapTrigger(5.0, NAN), std::invalid_argument);
  const LocalMapPublisher::Sink sink{[] {return size_t(1);}, [](PointCloud2 &&) {}};
  LocalMapParams bad_voxel;
  bad_voxel.voxel_size = -0.1;
  LocalMapParams bad_radius;
  bad_radius.radius = 0.0;
  LocalMapParams bad_tiles;
  bad_tiles.max_tiles = 0;
  LocalMapParams bad_distance;
  bad_distance.update_distance = INFINITY;
  LocalMapParams bad_period;
  bad_period.min_period = -1.0;
  for (const LocalMapParams & p : {bad_voxel, bad_radius, bad_tiles, bad_distance, bad_period}) {
    EXPECT_THROW(LocalMapPublisher(fake_query(1), sink, "map", p), std::invalid_argument);
  }
  EXPECT_THROW(LocalMapPublisher(fake_query(1), sink, "", LocalMapParams()), std::invalid_argument);
  EXPECT_NO_THROW(LocalMapPublisher(fake_query(1), sink, "map", LocalMapParams()));
}

TEST(LocalMapWorker, BuildsNothingWithoutASubscriberAndServesALateOneWithoutMotion) {
  std::atomic<int> queries{0};
  std::atomic<size_t> subscribers{0};
  std::atomic<int> published{0};
  std::atomic<uint32_t> width{0};
  LocalMapPublisher publisher(fake_query(3, &queries),
    {[&] {return subscribers.load();}, [&](PointCloud2 && msg) {
        width = msg.width;
        published++;
      }}, "map", fast_params());
  publisher.start();
  publisher.set_pose(at(0.0));
  std::this_thread::sleep_for(300ms);
  EXPECT_EQ(queries, 0);
  EXPECT_EQ(published, 0);

  subscribers = 1;  // the pose has not changed
  ASSERT_TRUE(wait_for([&] {return published.load() == 1;}));
  EXPECT_EQ(width, 1u);  // tile 0 only: the others are 100 m and more away
  std::this_thread::sleep_for(300ms);
  EXPECT_EQ(published, 1);  // standing still: nothing more

  publisher.set_pose(at(60.0));  // moved, tiles 1 within 50 m, tile 0 beyond it
  ASSERT_TRUE(wait_for([&] {return published.load() == 2;}));
  publisher.set_pose(at(70.0));  // same tile set
  std::this_thread::sleep_for(300ms);
  EXPECT_EQ(published, 2);
  publisher.stop();
}

TEST(LocalMapWorker, TheHandOverDoesNotWaitForTheQueryOrAStuckPublish) {
  std::promise<void> release;
  auto released = release.get_future().share();
  std::atomic<int> entered{0};
  LocalMapPublisher publisher(fake_query(3),
    {[] {return size_t(1);}, [&](PointCloud2 &&) {
        entered++;
        released.wait();
      }}, "map", fast_params());
  publisher.start();
  publisher.set_pose(at(0.0));
  ASSERT_TRUE(wait_for([&] {return entered.load() == 1;}));  // the worker is stuck in publish()
  const auto begin = std::chrono::steady_clock::now();
  for (int i = 0; i < 1000; i++) {
    publisher.set_pose(at(1.0 * i), i % 2 == 0);
  }
  EXPECT_LT(std::chrono::steady_clock::now() - begin, 1s);
  release.set_value();
  publisher.stop();  // joins once publish() returns
}

TEST(LocalMapWorker, TheSameTilesInAnotherOrderAreTheSameSet) {
  std::atomic<bool> reversed{false};
  std::atomic<int> queries{0};
  std::atomic<int> published{0};
  LocalMapParams params = fast_params();
  params.radius = 100.0;
  LocalMapPublisher publisher(fake_query(3, &queries, &reversed),
    {[] {return size_t(1);}, [&](PointCloud2 &&) {published++;}}, "map", params);
  publisher.start();
  publisher.set_pose(at(50.0));  // tiles 0 and 1 (tile 2 is 150 m away)
  ASSERT_TRUE(wait_for([&] {return published.load() == 1;}));
  reversed = true;
  publisher.set_pose(at(45.0));  // moved 5 m: queried again, tiles 1 and 0 in the other order
  ASSERT_TRUE(wait_for([&] {return queries.load() == 2;}));
  std::this_thread::sleep_for(300ms);
  EXPECT_EQ(published, 1);
}

TEST(LocalMapWorker, SurvivesAFailingSubscriberCountAndPublishesLater) {
  std::atomic<int> polls{0};
  std::atomic<int> published{0};
  LocalMapPublisher publisher(fake_query(1),
    {[&]() -> size_t {
        const int n = polls++;
        if (n == 0) {
          throw std::runtime_error("count failed");
        }
        if (n == 1) {
          throw 42;  // not a std::exception
        }
        return 1;
      }, [&](PointCloud2 &&) {published++;}}, "map", fast_params());
  publisher.start();
  publisher.set_pose(at(0.0));
  ASSERT_TRUE(wait_for([&] {return published.load() == 1;}));
  EXPECT_GE(polls, 3);
  std::this_thread::sleep_for(200ms);
  EXPECT_EQ(published, 1);
}

TEST(LocalMapWorker, RestartForcesTheFirstPoseAgain) {
  std::atomic<int> published{0};
  LocalMapPublisher publisher(fake_query(1),
    {[] {return size_t(1);}, [&](PointCloud2 &&) {published++;}}, "map", fast_params());
  publisher.start();
  publisher.set_pose(at(0.0));
  ASSERT_TRUE(wait_for([&] {return published.load() == 1;}));
  publisher.stop();
  publisher.start();
  std::this_thread::sleep_for(300ms);
  EXPECT_EQ(published, 1);  // the pose of the last activation is gone
  publisher.set_pose(at(0.0));  // the same tile set, but a new activation
  ASSERT_TRUE(wait_for([&] {return published.load() == 2;}));
}

class LocalMapRosTest : public testing::Test {
protected:
  void SetUp() override {rclcpp::init(0, nullptr);}
  void TearDown() override {rclcpp::shutdown();}
};

TEST_F(LocalMapRosTest, IsReliableVolatileDepthOneAndAServesALateSubscriber) {
  auto node = std::make_shared<rclcpp::Node>("local_map_test");
  LocalMapPublisher publisher(node->get_node_topics_interface(), node->get_clock(), fake_query(2),
    "map", fast_params());
  const auto infos = node->get_publishers_info_by_topic("/local_map_test/local_map");
  ASSERT_EQ(infos.size(), 1u);
  const auto qos = infos[0].qos_profile();
  EXPECT_EQ(qos.reliability(), rclcpp::ReliabilityPolicy::Reliable);
  EXPECT_EQ(qos.durability(), rclcpp::DurabilityPolicy::Volatile);
  EXPECT_EQ(local_map_qos().get_rmw_qos_profile().depth, 1u);

  publisher.start();
  publisher.set_pose(at(0.0));  // before anyone listens
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  const auto spin_for = [&](auto done) {
      const auto deadline = std::chrono::steady_clock::now() + 10s;
      while (!done() && std::chrono::steady_clock::now() < deadline) {
        executor.spin_some(10ms);
      }
    };
  auto observer = std::make_shared<rclcpp::Node>("local_map_observer");
  executor.add_node(observer);
  std::vector<PointCloud2> received;
  auto sub = observer->create_subscription<PointCloud2>(
    "/local_map_test/local_map", rclcpp::QoS(1).reliable(),
    [&](const PointCloud2::ConstSharedPtr msg) {received.push_back(*msg);});
  spin_for([&] {return !received.empty();});
  ASSERT_EQ(received.size(), 1u);
  EXPECT_EQ(received[0].header.frame_id, "map");
  EXPECT_EQ(received[0].width, 1u);
}

// The keys of localization_ros: off with the LocalMapParams defaults when absent, each key read, a
// bad value rejected also when the topic is off
TEST(LocalMapConfig, KeysAreReadFromTheConfig) {
  const auto config_for = [](const std::string & name, const std::string & section) {
      const std::string path = testing::TempDir() + name;
      std::ofstream(path) << "{\"localization_ros\": {" << section << "}}";
      return glim::Config(path);
    };
  const auto defaults = read_local_map_settings(config_for("local_map_default.json", ""));
  const LocalMapParams expected;
  EXPECT_FALSE(defaults.enabled);
  EXPECT_EQ(defaults.params.radius, expected.radius);
  EXPECT_EQ(defaults.params.voxel_size, expected.voxel_size);
  EXPECT_EQ(defaults.params.max_tiles, expected.max_tiles);
  EXPECT_EQ(defaults.params.update_distance, expected.update_distance);
  EXPECT_EQ(defaults.params.min_period, expected.min_period);

  const auto set = read_local_map_settings(config_for(
      "local_map_set.json",
      "\"publish_local_map\": true, \"local_map_radius\": 11.0, \"local_map_voxel\": 0.3, "
      "\"local_map_max_tiles\": 4, \"local_map_update_distance\": 2.5, "
      "\"local_map_min_period\": 0.25"));
  EXPECT_TRUE(set.enabled);
  EXPECT_EQ(set.params.radius, 11.0);
  EXPECT_EQ(set.params.voxel_size, 0.3);
  EXPECT_EQ(set.params.max_tiles, 4);
  EXPECT_EQ(set.params.update_distance, 2.5);
  EXPECT_EQ(set.params.min_period, 0.25);

  for (const char * bad : {"\"local_map_radius\": 0.0", "\"local_map_voxel\": -0.1",
      "\"local_map_max_tiles\": 0", "\"local_map_update_distance\": 0.0",
      "\"local_map_min_period\": -1.0"})
  {
    EXPECT_THROW(read_local_map_settings(config_for("local_map_bad.json", bad)),
      std::invalid_argument) << bad;
  }
}
