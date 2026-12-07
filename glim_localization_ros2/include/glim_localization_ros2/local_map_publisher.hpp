// Copyright (c) 2026 atinfinity
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#pragma once

#include <condition_variable>
#include <cstddef>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "Eigen/Geometry"

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

#include "glim/util/config.hpp"
#include "glim_localization/map/map_tile.hpp"

namespace glim_localization_ros2
{

/// Settings of ~/local_map (the "localization_ros" keys local_map_*)
struct LocalMapParams
{
  double voxel_size = 0.2;        ///< local_map_voxel [m]; 0 keeps every point
  double radius = 50.0;           ///< local_map_radius [m]: tiles within this distance of the pose
  int max_tiles = 32;             ///< local_map_max_tiles
  double update_distance = 5.0;   ///< local_map_update_distance [m] moved since the last query
  double min_period = 1.0;        ///< local_map_min_period [s] between two queries
};

/// @throw std::invalid_argument naming the config key of a value that is out of range or not finite
void check_local_map_params(const LocalMapParams & params);

/// publish_local_map and the local_map_* keys of the "localization_ros" section of config_ros.json
struct LocalMapSettings
{
  bool enabled = false;  ///< publish_local_map: construct the LocalMapPublisher only when true
  LocalMapParams params;
};

/// Read the keys (defaults as in LocalMapParams) and check them, also when disabled
/// @throw std::invalid_argument see check_local_map_params
LocalMapSettings read_local_map_settings(const glim::Config & config_ros);

/// QoS of ~/local_map: reliable, volatile, depth 1 (no copy is held for a late subscriber; the
/// publisher republishes when one joins)
inline rclcpp::QoS local_map_qos() {return rclcpp::QoS(1).reliable().durability_volatile();}

/// When ~/local_map is queried and published. No ROS, no clock and no thread: the caller passes the
/// time in seconds. Not thread-safe (the worker owns it).
class LocalMapTrigger {
public:
  /// @throw std::invalid_argument see check_local_map_params
  LocalMapTrigger(double update_distance, double min_period);

  /// The next should_query (with a subscriber) is true: the first pose after a reset or an
  /// activation
  void force();

  /// Whether to query the tiles at this pose. False without a subscriber (nothing is built then),
  /// and within min_period of the last query. Otherwise true for the first pose, after force(),
  /// when a subscriber joined since the last publish, or when the pose is update_distance away
  /// from the last query position.
  bool should_query(const Eigen::Vector3d & position, double now, size_t subscribers);

  /// Record a query at this pose
  void on_query(const Eigen::Vector3d & position, double now);

  /// Whether the cloud of these tile ids (sorted) must be published: they differ from the last
  /// published ones, or a subscriber joined since
  bool should_publish(const std::vector<int> & tile_ids) const;

  /// Record a publish of these tile ids to this many subscribers
  void on_publish(const std::vector<int> & tile_ids, size_t subscribers);

private:
  double update_distance_;
  double min_period_;
  bool forced_ = false;
  bool republish_ = false;  ///< A subscriber joined since the last publish
  size_t published_subscribers_ = 0;
  std::optional<Eigen::Vector3d> last_position_;
  double last_query_time_ = 0.0;
  std::optional<std::vector<int>> published_ids_;
};

/// Publishes the tiles around the pose on ~/local_map (see local_map_qos) while the topic has a
/// subscriber. set_pose() only locks, copies and notifies; the query, the voxel build and publish()
/// run on a worker thread, so a slow subscriber blocks the worker only. ROS only; the core does not
/// depend on it.
///
/// Known limit: the worker reads the subscriber count every 50 ms, so a subscriber that leaves and
/// another that joins within one poll leave the count unchanged and get no republish.
class LocalMapPublisher {
public:
  using QueryFn = std::function<std::vector<glim_localization::MapTile::ConstPtr>(
        const Eigen::Isometry3d &, double, int)>;
  /// The output of the worker; the tests replace it
  struct Sink
  {
    std::function<size_t()> subscriber_count;
    std::function<void(sensor_msgs::msg::PointCloud2 &&)> publish;
  };

  /// Publishes on ~/local_map of the node. query is MapManager::query of the loaded map (both front
  /// ends pass a lambda over their shared_ptr<const MapManager>).
  /// @throw std::invalid_argument if frame_id is empty, query is null or the params are invalid
  LocalMapPublisher(
    const rclcpp::node_interfaces::NodeTopicsInterface::SharedPtr & topics,
    const rclcpp::Clock::SharedPtr & clock, QueryFn query,
    const std::string & frame_id, const LocalMapParams & params);

  /// The same without a node: the clouds go to sink
  LocalMapPublisher(
    QueryFn query, Sink sink, const std::string & frame_id, const LocalMapParams & params)
  : LocalMapPublisher(std::move(query), std::move(sink), frame_id, params, false) {}

  ~LocalMapPublisher();
  LocalMapPublisher(const LocalMapPublisher &) = delete;
  LocalMapPublisher & operator=(const LocalMapPublisher &) = delete;

  /// start() and stop() expect one caller thread at a time (the serialized lifecycle callbacks).
  /// Start the worker. The first pose after it forces a query. No effect when running.
  void start();
  /// Stop and join the worker. No effect when stopped.
  void stop();

  /// Hand over the newest pose of the IMU in the map frame (any thread; locks, copies, notifies).
  /// force: the first pose after a reset or relocalization, which forces a query.
  void set_pose(const Eigen::Isometry3d & T_map_imu, bool force = false);

private:
  /// sink_follows: the sink is set by the delegating constructor
  LocalMapPublisher(
    QueryFn query, Sink sink, const std::string & frame_id, const LocalMapParams & params,
    bool sink_follows);

  void run();
  void step(LocalMapTrigger & trigger);
  void warn_once(const std::string & what);

  QueryFn query_;
  Sink sink_;
  std::string frame_id_;
  LocalMapParams params_;

  std::mutex mutex_;
  std::condition_variable cv_;
  std::optional<Eigen::Isometry3d> pose_;
  bool force_ = false;
  bool running_ = false;
  bool warned_ = false;  ///< Worker only: a failure was reported since the last publish
  std::thread worker_;
};

}  // namespace glim_localization_ros2
