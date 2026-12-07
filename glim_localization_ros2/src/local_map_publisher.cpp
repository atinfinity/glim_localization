// Copyright (c) 2026 atinfinity
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include "glim_localization_ros2/local_map_publisher.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <utility>

#include "spdlog/spdlog.h"

#include "glim_localization_ros2/map_publisher.hpp"

namespace glim_localization_ros2
{

namespace
{

// How often the worker looks at the subscriber count when no pose arrives
constexpr std::chrono::milliseconds kPollPeriod{50};

double steady_seconds()
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

}  // namespace

void check_local_map_params(const LocalMapParams & p)
{
  if (!std::isfinite(p.voxel_size) || p.voxel_size < 0.0) {
    throw std::invalid_argument("local_map_voxel must be finite and not negative");
  }
  if (!std::isfinite(p.radius) || p.radius <= 0.0) {
    throw std::invalid_argument("local_map_radius must be finite and positive");
  }
  if (p.max_tiles < 1) {
    throw std::invalid_argument("local_map_max_tiles must be at least 1");
  }
  if (!std::isfinite(p.update_distance) || p.update_distance <= 0.0) {
    throw std::invalid_argument("local_map_update_distance must be finite and positive");
  }
  if (!std::isfinite(p.min_period) || p.min_period < 0.0) {
    throw std::invalid_argument("local_map_min_period must be finite and not negative");
  }
}

LocalMapSettings read_local_map_settings(const glim::Config & config)
{
  LocalMapSettings settings;
  auto & p = settings.params;
  const char * section = "localization_ros";
  settings.enabled = config.param<bool>(section, "publish_local_map", settings.enabled);
  p.radius = config.param<double>(section, "local_map_radius", p.radius);
  p.voxel_size = config.param<double>(section, "local_map_voxel", p.voxel_size);
  p.max_tiles = config.param<int>(section, "local_map_max_tiles", p.max_tiles);
  p.update_distance = config.param<double>(section, "local_map_update_distance", p.update_distance);
  p.min_period = config.param<double>(section, "local_map_min_period", p.min_period);
  check_local_map_params(p);
  return settings;
}

LocalMapTrigger::LocalMapTrigger(double update_distance, double min_period)
: update_distance_(update_distance), min_period_(min_period)
{
  LocalMapParams params;
  params.update_distance = update_distance;
  params.min_period = min_period;
  check_local_map_params(params);
}

void LocalMapTrigger::force()
{
  forced_ = true;
}

bool LocalMapTrigger::should_query(
  const Eigen::Vector3d & position, double now, size_t subscribers)
{
  // A subscriber that left and came back is a new one
  published_subscribers_ = std::min(published_subscribers_, subscribers);
  if (subscribers == 0) {
    return false;
  }
  republish_ = republish_ || subscribers > published_subscribers_;
  if (last_position_ && now - last_query_time_ < min_period_) {
    return false;
  }
  return !last_position_ || forced_ || republish_ ||
         (position - *last_position_).norm() >= update_distance_;
}

void LocalMapTrigger::on_query(const Eigen::Vector3d & position, double now)
{
  last_position_ = position;
  last_query_time_ = now;
  forced_ = false;
}

bool LocalMapTrigger::should_publish(const std::vector<int> & tile_ids) const
{
  return republish_ || !published_ids_ || *published_ids_ != tile_ids;
}

void LocalMapTrigger::on_publish(const std::vector<int> & tile_ids, size_t subscribers)
{
  published_ids_ = tile_ids;
  published_subscribers_ = subscribers;
  republish_ = false;
}

LocalMapPublisher::LocalMapPublisher(
  const rclcpp::node_interfaces::NodeTopicsInterface::SharedPtr & topics,
  const rclcpp::Clock::SharedPtr & clock, QueryFn query,
  const std::string & frame_id, const LocalMapParams & params)
: LocalMapPublisher(std::move(query), Sink{}, frame_id, params, true)
{
  auto node_topics = topics;  // create_publisher does not take a const shared_ptr
  const auto pub = rclcpp::create_publisher<sensor_msgs::msg::PointCloud2>(node_topics,
      "~/local_map", local_map_qos());
  sink_.subscriber_count = [pub]() {return pub->get_subscription_count();};
  sink_.publish = [pub, clock](sensor_msgs::msg::PointCloud2 && msg) {
      msg.header.stamp = clock->now();
      pub->publish(std::move(msg));
    };
}

LocalMapPublisher::LocalMapPublisher(
  QueryFn query, Sink sink, const std::string & frame_id, const LocalMapParams & params,
  bool sink_follows)
: query_(std::move(query)), sink_(std::move(sink)), frame_id_(frame_id), params_(params)
{
  if (frame_id_.empty()) {
    throw std::invalid_argument("the map frame name must not be empty");
  }
  if (!query_ || (!sink_follows && (!sink_.subscriber_count || !sink_.publish))) {
    throw std::invalid_argument("the local map needs a query and a sink");
  }
  check_local_map_params(params_);
}

LocalMapPublisher::~LocalMapPublisher()
{
  stop();
}

void LocalMapPublisher::start()
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (running_) {
    return;
  }
  running_ = true;
  pose_.reset();
  force_ = false;
  worker_ = std::thread(&LocalMapPublisher::run, this);
}

void LocalMapPublisher::stop()
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!running_) {
      return;
    }
    running_ = false;
  }
  cv_.notify_all();
  worker_.join();
}

void LocalMapPublisher::set_pose(const Eigen::Isometry3d & T_map_imu, bool force)
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    pose_ = T_map_imu;
    force_ = force_ || force;
  }
  cv_.notify_one();
}

void LocalMapPublisher::run()
{
  LocalMapTrigger trigger(params_.update_distance, params_.min_period);
  trigger.force();  // the first pose after each start
  while (true) {
    {
      std::unique_lock<std::mutex> lock(mutex_);
      cv_.wait_for(lock, kPollPeriod);
      if (!running_) {
        return;
      }
    }
    step(trigger);
  }
}

void LocalMapPublisher::step(LocalMapTrigger & trigger)
{
  std::optional<Eigen::Isometry3d> pose;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    pose = pose_;
    if (force_) {
      trigger.force();
      force_ = false;
    }
  }
  if (!pose) {
    return;
  }
  // Nothing may leave the worker thread (it would terminate the process)
  try {
    const double now = steady_seconds();
    const size_t subscribers = sink_.subscriber_count();
    if (!trigger.should_query(pose->translation(), now, subscribers)) {
      return;
    }
    trigger.on_query(pose->translation(), now);
    std::vector<int> ids;
    auto tiles = query_(*pose, params_.radius, params_.max_tiles);
    tiles.erase(std::remove(tiles.begin(), tiles.end(), nullptr), tiles.end());
    for (const auto & tile : tiles) {
      ids.push_back(tile->id);
    }
    std::sort(ids.begin(), ids.end());
    if (!trigger.should_publish(ids)) {
      return;
    }
    // The error text of a too large cloud names map_cloud_voxel (the shared builder); the catch
    // below names local_map_voxel instead
    auto msg = make_map_cloud(tiles, params_.voxel_size, frame_id_);
    sink_.publish(std::move(msg));
    trigger.on_publish(ids, subscribers);
    warned_ = false;
  } catch (const std::length_error & e) {
    warn_once(std::string(e.what()) + " (raise local_map_voxel)");
  } catch (const std::exception & e) {
    warn_once(e.what());
  } catch (...) {
    warn_once("unknown exception");
  }
}

void LocalMapPublisher::warn_once(const std::string & what)
{
  // A failure that repeats (every 50 ms for a failing subscriber count) is reported once, until a
  // publish succeeds again
  if (!warned_) {
    warned_ = true;
    spdlog::warn("[glim_localization] ~/local_map is not published: {}", what);
  }
}

}  // namespace glim_localization_ros2
