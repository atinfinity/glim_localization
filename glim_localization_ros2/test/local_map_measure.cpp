// Copyright (c) 2026 atinfinity
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

// Test-only measurement harness of ~/map and ~/local_map (issue 229,
// docs/progress/2026-12-07-local-map-harness.md). Built under BUILD_TESTING only and not
// installed. All times are steady-clock nanoseconds (one clock for both processes on a host).
//
//   local_map_measure drive --map <dir> --out <dir> [options]
//     Loads the map like the R2 node at configure (MapManager), publishes ~/map with
//     MapPublisher when publish_map, builds ~/local_map with LocalMapPublisher when
//     publish_local_map, and hands over the poses of the fixed route at 10 Hz in wall time.
//     Writes <out>/builds.csv (header
//     query_start_ns,publish_start_ns,publish_end_ns,points,data_bytes; one row per published
//     cloud) and <out>/run.json (arm, map, every resolved option, route, vm_hwm_kb, pose_count).
//     --map DIR             compiled map (required)
//     --out DIR             output directory (required)
//     --arm NAME            label written to run.json
//     --node-name NAME      topics /NAME/map and /NAME/local_map (default local_map_measure)
//     --config DIR          GLIM config dir: the odometry map parameters and the
//                           localization_ros keys of config_ros.json are the defaults below
//     --publish-map 0|1     --map-voxel M          (publish_map, map_cloud_voxel)
//     --publish-local-map 0|1   --local-voxel M    --local-radius M    --local-max-tiles N
//     --local-update-distance M   --local-min-period S    (the local_map_* keys)
//     --duration S          total route time (default 460 = 800 m at 2 m/s + 60 s standing)
//     --stand S             seconds standing at the end (default 60)
//     --wait-subscribers N  wait up to 30 s for N subscribers of ~/local_map (default 0)
//     Without --config the defaults of the structs apply (publish_map on, voxels 0.5 and 0.2,
//     radius 50, publish_local_map off). An explicit option overrides the config.
//   local_map_measure view --map-topic T --local-topic T --out <dir> [--duration S]
//     Subscribes serialized to the map topic (reliable, transient local, depth 1) and to the
//     local topic (reliable, volatile, depth 1) for --duration seconds (default: until SIGINT
//     or SIGTERM) and writes <out>/messages.csv (header recv_ns,topic,points,serialized_bytes;
//     points = width * height).
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "Eigen/Geometry"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

#include "glim/util/config.hpp"
#include "glim_localization/map/map_manager.hpp"
#include "glim_localization/odometry/localization_backend.hpp"
#include "glim_localization_ros2/local_map_publisher.hpp"
#include "glim_localization_ros2/map_publisher.hpp"

namespace lmm
{

using Clock = std::chrono::steady_clock;
using sensor_msgs::msg::PointCloud2;

int64_t now_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
      Clock::now().time_since_epoch()).count();
}

/// The route runs from (kStartXy, kStartXy) along the 45 deg diagonal
constexpr double kStartXy = -282.84;
constexpr double kSpeed = 2.0;        ///< [m/s]
constexpr double kRateHz = 10.0;
constexpr double kDefaultStand = 60.0;
constexpr double kDefaultDuration = 800.0 / kSpeed + kDefaultStand;

struct RoutePose
{
  double t;                    ///< seconds from the first pose
  Eigen::Vector3d position;    ///< z = 0
  bool standing;               ///< the pose of the standing phase (t >= duration - stand)
};

/// The poses k / rate_hz, k = 0..duration * rate_hz: speed along the diagonal until duration -
//    stand,
/// then standing
std::vector<RoutePose> make_route(
  double duration_s, double stand_s, double speed = kSpeed, double rate_hz = kRateHz)
{
  const double moving = std::max(0.0, duration_s - stand_s);
  const Eigen::Vector3d dir = Eigen::Vector3d(1.0, 1.0, 0.0).normalized();
  std::vector<RoutePose> route;
  for (int k = 0; k <= static_cast<int>(std::floor(duration_s * rate_hz + 1e-9)); k++) {
    const double t = k / rate_hz;
    route.push_back({t,
        Eigen::Vector3d(kStartXy, kStartXy, 0.0) + dir * speed * std::min(t, moving),
        t >= moving - 1e-9});
  }
  return route;
}

/// The value of "<key>:" (kB) in the text of /proc/self/status; nullopt if there is no such line
std::optional<int64_t> status_kb(const std::string & status, const std::string & key)
{
  std::istringstream in(status);
  std::string line;
  while (std::getline(in, line)) {
    if (line.compare(0, key.size() + 1, key + ":") == 0) {
      return std::atol(line.c_str() + key.size() + 1);
    }
  }
  return std::nullopt;
}

std::string read_file(const std::string & path)
{
  std::ifstream in(path);
  return std::string(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
}

/// The peak resident set of this process (VmHWM) [kB]; -1 if it cannot be read
int64_t peak_rss_kb()
{
  return status_kb(read_file("/proc/self/status"), "VmHWM").value_or(-1);
}

using Options = std::map<std::string, std::string>;

Options parse_options(int argc, char ** argv, const std::vector<std::string> & known)
{
  Options options;
  for (int i = 2; i < argc; i += 2) {
    const std::string key = argv[i];
    if (key.rfind("--", 0) != 0 || i + 1 >= argc ||
      std::find(known.begin(), known.end(), key.substr(2)) == known.end())
    {
      throw std::invalid_argument("bad option: " + key);
    }
    options[key.substr(2)] = argv[i + 1];
  }
  return options;
}

std::string json_str(const std::string & s)
{
  std::string out = "\"";
  for (const char c : s) {
    out += (c == '"' || c == '\\') ? std::string("\\") + c : std::string(1, c);
  }
  return out + "\"";
}

struct Build
{
  int64_t query_start_ns, publish_start_ns, publish_end_ns;
  size_t points, data_bytes;
};

int drive(const Options & o)
{
  for (const char * required : {"map", "out"}) {
    if (!o.count(required)) {
      throw std::invalid_argument(std::string("--") + required + " is required");
    }
  }
  const auto num = [&](const char * key, double fallback) {
      return o.count(key) ? std::stod(o.at(key)) : fallback;
    };
  glim_localization::MapManagerParams manager_params;
  glim_localization_ros2::MapPublisherParams map_params;
  glim_localization_ros2::LocalMapSettings local;
  if (o.count("config")) {
    glim::GlobalConfig::instance(o.at("config"), true);
    const auto odometry = glim_localization::make_localization_params(
      glim_localization::localization_backend_from_config());
    manager_params = glim_localization::localization_map_params(*odometry);
    const glim::Config config_ros(glim::GlobalConfig::get_config_path("config_ros"));
    map_params = glim_localization_ros2::read_map_publisher_params(config_ros);
    local = glim_localization_ros2::read_local_map_settings(config_ros);
  }
  map_params.enabled = num("publish-map", map_params.enabled) != 0.0;
  map_params.voxel_size = num("map-voxel", map_params.voxel_size);
  local.enabled = num("publish-local-map", local.enabled) != 0.0;
  local.params.voxel_size = num("local-voxel", local.params.voxel_size);
  local.params.radius = num("local-radius", local.params.radius);
  local.params.max_tiles = static_cast<int>(num("local-max-tiles", local.params.max_tiles));
  local.params.update_distance = num("local-update-distance", local.params.update_distance);
  local.params.min_period = num("local-min-period", local.params.min_period);
  const double duration = num("duration", kDefaultDuration);
  const double stand = num("stand", kDefaultStand);
  const std::string node_name = o.count("node-name") ? o.at("node-name") : "local_map_measure";

  rclcpp::init(0, nullptr);
  auto node = std::make_shared<rclcpp::Node>(node_name);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::thread spinner([&] {executor.spin();});

  auto map = std::make_shared<glim_localization::MapManager>(manager_params);
  if (!map->load(o.at("map"))) {
    throw std::runtime_error("failed to load the map " + o.at("map"));
  }
  const auto tiles = map->tiles();
  const size_t map_points = glim_localization_ros2::count_map_points(tiles);
  size_t published_map_points = 0;
  std::unique_ptr<glim_localization_ros2::MapPublisher> map_publisher;
  if (map_params.enabled) {
    map_publisher = std::make_unique<glim_localization_ros2::MapPublisher>(
      node->get_node_topics_interface(), node->get_clock(), "map", map_params.voxel_size);
    published_map_points = map_publisher->publish(tiles);
  }

  std::mutex mutex;
  std::vector<Build> builds;
  std::atomic<int64_t> query_start_ns{0};
  std::unique_ptr<glim_localization_ros2::LocalMapPublisher> local_publisher;
  rclcpp::Publisher<PointCloud2>::SharedPtr local_pub;
  if (local.enabled) {
    local_pub = node->create_publisher<PointCloud2>("~/local_map",
        glim_localization_ros2::local_map_qos());
    local_publisher = std::make_unique<glim_localization_ros2::LocalMapPublisher>(
      [map, &query_start_ns](const Eigen::Isometry3d & pose, double radius, int max_tiles) {
        query_start_ns = now_ns();
        return map->query(pose, radius, max_tiles);
      },
      glim_localization_ros2::LocalMapPublisher::Sink{
        [pub = local_pub]() {return pub->get_subscription_count();},
        [&, pub = local_pub](PointCloud2 && msg) {
          Build b{query_start_ns.load(), now_ns(), 0, size_t(msg.width) * msg.height,
            msg.data.size()};
          msg.header.stamp = node->now();
          pub->publish(std::move(msg));
          b.publish_end_ns = now_ns();
          std::lock_guard<std::mutex> lock(mutex);
          builds.push_back(b);
        }},
      "map", local.params);
    const int wait = static_cast<int>(num("wait-subscribers", 0));
    for (int i = 0; i < 300 && static_cast<int>(local_pub->get_subscription_count()) < wait; i++) {
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    if (static_cast<int>(local_pub->get_subscription_count()) < wait) {
      throw std::runtime_error("no subscriber of ~/local_map within 30 s");
    }
    local_publisher->start();
  }

  const auto route = make_route(duration, stand);
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.linear() = Eigen::AngleAxisd(M_PI / 4.0, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  const int64_t start_ns = now_ns();
  int64_t standing_start_ns = 0;
  const auto t0 = Clock::now();
  for (size_t k = 0; k < route.size(); k++) {
    std::this_thread::sleep_until(t0 + std::chrono::duration_cast<Clock::duration>(
        std::chrono::duration<double>(route[k].t)));
    if (route[k].standing && standing_start_ns == 0) {
      standing_start_ns = now_ns();
    }
    pose.translation() = route[k].position;
    if (local_publisher) {
      local_publisher->set_pose(pose, k == 0);
    }
  }
  const int64_t end_ns = now_ns();
  if (local_publisher) {
    local_publisher->stop();
  }
  executor.cancel();
  spinner.join();

  const std::string out = o.at("out");
  std::filesystem::create_directories(out);
  {
    std::ofstream csv(out + "/builds.csv");
    csv << "query_start_ns,publish_start_ns,publish_end_ns,points,data_bytes\n";
    for (const auto & b : builds) {
      csv << b.query_start_ns << ',' << b.publish_start_ns << ',' << b.publish_end_ns << ',' <<
        b.points << ','
          << b.data_bytes << '\n';
    }
  }
  const int64_t vm_hwm_kb = peak_rss_kb();
  std::ofstream json(out + "/run.json");
  json << "{\n  \"arm\": " << json_str(o.count("arm") ? o.at("arm") : "") << ",\n  \"map\": " <<
    json_str(o.at("map"))
       << ",\n  \"config\": " << json_str(o.count("config") ? o.at("config") : "")
       << ",\n  \"map_tiles\": " << tiles.size() << ",\n  \"map_points\": " << map_points
       << ",\n  \"published_map_points\": " << published_map_points <<
    ",\n  \"values\": {\"publish_map\": "
       << map_params.enabled << ", \"map_cloud_voxel\": " << map_params.voxel_size <<
    ", \"publish_local_map\": "
       << local.enabled << ", \"local_map_voxel\": " << local.params.voxel_size <<
    ", \"local_map_radius\": "
       << local.params.radius << ", \"local_map_max_tiles\": " << local.params.max_tiles
       << ", \"local_map_update_distance\": " << local.params.update_distance <<
    ", \"local_map_min_period\": "
       << local.params.min_period << "},\n  \"route\": {\"start\": [" << kStartXy << ", " <<
    kStartXy
       << ", 0], \"end\": [" << route.back().position.x() << ", " << route.back().position.y()
       << ", 0], \"speed\": " << kSpeed << ", \"rate_hz\": " << kRateHz << ", \"duration_s\": " <<
    duration
       << ", \"stand_s\": " << stand << "},\n  \"pose_count\": " << route.size() <<
    ",\n  \"build_count\": "
       << builds.size() << ",\n  \"start_ns\": " << start_ns << ",\n  \"standing_start_ns\": "
       << standing_start_ns << ",\n  \"end_ns\": " << end_ns << ",\n  \"vm_hwm_kb\": " <<
    vm_hwm_kb << "\n}\n";
  rclcpp::shutdown();
  return 0;
}

int view(const Options & o)
{
  for (const char * required : {"map-topic", "local-topic", "out"}) {
    if (!o.count(required)) {
      throw std::invalid_argument(std::string("--") + required + " is required");
    }
  }
  rclcpp::init(0, nullptr);
  auto node = std::make_shared<rclcpp::Node>("local_map_measure_view");
  std::mutex mutex;
  std::ostringstream rows;
  const auto subscribe = [&](const std::string & topic, const rclcpp::QoS & qos) {
      return node->create_generic_subscription(topic, "sensor_msgs/msg/PointCloud2", qos,
               [&, topic](std::shared_ptr<rclcpp::SerializedMessage> msg) {
                 const int64_t recv_ns = now_ns();
                 PointCloud2 cloud;
                 rclcpp::Serialization<PointCloud2>().deserialize_message(msg.get(), &cloud);
                 std::lock_guard<std::mutex> lock(mutex);
                 rows << recv_ns << ',' << topic << ',' << size_t(cloud.width) * cloud.height <<
                   ',' << msg->size()
                      << '\n';
               });
    };
  const auto map_sub = subscribe(o.at("map-topic"), rclcpp::QoS(1).reliable().transient_local());
  const auto local_sub = subscribe(o.at("local-topic"), glim_localization_ros2::local_map_qos());
  const double duration = o.count("duration") ? std::stod(o.at("duration")) : 0.0;
  const auto end = Clock::now() + std::chrono::duration<double>(duration);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  while (rclcpp::ok() && (duration <= 0.0 || Clock::now() < end)) {
    executor.spin_some(std::chrono::milliseconds(50));
  }
  std::filesystem::create_directories(o.at("out"));
  std::ofstream(o.at("out") + "/messages.csv") << "recv_ns,topic,points,serialized_bytes\n" <<
    rows.str();
  rclcpp::shutdown();
  return 0;
}

}  // namespace lmm

#ifndef LOCAL_MAP_MEASURE_NO_MAIN
int main(int argc, char ** argv)
{
  try {
    const std::string mode = argc > 1 ? argv[1] : "";
    if (mode == "drive") {
      return lmm::drive(lmm::parse_options(argc, argv,
               {"map", "out", "arm", "node-name", "config", "publish-map",
                 "map-voxel", "publish-local-map", "local-voxel", "local-radius", "local-max-tiles",
                 "local-update-distance", "local-min-period", "duration", "stand",
                 "wait-subscribers"}));
    }
    if (mode == "view") {
      return lmm::view(lmm::parse_options(argc, argv,
               {"map-topic", "local-topic", "out", "duration"}));
    }
    std::cerr << "usage: local_map_measure drive|view [--option value ...] (see the file header)\n";
    return 2;
  } catch (const std::exception & e) {
    std::cerr << "local_map_measure: " << e.what() << "\n";
    return 1;
  }
}
#endif
