// Copyright (c) 2026 atinfinity
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

// R1: a GLIM extension module that publishes the localization result from inside glim_rosnode /
// glim_rosbag.
//
// EstimateBridge adapts glim::EstimationFrame (via OdometryEstimationCallbacks) to FrameEstimate
// and drives LocalizationPublisher. A frame is published in its state
// (LocalizationCallbacks::on_frame_state, before its status), so a LOST frame gives no ~/pose.
// It subscribes to
// /initialpose and forwards it to the odometry with LocalizationCallbacks::request_reset, and
// publishes the map that the odometry module loaded on ~/map (latched). With wheel_odom_topic set,
// it feeds nav_msgs/Odometry twists to the odometry (LocalizationCallbacks::insert_wheel_odom).
// Settings come from the "localization_ros" section of config_ros.json (see
// config/r1/config_ros.json).
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "Eigen/Geometry"

#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "rclcpp/rclcpp.hpp"
#include "spdlog/spdlog.h"

#include "glim/util/config.hpp"
#include "glim/util/extension_module_ros2.hpp"

#include "glim_localization/odometry/odometry_estimation_localization.hpp"
#include "glim_localization_ros2/estimate_bridge.hpp"
#include "glim_localization_ros2/imu_rate_odometry.hpp"
#include "glim_localization_ros2/imu_scale.hpp"
#include "glim_localization_ros2/init_pose_lead.hpp"
#include "glim_localization_ros2/localization_publisher.hpp"
#include "glim_localization_ros2/local_map_publisher.hpp"
#include "glim_localization_ros2/map_publisher.hpp"
#include "glim_localization_ros2/wheel_odom_input.hpp"

namespace glim_localization_ros2
{

namespace
{

int64_t steady_now_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

/// Depth of the IMU subscription of the initial pose check. Only the newest stamp is used, and a
/// deep queue makes the extension serve old samples while a newer /initialpose is already waiting:
/// the reference then lags the pose (measured under glim_rosnode on one CPU at 40x playback: about
/// 10 s of data at depth 1000, at most 0.09 s at depth 10; see the progress entry
/// 2026-11-30-r1-initialpose-lead).
constexpr size_t kImuQosDepth = 10;

/// GLIM's TopicSubscription subscribes with a reliable QoS of depth 100, which does not match a
/// best-effort IMU publisher (the usual sensor QoS). The IMU reference of the initial pose check
/// subscribes best effort with a small depth instead, which matches both kinds of publisher. The
/// subscription is also created under glim_rosbag (GlimROS creates the extension subscriptions
/// there too), where no publisher feeds it: the bag messages come through
/// insert_message_instance, which this class inherits.
class ImuSubscription : public glim::TopicSubscription<sensor_msgs::msg::Imu>
{
public:
  using Msg = sensor_msgs::msg::Imu;
  template<typename Callback>
  ImuSubscription(const std::string & topic, const Callback & callback)
  : glim::TopicSubscription<Msg>(topic, "sensor_msgs/msg/Imu", callback) {}

  void create_subscriber(rclcpp::Node & node) override
  {
    sub = node.create_subscription<Msg>(topic, rclcpp::SensorDataQoS().keep_last(kImuQosDepth),
        [this](const std::shared_ptr<Msg> msg) {callback(msg);});
  }
};

}  // namespace

class LocalizationExtension : public glim::ExtensionModuleROS2 {
public:
  using PoseMsg = geometry_msgs::msg::PoseWithCovarianceStamped;
  using OdometryMsg = nav_msgs::msg::Odometry;

  LocalizationExtension()
  : bridge_(std::make_shared<EstimateBridge>()) {}

  // The callbacks and the process claim stay in the static slots after the extension is destroyed
  // (see EstimateBridge)
  ~LocalizationExtension() override
  {
    bridge_->detach();
    if (local_map_publisher_) {
      local_map_publisher_->stop();
    }
    if (wheel_) {
      spdlog::info(
        "[glim_localization] wheel odometry received {}, rejected {}, dropped by the odometry {}",
        wheel_->received.load(), wheel_->rejected.load(), wheel_->dropped.load());
    }
  }

  std::vector<glim::GenericTopicSubscription::Ptr> create_subscriptions(
    rclcpp::Node & node) override
  {
    const glim::Config config(glim::GlobalConfig::get_config_path("config_ros"));
    const LocalizationPublisherParams params = read_publisher_params(config);
    auto publisher = std::make_unique<LocalizationPublisher>(
      LocalizationPublisher::NodeInterfaces(
        node.get_node_base_interface(), node.get_node_clock_interface(),
        node.get_node_logging_interface(), node.get_node_parameters_interface(),
        node.get_node_topics_interface()),
      params);
    // Null unless localization_ros.publish_odometry_imu: fed by the IMU subscription below
    const auto imu_rate = publisher->imu_rate();
    bridge_->attach(std::move(publisher), params);

    // The slots are not thread-safe: register before the first frame, which cannot come before this
    // constructor chain is done. One localization per process (see EstimateBridge): the claim is
    // held for the rest of the process, the extension never disconnects. If another localization
    // holds it, the exception leaves GlimROS's constructor, which does not catch it: glim_rosnode
    // ends through std::terminate, a component container answers LoadNode with the message. Logged
    // here too, so it is in GLIM's log either way.
    try {
      EstimateBridge::connect(bridge_,
          std::string("R1 extension of ") + node.get_fully_qualified_name());
    } catch (const std::exception & e) {
      spdlog::error("[glim_localization] {}", e.what());
      throw;
    }

    // ~/map: glim_ros2 creates the odometry module (which loads the map) before the extensions, so
    // the map is there
    const MapPublisherParams map_params = read_map_publisher_params(config);
    if (map_params.enabled) {
      if (const auto map = glim_localization::LocalizationCallbacks::loaded_map()) {
        const auto tiles = map->tiles();
        const size_t num_map_points = count_map_points(tiles);
        if (map_params.voxel_size <= 0.0 && num_map_points > kLargeMapCloudPoints) {
          spdlog::warn(
            "[glim_localization] map_cloud_voxel is 0 and the map has {} points: "
            "~/map is large and slow to build and send; set map_cloud_voxel",
            num_map_points);
        }
        map_publisher_ = std::make_unique<MapPublisher>(node.get_node_topics_interface(),
            node.get_clock(), params.map_frame, map_params.voxel_size);
        try {
          const size_t num_points = map_publisher_->publish(tiles);
          spdlog::info("[glim_localization] published ~/map: {} points from {} tiles (voxel {} m)",
              num_points, map->size(), map_params.voxel_size);
        } catch (const std::length_error & e) {
          spdlog::warn("[glim_localization] ~/map is not published: {}", e.what());
        }
      } else {
        spdlog::warn(
            "[glim_localization] no localization odometry is loaded, so ~/map is not published");
      }
    }

    // ~/local_map: opt-in. The query lambda holds the map, so it outlives the worker whatever the
    // destruction order. Poses come from the bridge (add_frame), with force after a reset
    const LocalMapSettings local_map_settings = read_local_map_settings(config);
    if (local_map_settings.enabled) {
      if (const auto map = glim_localization::LocalizationCallbacks::loaded_map()) {
        local_map_publisher_ = std::make_shared<LocalMapPublisher>(
          node.get_node_topics_interface(), node.get_clock(),
          [map](const Eigen::Isometry3d & pose, double radius, int max_tiles) {
            return map->query(pose, radius, max_tiles);
          },
          params.map_frame, local_map_settings.params);
        local_map_publisher_->start();
        bridge_->set_local_map(local_map_publisher_);
        spdlog::info("[glim_localization] ~/local_map is on (radius {} m, voxel {} m)",
            local_map_settings.params.radius, local_map_settings.params.voxel_size);
      } else {
        spdlog::warn(
          "[glim_localization] no localization odometry is loaded, so ~/local_map is not "
          "published");
      }
    }

    const auto bridge = bridge_;
    const double configured_lead = config.param<double>("localization_ros", "max_init_pose_lead",
        kDefaultMaxInitPoseLead);
    const double max_init_pose_lead = sanitize_max_init_pose_lead(configured_lead);
    if (max_init_pose_lead != configured_lead) {
      spdlog::warn(
        "[glim_localization] localization_ros.max_init_pose_lead must be finite and not negative "
        "(got {}): using {}", configured_lead, max_init_pose_lead);
    }
    const auto guard = std::make_shared<InitPoseLeadGuard>(max_init_pose_lead);
    std::vector<glim::GenericTopicSubscription::Ptr> subscriptions = {
      std::make_shared<glim::TopicSubscription<PoseMsg>>(
        "/initialpose", "geometry_msgs/msg/PoseWithCovarianceStamped",
        [bridge, guard](const std::shared_ptr<const PoseMsg> & msg) {
          handle_initial_pose(*bridge, *guard, *msg);
        })};

    // The reference of the /initialpose check: the IMU samples as they are received, with the
    // stamp the odometry gets (header + glim_ros.imu_time_offset). A second subscription next to
    // the one of GlimROS: each gets its own copy of every message.
    const auto imu_topic = config.param<std::string>("glim_ros", "imu_topic", "/imu");
    double imu_time_offset = config.param<double>("glim_ros", "imu_time_offset", 0.0);
    if (!std::isfinite(imu_time_offset)) {
      imu_time_offset = 0.0;
    }
    // The same samples feed the IMU-rate output (~/odometry_imu). GlimROS scales the raw message
    // before its odometry gets it, so the scales are applied here the same way
    const auto imu_feed = std::make_shared<ImuFeed>();
    imu_feed->imu_rate = imu_rate;
    imu_feed->acc_scale = config.param<double>("glim_ros", "acc_scale", 0.0);
    imu_feed->ang_scale = config.param<double>("glim_ros", "ang_scale", 1.0);
    if (!imu_topic.empty()) {
      subscriptions.push_back(std::make_shared<ImuSubscription>(imu_topic,
        [guard, imu_feed, imu_time_offset](
          const std::shared_ptr<const sensor_msgs::msg::Imu> & msg) {
          handle_imu(*guard, *msg, imu_time_offset);
          feed_imu_rate(*imu_feed, *msg, imu_time_offset);
        }));
    }

    // Wheel odometry. GLIM subscribes with its own QoS (reliable, depth 100), so wheel_odom_qos of
    // R2 does not apply here.
    const auto wheel_topic = config.param<std::string>("localization_ros", "wheel_odom_topic", "");
    if (!wheel_topic.empty()) {
      WheelOdomInputParams wheel_params;
      wheel_params.child_frame_id = config.param<std::string>("localization_ros",
          "wheel_odom_child_frame_id", "");
      wheel_params.time_offset = config.param<double>("localization_ros", "wheel_odom_time_offset",
          0.0);
      if (!std::isfinite(wheel_params.time_offset)) {
        spdlog::error(
          "[glim_localization] localization_ros.wheel_odom_time_offset must be finite: "
          "not subscribing to {}", wheel_topic);
      } else if (!glim_localization::LocalizationCallbacks::wheel_odom_enabled()) {
        spdlog::warn(
          "[glim_localization] localization_ros.wheel_odom_topic is set but "
          "odometry_estimation.wheel_odom_enabled is false (or no localization odometry is "
          "loaded): not subscribing to {}", wheel_topic);
      } else {
        auto wheel = std::make_shared<WheelInput>();
        wheel->topic = wheel_topic;
        wheel->params = wheel_params;
        wheel_ = wheel;
        spdlog::info("[glim_localization] wheel odometry on {} (child_frame_id '{}')", wheel_topic,
            wheel_params.child_frame_id.empty() ? "any" : wheel_params.child_frame_id);
        subscriptions.push_back(std::make_shared<glim::TopicSubscription<OdometryMsg>>(
          wheel_topic, "nav_msgs/msg/Odometry",
            [wheel](const std::shared_ptr<const OdometryMsg> & msg) {
              handle_wheel_odom(*wheel, *msg);
          }));
      }
    }
    return subscriptions;
  }

private:
  /// State of the wheel odometry subscription, shared with its callback
  struct WheelInput
  {
    std::string topic;
    WheelOdomInputParams params;
    std::atomic<size_t> received{0};
    std::atomic<size_t> rejected{0};  ///< By the conversion (frame, stamp, value)
    std::atomic<size_t> dropped{0};   ///< By the odometry (not newer than the last)
    std::atomic<int64_t> last_warning_ns{0};
    std::atomic<bool> frame_logged{false};  ///< The accepted child_frame_id was logged (any frame)
  };

  static void handle_wheel_odom(WheelInput & wheel, const OdometryMsg & msg)
  {
    ++wheel.received;
    WheelOdomSample sample;
    const auto reject = convert_wheel_odom(msg, wheel.params, sample);
    if (reject != WheelOdomReject::NONE) {
      ++wheel.rejected;
      // At most one warning per 5 s (wall clock)
      const int64_t now = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
      int64_t last = wheel.last_warning_ns.load();
      if ((last == 0 || now - last >= 5000000000LL) &&
        wheel.last_warning_ns.compare_exchange_strong(last, now))
      {
        spdlog::warn(
          "[glim_localization] rejecting wheel odometry on {}: {} (child_frame_id '{}', "
          "expected '{}'; {} rejected so far)", wheel.topic, to_string(reject),
          msg.child_frame_id, wheel.params.child_frame_id, wheel.rejected.load());
      }
      return;
    }
    if (wheel.params.child_frame_id.empty() && !wheel.frame_logged.exchange(true)) {
      spdlog::info("[glim_localization] wheel odometry on {}: child_frame_id '{}'", wheel.topic,
          msg.child_frame_id);
    }
    if (!glim_localization::LocalizationCallbacks::insert_wheel_odom(sample.stamp,
      sample.linear_vel, sample.angular_vel))
    {
      ++wheel.dropped;
    }
  }

  /// The IMU-rate output and the unit of the samples, shared with the IMU subscription. Used from
  /// that callback only (one callback group), so acc_scale needs no lock
  struct ImuFeed
  {
    std::shared_ptr<ImuRateOdometry> imu_rate;  ///< Null: the output is off
    double acc_scale = 0.0;                     ///< 0: detect from the first sample, as GlimROS
    double ang_scale = 1.0;
  };

  static void feed_imu_rate(
    ImuFeed & feed, const sensor_msgs::msg::Imu & msg, double imu_time_offset)
  {
    if (!feed.imu_rate) {
      return;
    }
    const Eigen::Vector3d acc(msg.linear_acceleration.x, msg.linear_acceleration.y,
      msg.linear_acceleration.z);
    if (std::abs(feed.acc_scale) < 1e-6) {
      bool unexpected = false;
      feed.acc_scale = detect_acc_scale(acc.norm(), unexpected);
      if (unexpected) {
        spdlog::warn("[glim_localization] unexpected acceleration norm {}: assuming [m/s^2]",
            acc.norm());
      }
      spdlog::info("[glim_localization] acc_scale={} (from the first IMU sample)", feed.acc_scale);
    }
    const Eigen::Vector3d gyro = feed.ang_scale * Eigen::Vector3d(msg.angular_velocity.x,
        msg.angular_velocity.y, msg.angular_velocity.z);
    feed.imu_rate->on_imu(
      msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9 + imu_time_offset,
      feed.acc_scale * acc, gyro);
  }

  static void handle_imu(
    InitPoseLeadGuard & guard, const sensor_msgs::msg::Imu & msg, double imu_time_offset)
  {
    const double stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9 + imu_time_offset;
    if (const auto reissue = guard.on_imu(stamp, steady_now_ns())) {
      // The pose that arrived before any IMU sample is far ahead of the data: replace it
      warn_clamped(reissue->ahead_by, "applying the pose at the next frame instead");
      glim_localization::LocalizationCallbacks::request_reset(reissue->T_map_imu,
          Eigen::Vector3d::Zero(), 0.0);
    }
  }

  static void warn_clamped(double ahead_by, const char * action)
  {
    spdlog::warn(
      "[glim_localization] /initialpose stamp is {:.3f} s ahead of the newest received IMU sample "
      "(max_init_pose_lead): the clocks differ (bag played without --clock?); {}", ahead_by,
      action);
  }

  static void handle_initial_pose(
    const EstimateBridge & bridge, InitPoseLeadGuard & guard, const PoseMsg & msg)
  {
    Eigen::Isometry3d T_map_imu;
    double min_stamp = 0.0;
    const std::string error = bridge.to_T_map_imu(msg, T_map_imu, min_stamp);
    if (!error.empty()) {
      spdlog::warn("[glim_localization] ignoring /initialpose: {}", error);
      return;
    }
    const auto decision = guard.on_pose(min_stamp, T_map_imu, steady_now_ns());
    if (decision.ahead_by) {
      warn_clamped(*decision.ahead_by, "applying the pose at the next frame");
    }
    // The stamp is frame time, like the GlimROS frames (cloud header + points_time_offset), so it
    // is passed as is
    spdlog::info("[glim_localization] /initialpose received (min_stamp={:.3f}{})", decision.stamp,
        decision.deferred ? ", not checked against the IMU data yet" : "");
    glim_localization::LocalizationCallbacks::request_reset(T_map_imu, Eigen::Vector3d::Zero(),
        decision.stamp);
  }

  std::shared_ptr<EstimateBridge> bridge_;
  std::unique_ptr<MapPublisher> map_publisher_;
  std::shared_ptr<LocalMapPublisher> local_map_publisher_;
  std::shared_ptr<WheelInput> wheel_;
};

}  // namespace glim_localization_ros2

extern "C" glim::ExtensionModule * create_extension_module()
{
  // An exception must not cross the C entry point that GLIM calls through dlsym.
  try {
    return new glim_localization_ros2::LocalizationExtension();
  } catch (const std::exception & e) {
    spdlog::error("failed to create the localization extension: {}", e.what());
    return nullptr;
  }
}
