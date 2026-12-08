// Copyright (c) 2026 atinfinity
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include "glim_localization_ros2/localization_publisher.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <string>

#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"

#include "glim_localization_ros2/map_publisher.hpp"

namespace glim_localization_ros2
{

namespace
{

using glim_localization::LocalizationState;
using glim_localization_msgs::msg::LocalizationStatus;
using DiagnosticStatus = diagnostic_msgs::msg::DiagnosticStatus;

builtin_interfaces::msg::Time to_time_msg(double stamp)
{
  builtin_interfaces::msg::Time msg;
  const double sec = std::floor(stamp);
  msg.sec = static_cast<int32_t>(sec);
  msg.nanosec = static_cast<uint32_t>(std::min(std::round((stamp - sec) * 1e9), 999999999.0));
  return msg;
}

/// `stamp` + `seconds` (>= 0), in integer nanoseconds so that the shift is exact. Saturates at
/// the largest representable stamp, so the result never decreases
builtin_interfaces::msg::Time add_seconds(builtin_interfaces::msg::Time stamp, double seconds)
{
  if (seconds == 0.0) {
    return stamp;
  }
  constexpr int64_t kNs = 1000000000LL;
  const int64_t add_ns = std::llround(std::min(seconds, 1e9) * 1e9);
  const int64_t total = static_cast<int64_t>(stamp.sec) * kNs + stamp.nanosec + add_ns;
  if (total / kNs > std::numeric_limits<int32_t>::max()) {
    stamp.sec = std::numeric_limits<int32_t>::max();
    stamp.nanosec = static_cast<uint32_t>(kNs - 1);
    return stamp;
  }
  stamp.sec = static_cast<int32_t>(total / kNs);
  stamp.nanosec = static_cast<uint32_t>(total % kNs);
  return stamp;
}

geometry_msgs::msg::Pose to_pose_msg(const Eigen::Isometry3d & T)
{
  const Eigen::Quaterniond q(Eigen::Quaterniond(T.rotation()).normalized());
  geometry_msgs::msg::Pose pose;
  pose.position.x = T.translation().x();
  pose.position.y = T.translation().y();
  pose.position.z = T.translation().z();
  pose.orientation.x = q.x();
  pose.orientation.y = q.y();
  pose.orientation.z = q.z();
  pose.orientation.w = q.w();
  return pose;
}

geometry_msgs::msg::TransformStamped to_transform_msg(
  const builtin_interfaces::msg::Time & stamp, const std::string & parent,
  const std::string & child, const Eigen::Isometry3d & T)
{
  const auto pose = to_pose_msg(T);
  geometry_msgs::msg::TransformStamped msg;
  msg.header.stamp = stamp;
  msg.header.frame_id = parent;
  msg.child_frame_id = child;
  msg.transform.translation.x = pose.position.x;
  msg.transform.translation.y = pose.position.y;
  msg.transform.translation.z = pose.position.z;
  msg.transform.rotation = pose.orientation;
  return msg;
}

int64_t key_ns(const builtin_interfaces::msg::Time & t)
{
  return static_cast<int64_t>(t.sec) * 1000000000LL + t.nanosec;
}

Eigen::Isometry3d from_transform_msg(const geometry_msgs::msg::Transform & msg)
{
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.linear() = Eigen::Quaterniond(msg.rotation.w, msg.rotation.x, msg.rotation.y,
        msg.rotation.z).normalized().toRotationMatrix();
  T.translation() = Eigen::Vector3d(msg.translation.x, msg.translation.y, msg.translation.z);
  return T;
}

bool is_finite(const Eigen::Isometry3d & T)
{
  return T.matrix().allFinite();
}

// The values are pinned to the core enums by test_message_constants.
uint8_t to_message_state(LocalizationState state)
{
  switch (state) {
    case LocalizationState::INITIALIZING:
      return LocalizationStatus::INITIALIZING;
    case LocalizationState::TRACKING:
      return LocalizationStatus::TRACKING;
    case LocalizationState::DEGRADED:
      return LocalizationStatus::DEGRADED;
    case LocalizationState::LOST:
      return LocalizationStatus::LOST;
  }
  return LocalizationStatus::LOST;
}

uint8_t to_message_reason(glim_localization::ResetReason reason)
{
  switch (reason) {
    case glim_localization::ResetReason::NONE:
      return LocalizationStatus::RESET_NONE;
    case glim_localization::ResetReason::EXTERNAL:
      return LocalizationStatus::RESET_EXTERNAL;
    case glim_localization::ResetReason::IMU_GAP:
      return LocalizationStatus::RESET_IMU_GAP;
  }
  return LocalizationStatus::RESET_NONE;
}

/// A row-major 6x6 covariance with the diagonal scaled by `scale` and zeros elsewhere
std::array<double, 36> make_covariance(const std::array<double, 6> & diagonal, double scale)
{
  std::array<double, 36> covariance{};
  for (size_t i = 0; i < 6; ++i) {
    covariance[i * 7] = diagonal[i] * scale;
  }
  return covariance;
}

bool valid_diagonal(const std::array<double, 6> & diagonal)
{
  for (const double v : diagonal) {
    if (!std::isfinite(v) || v < 0.0) {
      return false;
    }
  }
  return true;
}

// WARN on DEGRADED, ERROR on LOST. INITIALIZING is a normal start-up state and is OK.
uint8_t diagnostic_level(uint8_t state)
{
  switch (state) {
    case LocalizationStatus::DEGRADED:
      return DiagnosticStatus::WARN;
    case LocalizationStatus::LOST:
      return DiagnosticStatus::ERROR;
    default:
      return DiagnosticStatus::OK;
  }
}

diagnostic_msgs::msg::KeyValue key_value(const std::string & key, const std::string & value)
{
  diagnostic_msgs::msg::KeyValue kv;
  kv.key = key;
  kv.value = value;
  return kv;
}

/// Why the search rejected the pose, with the numbers that matter for that reason (the thresholds
/// are in the odometry config, not in the message).
std::string init_search_rejection_reason(
  const glim_localization_msgs::msg::LocalizationStatus & msg)
{
  using glim_localization_msgs::msg::LocalizationStatus;
  char text[160];
  switch (msg.init_search_reason) {
    case LocalizationStatus::INIT_SEARCH_REASON_TRUNCATED:
      std::snprintf(text, sizeof(text), "time budget ran out after %d of %d candidates",
          msg.init_search_candidates, msg.init_search_candidates_total);
      break;
    case LocalizationStatus::INIT_SEARCH_REASON_LOW_SCORE:
      std::snprintf(text, sizeof(text), "best inlier ratio %.3f is below the minimum",
          msg.init_search_score);
      break;
    case LocalizationStatus::INIT_SEARCH_REASON_AMBIGUOUS:
      std::snprintf(text, sizeof(text), "ambiguous: best inlier ratio %.3f, runner-up %.3f",
          msg.init_search_score, msg.init_search_runner_up_score);
      break;
    case LocalizationStatus::INIT_SEARCH_REASON_NO_CANDIDATE:
      std::snprintf(text, sizeof(text), "no candidate to score");
      break;
    case LocalizationStatus::INIT_SEARCH_REASON_OUT_OF_RANGE:
      std::snprintf(text, sizeof(text),
          "out of range: inlier ratio %.3f beyond the maximum translation, best within %.3f",
          msg.init_search_score, msg.init_search_runner_up_score);
      break;
    default:
      std::snprintf(text, sizeof(text), "reason %d", static_cast<int>(msg.init_search_reason));
      break;
  }
  return text;
}

}  // namespace

TfMode parse_tf_mode(const std::string & name)
{
  if (name == "internal_odom") {
    return TfMode::INTERNAL_ODOM;
  }
  if (name == "external_odom") {
    return TfMode::EXTERNAL_ODOM;
  }
  if (name == "none") {
    return TfMode::NONE;
  }
  throw std::invalid_argument("unknown tf_mode '" + name +
      "' (internal_odom, external_odom or none)");
}

const char * to_string(TfMode mode)
{
  switch (mode) {
    case TfMode::INTERNAL_ODOM:
      return "internal_odom";
    case TfMode::EXTERNAL_ODOM:
      return "external_odom";
    case TfMode::NONE:
      return "none";
  }
  return "unknown";
}

LocalizationPublisher::LocalizationPublisher(
  NodeInterfaces node,
  const LocalizationPublisherParams & params)
: params_(params),
  node_(node),
  clock_(node.get_node_clock_interface()->get_clock())
{
  if (params_.map_frame.empty() || params_.base_frame.empty() ||
    (params_.tf_mode != TfMode::NONE && params_.odom_frame.empty()))
  {
    throw std::invalid_argument("frame names must not be empty");
  }
  if (!is_finite(params_.T_base_imu) || !std::isfinite(params_.diagnostics_period) ||
    params_.diagnostics_period < 0.0 || !std::isfinite(params_.pose_age_warn) ||
    params_.pose_age_warn < 0.0 || !std::isfinite(params_.aligned_points_voxel) ||
    params_.aligned_points_voxel < 0.0)
  {
    throw std::invalid_argument(
        "T_base_imu, diagnostics_period, pose_age_warn and aligned_points_voxel must be finite and "
        "not negative");
  }
  if (!valid_diagonal(params_.pose_covariance_diagonal) ||
    !valid_diagonal(params_.twist_covariance_diagonal))
  {
    throw std::invalid_argument(
        "pose_covariance_diagonal and twist_covariance_diagonal must be finite and not negative");
  }
  if (!std::isfinite(params_.degraded_covariance_scale) ||
    params_.degraded_covariance_scale < 1.0)
  {
    throw std::invalid_argument("degraded_covariance_scale must be finite and at least 1");
  }
  if (!std::isfinite(params_.map_odom_transform_tolerance) ||
    params_.map_odom_transform_tolerance < 0.0)
  {
    throw std::invalid_argument("map_odom_transform_tolerance must be finite and not negative");
  }
  if (params_.tf_mode == TfMode::NONE &&
    std::all_of(params_.pose_covariance_diagonal.begin(), params_.pose_covariance_diagonal.end(),
    [](double v) {return v == 0.0;}))
  {
    RCLCPP_WARN(node_.get_node_logging_interface()->get_logger(),
        "tf_mode is none and pose_covariance_diagonal is all zero: ~/pose and ~/odometry carry a "
        "zero covariance, which a consumer that fuses them (for example an EKF) cannot weight");
  }

  auto topics = node_.get_node_topics_interface();
  pose_pub_ = rclcpp::create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(topics,
      "~/pose", rclcpp::QoS(10));
  odometry_pub_ = rclcpp::create_publisher<nav_msgs::msg::Odometry>(topics, "~/odometry",
      rclcpp::QoS(10));
  if (params_.publish_aligned_points) {
    aligned_points_pub_ = rclcpp::create_publisher<sensor_msgs::msg::PointCloud2>(topics,
        "~/aligned_points", rclcpp::SensorDataQoS());
  }
  status_pub_ = rclcpp::create_publisher<LocalizationStatus>(topics, "~/status", rclcpp::QoS(10));
  diagnostics_pub_ = rclcpp::create_publisher<diagnostic_msgs::msg::DiagnosticArray>(topics,
      "/diagnostics", rclcpp::QoS(10));

  if (params_.tf_mode != TfMode::NONE) {
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(&node_);
  }
  if (params_.tf_mode == TfMode::EXTERNAL_ODOM) {
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(clock_);
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_, &node_, false);
  }
  last_diag_time_ = rclcpp::Time(0, 0, clock_->get_clock_type());

  if (params_.publish_odometry_imu) {
    ImuRateOdometryParams imu;
    imu.map_frame = params_.map_frame;
    imu.odom_frame = params_.odom_frame;
    imu.base_frame = params_.base_frame;
    // The IMU-rate odom->base replaces the LiDAR-rate one, in internal_odom only
    imu.publish_odom_base = params_.tf_mode == TfMode::INTERNAL_ODOM;
    imu.T_base_imu = params_.T_base_imu;
    imu.pose_covariance_diagonal = params_.pose_covariance_diagonal;
    imu.twist_covariance_diagonal = params_.twist_covariance_diagonal;
    imu.degraded_covariance_scale = params_.degraded_covariance_scale;
    imu.max_propagation = params_.odometry_imu_max_propagation;
    imu_rate_ = std::make_shared<ImuRateOdometry>(node_, imu);
  }
}

void LocalizationPublisher::suspend_imu_rate()
{
  if (imu_rate_) {
    imu_rate_->suspend();
  }
}

LocalizationPublisher::~LocalizationPublisher() = default;

void LocalizationPublisher::note_frame_without_gyro()
{
  frames_without_gyro_.fetch_add(1, std::memory_order_relaxed);
}

size_t LocalizationPublisher::tf_lookup_failures() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return tf_lookup_failures_;
}

size_t LocalizationPublisher::unpaired_frames() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return unpaired_frames_;
}

size_t LocalizationPublisher::stale_frames() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return stale_frames_;
}

size_t LocalizationPublisher::aligned_clouds() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return aligned_clouds_;
}

bool LocalizationPublisher::on_frame(const FrameEstimate & frame)
{
  if (!std::isfinite(frame.stamp) || frame.stamp < 0.0 || !is_finite(frame.T_map_imu) ||
    !frame.v_map_imu.allFinite() || !frame.w_imu.allFinite() ||
    (imu_rate_ && !frame.imu_bias.allFinite()))
  {
    // The bias is read only by the IMU-rate output: a frame it would reject must not consume a
    // pending re-anchor
    RCLCPP_WARN_THROTTLE(node_.get_node_logging_interface()->get_logger(), *clock_, 5000,
        "dropped a frame with a non-finite stamp, pose, velocity or IMU bias");
    return false;
  }

  std::lock_guard<std::mutex> lock(mutex_);
  if (last_stamp_ && frame.stamp <= *last_stamp_ && !allow_older_stamp_) {
    ++stale_frames_;
    RCLCPP_WARN_THROTTLE(node_.get_node_logging_interface()->get_logger(), *clock_, 5000,
        "dropped a frame whose stamp is not newer than the last one");
    return false;
  }
  last_stamp_ = frame.stamp;
  allow_older_stamp_ = false;
  if (pending_) {
    ++unpaired_frames_;
  }
  pending_ = frame;
  return true;
}

void LocalizationPublisher::publish_frame(const FrameEstimate & frame, uint8_t state)
{
  const bool lost = state == LocalizationStatus::LOST;
  const Eigen::Isometry3d T_map_base = frame.T_map_imu * params_.T_base_imu.inverse();
  const auto stamp = to_time_msg(frame.stamp);

  // The anchor state of the IMU-rate output, at every paired frame in every state. In internal_odom
  // it also owns A: the first frame after an external reset re-anchors it against the newest
  // propagated sample, not against this frame
  std::optional<Eigen::Isometry3d> imu_anchor;
  if (imu_rate_) {
    const bool internal = params_.tf_mode == TfMode::INTERNAL_ODOM;
    const Eigen::Isometry3d A = imu_rate_->on_correction(frame.stamp, frame.T_map_imu,
        frame.v_map_imu, frame.imu_bias, state, internal && reanchor_);
    if (internal) {
      imu_anchor = A;
    }
  }

  // A lost frame is published nowhere but odom->base (internal_odom): a consumer must not see a
  // pose it cannot tell is lost.
  if (!lost) {
    // The configured diagonals are tuning values, not an estimate; INITIALIZING and DEGRADED are
    // widened by degraded_covariance_scale, TRACKING is not
    const double scale = state == LocalizationStatus::TRACKING ? 1.0 :
      params_.degraded_covariance_scale;
    const auto pose_covariance = make_covariance(params_.pose_covariance_diagonal, scale);
    const auto twist_covariance = make_covariance(params_.twist_covariance_diagonal, scale);
    geometry_msgs::msg::PoseWithCovarianceStamped pose;
    pose.header.stamp = stamp;
    pose.header.frame_id = params_.map_frame;
    pose.pose.pose = to_pose_msg(T_map_base);
    pose.pose.covariance = pose_covariance;
    pose_pub_->publish(pose);
    if (params_.stage_trace) {
      params_.stage_trace->mark(frame.stamp, StageMark::POSE);
    }

    // The twist is in the child frame (REP-105). The estimate is of the IMU, so the velocity of the
    // base origin is the IMU velocity plus w x p, with p the base origin in the IMU frame.
    const Eigen::Matrix3d R_base_imu = params_.T_base_imu.rotation();
    const Eigen::Vector3d p_base_in_imu = params_.T_base_imu.inverse().translation();
    const Eigen::Vector3d v_imu = frame.T_map_imu.rotation().transpose() * frame.v_map_imu;
    const Eigen::Vector3d v_base = R_base_imu * (v_imu + frame.w_imu.cross(p_base_in_imu));
    const Eigen::Vector3d w_base = R_base_imu * frame.w_imu;
    nav_msgs::msg::Odometry odometry;
    odometry.header = pose.header;
    odometry.child_frame_id = params_.base_frame;
    odometry.pose.pose = pose.pose.pose;
    odometry.pose.covariance = pose_covariance;
    odometry.twist.covariance = twist_covariance;
    odometry.twist.twist.linear.x = v_base.x();
    odometry.twist.twist.linear.y = v_base.y();
    odometry.twist.twist.linear.z = v_base.z();
    odometry.twist.twist.angular.x = w_base.x();
    odometry.twist.twist.angular.y = w_base.y();
    odometry.twist.twist.angular.z = w_base.z();
    odometry_pub_->publish(odometry);
    publish_aligned_points(frame, stamp);
  }

  if (params_.tf_mode == TfMode::NONE || (lost && params_.tf_mode == TfMode::EXTERNAL_ODOM)) {
    return;
  }
  Eigen::Isometry3d T_odom_base = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d T_map_odom = Eigen::Isometry3d::Identity();
  if (compute_odom_base(stamp, T_map_base, imu_anchor, T_odom_base, T_map_odom)) {
    publish_tf(stamp, T_map_odom, T_odom_base, !lost);
  }
}

void LocalizationPublisher::publish_aligned_points(
  const FrameEstimate & frame,
  const builtin_interfaces::msg::Time & stamp)
{
  if (!aligned_points_pub_ || !frame.points_imu) {
    return;
  }
  try {
    // Built only for a subscriber: without one the topic costs nothing per frame
    if (aligned_points_pub_->get_subscription_count() == 0) {
      return;
    }
    // In the map frame, so that a display does not depend on the TF at the frame stamp
    auto msg = make_aligned_cloud(*frame.points_imu, frame.T_map_imu,
        params_.aligned_points_voxel, params_.map_frame);
    msg.header.stamp = stamp;
    aligned_points_pub_->publish(msg);
    ++aligned_clouds_;
  } catch (const std::exception & e) {
    // Not expected for a scan (the cap is 1 GiB); never let it reach the odometry thread
    RCLCPP_WARN_THROTTLE(node_.get_node_logging_interface()->get_logger(), *clock_, 5000,
        "~/aligned_points is not published: %s", e.what());
  }
}

bool LocalizationPublisher::compute_odom_base(
  const builtin_interfaces::msg::Time & stamp, const Eigen::Isometry3d & T_map_base,
  const std::optional<Eigen::Isometry3d> & imu_anchor,
  Eigen::Isometry3d & T_odom_base, Eigen::Isometry3d & T_map_odom)
{
  if (params_.tf_mode == TfMode::EXTERNAL_ODOM) {
    try {
      // The message stamp is a double converted to ns: near 1.7e9 s a double has 238 ns resolution,
      // so the stamp can be a few ns after an odom sample at the true stamp, and a lookup there
      // would extrapolate. Look up one resolution step earlier (239 ns at 1.7e9 s): the conversion
      // error is at most half a step, so the lookup is never after the true stamp and at most about
      // 0.36 us before it. When that is before the oldest sample (the first sample is at the frame
      // stamp), look up at the stamp itself.
      const int64_t ns = key_ns(stamp);
      const double s = static_cast<double>(stamp.sec) + stamp.nanosec * 1e-9;
      const int64_t margin = static_cast<int64_t>(std::ceil(
          (std::nextafter(s, std::numeric_limits<double>::infinity()) - s) * 1e9));
      const auto lookup = [&](int64_t at_ns) {
          return tf_buffer_->lookupTransform(params_.odom_frame, params_.base_frame,
              tf2::TimePoint(std::chrono::nanoseconds(at_ns)));
        };
      geometry_msgs::msg::TransformStamped transform;
      if (ns > margin) {
        try {
          transform = lookup(ns - margin);
        } catch (const tf2::ExtrapolationException &) {
          transform = lookup(ns);
        }
      } else {
        transform = lookup(ns);
      }
      T_odom_base = from_transform_msg(transform.transform);
      T_map_odom = T_map_base * T_odom_base.inverse();
      return true;
    } catch (const tf2::TransformException & e) {
      ++tf_lookup_failures_;
      RCLCPP_WARN_THROTTLE(
        node_.get_node_logging_interface()->get_logger(), *clock_, 5000,
          "no %s->%s at the frame stamp, map->odom is not published: %s",
        params_.odom_frame.c_str(), params_.base_frame.c_str(), e.what());
      return false;
    }
  }

  // internal_odom: odom->base = anchor * pose. The anchor is identity at the first frame and
  // changes only at the first frame after an external reset, where odom->base is kept at its last
  // value.
  if (imu_anchor) {
    // ImuRateOdometry owns A (its last published odom->base is at IMU rate)
    anchor_ = *imu_anchor;
    anchor_inverse_ = anchor_.inverse();
    reanchor_ = false;
  } else if (reanchor_ || !has_odom_base_) {
    anchor_ = has_odom_base_ ? Eigen::Isometry3d(last_odom_base_ *
        T_map_base.inverse()) : Eigen::Isometry3d::Identity();
    anchor_inverse_ = anchor_.inverse();
    reanchor_ = false;
  }
  T_odom_base = anchor_ * T_map_base;
  T_map_odom = anchor_inverse_;
  last_odom_base_ = T_odom_base;
  has_odom_base_ = true;
  return true;
}

void LocalizationPublisher::publish_tf(
  const builtin_interfaces::msg::Time & stamp,
  const Eigen::Isometry3d & T_map_odom, const Eigen::Isometry3d & T_odom_base, bool with_map_odom)
{
  std::vector<geometry_msgs::msg::TransformStamped> transforms;
  if (with_map_odom) {
    // Only map->odom is post-dated; odom->base keeps the frame stamp
    transforms.push_back(to_transform_msg(add_seconds(stamp, params_.map_odom_transform_tolerance),
        params_.map_frame, params_.odom_frame, T_map_odom));
  }
  // With the IMU-rate output, it is the only writer of odom->base: a frame stamp is older than
  // samples already sent
  if (params_.tf_mode == TfMode::INTERNAL_ODOM && !imu_rate_) {
    transforms.push_back(to_transform_msg(stamp, params_.odom_frame, params_.base_frame,
        T_odom_base));
  }
  if (!transforms.empty()) {
    tf_broadcaster_->sendTransform(transforms);
  }
}

void LocalizationPublisher::on_frame_state(const glim_localization::LocalizationFrameState & state)
{
  if (state.frame_id < 0 || !std::isfinite(state.stamp)) {
    return;
  }
  // The state of the frame reaches the publisher (the estimate and the inlier ratio are done): t7
  if (params_.stage_trace) {
    params_.stage_trace->state(state.stamp, state.processing_time, state.state_time);
  }

  std::lock_guard<std::mutex> lock(mutex_);
  published_.reset();
  if (!pending_ || pending_->stamp != state.stamp) {
    return;
  }
  const FrameEstimate frame = *pending_;
  pending_.reset();
  if (frame.frame_id >= 0 && frame.frame_id != state.frame_id) {
    // The state of another frame at the same stamp: it is not this frame's
    ++unpaired_frames_;
    return;
  }
  publish_frame(frame, to_message_state(state.state));
  Published published;
  published.stamp = frame.stamp;
  published.frame_id = state.frame_id;
  // The node clock now minus the node clock at the receipt of the frame's cloud: one clock, so the
  // age does not depend on the header stamps. A sim clock that reads 0 has no time yet, and a
  // negative age is a clock that stepped back: no age in either case. The receipt is taken for
  // every paired frame, so that its entry (and the older ones) are erased
  const std::optional<int64_t> received =
    params_.receive_time_ns ? params_.receive_time_ns(state.stamp) : std::nullopt;
  const int64_t now_ns = clock_->now().nanoseconds();
  // A reading of 0 is a sim clock before the first /clock, at receipt or now: no age
  if (received && *received != 0 && now_ns != 0 && now_ns >= *received) {
    published.pose_age = static_cast<double>(now_ns - *received) * 1e-9;
  }
  published_ = published;
}

void LocalizationPublisher::on_status(const glim_localization::LocalizationStatus & status)
{
  const bool for_frame = status.frame_id >= 0 && std::isfinite(status.stamp);
  // A frame dropped while waiting for the first pose: its stamp is a frame time, but there is no
  // estimate
  const bool waiting = status.first_pose_wait_drops > 0 && status.stamp >= 0.0;

  LocalizationStatus msg;
  msg.state = to_message_state(status.state);
  msg.reset_count = status.reset_count;
  msg.num_tiles = status.num_tiles;
  msg.num_map_factors = status.num_map_factors;
  msg.inlier_ratio = status.inlier_ratio;
  msg.residual = status.residual;
  msg.processing_time = status.processing_time;
  msg.last_reset_reason = to_message_reason(status.last_reset_reason);
  // Same values, pinned by test_message_constants
  msg.init_search = static_cast<uint8_t>(status.init_search);
  msg.init_search_reason = static_cast<uint8_t>(status.init_search_reason);
  msg.init_search_candidates = status.init_search_candidates;
  msg.init_search_candidates_total = status.init_search_candidates_total;
  msg.init_search_score = status.init_search_score;
  msg.init_search_yaw_offset = status.init_search_yaw_offset;
  msg.init_search_runner_up_score = status.init_search_runner_up_score;
  msg.init_search_runner_up_yaw_offset = status.init_search_runner_up_yaw_offset;
  msg.init_search_time = status.init_search_time;
  msg.wheel_factors = status.wheel_factors;
  msg.wheel_gated = status.wheel_gated;
  msg.wheel_readmitted = status.wheel_readmitted;
  msg.wheel_missing = status.wheel_missing;
  msg.first_pose_wait_drops = status.first_pose_wait_drops;
  msg.header.frame_id = params_.map_frame;
  msg.pose_age = std::numeric_limits<double>::quiet_NaN();
  msg.input_backlog_drops = params_.input_backlog_drops ?
    static_cast<int32_t>(std::min<size_t>(
      params_.input_backlog_drops(), std::numeric_limits<int32_t>::max())) :
    0;
  msg.frames_without_gyro = static_cast<int32_t>(std::min<size_t>(
      frames_without_gyro_.load(), std::numeric_limits<int32_t>::max()));

  // The odometry has finished the status of this frame (its finish_time ends here): t8
  if (params_.stage_trace && for_frame) {
    params_.stage_trace->status(status.stamp, status.processing_time, status.finish_time);
  }

  std::lock_guard<std::mutex> lock(mutex_);
  // A reset status is stamped with min_stamp, which may be 0 and is not a frame time: use the last
  // frame stamp, or the current time before the first frame
  msg.header.stamp =
    for_frame || waiting ? to_time_msg(status.stamp) :
    (last_stamp_ ? to_time_msg(*last_stamp_) : builtin_interfaces::msg::Time(clock_->now()));
  // A status that is not for a frame comes from a reset (a reset, or LOST when the initial pose
  // search rejects the pose) or from a frame dropped while waiting for the first pose after it. A
  // frame stored before it is from before the reset and is dropped: after an external reset,
  // odom->base must be re-anchored at a frame after it
  if (!for_frame && pending_) {
    pending_.reset();
    ++unpaired_frames_;
  }
  if (status.reset_count != last_reset_count_) {
    last_reset_count_ = status.reset_count;
    // The output of every reset stays off until the next paired frame
    if (imu_rate_) {
      imu_rate_->suspend();
    }
    if (status.last_reset_reason == glim_localization::ResetReason::EXTERNAL) {
      reanchor_ = true;
      allow_older_stamp_ = true;
    }
  }

  // The status of the frame that on_frame_state published: its pose age (taken there), and t11.
  // Taken once: a later LOST status that repeats the stamp and id of the frame has no age
  std::optional<double> paired_stamp;
  if (published_ && for_frame && published_->stamp == status.stamp &&
    published_->frame_id == status.frame_id)
  {
    msg.pose_age = published_->pose_age;
    paired_stamp = published_->stamp;
  }
  published_.reset();
  status_pub_->publish(msg);
  publish_diagnostics(msg);
  // t11: the last publish of the frame (pose, odometry, aligned points, TF, status, diagnostics)
  if (params_.stage_trace && paired_stamp) {
    params_.stage_trace->mark(*paired_stamp, StageMark::LAST);
  }
}

void LocalizationPublisher::publish_diagnostics(const LocalizationStatus & msg)
{
  // The largest pose age since the previous message, this frame included: /diagnostics is
  // throttled, so only the maximum keeps a spike visible there. fmax ignores NaN
  pose_age_max_ = std::fmax(pose_age_max_, msg.pose_age);
  // Only a WARN from the age: it never lowers the level of the state. NaN compares false
  const bool age_warn = params_.pose_age_warn > 0.0 && pose_age_max_ > params_.pose_age_warn;
  uint8_t level = diagnostic_level(msg.state);
  if (age_warn && level < DiagnosticStatus::WARN) {
    level = DiagnosticStatus::WARN;
  }
  const auto now = clock_->now();
  const bool changed = !last_diag_level_ || *last_diag_level_ != level;
  // A clock that stepped back (a sim clock restarted) restarts the period
  if (!changed && last_diag_time_.nanoseconds() != 0 && now >= last_diag_time_ &&
    (now - last_diag_time_).seconds() < params_.diagnostics_period)
  {
    return;
  }
  last_diag_level_ = level;
  last_diag_time_ = now;

  const auto state_name = glim_localization::to_string(static_cast<LocalizationState>(msg.state));
  DiagnosticStatus status;
  status.level = level;
  status.name = params_.diagnostics_name;
  status.hardware_id = params_.diagnostics_hardware_id;
  status.message = state_name;
  if (msg.init_search == LocalizationStatus::INIT_SEARCH_REJECTED) {
    status.message += ": the initial pose search rejected the given pose (" +
      init_search_rejection_reason(msg) + ")";
  }
  if (age_warn) {
    status.message += ": pose age " + std::to_string(pose_age_max_) + " s is above pose_age_warn " +
      std::to_string(params_.pose_age_warn) + " s";
  }
  status.values.push_back(key_value("state", state_name));
  status.values.push_back(key_value("reset_count", std::to_string(msg.reset_count)));
  status.values.push_back(key_value("last_reset_reason", std::to_string(msg.last_reset_reason)));
  status.values.push_back(key_value("num_tiles", std::to_string(msg.num_tiles)));
  status.values.push_back(key_value("num_map_factors", std::to_string(msg.num_map_factors)));
  status.values.push_back(key_value("inlier_ratio", std::to_string(msg.inlier_ratio)));
  status.values.push_back(key_value("residual", std::to_string(msg.residual)));
  status.values.push_back(key_value("processing_time", std::to_string(msg.processing_time)));
  status.values.push_back(key_value("init_search",
      glim_localization::to_string(
      static_cast<glim_localization::InitSearchResult>(msg.init_search))));
  status.values.push_back(
    key_value("init_search_reason",
      glim_localization::to_string(
      static_cast<glim_localization::InitSearchReason>(msg.init_search_reason))));
  status.values.push_back(key_value("init_search_candidates",
      std::to_string(msg.init_search_candidates)));
  status.values.push_back(key_value("init_search_candidates_total",
      std::to_string(msg.init_search_candidates_total)));
  status.values.push_back(key_value("init_search_score", std::to_string(msg.init_search_score)));
  status.values.push_back(key_value("init_search_yaw_offset_deg",
      std::to_string(msg.init_search_yaw_offset * 180.0 / M_PI)));
  status.values.push_back(key_value("init_search_runner_up_score",
      std::to_string(msg.init_search_runner_up_score)));
  status.values.push_back(key_value("init_search_runner_up_yaw_offset_deg",
      std::to_string(msg.init_search_runner_up_yaw_offset * 180.0 / M_PI)));
  status.values.push_back(key_value("init_search_time", std::to_string(msg.init_search_time)));
  status.values.push_back(key_value("wheel_factors", std::to_string(msg.wheel_factors)));
  status.values.push_back(key_value("wheel_gated", std::to_string(msg.wheel_gated)));
  status.values.push_back(key_value("wheel_readmitted", std::to_string(msg.wheel_readmitted)));
  status.values.push_back(key_value("wheel_missing", std::to_string(msg.wheel_missing)));
  status.values.push_back(key_value("pose_age", std::to_string(msg.pose_age)));
  status.values.push_back(key_value("pose_age_max", std::to_string(pose_age_max_)));
  status.values.push_back(key_value("input_backlog_drops",
      std::to_string(msg.input_backlog_drops)));
  status.values.push_back(key_value("frames_without_gyro",
      std::to_string(msg.frames_without_gyro)));
  pose_age_max_ = std::numeric_limits<double>::quiet_NaN();

  diagnostic_msgs::msg::DiagnosticArray array;
  array.header.stamp = now;
  array.status.push_back(status);
  diagnostics_pub_->publish(array);
}

}  // namespace glim_localization_ros2
