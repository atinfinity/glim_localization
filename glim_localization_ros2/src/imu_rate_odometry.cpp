// Copyright (c) 2026 atinfinity
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include "glim_localization_ros2/imu_rate_odometry.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "glim_localization_msgs/msg/localization_status.hpp"

namespace glim_localization_ros2
{

namespace
{

using glim_localization_msgs::msg::LocalizationStatus;

// The buffer of the propagator; a sample this much older than the newest one is a clock that
// stepped back
constexpr double kBufferDuration = 2.0;

builtin_interfaces::msg::Time to_time_msg(double stamp)
{
  builtin_interfaces::msg::Time msg;
  const double sec = std::floor(stamp);
  msg.sec = static_cast<int32_t>(sec);
  msg.nanosec = static_cast<uint32_t>(std::min(std::round((stamp - sec) * 1e9), 999999999.0));
  return msg;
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

bool valid_diagonal(const std::array<double, 6> & diagonal)
{
  return std::all_of(diagonal.begin(), diagonal.end(),
           [](double v) {return std::isfinite(v) && v >= 0.0;});
}

std::array<double, 36> make_covariance(const std::array<double, 6> & diagonal, double scale)
{
  std::array<double, 36> covariance{};
  for (size_t i = 0; i < 6; ++i) {
    covariance[i * 7] = diagonal[i] * scale;
  }
  return covariance;
}

glim_localization::ImuPropagatorParams make_propagator_params(const ImuRateOdometryParams & params)
{
  glim_localization::ImuPropagatorParams p;
  p.max_propagation_duration = params.max_propagation;
  p.max_buffer_duration = kBufferDuration;
  return p;
}

}  // namespace

ImuRateOdometry::ImuRateOdometry(NodeInterfaces node, const ImuRateOdometryParams & params)
: params_(params),
  node_(node),
  propagator_(make_propagator_params(params))
{
  if (params_.map_frame.empty() || params_.base_frame.empty() ||
    (params_.publish_odom_base && params_.odom_frame.empty()))
  {
    throw std::invalid_argument("frame names must not be empty");
  }
  if (!params_.T_base_imu.matrix().allFinite() ||
    !valid_diagonal(params_.pose_covariance_diagonal) ||
    !valid_diagonal(params_.twist_covariance_diagonal))
  {
    throw std::invalid_argument(
        "T_base_imu must be finite, the covariance diagonals finite and not negative");
  }
  if (!std::isfinite(params_.degraded_covariance_scale) ||
    params_.degraded_covariance_scale < 1.0)
  {
    throw std::invalid_argument("degraded_covariance_scale must be finite and at least 1");
  }
  if (!std::isfinite(params_.max_propagation) || params_.max_propagation <= 0.0 ||
    params_.max_propagation > kBufferDuration)
  {
    throw std::invalid_argument("max_propagation must be in (0, 2] s");
  }
  // IMU rate: a deeper queue than ~/odometry, so that a burst is not dropped on the way
  odometry_pub_ = rclcpp::create_publisher<nav_msgs::msg::Odometry>(
    node_.get_node_topics_interface(), "~/odometry_imu", rclcpp::QoS(100));
  if (params_.publish_odom_base) {
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(&node_);
  }
}

ImuRateOdometry::~ImuRateOdometry() = default;

Eigen::Isometry3d ImuRateOdometry::anchor() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return anchor_;
}

void ImuRateOdometry::suspend()
{
  std::lock_guard<std::mutex> lock(mutex_);
  suspended_ = true;
}

Eigen::Isometry3d ImuRateOdometry::on_correction(
  double stamp, const Eigen::Isometry3d & T_map_imu, const Eigen::Vector3d & v_map_imu,
  const Eigen::Matrix<double, 6, 1> & bias, uint8_t state, bool reanchor)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!propagator_.set_state(stamp, T_map_imu, v_map_imu,
    gtsam::imuBias::ConstantBias(bias)))
  {
    return anchor_;
  }
  const Eigen::Isometry3d T_base_imu_inverse = params_.T_base_imu.inverse();
  const Eigen::Isometry3d T_map_base_frame = T_map_imu * T_base_imu_inverse;
  if (!has_anchor_) {
    anchor_ = Eigen::Isometry3d::Identity();
    has_anchor_ = true;
  } else if (reanchor && last_odom_base_) {
    // The new state propagated to the newest sample, or at the frame itself without one: the
    // next sample then moves odom->base by one interval of motion, not by the latency
    const auto latest = propagator_.latest();
    const Eigen::Isometry3d T_map_base_ref = latest ?
      Eigen::Isometry3d(latest->T_world_imu * T_base_imu_inverse) : T_map_base_frame;
    anchor_ = *last_odom_base_ * T_map_base_ref.inverse();
  }
  if (!last_odom_base_) {
    last_odom_base_ = anchor_ * T_map_base_frame;
  }
  has_state_ = true;
  suspended_ = false;
  state_ = state;
  anchor_stamp_ = stamp;
  bias_ = bias;
  return anchor_;
}

bool ImuRateOdometry::on_imu(
  double stamp, const Eigen::Vector3d & acc, const Eigen::Vector3d & gyro)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!std::isfinite(stamp) || !acc.allFinite() || !gyro.allFinite()) {
    return false;
  }
  // The clock stepped back. A late correction still stamped in the old time base then lies ahead
  // of every new sample, so output stays off until a correction in the new time base.
  if (newest_stamp_ && stamp < *newest_stamp_ - kBufferDuration) {
    propagator_.clear();
    has_state_ = false;
    newest_stamp_.reset();
  }
  if (!propagator_.add_imu(stamp, acc, gyro)) {
    return false;
  }
  newest_stamp_ = stamp;
  newest_gyro_ = gyro;
  if (!has_state_ || suspended_ || stamp <= anchor_stamp_) {
    return false;
  }
  const auto latest = propagator_.latest();
  if (!latest || latest->stamp != stamp) {
    return false;
  }
  publish_sample(stamp, *latest);
  return true;
}

void ImuRateOdometry::publish_sample(double stamp, const glim_localization::ImuPropagatorState & s)
{
  const Eigen::Isometry3d T_map_base = s.T_world_imu * params_.T_base_imu.inverse();
  const Eigen::Isometry3d T_odom_base = anchor_ * T_map_base;
  last_odom_base_ = T_odom_base;
  const auto time = to_time_msg(stamp);

  if (state_ != LocalizationStatus::LOST) {
    const double scale = state_ == LocalizationStatus::TRACKING ?
      1.0 : params_.degraded_covariance_scale;
    const auto pose_covariance = make_covariance(params_.pose_covariance_diagonal, scale);
    const auto twist_covariance = make_covariance(params_.twist_covariance_diagonal, scale);
    // As ~/odometry: the twist is in the base frame, the velocity of the base origin is the IMU
    // velocity plus w x p, with p the base origin in the IMU frame. w is the newest raw rate
    // without the bias of the anchor
    const Eigen::Vector3d w_imu = newest_gyro_ - bias_.tail<3>();
    const Eigen::Matrix3d R_base_imu = params_.T_base_imu.rotation();
    const Eigen::Vector3d p_base_in_imu = params_.T_base_imu.inverse().translation();
    const Eigen::Vector3d v_imu = s.T_world_imu.rotation().transpose() * s.v_world_imu;
    const Eigen::Vector3d v_base = R_base_imu * (v_imu + w_imu.cross(p_base_in_imu));
    const Eigen::Vector3d w_base = R_base_imu * w_imu;
    nav_msgs::msg::Odometry odometry;
    odometry.header.stamp = time;
    odometry.header.frame_id = params_.map_frame;
    odometry.child_frame_id = params_.base_frame;
    odometry.pose.pose = to_pose_msg(T_map_base);
    odometry.pose.covariance = pose_covariance;
    odometry.twist.covariance = twist_covariance;
    odometry.twist.twist.linear.x = v_base.x();
    odometry.twist.twist.linear.y = v_base.y();
    odometry.twist.twist.linear.z = v_base.z();
    odometry.twist.twist.angular.x = w_base.x();
    odometry.twist.twist.angular.y = w_base.y();
    odometry.twist.twist.angular.z = w_base.z();
    odometry_pub_->publish(odometry);
  }

  if (tf_broadcaster_) {
    const auto pose = to_pose_msg(T_odom_base);
    geometry_msgs::msg::TransformStamped transform;
    transform.header.stamp = time;
    transform.header.frame_id = params_.odom_frame;
    transform.child_frame_id = params_.base_frame;
    transform.transform.translation.x = pose.position.x;
    transform.transform.translation.y = pose.position.y;
    transform.transform.translation.z = pose.position.z;
    transform.transform.rotation = pose.orientation;
    tf_broadcaster_->sendTransform(transform);
  }
}

}  // namespace glim_localization_ros2
