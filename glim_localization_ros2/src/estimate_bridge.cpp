// Copyright (c) 2026 atinfinity
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include "glim_localization_ros2/estimate_bridge.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

#include "spdlog/spdlog.h"

#include "glim/odometry/callbacks.hpp"

namespace glim_localization_ros2
{

Eigen::Isometry3d parse_pose7(const std::vector<double> & v, const std::string & name)
{
  if (v.size() != 7) {
    throw std::invalid_argument(name + " must have 7 values [x, y, z, qx, qy, qz, qw]");
  }
  const Eigen::Quaterniond q(v[6], v[3], v[4], v[5]);
  if (!std::isfinite(q.norm()) || q.norm() < 1e-6 || !std::all_of(v.begin(), v.begin() + 3,
    [](double x) {return std::isfinite(x);}))
  {
    throw std::invalid_argument(name + " is not a valid pose");
  }
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.linear() = q.normalized().toRotationMatrix();
  T.translation() = Eigen::Vector3d(v[0], v[1], v[2]);
  return T;
}

std::array<double, 6> parse_diagonal(const std::vector<double> & v, const std::string & name)
{
  if (v.size() != 6) {
    throw std::invalid_argument(name + " must have 6 values");
  }
  for (const double x : v) {
    if (!std::isfinite(x) || x < 0.0) {
      throw std::invalid_argument(name + " must be finite and not negative");
    }
  }
  std::array<double, 6> diagonal{};
  std::copy(v.begin(), v.end(), diagonal.begin());
  return diagonal;
}

LocalizationPublisherParams read_publisher_params(const glim::Config & config)
{
  LocalizationPublisherParams params;
  params.map_frame = config.param<std::string>("glim_ros", "map_frame_id", params.map_frame);
  params.odom_frame = config.param<std::string>("glim_ros", "odom_frame_id", params.odom_frame);
  const std::string section = "localization_ros";
  params.base_frame = config.param<std::string>(section, "base_frame_id", params.base_frame);
  params.tf_mode = parse_tf_mode(config.param<std::string>(section, "tf_mode",
      to_string(params.tf_mode)));
  params.diagnostics_period = config.param<double>(section, "diagnostics_period",
      params.diagnostics_period);
  params.pose_age_warn = config.param<double>(section, "pose_age_warn", params.pose_age_warn);
  if (!std::isfinite(params.pose_age_warn) || params.pose_age_warn < 0.0) {
    throw std::invalid_argument("pose_age_warn must be finite and not negative");
  }
  params.publish_aligned_points = config.param<bool>(section, "publish_aligned_points",
      params.publish_aligned_points);
  params.aligned_points_voxel = config.param<double>(section, "aligned_points_voxel",
      params.aligned_points_voxel);
  if (!std::isfinite(params.aligned_points_voxel) || params.aligned_points_voxel < 0.0) {
    throw std::invalid_argument("aligned_points_voxel must be finite and not negative");
  }
  // Also checked in the LocalizationPublisher constructor; here so that R2 fails at configure
  params.pose_covariance_diagonal = parse_diagonal(config.param<std::vector<double>>(section,
      "pose_covariance_diagonal", std::vector<double>(6, 0.0)), "pose_covariance_diagonal");
  params.twist_covariance_diagonal = parse_diagonal(config.param<std::vector<double>>(section,
      "twist_covariance_diagonal", std::vector<double>(6, 0.0)), "twist_covariance_diagonal");
  params.degraded_covariance_scale = config.param<double>(section, "degraded_covariance_scale",
      params.degraded_covariance_scale);
  if (!std::isfinite(params.degraded_covariance_scale) || params.degraded_covariance_scale < 1.0) {
    throw std::invalid_argument("degraded_covariance_scale must be finite and at least 1");
  }
  params.map_odom_transform_tolerance = config.param<double>(section,
      "map_odom_transform_tolerance", params.map_odom_transform_tolerance);
  if (!std::isfinite(params.map_odom_transform_tolerance) ||
    params.map_odom_transform_tolerance < 0.0)
  {
    throw std::invalid_argument("map_odom_transform_tolerance must be finite and not negative");
  }
  params.publish_odometry_imu = config.param<bool>(section, "publish_odometry_imu",
      params.publish_odometry_imu);
  params.odometry_imu_max_propagation = config.param<double>(section,
      "odometry_imu_max_propagation", params.odometry_imu_max_propagation);
  // Also checked in the ImuRateOdometry constructor; here so that R2 fails at configure. Only
  // while the output is on: a bad value of a key that is off is not read
  if (params.publish_odometry_imu &&
    !(std::isfinite(params.odometry_imu_max_propagation) &&
    params.odometry_imu_max_propagation > 0.0 && params.odometry_imu_max_propagation <= 2.0))
  {
    throw std::invalid_argument("odometry_imu_max_propagation must be in (0, 2] seconds");
  }
  params.T_base_imu = parse_pose7(config.param<std::vector<double>>(section, "T_base_imu",
      {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0}), "T_base_imu");
  return params;
}

void EstimateBridge::connect(
  const std::shared_ptr<EstimateBridge> & bridge,
  const std::string & owner)
{
  std::lock_guard<std::mutex> lock(bridge->connection_mutex_);
  if (bridge->claim_) {
    throw std::logic_error("the estimate bridge of " + owner + " is already connected");
  }
  // First: a second localization is refused before it touches the slots, which the odometry thread
  // of the first one may be dispatching
  auto claim = glim_localization::ProcessClaim::acquire(owner);

  // The IMU, frame, frame state and status callbacks all run on the thread of
  // AsyncOdometryEstimation (insert_imu, insert_frame and the reset applied there); the mutex also
  // covers attach, detach and the pose conversion, which run on other threads.
  bridge->imu_callback_id_ = glim::OdometryEstimationCallbacks::on_insert_imu.add(
    [bridge](const double stamp, const Eigen::Vector3d &, const Eigen::Vector3d & angular_vel) {
      bridge->add_imu(stamp, angular_vel);
    });
  bridge->frame_callback_id_ = glim::OdometryEstimationCallbacks::on_update_new_frame.add(
    [bridge](const glim::EstimationFrame::ConstPtr & frame) {
      if (frame) {
        bridge->add_frame(*frame);
      }
  });
  bridge->frame_state_callback_id_ = glim_localization::LocalizationCallbacks::on_frame_state.add(
    [bridge](const glim_localization::LocalizationFrameState & state) {
      bridge->add_frame_state(state);
    });
  bridge->status_callback_id_ = glim_localization::LocalizationCallbacks::on_status.add(
    [bridge](const glim_localization::LocalizationStatus & status) {bridge->add_status(status);});
  bridge->claim_.emplace(std::move(claim));
}

void EstimateBridge::disconnect()
{
  std::lock_guard<std::mutex> lock(connection_mutex_);
  if (!claim_) {
    return;
  }
  // CallbackSlot::remove (GLIM 1a197c9) is `callbacks[id] = nullptr`, with no lock against call():
  // it is safe only because no odometry thread runs any more (R2 calls this after stop() has joined
  // it, and the claim keeps any other localization out of the process). The ids stay valid
  // because the vector never shrinks. Emptying the entries destroys the lambdas and their
  // references to this bridge; the caller is still holding one.
  glim::OdometryEstimationCallbacks::on_insert_imu.remove(imu_callback_id_);
  glim::OdometryEstimationCallbacks::on_update_new_frame.remove(frame_callback_id_);
  glim_localization::LocalizationCallbacks::on_frame_state.remove(frame_state_callback_id_);
  glim_localization::LocalizationCallbacks::on_status.remove(status_callback_id_);
  imu_callback_id_ = frame_callback_id_ = frame_state_callback_id_ = status_callback_id_ = -1;
  claim_.reset();
}

bool EstimateBridge::connected() const
{
  std::lock_guard<std::mutex> lock(connection_mutex_);
  return claim_.has_value();
}

void EstimateBridge::attach(
  std::unique_ptr<LocalizationPublisher> publisher,
  const LocalizationPublisherParams & params)
{
  std::lock_guard<std::mutex> lock(mutex_);
  publisher_ = std::move(publisher);
  map_frame_ = params.map_frame;
  T_base_imu_ = params.T_base_imu;
  gyro_ = GyroBuffer();
  frames_without_gyro_ = 0;
  last_reset_count_.reset();
  force_local_map_ = false;
}

void EstimateBridge::set_local_map(std::shared_ptr<LocalMapPublisher> local_map)
{
  std::lock_guard<std::mutex> lock(mutex_);
  local_map_ = std::move(local_map);
}

void EstimateBridge::detach()
{
  std::unique_ptr<LocalizationPublisher> publisher;
  std::shared_ptr<LocalMapPublisher> local_map;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    publisher = std::move(publisher_);
    local_map = std::move(local_map_);
  }
  // Destroyed outside the lock: no callback can reach it any more
}

bool EstimateBridge::attached() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return publisher_ != nullptr;
}

void EstimateBridge::add_imu(double stamp, const Eigen::Vector3d & angular_vel)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (publisher_ && std::isfinite(stamp)) {
    gyro_.add(stamp, angular_vel);
  }
}

void EstimateBridge::add_frame(const glim::EstimationFrame & frame)
{
  FrameEstimate estimate;
  estimate.stamp = frame.stamp;
  estimate.frame_id = static_cast<int>(frame.id);
  estimate.T_map_imu = frame.T_world_imu;
  estimate.v_map_imu = frame.v_world_imu;
  estimate.imu_bias = frame.imu_bias;  // acc, gyro
  // A shared pointer copy, no point copy on the odometry thread. The points are deskewed in the IMU
  // frame when frame_id is IMU, as in GLIM's IMU odometry and in this core
  if (frame.frame_id == glim::FrameID::IMU) {
    estimate.points_imu = frame.frame;
  } else if (frame.frame && !warned_non_imu_frame_.exchange(true)) {
    spdlog::warn(
      "[glim_localization] a frame has its points in frame_id {}, not IMU: "
      "~/aligned_points is not published for such frames",
      static_cast<int>(frame.frame_id));
  }

  std::lock_guard<std::mutex> lock(mutex_);
  if (!publisher_) {
    return;
  }
  Eigen::Vector3d gyro;
  if (!gyro_.nearest(frame.stamp, gyro)) {
    // No sample near the stamp: the frame is older than the gyro buffer (30 s behind the newest IMU
    // sample) or the IMU has a gap there. Throttled: the first rejected frame, then every 100th
    publisher_->note_frame_without_gyro();
    if (frames_without_gyro_++ % 100 == 0) {
      spdlog::warn(
        "[glim_localization] a frame has no IMU sample within {} s of its stamp (more than {} s "
        "behind the newest IMU sample, or an IMU gap): it is not published ({} so far)",
        GyroBuffer::MAX_GAP,
        GyroBuffer::WINDOW,
        frames_without_gyro_);
    }
    return;
  }
  estimate.w_imu = gyro - frame.imu_bias.tail<3>();  // bias-corrected, in the IMU frame
  const bool accepted = publisher_->on_frame(estimate);
  // Only a frame the publisher kept (a dropped one has a stale stamp or a non-finite pose, which
  // would freeze the trigger at a NaN position); a pending force waits for the next one
  if (accepted && local_map_) {
    // Lock, copy, notify: the query and the build run on the worker. force: the first pose after a
    // reset (see add_status)
    local_map_->set_pose(frame.T_world_imu, force_local_map_);
    force_local_map_ = false;
  }
}

void EstimateBridge::add_frame_state(const glim_localization::LocalizationFrameState & state)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (publisher_) {
    publisher_->on_frame_state(state);
  }
}

void EstimateBridge::add_status(const glim_localization::LocalizationStatus & status)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!publisher_) {
    return;
  }
  // A reset or a relocalization changes reset_count; the status of it comes before the next frame
  if (last_reset_count_ && *last_reset_count_ != status.reset_count) {
    force_local_map_ = true;
  }
  last_reset_count_ = status.reset_count;
  publisher_->on_status(status);
}

size_t EstimateBridge::frames_without_gyro() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return frames_without_gyro_;
}

EstimateBridge::DropCounts EstimateBridge::drop_counts() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  DropCounts counts;
  if (publisher_) {
    counts.frames_without_gyro = frames_without_gyro_;
    counts.unpaired_frames = publisher_->unpaired_frames();
    counts.stale_frames = publisher_->stale_frames();
    counts.tf_lookup_failures = publisher_->tf_lookup_failures();
  }
  return counts;
}

std::string EstimateBridge::to_T_map_imu(
  const PoseMsg & msg, Eigen::Isometry3d & T_map_imu,
  double & min_stamp) const
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!publisher_) {
    return "the localization is not active";
  }
  if (!msg.header.frame_id.empty() && msg.header.frame_id != map_frame_) {
    return "the pose is in frame '" + msg.header.frame_id + "': expected '" + map_frame_ + "'";
  }
  const auto & p = msg.pose.pose;
  const Eigen::Quaterniond q(p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z);
  const Eigen::Vector3d t(p.position.x, p.position.y, p.position.z);
  if (!t.allFinite() || !q.coeffs().allFinite() || q.norm() < 1e-6) {
    return "the pose has a non-finite position or a zero quaternion";
  }
  Eigen::Isometry3d T_map_base = Eigen::Isometry3d::Identity();
  T_map_base.linear() = q.normalized().toRotationMatrix();
  T_map_base.translation() = t;
  T_map_imu = T_map_base * T_base_imu_;
  // 0 for an unstamped pose: applies at the next frame
  min_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9;
  return "";
}

}  // namespace glim_localization_ros2
