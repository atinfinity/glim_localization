// Copyright (c) 2026 atinfinity
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

#include "Eigen/Geometry"

#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/node_interfaces/node_base_interface.hpp"
#include "rclcpp/node_interfaces/node_clock_interface.hpp"
#include "rclcpp/node_interfaces/node_logging_interface.hpp"
#include "rclcpp/node_interfaces/node_parameters_interface.hpp"
#include "rclcpp/node_interfaces/node_topics_interface.hpp"
#include "rclcpp/node_interfaces/node_interfaces.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/transform_broadcaster.h"

#include "glim_localization/odometry/imu_propagator.hpp"

namespace glim_localization_ros2
{

struct ImuRateOdometryParams
{
  std::string map_frame = "map";
  std::string odom_frame = "odom";
  std::string base_frame = "base_link";
  /// Send odom->base at each sample (internal_odom). false: ~/odometry_imu only
  bool publish_odom_base = true;
  /// Pose of the IMU in the base frame (as LocalizationPublisherParams::T_base_imu)
  Eigen::Isometry3d T_base_imu = Eigen::Isometry3d::Identity();
  /// Diagonals of the covariances, as in LocalizationPublisherParams. A tuning value; not grown
  /// with the propagation time
  std::array<double, 6> pose_covariance_diagonal{};
  std::array<double, 6> twist_covariance_diagonal{};
  /// Factor (>= 1) on both diagonals while the state is INITIALIZING or DEGRADED
  double degraded_covariance_scale = 1.0;
  /// The output stops when the newest sample is more than this after the state [s]; in (0, 2]
  double max_propagation = 0.5;
};

/// An IMU-rate prediction from the newest estimate: ~/odometry_imu (nav_msgs/Odometry, map frame)
/// and odom->base at the stamp of each accepted IMU sample. ROS only. The propagation is in the
/// map frame, odom->base = A * T_map_base with A the anchor this class owns (identity at the first
/// correction; changed only by a re-anchor, so that an external reset does not step odom->base).
/// map->odom is never sent (it is inverse(A), published by the caller).
///
/// Thread-safe: one mutex of its own, held while publishing, so the stamps of the messages
/// increase strictly, except after the clock steps back by more than 2 s (a bag played again):
/// then output stops until a correction in the new time base and restarts from the new stamps.
/// The IMU path (on_imu) takes only this mutex. A caller that holds other locks in the frame path
/// takes them before this one.
class ImuRateOdometry {
public:
  using NodeInterfaces = rclcpp::node_interfaces::NodeInterfaces<
    rclcpp::node_interfaces::NodeBaseInterface,
    rclcpp::node_interfaces::NodeClockInterface,
    rclcpp::node_interfaces::NodeLoggingInterface,
    rclcpp::node_interfaces::NodeParametersInterface,
    rclcpp::node_interfaces::NodeTopicsInterface>;

  /// @param state_* values are those of glim_localization_msgs::msg::LocalizationStatus
  /// @throw std::invalid_argument for an empty frame name, a T_base_imu, covariance diagonal or
  /// degraded_covariance_scale that LocalizationPublisher would reject, or a max_propagation
  /// that is not in (0, 2]
  ImuRateOdometry(NodeInterfaces node, const ImuRateOdometryParams & params);
  ~ImuRateOdometry();

  /// A raw IMU sample (acc: specific force in m/s^2 with the scale applied, gyro in rad/s, IMU
  /// frame, stamp in the time base of the frames). Publishes when it moves the output: the
  /// output is active, and the sample is newer than the previous one and after the state.
  /// Returns whether it published. A sample more than 2 s older than the newest one (a clock that
  /// stepped back) clears the propagation first and is accepted; output resumes at the next
  /// correction
  bool on_imu(double stamp, const Eigen::Vector3d & acc, const Eigen::Vector3d & gyro);

  /// The estimate of a paired frame (state: a LocalizationStatus state constant; bias: acc then
  /// gyro, as in the estimator). Sets the anchor state and ends a suspension; publishes nothing.
  /// reanchor (the first frame after an external reset): A is recomputed so that odom->base stays
  /// at its last published value against the new state propagated to the newest sample.
  /// Returns A (odom->base = A * T_map_base). A non-finite input changes nothing
  Eigen::Isometry3d on_correction(
    double stamp, const Eigen::Isometry3d & T_map_imu, const Eigen::Vector3d & v_map_imu,
    const Eigen::Matrix<double, 6, 1> & bias, uint8_t state, bool reanchor);

  /// Stop the output until the next on_correction (a status whose reset count changed). The
  /// buffered samples are kept; odom->base holds its last value
  void suspend();

  /// The current anchor A
  Eigen::Isometry3d anchor() const;

private:
  void publish_sample(double stamp, const glim_localization::ImuPropagatorState & s);

  const ImuRateOdometryParams params_;
  NodeInterfaces node_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odometry_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  mutable std::mutex mutex_;
  glim_localization::ImuPropagator propagator_;
  bool has_state_ = false;   ///< A correction since construction or the clock step back
  bool suspended_ = false;
  bool has_anchor_ = false;  ///< A was set (the first correction)
  uint8_t state_ = 0;
  double anchor_stamp_ = 0.0;
  Eigen::Matrix<double, 6, 1> bias_ = Eigen::Matrix<double, 6, 1>::Zero();
  std::optional<double> newest_stamp_;
  Eigen::Vector3d newest_gyro_ = Eigen::Vector3d::Zero();
  Eigen::Isometry3d anchor_ = Eigen::Isometry3d::Identity();
  std::optional<Eigen::Isometry3d> last_odom_base_;
};

}  // namespace glim_localization_ros2
