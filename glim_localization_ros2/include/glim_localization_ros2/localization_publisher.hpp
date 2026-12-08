// Copyright (c) 2026 atinfinity
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#pragma once

#include <cstddef>
#include <cstdint>
#include <array>
#include <atomic>
#include <limits>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>

#include "Eigen/Geometry"

#include "gtsam_points/types/point_cloud.hpp"

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "glim_localization_msgs/msg/localization_status.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/node_interfaces/node_interfaces.hpp"
#include "rclcpp/node_interfaces/node_base_interface.hpp"
#include "rclcpp/node_interfaces/node_clock_interface.hpp"
#include "rclcpp/node_interfaces/node_logging_interface.hpp"
#include "rclcpp/node_interfaces/node_parameters_interface.hpp"
#include "rclcpp/node_interfaces/node_topics_interface.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2_ros/transform_listener.h"

#include "glim_localization/odometry/odometry_estimation_localization.hpp"
#include "glim_localization_ros2/imu_rate_odometry.hpp"
#include "glim_localization_ros2/stage_trace.hpp"

namespace glim_localization_ros2
{

/// Which transforms are published.
enum class TfMode
{
  /// map->odom (an anchor, changed only by an external reset) and odom->base = anchor * pose
  INTERNAL_ODOM,
  EXTERNAL_ODOM,  ///< map->odom only, computed from an odom->base published by someone else
  NONE            ///< No TF
};

/// @throw std::invalid_argument for a name other than internal_odom, external_odom, none
TfMode parse_tf_mode(const std::string & name);
const char * to_string(TfMode mode);

struct LocalizationPublisherParams
{
  std::string map_frame = "map";
  std::string odom_frame = "odom";
  std::string base_frame = "base_link";
  TfMode tf_mode = TfMode::INTERNAL_ODOM;
  /// Pose of the IMU in the base frame. The estimate is of the IMU, so T_map_base = T_map_imu *
  /// inverse(T_base_imu)
  Eigen::Isometry3d T_base_imu = Eigen::Isometry3d::Identity();
  /// Minimum time between /diagnostics messages [s]. A change of level is published at once, and a
  /// clock that steps back restarts the period
  double diagnostics_period = 1.0;
  /// Pose age [s] above which /diagnostics is WARN (pose_age_max since the previous message, so a
  /// spike between two throttled messages counts). 0 (the default) means no level. Finite and not
  /// negative
  double pose_age_warn = 0.0;
  /// Frames the input queue dropped since activate, for ~/status (input_backlog_drops). Unset (R1)
  /// reports 0. Called on the odometry thread, so it must be thread-safe
  std::function<size_t()> input_backlog_drops;
  /// The node clock [ns] at the receipt of the point cloud of the frame with this stamp (see
  /// ReceiveTimes::take), for pose_age. Unset (R1), or an empty result, makes pose_age NaN. Called
  /// on the odometry thread, once per paired frame, so it must be thread-safe
  std::function<std::optional<int64_t>(double)> receive_time_ns;
  /// The opt-in stage trace (R2 only, see StageTrace): the publisher marks the status, the pose and
  /// the end of the publishing of each paired frame. Null (the default) means off: one branch per
  /// frame
  std::shared_ptr<StageTrace> stage_trace;
  /// Publish ~/aligned_points: the scan of each published frame in the map frame
  bool publish_aligned_points = true;
  /// Downsampling voxel of ~/aligned_points [m]: one point (the centroid) per voxel. 0 keeps every
  /// point
  double aligned_points_voxel = 0.0;
  /// Diagonal of the covariance written to ~/pose and to the pose of ~/odometry: x, y, z [m^2],
  /// then roll, pitch, yaw [rad^2] about the axes of the map frame. A tuning value, not an
  /// estimate. All zero (the default) is the message default and means "not estimated"
  std::array<double, 6> pose_covariance_diagonal{};
  /// Same for the twist of ~/odometry, in the child frame: vx, vy, vz [m^2/s^2], then wx, wy, wz
  /// [rad^2/s^2]
  std::array<double, 6> twist_covariance_diagonal{};
  /// Factor (>= 1) on both diagonals while the state is INITIALIZING or DEGRADED. 1 changes nothing
  double degraded_covariance_scale = 1.0;
  /// Added to the stamp of the map->odom transform only [s] (>= 0): each correction is declared
  /// valid until this long after its frame. 0 (the default) stamps it with the frame. odom->base,
  /// ~/pose, ~/odometry and ~/status are never shifted
  double map_odom_transform_tolerance = 0.0;
  /// Create an ImuRateOdometry (~/odometry_imu, and odom->base at IMU rate in internal_odom, where
  /// the LiDAR-rate odom->base is then not sent). The caller feeds it IMU through imu_rate().
  /// false (the default) changes nothing
  bool publish_odometry_imu = false;
  /// ImuRateOdometryParams::max_propagation [s], in (0, 2]; checked only when publish_odometry_imu
  double odometry_imu_max_propagation = 0.5;
  std::string diagnostics_name = "glim_localization: localization";
  std::string diagnostics_hardware_id = "glim_localization";
};

/// The estimate of one frame, in the map frame. Built by the caller from the core's
/// EstimationFrame.
struct FrameEstimate
{
  double stamp = 0.0;                                     ///< Frame time [s]
  /// EstimationFrame::id, the key of the frame's status together with the stamp. -1 = not given:
  /// the frame then pairs by stamp only
  int frame_id = -1;
  Eigen::Isometry3d T_map_imu = Eigen::Isometry3d::Identity();
  /// Linear velocity of the IMU in the map frame
  Eigen::Vector3d v_map_imu = Eigen::Vector3d::Zero();
  /// Bias-corrected angular velocity in the IMU frame
  Eigen::Vector3d w_imu = Eigen::Vector3d::Zero();
  /// IMU bias of the frame, acc then gyro (EstimationFrame::imu_bias, the order of gtsam's
  /// ConstantBias(Vector6)). Zero when not given
  Eigen::Matrix<double, 6, 1> imu_bias = Eigen::Matrix<double, 6, 1>::Zero();
  /// Deskewed points of the frame in the IMU frame (EstimationFrame::frame, shared, not copied).
  /// Null when the frame has none; ~/aligned_points is then not published for it
  gtsam_points::PointCloud::ConstPtr points_imu;
};

/// Publishes ~/pose, ~/odometry, ~/aligned_points, ~/status, /diagnostics and TF. Shared by the R1
/// extension and the R2 node. ROS only; the core does not depend on it. Methods are thread-safe. In
/// external_odom the node must be spun (it listens to /tf).
class LocalizationPublisher {
public:
  using NodeInterfaces = rclcpp::node_interfaces::NodeInterfaces<
    rclcpp::node_interfaces::NodeBaseInterface,
    rclcpp::node_interfaces::NodeClockInterface,
    rclcpp::node_interfaces::NodeLoggingInterface,
    rclcpp::node_interfaces::NodeParametersInterface,
    rclcpp::node_interfaces::NodeTopicsInterface>;

  /// @throw std::invalid_argument if a frame name is empty, or if the parameters are not finite or
  /// negative (T_base_imu, diagnostics_period, aligned_points_voxel), if a covariance diagonal
  /// value is not finite or is negative, or if degraded_covariance_scale is not finite or below 1
  LocalizationPublisher(
    NodeInterfaces node,
    const LocalizationPublisherParams & params = LocalizationPublisherParams());
  ~LocalizationPublisher();

  /// Store a frame. Nothing is published until on_frame_state gets the state of the same frame
  /// (same stamp and, if the frame has an id, the same frame id). Frames with a non-finite stamp,
  /// pose, velocity or angular velocity are dropped. A frame whose stamp is not newer than the last
  /// accepted one is dropped, unless an external reset came since. A stored frame is dropped if a
  /// newer frame or a reset status (frame_id < 0) comes before its state.
  /// @return false if the frame was dropped (non-finite values or a stale stamp), true if stored
  bool on_frame(const FrameEstimate & frame);

  /// The state of an estimated frame (LocalizationCallbacks::on_frame_state), which the core hands
  /// out before the status of the frame (#325). Publishes the pending frame in that state if the
  /// state is for it (frame_id >= 0, the same stamp, and the same frame id unless the frame has
  /// none): ~/pose, ~/odometry, ~/aligned_points and TF, and the anchor of the IMU-rate output. A
  /// state of another frame at the same stamp drops the pending frame (counted in
  /// unpaired_frames()). pose_age (node clock now minus the node clock at the receipt of the
  /// frame's point cloud, params.receive_time_ns) is taken here, when the frame is handed to
  /// publish_frame, whatever is sent in that state (in LOST at most odom->base); it is reported in
  /// the ~/status of the same frame. It is NaN when there is no receipt, the clock reads 0 or the
  /// age is negative.
  void on_frame_state(const glim_localization::LocalizationFrameState & state);

  /// Publish ~/status and /diagnostics. The status of a frame that on_frame_state paired and
  /// published carries its pose_age; every other status has a NaN pose_age. A status that is not
  /// for a frame (frame_id < 0, as emitted when a reset is applied, or LOST when the initial pose
  /// search then rejects the pose) carries stamp = the reset's min_stamp, which may be 0. It is
  /// stamped with the last accepted frame stamp, or with the current time if there is none, and
  /// never used as a pose time. Such a status drops the pending frame, which is from before the
  /// reset. An external reset re-anchors odom->base at the next frame. A status with
  /// first_pose_wait_drops above 0 is not for a frame either, but keeps its own stamp, that of the
  /// dropped frame. A status of a frame never publishes a pose: on_frame_state has done that.
  void on_status(const glim_localization::LocalizationStatus & status);

  /// Count one frame that was not published for lack of a gyro sample (EstimateBridge calls it in
  /// its rejection branch). Reaches ~/status and /diagnostics as frames_without_gyro, saturating at
  /// INT32_MAX. Takes no lock, so it is safe under the bridge's mutex
  void note_frame_without_gyro();

  /// Frames for which external odom->base was not available, so no map->odom was published (for
  /// tests and logs)
  size_t tf_lookup_failures() const;
  /// Frames dropped because a newer frame or a reset status came before their state, or the state
  /// of another frame at their stamp
  size_t unpaired_frames() const;
  /// Frames dropped because their stamp was not newer than the last accepted one
  size_t stale_frames() const;
  /// ~/aligned_points messages built and published. A cloud is built only while the topic has a
  /// subscriber (for tests)
  size_t aligned_clouds() const;
  /// The IMU-rate output, or null when publish_odometry_imu is false. The front end feeds raw IMU
  /// to it (on_imu); it takes only its own mutex
  std::shared_ptr<ImuRateOdometry> imu_rate() const {return imu_rate_;}
  /// Stop the IMU-rate output until the next paired frame (the node calls it at deactivate). No-op
  /// when publish_odometry_imu is false. A frame still in flight ends the suspension, so call it
  /// after the estimator is detached
  void suspend_imu_rate();
  /// The buffer that listens to /tf in external_odom, otherwise null (for tests)
  const tf2_ros::Buffer * tf_buffer() const {return tf_buffer_.get();}

private:
  void publish_frame(const FrameEstimate & frame, uint8_t state);
  bool compute_odom_base(
    const builtin_interfaces::msg::Time & stamp,
    const Eigen::Isometry3d & T_map_base, const std::optional<Eigen::Isometry3d> & imu_anchor,
    Eigen::Isometry3d & T_odom_base, Eigen::Isometry3d & T_map_odom);
  void publish_tf(
    const builtin_interfaces::msg::Time & stamp, const Eigen::Isometry3d & T_map_odom,
    const Eigen::Isometry3d & T_odom_base, bool with_map_odom);
  void publish_aligned_points(
    const FrameEstimate & frame,
    const builtin_interfaces::msg::Time & stamp);
  void publish_diagnostics(const glim_localization_msgs::msg::LocalizationStatus & msg);

  const LocalizationPublisherParams params_;
  NodeInterfaces node_;
  rclcpp::Clock::SharedPtr clock_;

  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odometry_pub_;
  /// Null when publish_aligned_points is false
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr aligned_points_pub_;
  rclcpp::Publisher<glim_localization_msgs::msg::LocalizationStatus>::SharedPtr status_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  /// Null when publish_odometry_imu is false. Lock order: mutex_ (and the bridge's) before its own
  std::shared_ptr<ImuRateOdometry> imu_rate_;  ///< Set in the constructor only
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  mutable std::mutex mutex_;
  // Pairing and stamp order
  std::optional<FrameEstimate> pending_;
  /// The frame that on_frame_state published last, until its status takes the pose age
  struct Published
  {
    double stamp = 0.0;
    int frame_id = -1;
    double pose_age = std::numeric_limits<double>::quiet_NaN();
  };
  std::optional<Published> published_;
  std::optional<double> last_stamp_;  ///< Stamp of the last accepted frame
  bool allow_older_stamp_ = false;    ///< An external reset came since the last accepted frame
  size_t unpaired_frames_ = 0;
  size_t stale_frames_ = 0;
  size_t aligned_clouds_ = 0;
  /// Frames noted by note_frame_without_gyro(); not under mutex_
  std::atomic<size_t> frames_without_gyro_{0};
  // internal_odom anchor: T_odom_base = anchor * T_map_base, T_map_odom = inverse(anchor)
  bool has_odom_base_ = false;
  bool reanchor_ = false;
  Eigen::Isometry3d anchor_ = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d anchor_inverse_ = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d last_odom_base_ = Eigen::Isometry3d::Identity();
  size_t tf_lookup_failures_ = 0;
  // diagnostics state
  std::optional<uint8_t> last_diag_level_;
  rclcpp::Time last_diag_time_{0, 0, RCL_ROS_TIME};
  /// Largest pose_age since the last /diagnostics message, NaN if none
  double pose_age_max_ = std::numeric_limits<double>::quiet_NaN();
  int last_reset_count_ = 0;
};

}  // namespace glim_localization_ros2
