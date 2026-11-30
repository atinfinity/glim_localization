// Copyright (c) 2026 atinfinity
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#pragma once

#include <cmath>
#include <cstdint>
#include <mutex>
#include <optional>

#include "Eigen/Geometry"

namespace glim_localization_ros2
{

/// Default of localization_ros.max_init_pose_lead [s] (R1)
constexpr double kDefaultMaxInitPoseLead = 60.0;
/// A reference IMU stamp older than this [s of steady time] is not used
constexpr double kMaxReferenceAge = 1.0;

/// max_init_pose_lead as given: not finite or negative gives the default. The caller warns when the
/// value changed.
inline double sanitize_max_init_pose_lead(double value)
{
  return (std::isfinite(value) && value >= 0.0) ? value : kDefaultMaxInitPoseLead;
}

/// R1: checks the stamp of an /initialpose against the newest IMU sample the extension has
/// received, and clamps a stamp that is far ahead of it. R1 has no reply channel, so it cannot
/// reject.
///
/// A stamp far ahead of the data means the clocks differ: with `ros2 bag play` without `--clock`,
/// RViz stamps /initialpose with the wall clock while the data carry bag time. The core then drops
/// every frame older than the stamp and the localization stops with no message.
///
/// The reference is the IMU data as they are received, not what the odometry has consumed. The
/// odometry runs behind the input when it has a backlog (glim_rosbag reads ahead of it), and a
/// correctly stamped pose is then ahead of what the odometry has seen. The reference is used only
/// while it is fresh: a sample must have been received within kMaxReferenceAge of steady time. With
/// no sample yet, or when the data stopped (the end of a run, a pause), the pose is passed
/// unchanged and checked at the next sample.
///
/// Plain C++. Both calls take one mutex, so the state stays consistent if they run on different
/// threads. That alone does not make the use correct: the caller calls request_reset() after the
/// mutex is released, so a concurrent on_pose() could be overtaken by the re-issue of an older
/// pose. The extension relies on its callbacks sharing the node's default mutually exclusive
/// callback group, so that they never run concurrently.
class InitPoseLeadGuard
{
public:
  struct Decision
  {
    /// The stamp to hand to the core: the given one, or 0 (the next frame) when clamped
    double stamp = 0.0;
    /// How far the stamp is ahead of the newest received IMU sample [s]; set when clamped
    std::optional<double> ahead_by;
    /// No fresh reference: the stamp is passed unchanged and the pose is held for the next sample
    bool deferred = false;
  };

  struct Reissue
  {
    Eigen::Isometry3d T_map_imu;
    double ahead_by = 0.0;
  };

  explicit InitPoseLeadGuard(double max_lead)
  : max_lead_(sanitize_max_init_pose_lead(max_lead)) {}

  /// @param stamp   pose stamp [s]; 0 (or not finite or not positive) means the next frame
  /// @param T_map_imu the pose, kept when the check is deferred
  /// @param now_ns  steady clock [ns]
  Decision on_pose(double stamp, const Eigen::Isometry3d & T_map_imu, int64_t now_ns)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    Decision decision;
    decision.stamp = stamp;
    // Any new pose supersedes a deferred one: the core keeps only the latest request too
    deferred_.reset();
    if (!std::isfinite(stamp) || !(stamp > 0.0)) {
      return decision;
    }
    if (!fresh(now_ns)) {
      decision.deferred = true;
      deferred_ = Deferred{stamp, T_map_imu};
      return decision;
    }
    // 1 us of tolerance, as in check_init_pose_delay: a double has 0.24 us resolution at 1.7e9 s
    if (stamp - reference_ > max_lead_ + 1e-6) {
      decision.ahead_by = stamp - reference_;
      decision.stamp = 0.0;
    }
    return decision;
  }

  /// An IMU sample was received (stamp as the odometry gets it, with imu_time_offset). The newest
  /// received sample is the reference, also when it is earlier than the last one (a bag played
  /// again). A deferred pose is checked now: returned when it is more than max_lead ahead.
  std::optional<Reissue> on_imu(double imu_stamp, int64_t now_ns)
  {
    if (!std::isfinite(imu_stamp)) {
      return std::nullopt;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    reference_ = imu_stamp;
    reference_ns_ = now_ns;
    has_reference_ = true;
    if (!deferred_) {
      return std::nullopt;
    }
    const Deferred pose = *deferred_;
    deferred_.reset();
    if (pose.stamp - imu_stamp > max_lead_ + 1e-6) {
      return Reissue{pose.T_map_imu, pose.stamp - imu_stamp};
    }
    return std::nullopt;
  }

private:
  struct Deferred
  {
    double stamp;
    Eigen::Isometry3d T_map_imu;
  };

  bool fresh(int64_t now_ns) const
  {
    return has_reference_ &&
           static_cast<double>(now_ns - reference_ns_) * 1e-9 <= kMaxReferenceAge;
  }

  const double max_lead_;
  std::mutex mutex_;
  bool has_reference_ = false;
  double reference_ = 0.0;
  int64_t reference_ns_ = 0;
  std::optional<Deferred> deferred_;
};

}  // namespace glim_localization_ros2
