// Copyright (c) 2026 atinfinity
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#pragma once

#include <cmath>
#include <optional>

namespace glim_localization_ros2
{

/// The online form of the replay rule for a late initial pose (DESIGN 6.5, max_init_pose_delay).
///
/// The core applies a stamped pose at the first frame at or after its stamp that it has not taken
/// yet. Online, the node compares the pose stamp with the stamp of the last frame the odometry
/// thread took off its queue (OdometryEstimationLocalization::last_input_frame_stamp). That frame
/// counts whatever happened to it: estimated, or dropped while waiting for the first pose, in an
/// IMU gap or while LOST. The pose applies at that frame or a later one, so it is at least
/// last_frame_stamp - stamp late. That lower bound is checked when the request arrives: a pose that
/// is already more than max_delay late is rejected; a shorter delay is accepted with a warning.
/// Frames still in the input queue are not counted (they get the pose too), so a frame that arrives
/// later than expected after the check is not caught. Plain C++, tested without ROS.
struct InitPoseDelay
{
  bool accept = true;
  /// Lower bound of how late the pose applies [s]; empty when it can apply on time (the stamp is
  /// newer than the last frame taken, the pose is unstamped, or no frame was taken yet)
  std::optional<double> late_by;
  /// How far the pose stamp is ahead of the newest point cloud [s]; set only when it is more than
  /// the allowed lead (the pose is then rejected). A stamp that far ahead means the pose and the
  /// sensors use different clocks, for example a stamp from the past clock after a bag restart.
  std::optional<double> ahead_by;
  /// True when late_by is so large (more than max_lead) that a clock step is the likelier cause
  /// than a slow node: the caller adds a clock hint to its message
  bool clock_hint = false;
};

/// @param stamp             stamp of the pose [s], in frame time like last_frame_stamp (not
///                          shifted by points_time_offset); 0 means "the next frame" and is always
///                          accepted
/// @param last_frame_stamp  stamp of the last frame the odometry took off its input queue,
///                          estimated or dropped
/// @param max_delay         max_init_pose_delay [s]
/// @param newest_points_stamp  stamp of the newest point cloud received (after the offset), empty
///                          when none came yet or it is not finite
/// @param max_lead          max_init_pose_lead [s]: a stamped pose further ahead of the newest
///                          point cloud than this is rejected (clock mismatch); a pose already
///                          late by more than this gets a clock hint in the message
inline InitPoseDelay check_init_pose_delay(
  double stamp, std::optional<double> last_frame_stamp,
  double max_delay, std::optional<double> newest_points_stamp = std::nullopt,
  double max_lead = 10.0)
{
  InitPoseDelay result;
  if (stamp == 0.0) {
    return result;
  }
  // Same 1 us tolerance as below: exactly max_lead ahead is accepted
  if (newest_points_stamp && std::isfinite(*newest_points_stamp) &&
    stamp - *newest_points_stamp > max_lead + 1e-6)
  {
    result.accept = false;
    result.ahead_by = stamp - *newest_points_stamp;
    return result;
  }
  if (!last_frame_stamp || !std::isfinite(*last_frame_stamp) || *last_frame_stamp < stamp) {
    return result;
  }
  result.late_by = *last_frame_stamp - stamp;
  // 1 us of tolerance keeps a delay of exactly max_delay on the accepted side: a double has about
  // 0.24 us resolution at 1.7e9 s, so the difference of two such stamps is off by that much
  result.accept = *result.late_by <= max_delay + 1e-6;
  result.clock_hint = !result.accept && *result.late_by > max_lead;
  return result;
}

}  // namespace glim_localization_ros2
