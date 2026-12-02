// Copyright (c) 2026 atinfinity
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#pragma once

#include <cstddef>
#include <optional>

namespace glim_localization_ros2
{

/// When to warn that the point cloud subscription of the R2 node receives nothing (#167).
///
/// The node polls the publishers of the points topic about once a second until the first cloud
/// arrives and passes what it sees to update(). Two warnings, each at most once per active period:
/// - mismatch: the subscription is reliable and a publisher is best effort. DDS does not match the
///   two, so that publisher delivers nothing to the node.
/// - no_cloud: a publisher has been on the topic for no_cloud_after seconds and no cloud came. The
///   clock restarts when the topic loses all its publishers. Not raised once mismatch was raised:
///   the mismatch already explains the silence.
/// Once a cloud arrived, done is set and the caller stops polling. Plain C++, tested without ROS.
class PointsQosWatch
{
public:
  struct Result
  {
    bool warn_mismatch = false;
    bool warn_no_cloud = false;
    /// A cloud arrived: nothing more to check
    bool done = false;
  };

  explicit PointsQosWatch(double no_cloud_after = 5.0)
  : no_cloud_after_(no_cloud_after) {}

  /// @param now                 steady time [s]
  /// @param subscription_reliable  the subscription's actual reliability is reliable
  /// @param num_publishers      publishers on the topic
  /// @param num_best_effort     of those, the ones that are best effort
  /// @param cloud_received      at least one cloud arrived since activate
  Result update(
    double now, bool subscription_reliable, std::size_t num_publishers,
    std::size_t num_best_effort, bool cloud_received)
  {
    Result result;
    if (cloud_received) {
      result.done = true;
      return result;
    }
    if (subscription_reliable && num_best_effort > 0 && !mismatch_warned_) {
      mismatch_warned_ = true;
      result.warn_mismatch = true;
    }
    if (num_publishers == 0) {
      publisher_since_.reset();
      return result;
    }
    if (!publisher_since_) {
      publisher_since_ = now;
    }
    if (!mismatch_warned_ && !no_cloud_warned_ && now - *publisher_since_ >= no_cloud_after_) {
      no_cloud_warned_ = true;
      result.warn_no_cloud = true;
    }
    return result;
  }

  double no_cloud_after() const {return no_cloud_after_;}

private:
  double no_cloud_after_;
  std::optional<double> publisher_since_;
  bool mismatch_warned_ = false;
  bool no_cloud_warned_ = false;
};

}  // namespace glim_localization_ros2
