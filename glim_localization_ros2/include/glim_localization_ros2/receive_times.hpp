// Copyright (c) 2026 atinfinity
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#pragma once

#include <cassert>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <map>
#include <mutex>
#include <optional>

namespace glim_localization_ros2
{

/// The node clock at the receipt of each point cloud that entered the input queue, by frame stamp
/// (the stamp after TimeKeeper, which is the stamp of the frame and of its status). The node
/// thread records, the odometry thread takes, so the pose age of a frame is measured on one clock
/// whatever the header stamps and the log times of a bag are. ROS-free.
///
/// Bounded: a frame the odometry drops or rejects never has its entry taken, and the entries of
/// the frames before one that is taken are erased with it; past kCapacity the oldest is erased.
class ReceiveTimes
{
public:
  static constexpr size_t kCapacity = 4096;

  /// The receipt of the frame with this stamp, at the clock reading of receive_ns. The stamp
  /// must be finite: a NaN key would break the ordering of the map. (A receive_ns of 0, a sim
  /// clock before the first /clock, is kept; the publisher turns it into no age.)
  void record(double stamp, int64_t receive_ns)
  {
    assert(std::isfinite(stamp));
    std::lock_guard<std::mutex> lock(mutex_);
    times_[stamp] = receive_ns;
    while (times_.size() > kCapacity) {
      times_.erase(times_.begin());
    }
  }

  /// The receipt of the frame with exactly this stamp, if recorded. Every entry up to this stamp
  /// is erased, found or not: the frames before it are published or dropped by now
  std::optional<int64_t> take(double stamp)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    std::optional<int64_t> found;
    const auto it = times_.find(stamp);
    if (it != times_.end()) {
      found = it->second;
    }
    times_.erase(times_.begin(), times_.upper_bound(stamp));
    return found;
  }

  size_t size() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return times_.size();
  }

  void clear()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    times_.clear();
  }

private:
  mutable std::mutex mutex_;
  std::map<double, int64_t> times_;
};

}  // namespace glim_localization_ros2
