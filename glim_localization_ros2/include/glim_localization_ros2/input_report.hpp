// Copyright (c) 2026 atinfinity
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>

namespace glim_localization_ros2
{

/// The state behind the /diagnostics entry "glim_localization: input" (DESIGN 6): the received
/// point clouds and the scans missing between them, by their stamps.
///
/// A gap of more than 1.5 times the running median period counts as round(gap / period) - 1
/// missing scans. This holds for a fixed-rate LiDAR only; the entry is always OK. The count cannot
/// tell the transport from the driver (or a clock that jumps forward), and sees nothing before the
/// first or after the last cloud.
///
/// - The median is over the last kWindow periods. Nothing is counted until there are that many;
///   then the gaps among the first ones are counted too. Every period enters the window, a gap
///   too, so a source that changes its rate is followed after half a window, and a source that
///   loses most of its scans is not seen (its median is the gap).
/// - A duplicate stamp is received and nothing else. A stamp that goes back (a bag played again, a
///   clock set back) starts the window afresh from that cloud and keeps the counts.
///
/// No clock and no ROS: stamps in seconds and steady time in nanoseconds are passed in. Not
/// thread-safe.
class InputReport
{
public:
  static constexpr size_t kWindow = 21;  ///< Odd, so that the median is one of the periods

  struct Snapshot
  {
    std::string message;
    size_t received = 0;
    double first_stamp = std::numeric_limits<double>::quiet_NaN();  ///< NaN: no cloud yet
    size_t stamp_gaps = 0;                                          ///< Gaps that were counted
    uint64_t missing_by_stamp = 0;                                  ///< Scans missing in them
    double period = 0.0;                                            ///< 0: not known yet
  };

  /// Forget everything, also what was published
  void on_activate() {*this = InputReport();}

  /// A cloud was received, with the stamp [s] of its header (a constant offset does not matter)
  void on_cloud(double stamp)
  {
    if (received_++ == 0) {
      first_stamp_ = stamp;
      last_stamp_ = stamp;
      return;
    }
    const double gap = stamp - last_stamp_;
    if (gap == 0.0) {
      return;
    }
    last_stamp_ = stamp;
    if (gap < 0.0) {
      num_periods_ = 0;
      return;
    }
    const bool full = num_periods_ >= kWindow;
    if (full) {
      count_gap(gap, median());
    }
    periods_[num_periods_++ % kWindow] = gap;
    if (!full && num_periods_ == kWindow) {
      const double period = median();
      for (const double first : periods_) {
        count_gap(first, period);
      }
    }
  }

  Snapshot snapshot() const
  {
    Snapshot s;
    s.received = received_;
    s.first_stamp = first_stamp_;
    s.stamp_gaps = stamp_gaps_;
    s.missing_by_stamp = missing_;
    s.period = num_periods_ >= kWindow ? median() : 0.0;
    if (received_ == 0) {
      s.message = "no point cloud yet";
    } else if (num_periods_ < kWindow) {
      s.message = "too few point clouds in a row to know the period";
    } else {
      s.message =
        "missing scans by stamp: transport or driver, only between the first and the last cloud";
    }
    return s;
  }

  /// True when the entry is to be published now: never published since activation, or period_s of
  /// steady time passed. A period under the 0.1 s tick of the caller means every tick. A new cloud
  /// alone does not make it due: that would be the rate of the clouds.
  bool due(int64_t now_ns, double period_s) const
  {
    return !published_ || period_s < 0.1 ||
           static_cast<double>(now_ns - published_ns_) >= period_s * 1e9;
  }

  /// Record that snapshot() was published
  void mark_published(int64_t now_ns)
  {
    published_ = true;
    published_ns_ = now_ns;
  }

private:
  /// Of a full window
  double median() const
  {
    auto sorted = periods_;
    std::nth_element(sorted.begin(), sorted.begin() + kWindow / 2, sorted.end());
    return sorted[kWindow / 2];
  }

  void count_gap(double gap, double period)
  {
    if (gap > 1.5 * period) {
      ++stamp_gaps_;
      missing_ += static_cast<uint64_t>(std::round(gap / period)) - 1;
    }
  }

  size_t received_ = 0;
  double first_stamp_ = std::numeric_limits<double>::quiet_NaN();
  double last_stamp_ = 0.0;
  std::array<double, kWindow> periods_{};
  size_t num_periods_ = 0;  ///< Since the last step back, also past kWindow
  size_t stamp_gaps_ = 0;
  uint64_t missing_ = 0;
  bool published_ = false;
  int64_t published_ns_ = 0;
};

}  // namespace glim_localization_ros2
