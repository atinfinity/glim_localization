// Copyright (c) 2026 atinfinity
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

namespace glim_localization_ros2
{

/// The state behind the /diagnostics entry "glim_localization: relocalize" (DESIGN 6,
/// ~/relocalize).
///
/// ~/relocalize answers when a request is queued; the odometry can still drop it at the next frame
/// (OdometryEstimationLocalization::relocalizations_ignored). This class turns the two counts into
/// a level that is republished, so a monitor that starts late, or an aggregator that times an entry
/// out, still sees it. Time is steady time in nanoseconds, passed in, so the class has no clock and
/// no ROS: the node feeds it from its drain timer, and a test feeds it numbers.
///
/// - OK from activation ("no request yet"), and while requests are accepted and applied.
/// - WARN from the moment the ignored count grows, for kWarnHoldNs (a request accepted meanwhile
///   does not clear it; another ignored request restarts the hold). After the hold the level is OK
///   again with the totals kept, and the message says how long ago the last one was.
class RelocalizeReport
{
public:
  enum Level : uint8_t { kOk = 0, kWarn = 1 };

  /// Six aggregator timeouts (the aggregator's default timeout is 5 s)
  static constexpr int64_t kWarnHoldNs = 30LL * 1000 * 1000 * 1000;

  struct Snapshot
  {
    Level level = kOk;
    std::string message;
    size_t requested = 0;
    size_t ignored = 0;
  };

  /// Forget everything: counts, the last ignored time and what was published
  void on_activate(int64_t now_ns)
  {
    (void)now_ns;
    requested_ = 0;
    ignored_ = 0;
    has_ignored_time_ = false;
    last_ignored_ns_ = 0;
    published_ = false;
  }

  /// A ~/relocalize was accepted. Does not change the level.
  void on_requested(int64_t now_ns)
  {
    (void)now_ns;
    ++requested_;
  }

  /// The odometry's count of dropped requests. Returns true when it grew (the time is recorded).
  bool on_ignored_total(size_t total, int64_t now_ns)
  {
    if (total <= ignored_) {
      return false;
    }
    ignored_ = total;
    last_ignored_ns_ = now_ns;
    has_ignored_time_ = true;
    return true;
  }

  Snapshot snapshot(int64_t now_ns) const
  {
    Snapshot s;
    s.requested = requested_;
    s.ignored = ignored_;
    if (has_ignored_time_ && now_ns - last_ignored_ns_ < kWarnHoldNs) {
      s.level = kWarn;
      s.message = "a request was ignored when applied (see the log)";
    } else if (has_ignored_time_) {
      s.message = "last ignored request " +
        std::to_string((now_ns - last_ignored_ns_) / 1000000000LL) + " s ago";
    } else {
      s.message = requested_ == 0 ? "no request yet" : "no request ignored";
    }
    return s;
  }

  /// True when the entry is to be published now: never published since activation; the level, the
  /// requested or the ignored count changed since the last publication; or period_s of steady time
  /// passed. A period under the 0.1 s tick of the caller means every tick.
  bool due(int64_t now_ns, double period_s) const
  {
    if (!published_) {
      return true;
    }
    const Snapshot s = snapshot(now_ns);
    if (s.level != published_level_ || s.requested != published_requested_ ||
      s.ignored != published_ignored_)
    {
      return true;
    }
    return period_s < 0.1 || static_cast<double>(now_ns - published_ns_) >= period_s * 1e9;
  }

  /// Record that snapshot(now_ns) was published
  void mark_published(int64_t now_ns)
  {
    const Snapshot s = snapshot(now_ns);
    published_ = true;
    published_ns_ = now_ns;
    published_level_ = s.level;
    published_requested_ = s.requested;
    published_ignored_ = s.ignored;
  }

private:
  size_t requested_ = 0;
  size_t ignored_ = 0;
  bool has_ignored_time_ = false;
  int64_t last_ignored_ns_ = 0;
  bool published_ = false;
  int64_t published_ns_ = 0;
  Level published_level_ = kOk;
  size_t published_requested_ = 0;
  size_t published_ignored_ = 0;
};

}  // namespace glim_localization_ros2
