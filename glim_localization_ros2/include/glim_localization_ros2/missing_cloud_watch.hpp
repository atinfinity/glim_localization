// Copyright (c) 2026 atinfinity
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#pragma once

#include <cstdint>
#include <deque>
#include <optional>

namespace glim_localization_ros2
{

/// When to warn that the R2 node loses point clouds (#184), from the counts of InputReport.
///
/// The caller passes the received clouds and the scans missing by stamp (both counted since
/// activate) about every 0.1 s. Over the last `window` seconds, the missing share is
/// missing / (received + missing). It warns when that share exceeds `ratio` and at least
/// `min_missing` scans are missing in the window, then not again for `throttle` seconds.
///
/// Defaults: 30 s, 2 %, 5 scans, 60 s. In arm A of the simulated benchmark of #129 the shipped
/// best effort points_qos lost 20, 47 and 34 of 601 clouds at 10 Hz (3.3 to 7.8 %), about 10 to
/// 23 in 30 s if spread evenly; the reliable setting and the Fast DDS profile lost none; 2 % is
/// 1.6 times under the lowest loss of arm A. A full window spans about window + 1 s, about 310
/// scans, so 7 missing are needed for a full window (fewer early in a run, at least 5). Lighter
/// default losses, about 2 % or less (other sessions in docs/benchmark.md lost 0.5 to 1.7 %), stay
/// silent by design: the warning is for a loss that is large. Losses between 2 and 3.3 % (14 and
/// 18 of 601 in one cell there) sit near the threshold and may or may not warn. Under 5 nothing is
/// said, also early in a run when the share of a few clouds would be large. Plain C++, tested
/// without ROS. Not thread-safe.
class MissingCloudWatch
{
public:
  struct Result
  {
    bool warn = false;
    uint64_t missing = 0;   ///< In the window
    uint64_t received = 0;  ///< In the window
    double span = 0.0;      ///< Seconds the window covers (full: about `window` + 1, up to + 1.1)
    double ratio = 0.0;     ///< The settings, for the message
    double throttle = 0.0;
  };

  explicit MissingCloudWatch(
    double window = 30.0, double ratio = 0.02, uint64_t min_missing = 5, double throttle = 60.0)
  : window_(window), ratio_(ratio), min_missing_(min_missing), throttle_(throttle) {}

  /// Forget everything, also when it last warned (a new activation)
  void on_activate() {*this = MissingCloudWatch(window_, ratio_, min_missing_, throttle_);}

  /// @param now       steady time [s]
  /// @param received  clouds received since activate
  /// @param missing   scans missing by stamp since activate
  Result update(double now, uint64_t received, uint64_t missing)
  {
    // Counts that go back come from a reset that on_activate() did not see: start afresh
    if (!samples_.empty() &&
      (received < samples_.back().received || missing < samples_.back().missing))
    {
      samples_.clear();
    }
    // The counts start at zero: what came before the first call counts too
    if (samples_.empty()) {
      samples_.push_back({now, 0, 0});
    }
    // One sample a second keeps the history short at the 0.1 s tick of the caller
    if (now - samples_.back().time >= 1.0) {
      samples_.push_back({now, received, missing});
    }
    // The oldest sample kept is the newest one at least `window` old, so the span reaches it
    while (samples_.size() > 1 && now - samples_[1].time >= window_) {
      samples_.pop_front();
    }
    const Sample & base = samples_.front();
    Result result;
    result.missing = missing - base.missing;
    result.received = received - base.received;
    result.span = now - base.time;
    result.ratio = ratio_;
    result.throttle = throttle_;
    const uint64_t total = result.missing + result.received;
    const bool over = result.missing >= min_missing_ &&
      static_cast<double>(result.missing) > ratio_ * static_cast<double>(total);
    if (over && (!warned_at_ || now - *warned_at_ >= throttle_)) {
      warned_at_ = now;
      result.warn = true;
    }
    return result;
  }

  double window() const {return window_;}

private:
  struct Sample
  {
    double time;
    uint64_t received;
    uint64_t missing;
  };

  double window_;
  double ratio_;
  uint64_t min_missing_;
  double throttle_;
  std::deque<Sample> samples_;
  std::optional<double> warned_at_;
};

}  // namespace glim_localization_ros2
