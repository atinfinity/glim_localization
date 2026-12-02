// Copyright (c) 2026 atinfinity
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

// When the R2 node warns that it loses point clouds (#184). No ROS.
#include <gtest/gtest.h>

#include <cstdint>

#include "glim_localization_ros2/missing_cloud_watch.hpp"

using glim_localization_ros2::MissingCloudWatch;

namespace
{

/// Feed a 10 Hz source for `seconds` at the 0.1 s tick, losing one scan in every `lose_every`
/// (0: none). Returns the number of warnings.
int run(
  MissingCloudWatch & watch, double & t, uint64_t & received, uint64_t & missing,
  double seconds, int lose_every)
{
  int warnings = 0;
  const double end = t + seconds;
  for (int i = 0; t < end; ++i, t += 0.1) {
    if (lose_every > 0 && i % lose_every == 0) {
      ++missing;
    } else {
      ++received;
    }
    warnings += watch.update(t, received, missing).warn;
  }
  return warnings;
}

}  // namespace

TEST(MissingCloudWatch, NoLossNoWarning) {
  MissingCloudWatch watch;
  double t = 0.0;
  uint64_t received = 0, missing = 0;
  EXPECT_EQ(run(watch, t, received, missing, 300.0, 0), 0);
}

TEST(MissingCloudWatch, LossUnderTheRatioDoesNotWarn) {
  {
    // 1 in 100 (1 %): at most 4 in a window, under 2 % and under 5
    MissingCloudWatch watch;
    double t = 0.0;
    uint64_t received = 0, missing = 0;
    EXPECT_EQ(run(watch, t, received, missing, 300.0, 100), 0);
  }
  {
    // 1 in 75 (1.3 %): 5 in a window of 31 s, enough scans but under 2 % of about 310
    MissingCloudWatch watch;
    double t = 0.0;
    uint64_t received = 0, missing = 0;
    EXPECT_EQ(run(watch, t, received, missing, 300.0, 75), 0);
    EXPECT_GE(watch.update(t, received, missing).missing, 4u);
  }
}

TEST(MissingCloudWatch, FewMissingScansDoNotWarnEarly) {
  MissingCloudWatch watch;
  // 4 of 10 missing, but only 4
  const auto r = watch.update(1.0, 6, 4);
  EXPECT_FALSE(r.warn);
  EXPECT_EQ(r.missing, 4u);
  EXPECT_TRUE(watch.update(2.0, 16, 5).warn);
}

TEST(MissingCloudWatch, LossOfTheDefaultQosWarnsOnceAThrottlePeriod) {
  MissingCloudWatch watch;
  double t = 0.0;
  uint64_t received = 0, missing = 0;
  // 1 in 30 (3.3 %): the lowest loss of the default in #129. One warning in the first minute
  int first = 0;
  double first_at = -1.0;
  for (int i = 0; t < 60.0; ++i, t += 0.1) {
    (i % 30 == 0 ? missing : received)++;
    const auto r = watch.update(t, received, missing);
    if (r.warn) {
      ++first;
      first_at = t;
      EXPECT_GE(r.missing, 5u);
      EXPECT_LE(r.span, watch.window() + 1.0);
    }
  }
  EXPECT_EQ(first, 1);
  EXPECT_LT(first_at, 30.0);
  // Then once every 60 s while it goes on
  EXPECT_EQ(run(watch, t, received, missing, 120.0, 30), 2);
}

TEST(MissingCloudWatch, OldLossLeavesTheWindow) {
  MissingCloudWatch watch(30.0, 0.02, 5, 1.0);
  double t = 0.0;
  uint64_t received = 0, missing = 0;
  EXPECT_GE(run(watch, t, received, missing, 10.0, 10), 1);
  // Without loss the window empties of missing scans after 30 s
  run(watch, t, received, missing, 32.0, 0);
  EXPECT_EQ(run(watch, t, received, missing, 60.0, 0), 0);
  EXPECT_EQ(watch.update(t, received, missing).missing, 0u);
}

TEST(MissingCloudWatch, ANewActivationResetsTheThrottle) {
  MissingCloudWatch watch;
  EXPECT_TRUE(watch.update(1.0, 50, 10).warn);
  EXPECT_FALSE(watch.update(2.0, 60, 20).warn);  // throttled
  watch.on_activate();
  // Counts start at zero again, and the warning is not throttled by the previous run
  const auto r = watch.update(3.0, 50, 10);
  EXPECT_TRUE(r.warn);
  EXPECT_EQ(r.missing, 10u);
  EXPECT_EQ(r.received, 50u);
}

TEST(MissingCloudWatch, CountsThatGoBackStartAfresh) {
  MissingCloudWatch watch;
  double t = 0.0;
  uint64_t received = 0, missing = 0;
  // Past the window, so that the oldest sample is no longer the zero of activate
  EXPECT_EQ(run(watch, t, received, missing, 40.0, 0), 0);
  const auto r = watch.update(t + 1.0, 50, 10);
  EXPECT_TRUE(r.warn);
  EXPECT_EQ(r.missing, 10u);
}

TEST(MissingCloudWatch, TheShareMustExceedTheRatio) {
  // A ratio exact in binary: 1 of 4 is the ratio itself, not above it
  MissingCloudWatch watch(30.0, 0.25, 1, 60.0);
  const auto at = watch.update(1.0, 3, 1);
  EXPECT_FALSE(at.warn);
  EXPECT_EQ(at.ratio, 0.25);
  const auto above = watch.update(1.5, 5, 2);
  EXPECT_TRUE(above.warn);
  EXPECT_EQ(above.throttle, 60.0);
}

TEST(MissingCloudWatch, AFullWindowSpansTheWindow) {
  MissingCloudWatch watch;
  double t = 0.0;
  uint64_t received = 0, missing = 0;
  run(watch, t, received, missing, 45.0, 0);
  for (int i = 0; i < 20; ++i, t += 0.1) {
    const auto r = watch.update(t, ++received, missing);
    // At least the window, and at most one sample interval more (1 s, up to 1.1 s at this tick)
    EXPECT_GE(r.span, watch.window()) << t;
    EXPECT_LE(r.span, watch.window() + 1.2) << t;
    EXPECT_GE(r.received, 295u) << t;
  }
}
