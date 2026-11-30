// Copyright (c) 2026 atinfinity
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

// The state of the /diagnostics entry of ~/relocalize (R2). No ROS, no clock: time is a number.
#include <gtest/gtest.h>

#include <cstdint>

#include "glim_localization_ros2/relocalize_report.hpp"

using glim_localization_ros2::RelocalizeReport;

namespace
{
constexpr int64_t kSec = 1000000000LL;
constexpr int64_t kHold = RelocalizeReport::kWarnHoldNs;
constexpr double kPeriod = 1.0;  // diagnostics_period default
}  // namespace

TEST(RelocalizeReport, IsOkWithNoCountsRightAfterActivation) {
  RelocalizeReport report;
  report.on_activate(5 * kSec);
  const auto s = report.snapshot(5 * kSec);
  EXPECT_EQ(s.level, RelocalizeReport::kOk);
  EXPECT_EQ(s.requested, 0u);
  EXPECT_EQ(s.ignored, 0u);
  EXPECT_EQ(s.message, "no request yet");
  EXPECT_TRUE(report.due(5 * kSec, kPeriod));  // the first tick publishes it
}

TEST(RelocalizeReport, WarnsWhenTheTotalGrowsNotOnARequest) {
  RelocalizeReport report;
  report.on_activate(0);
  report.on_requested(1 * kSec);
  EXPECT_EQ(report.snapshot(1 * kSec).level, RelocalizeReport::kOk);
  EXPECT_EQ(report.snapshot(1 * kSec).requested, 1u);
  EXPECT_FALSE(report.on_ignored_total(0, 2 * kSec));
  EXPECT_EQ(report.snapshot(2 * kSec).level, RelocalizeReport::kOk);
  EXPECT_TRUE(report.on_ignored_total(1, 3 * kSec));
  const auto s = report.snapshot(3 * kSec);
  EXPECT_EQ(s.level, RelocalizeReport::kWarn);
  EXPECT_EQ(s.requested, 1u);
  EXPECT_EQ(s.ignored, 1u);
  EXPECT_FALSE(report.on_ignored_total(1, 4 * kSec));  // the same total again is not news
}

TEST(RelocalizeReport, ARequestAcceptedDuringTheHoldKeepsTheWarn) {
  RelocalizeReport report;
  report.on_activate(0);
  report.on_requested(0);
  report.on_ignored_total(1, 1 * kSec);
  report.on_requested(2 * kSec);
  const auto s = report.snapshot(2 * kSec);
  EXPECT_EQ(s.level, RelocalizeReport::kWarn);
  EXPECT_EQ(s.requested, 2u);
}

TEST(RelocalizeReport, AnotherIgnoredRequestRestartsTheHold) {
  RelocalizeReport report;
  report.on_activate(0);
  report.on_ignored_total(1, 0);
  report.on_ignored_total(2, kHold - kSec);
  EXPECT_EQ(report.snapshot(kHold + kSec).level, RelocalizeReport::kWarn);
  EXPECT_EQ(report.snapshot(2 * kHold - kSec - 1).level, RelocalizeReport::kWarn);
  EXPECT_EQ(report.snapshot(2 * kHold - kSec).level, RelocalizeReport::kOk);
}

TEST(RelocalizeReport, IsOkAgainAtExactlyTheHoldWithTheTotalsKept) {
  RelocalizeReport report;
  report.on_activate(0);
  report.on_requested(0);
  report.on_ignored_total(1, 10 * kSec);
  EXPECT_EQ(report.snapshot(10 * kSec + kHold - 1).level, RelocalizeReport::kWarn);
  const auto s = report.snapshot(10 * kSec + kHold);
  EXPECT_EQ(s.level, RelocalizeReport::kOk);
  EXPECT_EQ(s.requested, 1u);
  EXPECT_EQ(s.ignored, 1u);
  EXPECT_EQ(s.message, "last ignored request 30 s ago");
}

TEST(RelocalizeReport, DueFollowsThePeriodAndAChange) {
  RelocalizeReport report;
  report.on_activate(0);
  report.mark_published(0);
  EXPECT_FALSE(report.due(kSec / 2, kPeriod));
  EXPECT_FALSE(report.due(kSec - 1, kPeriod));
  EXPECT_TRUE(report.due(kSec, kPeriod));
  report.mark_published(kSec);
  EXPECT_FALSE(report.due(kSec + kSec / 10, kPeriod));
  // a change is published at once, whatever the period
  report.on_requested(kSec + kSec / 10);
  EXPECT_TRUE(report.due(kSec + kSec / 10, kPeriod));
  report.mark_published(kSec + kSec / 10);
  EXPECT_FALSE(report.due(kSec + kSec / 5, kPeriod));
  report.on_ignored_total(1, kSec + kSec / 5);
  EXPECT_TRUE(report.due(kSec + kSec / 5, kPeriod));
  report.mark_published(kSec + kSec / 5);
  EXPECT_FALSE(report.due(kSec + kSec / 4, kPeriod));
  // the level going back to OK is a change too
  EXPECT_TRUE(report.due(kSec + kSec / 5 + kHold, kPeriod));
}

TEST(RelocalizeReport, APeriodUnderTheTickMeansEveryTick) {
  RelocalizeReport report;
  report.on_activate(0);
  report.mark_published(0);
  EXPECT_TRUE(report.due(kSec / 100, 0.0));
  EXPECT_TRUE(report.due(kSec / 100, 0.05));
  EXPECT_FALSE(report.due(kSec / 100, 0.5));
}

TEST(RelocalizeReport, ActivateClearsEverything) {
  RelocalizeReport report;
  report.on_activate(0);
  report.on_requested(0);
  report.on_ignored_total(1, 1 * kSec);
  report.mark_published(1 * kSec);
  report.on_activate(2 * kSec);
  const auto s = report.snapshot(2 * kSec);
  EXPECT_EQ(s.level, RelocalizeReport::kOk);
  EXPECT_EQ(s.requested, 0u);
  EXPECT_EQ(s.ignored, 0u);
  EXPECT_TRUE(report.due(2 * kSec, kPeriod));  // nothing published since the activation
  // a total of 1 is news again (a new odometry counts from 0)
  EXPECT_TRUE(report.on_ignored_total(1, 3 * kSec));
}
