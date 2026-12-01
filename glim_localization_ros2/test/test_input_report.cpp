// Copyright (c) 2026 atinfinity
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

// The state of the /diagnostics entry of the received clouds (R2). No ROS, no clock.
#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <random>
#include <set>

#include "glim_localization_ros2/input_report.hpp"

using glim_localization_ros2::InputReport;

namespace
{
constexpr int64_t kSec = 1000000000LL;
constexpr int kWindow = static_cast<int>(InputReport::kWindow);
constexpr double kEpoch = 1.7e9;  // the stamps of a real clock

/// Clouds first..last at 10 Hz, without those in `lost`
void feed(InputReport & report, int first, int last, const std::set<int> & lost = {})
{
  for (int k = first; k <= last; ++k) {
    if (lost.count(k) == 0) {
      report.on_cloud(kEpoch + 0.1 * k);
    }
  }
}
}  // namespace

TEST(InputReport, HasNoFirstStampBeforeTheFirstCloud) {
  InputReport report;
  EXPECT_EQ(report.snapshot().received, 0u);
  EXPECT_TRUE(std::isnan(report.snapshot().first_stamp));
  EXPECT_EQ(report.snapshot().message, "no point cloud yet");
  report.on_cloud(0.0);  // a stamp of zero is a stamp
  EXPECT_EQ(report.snapshot().received, 1u);
  EXPECT_EQ(report.snapshot().first_stamp, 0.0);
  report.on_cloud(0.1);
  EXPECT_EQ(report.snapshot().first_stamp, 0.0);
  EXPECT_EQ(report.snapshot().period, 0.0);
}

TEST(InputReport, CountsTheGapsOfTheFirstWindowOnceItIsFull) {
  InputReport report;
  // kWindow clouds are kWindow - 1 periods: cloud 5 and clouds 8, 9 are lost
  feed(report, 0, kWindow + 2, {5, 8, 9});
  EXPECT_EQ(report.snapshot().received, InputReport::kWindow);
  EXPECT_EQ(report.snapshot().missing_by_stamp, 0u);
  EXPECT_EQ(report.snapshot().period, 0.0);
  feed(report, kWindow + 3, kWindow + 3);
  EXPECT_EQ(report.snapshot().stamp_gaps, 2u);
  EXPECT_EQ(report.snapshot().missing_by_stamp, 3u);
  EXPECT_NEAR(report.snapshot().period, 0.1, 1e-6);
  feed(report, kWindow + 4, 10 * kWindow);  // not counted again
  EXPECT_EQ(report.snapshot().missing_by_stamp, 3u);
}

TEST(InputReport, CountsEachScanMissingInAGapOfAFullWindow) {
  InputReport report;
  feed(report, 0, 100, {40, 60, 61, 62, 63});
  EXPECT_EQ(report.snapshot().received, 96u);
  EXPECT_EQ(report.snapshot().stamp_gaps, 2u);
  EXPECT_EQ(report.snapshot().missing_by_stamp, 5u);
}

TEST(InputReport, TheThresholdIsOneAndAHalfPeriods) {
  InputReport report;
  for (int k = 0; k <= kWindow; ++k) {
    report.on_cloud(k);  // exact in binary
  }
  double stamp = kWindow;
  report.on_cloud(stamp += 1.5);
  EXPECT_EQ(report.snapshot().stamp_gaps, 0u);
  report.on_cloud(stamp += 1.5625);
  EXPECT_EQ(report.snapshot().stamp_gaps, 1u);
  EXPECT_EQ(report.snapshot().missing_by_stamp, 1u);
  report.on_cloud(stamp += 2.4375);  // rounds to 2
  EXPECT_EQ(report.snapshot().missing_by_stamp, 2u);
}

TEST(InputReport, CountsRandomLossExactlyAlsoWithJitter) {
  for (const size_t num_lost : {9u, 76u}) {
    for (const double jitter : {0.0, 0.01}) {
      for (unsigned seed = 0; seed < 20; ++seed) {
        std::mt19937 rng(seed);
        std::set<int> lost;
        while (lost.size() < num_lost) {
          lost.insert(1 + static_cast<int>(rng() % 599));  // not the first or the last
        }
        InputReport report;
        for (int k = 0; k <= 600; ++k) {
          const double noise = jitter * (static_cast<double>(rng() % 2001) / 1000.0 - 1.0);
          if (lost.count(k) == 0) {
            report.on_cloud(kEpoch + 0.1 * k + noise);
          }
        }
        EXPECT_EQ(report.snapshot().missing_by_stamp, num_lost) << jitter << " " << seed;
        EXPECT_EQ(report.snapshot().received, 601 - num_lost);
      }
    }
  }
}

TEST(InputReport, SeesNothingBeforeTheFirstAndAfterTheLastCloud) {
  InputReport report;
  feed(report, 7, 90);  // 0..6 and 91.. never arrived
  EXPECT_EQ(report.snapshot().received, 84u);
  EXPECT_EQ(report.snapshot().missing_by_stamp, 0u);
  EXPECT_DOUBLE_EQ(report.snapshot().first_stamp, kEpoch + 0.7);
}

TEST(InputReport, FollowsASourceThatChangesItsRate) {
  InputReport report;
  feed(report, 0, 50);
  double stamp = kEpoch + 5.0;
  for (int k = 0; k < 200; ++k) {
    report.on_cloud(stamp += 0.2);
  }
  // Until the median is the new period: half of the window and one
  EXPECT_EQ(report.snapshot().missing_by_stamp, InputReport::kWindow / 2 + 1);
  EXPECT_NEAR(report.snapshot().period, 0.2, 1e-6);
  for (int k = 0; k < 200; ++k) {
    report.on_cloud(stamp += 0.1);  // faster: nothing is missing
  }
  EXPECT_EQ(report.snapshot().missing_by_stamp, InputReport::kWindow / 2 + 1);
  EXPECT_NEAR(report.snapshot().period, 0.1, 1e-6);
}

TEST(InputReport, DoesNotSeeASourceThatLosesEverySecondScan) {
  InputReport report;
  for (int k = 0; k < 200; k += 2) {
    feed(report, k, k);
  }
  EXPECT_EQ(report.snapshot().missing_by_stamp, 0u);  // a limit, not a feature
}

TEST(InputReport, ADuplicateStampIsOnlyReceived) {
  InputReport report;
  for (int k = 0; k <= 60; ++k) {
    for (int copy = 0; copy < 3; ++copy) {
      feed(report, k, k, {45});
    }
  }
  EXPECT_EQ(report.snapshot().received, 180u);
  EXPECT_EQ(report.snapshot().missing_by_stamp, 1u);
  EXPECT_NEAR(report.snapshot().period, 0.1, 1e-6);
}

TEST(InputReport, AStampThatGoesBackStartsTheWindowAfreshAndKeepsTheCounts) {
  InputReport report;
  feed(report, 0, 60, {30});
  feed(report, 10, 10 + kWindow - 1);  // kWindow - 1 periods from the cloud that went back
  auto s = report.snapshot();
  EXPECT_EQ(s.missing_by_stamp, 1u);
  EXPECT_EQ(s.period, 0.0);
  EXPECT_EQ(s.message, "too few point clouds in a row to know the period");
  EXPECT_DOUBLE_EQ(s.first_stamp, kEpoch);  // of the activation
  feed(report, 10 + kWindow, 100, {80, 81});
  s = report.snapshot();
  EXPECT_EQ(s.stamp_gaps, 2u);
  EXPECT_EQ(s.missing_by_stamp, 3u);
}

TEST(InputReport, AnAdjacentSwapCountsTwoScansThatDidArrive) {
  InputReport report;
  feed(report, 0, 49);
  feed(report, 51, 51);
  feed(report, 50, 50);  // late: a step back
  feed(report, 52, 100);
  EXPECT_EQ(report.snapshot().received, 101u);
  EXPECT_EQ(report.snapshot().stamp_gaps, 2u);  // a limit, not a feature
  EXPECT_EQ(report.snapshot().missing_by_stamp, 2u);
}

TEST(InputReport, AClockThatJumpsForwardIsOneGapWithManyScans) {
  InputReport report;
  feed(report, 0, 50);
  feed(report, 36050, 36100);  // an hour on: the stamps cannot tell this from an outage
  EXPECT_EQ(report.snapshot().stamp_gaps, 1u);
  EXPECT_EQ(report.snapshot().missing_by_stamp, 35999u);
}

TEST(InputReport, AWrapOfTheHeaderSecondsIsAStepBack) {
  InputReport report;
  for (int k = -50; k < 0; ++k) {
    report.on_cloud(2147483648.0 + 0.1 * k);
  }
  for (int k = 0; k < 50; ++k) {
    report.on_cloud(-2147483648.0 + 0.1 * k);
  }
  EXPECT_EQ(report.snapshot().received, 100u);
  EXPECT_EQ(report.snapshot().missing_by_stamp, 0u);
  // The other way round: the largest gap of two header stamps does not overflow the count
  for (int k = 0; k <= 2 * kWindow; ++k) {
    report.on_cloud(-2147483000.0 + k / 1024.0);  // exact in binary
  }
  const auto before = report.snapshot().missing_by_stamp;
  report.on_cloud(2147483647.0);
  EXPECT_EQ(
    report.snapshot().missing_by_stamp - before, 4294966647ULL * 1024 - 2 * kWindow - 1);
}

TEST(InputReport, IsDueAtOnceAndThenEveryPeriodAndActivationForgets) {
  InputReport report;
  EXPECT_TRUE(report.due(5 * kSec, 1.0));
  report.mark_published(5 * kSec);
  EXPECT_FALSE(report.due(6 * kSec - 1, 1.0));
  report.on_cloud(1.0);
  EXPECT_FALSE(report.due(6 * kSec - 1, 1.0));  // a cloud alone does not make it due
  EXPECT_TRUE(report.due(6 * kSec, 1.0));
  EXPECT_TRUE(report.due(5 * kSec, 0.05));  // under the tick: every tick
  feed(report, 0, 50, {30});
  report.on_activate();
  EXPECT_TRUE(report.due(5 * kSec, 1.0));
  const auto s = report.snapshot();
  EXPECT_EQ(s.received, 0u);
  EXPECT_TRUE(std::isnan(s.first_stamp));
  EXPECT_EQ(s.stamp_gaps, 0u);
  EXPECT_EQ(s.missing_by_stamp, 0u);
  EXPECT_EQ(s.period, 0.0);
}
