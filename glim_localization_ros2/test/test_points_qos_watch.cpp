// Copyright (c) 2026 atinfinity
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

// When the R2 node warns that its point cloud subscription receives nothing (#167). No ROS.
#include <gtest/gtest.h>

#include "glim_localization_ros2/points_qos_watch.hpp"

using glim_localization_ros2::PointsQosWatch;

TEST(PointsQosWatch, ReliableSubscriptionAndBestEffortPublisherWarnOnce) {
  PointsQosWatch watch(5.0);
  const auto first = watch.update(0.0, true, 1, 1, false);
  EXPECT_TRUE(first.warn_mismatch);
  EXPECT_FALSE(first.warn_no_cloud);
  EXPECT_FALSE(first.done);
  for (double t = 1.0; t < 20.0; t += 1.0) {
    const auto r = watch.update(t, true, 1, 1, false);
    EXPECT_FALSE(r.warn_mismatch) << t;
    // the mismatch already explains why nothing comes
    EXPECT_FALSE(r.warn_no_cloud) << t;
  }
}

TEST(PointsQosWatch, BestEffortSubscriptionMatchesEveryPublisher) {
  PointsQosWatch watch(5.0);
  EXPECT_FALSE(watch.update(0.0, false, 2, 1, false).warn_mismatch);
  EXPECT_FALSE(watch.update(1.0, false, 2, 2, false).warn_mismatch);
}

TEST(PointsQosWatch, ReliablePublishersMatchAReliableSubscription) {
  PointsQosWatch watch(5.0);
  EXPECT_FALSE(watch.update(0.0, true, 2, 0, false).warn_mismatch);
}

TEST(PointsQosWatch, NoCloudWarnsOnceAfterThePublisherAppeared) {
  PointsQosWatch watch(5.0);
  // No publisher: nothing to expect yet, however long
  EXPECT_FALSE(watch.update(0.0, false, 0, 0, false).warn_no_cloud);
  EXPECT_FALSE(watch.update(100.0, false, 0, 0, false).warn_no_cloud);
  // The clock starts when the publisher appears
  EXPECT_FALSE(watch.update(101.0, false, 1, 0, false).warn_no_cloud);
  EXPECT_FALSE(watch.update(105.9, false, 1, 0, false).warn_no_cloud);
  EXPECT_TRUE(watch.update(106.0, false, 1, 0, false).warn_no_cloud);
  EXPECT_FALSE(watch.update(107.0, false, 1, 0, false).warn_no_cloud);
  EXPECT_FALSE(watch.update(200.0, false, 1, 0, false).warn_no_cloud);
}

TEST(PointsQosWatch, ThePublisherLeavingRestartsTheClock) {
  PointsQosWatch watch(5.0);
  watch.update(0.0, false, 1, 0, false);
  watch.update(4.0, false, 0, 0, false);
  EXPECT_FALSE(watch.update(6.0, false, 1, 0, false).warn_no_cloud);
  EXPECT_FALSE(watch.update(10.9, false, 1, 0, false).warn_no_cloud);
  EXPECT_TRUE(watch.update(11.0, false, 1, 0, false).warn_no_cloud);
}

TEST(PointsQosWatch, ACloudEndsTheWatch) {
  PointsQosWatch watch(5.0);
  watch.update(0.0, true, 1, 0, false);
  const auto r = watch.update(10.0, true, 1, 1, true);
  EXPECT_TRUE(r.done);
  EXPECT_FALSE(r.warn_mismatch);
  EXPECT_FALSE(r.warn_no_cloud);
}

TEST(PointsQosWatch, ABestEffortPublisherJoiningLaterIsReported) {
  PointsQosWatch watch(5.0);
  EXPECT_FALSE(watch.update(0.0, true, 1, 0, false).warn_mismatch);
  EXPECT_TRUE(watch.update(2.0, true, 2, 1, false).warn_mismatch);
  // and the silence after it is not reported a second time
  EXPECT_FALSE(watch.update(10.0, true, 2, 1, false).warn_no_cloud);
}
