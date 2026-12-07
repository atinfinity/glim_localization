// Copyright (c) 2026 atinfinity
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

// GyroBuffer pairs a frame with the gyro sample of its stamp, and refuses a sample that is too far
// away.
#include <gtest/gtest.h>

#include <cmath>

#include "glim_localization_ros2/gyro_buffer.hpp"

using glim_localization_ros2::GyroBuffer;

namespace
{
// 200 Hz samples from t0 for n samples; the gyro x value is the sample index.
GyroBuffer filled(double t0, int n)
{
  GyroBuffer buffer;
  for (int i = 0; i < n; i++) {
    buffer.add(t0 + i * 0.005, Eigen::Vector3d(i, 0.0, 0.0));
  }
  return buffer;
}
}  // namespace

TEST(GyroBuffer, ReturnsTheNearestSample) {
  const GyroBuffer buffer = filled(10.0, 100);
  Eigen::Vector3d g;
  ASSERT_TRUE(buffer.nearest(10.2, g));
  EXPECT_DOUBLE_EQ(g.x(), 40.0);
  ASSERT_TRUE(buffer.nearest(10.2012, g));  // between 40 and 41, nearer to 40
  EXPECT_DOUBLE_EQ(g.x(), 40.0);
  ASSERT_TRUE(buffer.nearest(10.2038, g));  // nearer to 41
  EXPECT_DOUBLE_EQ(g.x(), 41.0);
}

TEST(GyroBuffer, EmptyOrNonFiniteStampGivesNothing) {
  GyroBuffer empty;
  Eigen::Vector3d g;
  EXPECT_FALSE(empty.nearest(1.0, g));
  const GyroBuffer buffer = filled(10.0, 10);
  EXPECT_FALSE(buffer.nearest(std::nan(""), g));
}

// The window is counted back from the newest sample. A frame far from every sample, here ahead of
// the newest one or older than the window, must not get one of them.
TEST(GyroBuffer, RejectsAFrameFarFromEverySample) {
  // 10.000 to 11.995; the window keeps all of it
  const GyroBuffer buffer = filled(10.0, 400);
  Eigen::Vector3d g;
  EXPECT_FALSE(buffer.nearest(12.5, g));  // ahead of the newest sample
  EXPECT_FALSE(buffer.nearest(9.5, g));   // before the oldest
  ASSERT_TRUE(buffer.nearest(11.9, g));
  EXPECT_DOUBLE_EQ(g.x(), 380.0);
  ASSERT_TRUE(buffer.nearest(10.2, g));  // 1.8 s behind the newest: kept
  EXPECT_DOUBLE_EQ(g.x(), 40.0);
  EXPECT_EQ(buffer.size(), 400u);
}

TEST(GyroBuffer, ToleranceIsAboutTwoPeriodsOf100Hz) {
  GyroBuffer buffer;
  buffer.add(5.0, Eigen::Vector3d::Zero());
  Eigen::Vector3d g;
  EXPECT_TRUE(buffer.nearest(5.019, g));
  EXPECT_FALSE(buffer.nearest(5.021, g));
  EXPECT_TRUE(buffer.nearest(4.981, g));
  EXPECT_FALSE(buffer.nearest(4.979, g));
}

TEST(GyroBuffer, StampsGoingBackwardsStartAgain) {
  GyroBuffer buffer = filled(10.0, 100);
  buffer.add(2.0, Eigen::Vector3d(7.0, 0.0, 0.0));
  EXPECT_EQ(buffer.size(), 1u);
  Eigen::Vector3d g;
  ASSERT_TRUE(buffer.nearest(2.001, g));
  EXPECT_DOUBLE_EQ(g.x(), 7.0);
}

// 30 s of samples are kept, counted back from the newest: a frame served that late still finds its
// sample.
TEST(GyroBuffer, KeepsThirtySecondsBehindTheNewestSample) {
  GyroBuffer buffer;
  for (int i = 0; i <= 3500; ++i) {  // 100 Hz, 0.0 to 35.0 s; the stamps are exact in double
    buffer.add(i / 100.0, Eigen::Vector3d(i, 0.0, 0.0));
  }
  EXPECT_EQ(buffer.size(), 3001u);  // 5.00 to 35.00
  Eigen::Vector3d g;
  ASSERT_TRUE(buffer.nearest(5.0, g));
  EXPECT_DOUBLE_EQ(g.x(), 500.0);
  EXPECT_FALSE(buffer.nearest(4.5, g));
}

TEST(GyroBuffer, ASampleAtExactlyTheWindowEdgeIsKept) {
  GyroBuffer buffer;
  buffer.add(0.0, Eigen::Vector3d(1.0, 0.0, 0.0));
  buffer.add(30.0, Eigen::Vector3d(2.0, 0.0, 0.0));
  EXPECT_EQ(buffer.size(), 2u);
  buffer.add(30.5, Eigen::Vector3d(3.0, 0.0, 0.0));  // 0.0 is now older than newest - 30.0
  EXPECT_EQ(buffer.size(), 2u);
}
