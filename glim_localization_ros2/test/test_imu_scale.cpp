// Copyright (c) 2026 atinfinity
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <gtest/gtest.h>

#include "glim_localization_ros2/imu_scale.hpp"

using glim_localization_ros2::detect_acc_scale;

// The same bounds as GlimROS: (7, 12) is m/s^2, (0.8, 1.2) is g, the rest is m/s^2 with a warning
TEST(ImuScale, DetectsTheUnitLikeGlimRos)
{
  bool unexpected = true;
  EXPECT_EQ(detect_acc_scale(9.81, unexpected), 1.0);
  EXPECT_FALSE(unexpected);
  EXPECT_EQ(detect_acc_scale(1.0, unexpected), 9.80665);
  EXPECT_FALSE(unexpected);
  EXPECT_EQ(detect_acc_scale(7.1, unexpected), 1.0);
  EXPECT_FALSE(unexpected);
  EXPECT_EQ(detect_acc_scale(11.9, unexpected), 1.0);
  EXPECT_FALSE(unexpected);
  EXPECT_EQ(detect_acc_scale(0.81, unexpected), 9.80665);
  EXPECT_FALSE(unexpected);
  EXPECT_EQ(detect_acc_scale(1.19, unexpected), 9.80665);
  EXPECT_FALSE(unexpected);
}

TEST(ImuScale, TheBoundsAndOtherNormsAreUnexpected)
{
  for (const double norm : {0.0, 0.5, 0.8, 1.2, 3.0, 7.0, 12.0, 100.0}) {
    bool unexpected = false;
    EXPECT_EQ(detect_acc_scale(norm, unexpected), 1.0) << norm;
    EXPECT_TRUE(unexpected) << norm;
  }
}
