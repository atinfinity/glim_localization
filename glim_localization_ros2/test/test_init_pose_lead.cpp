// Copyright (c) 2026 atinfinity
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

// InitPoseLeadGuard: the R1 check of an /initialpose stamp against the received IMU data.
// Plain C++; the guard has no input from the odometry, which is what keeps a correctly stamped
// pose from being clamped when the odometry runs behind the input.
#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "glim_localization_ros2/init_pose_lead.hpp"

using glim_localization_ros2::InitPoseLeadGuard;
using glim_localization_ros2::kDefaultMaxInitPoseLead;
using glim_localization_ros2::sanitize_max_init_pose_lead;

namespace
{
constexpr int64_t kSecond = 1000000000LL;
constexpr double kStart = 1.7e9;  // a bag stamp, so doubles have their epoch-scale resolution

Eigen::Isometry3d pose(double x)
{
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.translation().x() = x;
  return T;
}
}  // namespace

TEST(InitPoseLead, DefaultIsSixtySeconds) {
  EXPECT_EQ(kDefaultMaxInitPoseLead, 60.0);
}

TEST(InitPoseLead, SanitizeKeepsFiniteNonNegativeValues) {
  EXPECT_EQ(sanitize_max_init_pose_lead(0.0), 0.0);
  EXPECT_EQ(sanitize_max_init_pose_lead(3.0), 3.0);
  EXPECT_EQ(sanitize_max_init_pose_lead(std::nan("")), 60.0);
  EXPECT_EQ(sanitize_max_init_pose_lead(std::numeric_limits<double>::infinity()), 60.0);
  EXPECT_EQ(sanitize_max_init_pose_lead(-1.0), 60.0);
}

TEST(InitPoseLead, ClampsAPoseFarAheadOfAFreshReference) {
  InitPoseLeadGuard guard(60.0);
  EXPECT_FALSE(guard.on_imu(kStart, 0).has_value());
  const auto decision = guard.on_pose(kStart + 61.0, pose(1.0), kSecond / 2);
  EXPECT_EQ(decision.stamp, 0.0);
  ASSERT_TRUE(decision.ahead_by.has_value());
  EXPECT_NEAR(*decision.ahead_by, 61.0, 1e-5);
  EXPECT_FALSE(decision.deferred);
}

TEST(InitPoseLead, KeepsAPoseWithinTheLeadBehindOrUnstamped) {
  InitPoseLeadGuard guard(60.0);
  guard.on_imu(kStart, 0);
  // Exactly the limit stays
  auto decision = guard.on_pose(kStart + 60.0, pose(1.0), 0);
  EXPECT_EQ(decision.stamp, kStart + 60.0);
  EXPECT_FALSE(decision.ahead_by.has_value());
  // Behind the data
  decision = guard.on_pose(kStart - 30.0, pose(1.0), 0);
  EXPECT_EQ(decision.stamp, kStart - 30.0);
  EXPECT_FALSE(decision.ahead_by.has_value());
  // Unstamped, and not finite
  for (const double stamp : {0.0, -5.0, std::nan(""), std::numeric_limits<double>::infinity()}) {
    decision = guard.on_pose(stamp, pose(1.0), 0);
    if (std::isnan(stamp)) {
      EXPECT_TRUE(std::isnan(decision.stamp));
    } else {
      EXPECT_EQ(decision.stamp, stamp);
    }
    EXPECT_FALSE(decision.ahead_by.has_value());
    EXPECT_FALSE(decision.deferred);
  }
}

// The guard has no input from the odometry. A pose that is ahead of what the odometry has consumed
// but behind the received data (an odometry with a backlog) is kept: only the received IMU counts.
TEST(InitPoseLead, ABacklogOfTheOdometryDoesNotClampACorrectPose) {
  InitPoseLeadGuard guard(60.0);
  // The extension has received data up to t + 40 s, while the odometry may be 30 s behind it
  guard.on_imu(kStart + 40.0, 0);
  const auto decision = guard.on_pose(kStart + 5.0, pose(1.0), 0);
  EXPECT_EQ(decision.stamp, kStart + 5.0);
  EXPECT_FALSE(decision.ahead_by.has_value());
  EXPECT_FALSE(decision.deferred);
}

TEST(InitPoseLead, PoseWithoutReferenceIsDeferredAndReissuedAtTheNextSample) {
  InitPoseLeadGuard guard(60.0);
  const auto decision = guard.on_pose(kStart + 1e9, pose(2.0), 0);
  EXPECT_EQ(decision.stamp, kStart + 1e9);
  EXPECT_FALSE(decision.ahead_by.has_value());
  EXPECT_TRUE(decision.deferred);

  const auto reissue = guard.on_imu(kStart, kSecond / 10);
  ASSERT_TRUE(reissue.has_value());
  EXPECT_TRUE(reissue->T_map_imu.isApprox(pose(2.0)));
  EXPECT_NEAR(reissue->ahead_by, 1e9, 1e-3);
  // Once only
  EXPECT_FALSE(guard.on_imu(kStart + 0.005, kSecond / 5).has_value());
}

TEST(InitPoseLead, DeferredPoseThatIsNotAheadIsNotReissued) {
  InitPoseLeadGuard guard(60.0);
  EXPECT_TRUE(guard.on_pose(kStart + 5.0, pose(2.0), 0).deferred);
  EXPECT_FALSE(guard.on_imu(kStart, kSecond / 10).has_value());
  // and it was dropped: a later sample far behind it does not bring it back
  EXPECT_FALSE(guard.on_imu(kStart - 1000.0, kSecond / 5).has_value());
}

// A reference that is older than 1 s of steady time is not used, for example the end of a previous
// run or a pause: neither a near nor a far pose is clamped, and the next sample decides.
TEST(InitPoseLead, StaleReferenceDefersEveryPose) {
  InitPoseLeadGuard guard(60.0);
  guard.on_imu(100.0, 0);
  const int64_t later = 2 * kSecond;
  auto near = guard.on_pose(5.0, pose(1.0), later);
  EXPECT_EQ(near.stamp, 5.0);
  EXPECT_TRUE(near.deferred);
  EXPECT_FALSE(near.ahead_by.has_value());
  // The next sample is at 1 s (a bag played again): the near pose is not ahead of it
  EXPECT_FALSE(guard.on_imu(1.0, later + kSecond / 100).has_value());

  // A far pose, with the reference gone stale again
  const int64_t much_later = later + 3 * kSecond;
  auto far = guard.on_pose(500.0, pose(3.0), much_later);
  EXPECT_EQ(far.stamp, 500.0);
  EXPECT_TRUE(far.deferred);
  EXPECT_FALSE(far.ahead_by.has_value());
  const auto reissue = guard.on_imu(1.0, much_later + kSecond / 100);
  ASSERT_TRUE(reissue.has_value());
  EXPECT_TRUE(reissue->T_map_imu.isApprox(pose(3.0)));
  EXPECT_NEAR(reissue->ahead_by, 499.0, 1e-9);
}

TEST(InitPoseLead, ReferenceIsFreshForExactlyOneSecond) {
  InitPoseLeadGuard guard(60.0);
  guard.on_imu(kStart, 0);
  EXPECT_FALSE(guard.on_pose(kStart + 100.0, pose(1.0), kSecond).deferred);
  EXPECT_TRUE(guard.on_pose(kStart + 100.0, pose(1.0), kSecond + 1).deferred);
}

TEST(InitPoseLead, TheReferenceFollowsTheNewestSampleAlsoWhenItIsEarlier) {
  InitPoseLeadGuard guard(60.0);
  guard.on_imu(kStart + 1000.0, 0);
  guard.on_imu(kStart, kSecond / 10);  // the bag started again
  const auto decision = guard.on_pose(kStart + 100.0, pose(1.0), kSecond / 5);
  EXPECT_EQ(decision.stamp, 0.0);
  EXPECT_TRUE(decision.ahead_by.has_value());
}

TEST(InitPoseLead, NonFiniteSampleIsIgnored) {
  InitPoseLeadGuard guard(60.0);
  EXPECT_FALSE(guard.on_imu(std::nan(""), 0).has_value());
  // still no reference
  EXPECT_TRUE(guard.on_pose(kStart + 100.0, pose(1.0), 0).deferred);
}

TEST(InitPoseLead, ASecondPoseReplacesTheDeferredOne) {
  InitPoseLeadGuard guard(60.0);
  EXPECT_TRUE(guard.on_pose(kStart + 1e6, pose(1.0), 0).deferred);
  EXPECT_TRUE(guard.on_pose(kStart + 2e6, pose(2.0), 1).deferred);
  const auto reissue = guard.on_imu(kStart, 2);
  ASSERT_TRUE(reissue.has_value());
  EXPECT_TRUE(reissue->T_map_imu.isApprox(pose(2.0)));
  EXPECT_FALSE(guard.on_imu(kStart + 0.01, 3).has_value());
}

// An unstamped pose is decided at once and applies at the next frame; it supersedes an older
// deferred pose in the core. The guard must not bring the older one back at the next sample.
TEST(InitPoseLead, AnUnstampedPoseDropsAnOlderDeferredOne) {
  InitPoseLeadGuard guard(60.0);
  ASSERT_TRUE(guard.on_pose(kStart + 1e9, pose(1.0), 0).deferred);
  const auto decision = guard.on_pose(0.0, pose(9.0), 1);
  EXPECT_EQ(decision.stamp, 0.0);
  EXPECT_FALSE(decision.deferred);
  EXPECT_FALSE(guard.on_imu(kStart, 2).has_value());
}

// The same when the newer pose is decided with a fresh reference: the sample that made the
// reference fresh has already settled the older pose (re-issued it or found it fine), so nothing
// is left to come back later.
// This documents the behaviour; none of the mutations of the guard that were tried fails it.
TEST(InitPoseLead, ADecidedPoseLeavesNothingDeferred) {
  InitPoseLeadGuard guard(60.0);
  ASSERT_TRUE(guard.on_pose(kStart + 1e9, pose(1.0), 0).deferred);
  ASSERT_TRUE(guard.on_imu(kStart, 1).has_value());
  const auto decision = guard.on_pose(kStart + 5.0, pose(9.0), 2);
  EXPECT_FALSE(decision.deferred);
  EXPECT_FALSE(guard.on_imu(kStart + 0.005, 3).has_value());
}

// Each sample refreshes the age of the reference, not only the first one
TEST(InitPoseLead, EachSampleRefreshesTheReference) {
  InitPoseLeadGuard guard(60.0);
  guard.on_imu(0.0, 0);
  guard.on_imu(2.0, kSecond * 9 / 10);
  const auto decision = guard.on_pose(2.5, pose(1.0), kSecond * 3 / 2);
  EXPECT_FALSE(decision.deferred);
  EXPECT_EQ(decision.stamp, 2.5);
}

// 1 us of tolerance on the limit, for a pose and for a held pose
TEST(InitPoseLead, TheLimitHasAMicrosecondOfTolerance) {
  InitPoseLeadGuard guard(60.0);
  guard.on_imu(100.0, 0);
  EXPECT_FALSE(guard.on_pose(160.0 + 5e-7, pose(1.0), 0).ahead_by.has_value());
  EXPECT_TRUE(guard.on_pose(160.0 + 2e-6, pose(1.0), 0).ahead_by.has_value());

  InitPoseLeadGuard held(60.0);
  ASSERT_TRUE(held.on_pose(160.0 + 5e-7, pose(1.0), 0).deferred);
  EXPECT_FALSE(held.on_imu(100.0, 1).has_value());
  // the reference is stale again 3 s later
  ASSERT_TRUE(held.on_pose(160.0 + 2e-6, pose(1.0), 3 * kSecond).deferred);
  EXPECT_TRUE(held.on_imu(100.0, 3 * kSecond + 1).has_value());
}

// The re-issue threshold is the same as for a pose: not at the limit, yes just beyond it
TEST(InitPoseLead, ReissueThreshold) {
  InitPoseLeadGuard guard(60.0);
  ASSERT_TRUE(guard.on_pose(160.0, pose(1.0), 0).deferred);
  EXPECT_FALSE(guard.on_imu(100.0, 1).has_value());
  ASSERT_TRUE(guard.on_pose(160.001, pose(1.0), 3 * kSecond).deferred);
  const auto reissue = guard.on_imu(100.0, 3 * kSecond + 1);
  ASSERT_TRUE(reissue.has_value());
  EXPECT_NEAR(reissue->ahead_by, 60.001, 1e-6);
}

// The constructor sanitizes the lead: not finite or negative gives 60, 0 is kept
TEST(InitPoseLead, ConstructorSanitizesTheLead) {
  for (const double bad : {std::nan(""), -1.0, std::numeric_limits<double>::infinity()}) {
    InitPoseLeadGuard guard(bad);
    guard.on_imu(0.0, 0);
    EXPECT_FALSE(guard.on_pose(60.0, pose(1.0), 0).ahead_by.has_value());
    EXPECT_TRUE(guard.on_pose(61.0, pose(1.0), 0).ahead_by.has_value());
  }
  InitPoseLeadGuard zero(0.0);
  zero.on_imu(0.0, 0);
  EXPECT_FALSE(zero.on_pose(1e-7, pose(1.0), 0).ahead_by.has_value());
  EXPECT_TRUE(zero.on_pose(1e-3, pose(1.0), 0).ahead_by.has_value());
}
