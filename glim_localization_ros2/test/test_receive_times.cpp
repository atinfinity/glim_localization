// Copyright (c) 2026 atinfinity
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

// ReceiveTimes keeps the receipt time of each queued frame, bounded, and hands it to the
// publisher once.
#include <gtest/gtest.h>

#include "glim_localization_ros2/receive_times.hpp"

using glim_localization_ros2::ReceiveTimes;

TEST(ReceiveTimes, TakeReturnsTheRecordedTimeOfExactlyThatStamp) {
  ReceiveTimes times;
  times.record(100.0, 5'000'000'000);
  times.record(100.1, 5'100'000'000);
  EXPECT_FALSE(times.take(100.05).has_value());
  EXPECT_EQ(times.take(100.1), 5'100'000'000);
  EXPECT_FALSE(times.take(100.1).has_value()) << "an entry is taken once";
}

TEST(ReceiveTimes, TakeErasesEveryEntryUpToTheStampAndKeepsTheNewer) {
  ReceiveTimes times;
  for (int k = 0; k < 5; ++k) {
    times.record(10.0 + k, 1000 + k);
  }
  ASSERT_EQ(times.size(), 5u);
  EXPECT_EQ(times.take(12.0), 1002);
  EXPECT_EQ(times.size(), 2u);
  EXPECT_FALSE(times.take(10.0).has_value()) << "an older entry went with the one taken";
  EXPECT_FALSE(times.take(11.0).has_value());
  EXPECT_EQ(times.take(13.0), 1003);
  // Not found: the older entries are erased all the same
  EXPECT_FALSE(times.take(14.5).has_value());
  EXPECT_EQ(times.size(), 0u);
}

TEST(ReceiveTimes, IsBoundedAndDropsTheOldestFirst) {
  ReceiveTimes times;
  const size_t extra = 10;
  for (size_t k = 0; k < ReceiveTimes::kCapacity + extra; ++k) {
    times.record(static_cast<double>(k), static_cast<int64_t>(k));
  }
  EXPECT_EQ(times.size(), ReceiveTimes::kCapacity);
  // The first `extra` entries are gone, the newest one is there
  EXPECT_FALSE(times.take(static_cast<double>(extra - 1)).has_value());
  EXPECT_EQ(times.take(static_cast<double>(ReceiveTimes::kCapacity + extra - 1)),
    static_cast<int64_t>(ReceiveTimes::kCapacity + extra - 1));
}

TEST(ReceiveTimes, TheOldestEntryOfAFullMapIsTheOneErased) {
  ReceiveTimes times;
  for (size_t k = 0; k < ReceiveTimes::kCapacity; ++k) {
    times.record(1000.0 + static_cast<double>(k), static_cast<int64_t>(k));
  }
  times.record(1000.0 + static_cast<double>(ReceiveTimes::kCapacity), 7);
  EXPECT_EQ(times.size(), ReceiveTimes::kCapacity);
  // Entry 0 is gone; entry 1 is still there
  EXPECT_EQ(times.take(1001.0), 1);
}

TEST(ReceiveTimes, ClearForgetsEverything) {
  ReceiveTimes times;
  times.record(1.0, 1);
  times.clear();
  EXPECT_EQ(times.size(), 0u);
  EXPECT_FALSE(times.take(1.0).has_value());
}
