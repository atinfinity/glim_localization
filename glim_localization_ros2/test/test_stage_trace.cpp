// Copyright (c) 2026 atinfinity
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

// StageTrace, the opt-in per-frame timestamps of the R2 node: off by default, one row per frame
// joined from the callback thread and the odometry thread, the CSV written at stop. Synthetic
// times only.
#include <gtest/gtest.h>
#include <unistd.h>

#include <atomic>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "glim_localization_ros2/stage_trace.hpp"

using glim_localization_ros2::StageMark;
using glim_localization_ros2::StageRow;
using glim_localization_ros2::StageTrace;

namespace
{

std::string temp_path(const char * name)
{
  return (std::filesystem::temp_directory_path() / (std::string("stage_trace_") +
         std::to_string(::getpid()) + "_" + name)).string();
}

std::vector<std::string> split(const std::string & line)
{
  std::vector<std::string> fields;
  std::stringstream ss(line);
  std::string field;
  while (std::getline(ss, field, ',')) {
    fields.push_back(field);
  }
  if (!line.empty() && line.back() == ',') {
    fields.emplace_back();
  }
  return fields;
}

}  // namespace

TEST(StageTrace, OffWithoutTheVariable) {
  // Off is a null pointer, so a call site has nothing to mark and no file can appear
  const std::string path = temp_path("off.csv");
  std::filesystem::remove(path);
  EXPECT_EQ(StageTrace::from_env_value(nullptr), nullptr);
  EXPECT_EQ(StageTrace::from_env_value(""), nullptr);
  EXPECT_FALSE(std::filesystem::exists(path));
  // On: the marks touch no file until write()
  const auto on = StageTrace::from_env_value(path.c_str());
  ASSERT_NE(on, nullptr);
  EXPECT_EQ(on->path(), path);
  on->begin(1.0, 1, 2);
  on->preprocessed(1.0, 1.1);
  on->status(1.0, 0.01, 0.012);
  on->mark(1.0, StageMark::LAST);
  EXPECT_FALSE(std::filesystem::exists(path));
  ASSERT_TRUE(on->write());
  EXPECT_TRUE(std::filesystem::exists(path));
  std::filesystem::remove(path);
}

TEST(StageTrace, ARowThatNeverGetsItsImuSampleDoesNotPinTheScan) {
  StageTrace trace("unused");
  // The first frame's scan end is far ahead of any IMU sample (a clock that stepped back)
  trace.begin(0.0, 1, 2);
  trace.preprocessed(0.0, 1e9);
  const size_t kFrames = StageTrace::kSearchDepth + 50;
  for (size_t k = 1; k <= kFrames; ++k) {
    trace.begin(static_cast<double>(k), 1, 2);
    trace.preprocessed(static_cast<double>(k), static_cast<double>(k) + 0.1);
  }
  // A sample that closes every frame: the old rows beyond the newest kSearchDepth are not scanned
  trace.on_imu(static_cast<double>(kFrames) + 1.0, 777);
  const auto rows = trace.rows();
  EXPECT_EQ(rows[0].t5_imu, StageRow::kUnset);
  EXPECT_EQ(rows[1].t5_imu, StageRow::kUnset) << "outside the window";
  EXPECT_EQ(rows.back().t5_imu, 777) << "the newest frames still close";
  EXPECT_EQ(rows[rows.size() - StageTrace::kSearchDepth].t5_imu, 777);
}

TEST(StageTrace, OneFrameJoinsTheMarksOfBothThreads) {
  StageTrace trace("unused");
  trace.begin(10.0, 100, 150);
  trace.preprocessed(10.0, 10.1, 400);
  trace.state(10.0, 0.012, 0.013, 850);
  trace.mark(10.0, StageMark::POSE, 870);
  trace.status(10.0, 0.012, 0.015, 900);
  trace.mark(10.0, StageMark::LAST, 990);
  const auto rows = trace.rows();
  ASSERT_EQ(rows.size(), 1u);
  EXPECT_EQ(rows[0].stamp, 10.0);
  EXPECT_EQ(rows[0].scan_end, 10.1);
  EXPECT_EQ(rows[0].t1_in, 100);
  EXPECT_EQ(rows[0].t2_convert, 150);
  EXPECT_EQ(rows[0].t3_pre, 400);
  EXPECT_EQ(rows[0].t7_state, 850);
  EXPECT_EQ(rows[0].t8_status, 900);
  EXPECT_EQ(rows[0].t9_pose, 870);
  EXPECT_EQ(rows[0].t11_last, 990);
  EXPECT_DOUBLE_EQ(rows[0].processing_time, 0.012);
  EXPECT_DOUBLE_EQ(rows[0].finish_time, 0.015);
  EXPECT_DOUBLE_EQ(rows[0].state_time, 0.013);
  EXPECT_EQ(rows[0].t5_imu, StageRow::kUnset) << "no IMU sample yet";
}

TEST(StageTrace, ImuWaitEndsAtTheFirstSampleAtOrAfterTheScanEnd) {
  StageTrace trace("unused");
  trace.begin(10.0, 1, 2);
  trace.preprocessed(10.0, 10.1, 3);
  trace.on_imu(10.05, 500);
  EXPECT_EQ(trace.rows()[0].t5_imu, StageRow::kUnset) << "a sample before the scan end";
  trace.on_imu(10.1, 600);
  EXPECT_EQ(trace.rows()[0].t5_imu, 600) << "at the scan end counts";
  trace.on_imu(10.2, 700);
  EXPECT_EQ(trace.rows()[0].t5_imu, 600) << "the first sample stays";
}

TEST(StageTrace, ImuAlreadyPastTheScanEndGivesTheTimeOfThatSample) {
  StageTrace trace("unused");
  trace.on_imu(11.0, 50);
  trace.begin(10.0, 1, 2);
  trace.preprocessed(10.0, 10.1, 300);
  EXPECT_EQ(trace.rows()[0].t5_imu, 50) << "before t3: the wait is zero";
}

TEST(StageTrace, EachFrameTakesItsOwnImuSample) {
  StageTrace trace("unused");
  trace.begin(1.0, 1, 2);
  trace.preprocessed(1.0, 1.1, 3);
  trace.begin(1.1, 4, 5);
  trace.preprocessed(1.1, 1.2, 6);
  trace.on_imu(1.1, 100);  // closes frame 1 only
  trace.on_imu(1.25, 200);  // and frame 2
  const auto rows = trace.rows();
  EXPECT_EQ(rows[0].t5_imu, 100);
  EXPECT_EQ(rows[1].t5_imu, 200);
}

TEST(StageTrace, AMarkWithoutItsRowIsCountedNotInvented) {
  StageTrace trace("unused");
  trace.begin(1.0, 1, 2);
  trace.status(2.0, 0.01, 0.01, 10);
  trace.mark(2.0, StageMark::POSE, 11);
  EXPECT_EQ(trace.rows().size(), 1u);
  EXPECT_EQ(trace.rows()[0].t8_status, StageRow::kUnset);
  EXPECT_EQ(trace.missed(), 2u);
}

TEST(StageTrace, MarksFindTheirFrameOnlyAmongTheNewestRows) {
  StageTrace trace("unused");
  for (size_t k = 0; k <= StageTrace::kSearchDepth; ++k) {
    trace.begin(static_cast<double>(k), 1, 2);
  }
  // The newest kSearchDepth rows are searched: the oldest of the kSearchDepth + 1 is out of reach
  trace.status(0.0, 0.01, 0.01, 10);
  EXPECT_EQ(trace.missed(), 1u);
  trace.status(1.0, 0.01, 0.01, 10);
  EXPECT_EQ(trace.rows()[1].t8_status, 10);
}

TEST(StageTrace, PastTheCapacityFramesAreCountedAndNotTraced) {
  StageTrace trace("unused", 2);
  trace.begin(1.0, 1, 2);
  trace.begin(2.0, 1, 2);
  trace.begin(3.0, 1, 2);
  EXPECT_EQ(trace.rows().size(), 2u);
  EXPECT_EQ(trace.dropped(), 1u);
  // The marks of the dropped frame are not real misses; a stamp that was never begun is
  trace.status(3.0, 0.01, 0.01, 10);
  trace.mark(3.0, StageMark::POSE, 11);
  EXPECT_EQ(trace.capped_marks(), 2u);
  EXPECT_EQ(trace.missed(), 0u);
  trace.status(0.5, 0.01, 0.01, 10);
  EXPECT_EQ(trace.missed(), 1u);
}

TEST(StageTrace, CsvHasTheHeaderAndEmptyFieldsForUnsetMarks) {
  const std::string path = temp_path("csv.csv");
  StageTrace trace(path);
  trace.begin(10.5, 100, 150);
  trace.preprocessed(10.5, 10.6, 400);
  trace.state(10.5, 0.02, 0.021, 850);
  trace.status(10.5, 0.02, 0.025, 900);
  trace.mark(10.5, StageMark::POSE, 950);  // no t11, no t5
  trace.preprocess_steps(10.5, 200, 300, 350);
  std::string error;
  ASSERT_TRUE(trace.write(&error)) << error;

  std::ifstream in(path);
  std::string line;
  ASSERT_TRUE(std::getline(in, line));
  EXPECT_EQ(line, StageTrace::header());
  const auto columns = split(line);
  ASSERT_EQ(columns.size(), 16u);
  EXPECT_EQ(columns[10], "finish_time_s");
  // Appended (#325), so that a reader of the first eleven columns is unchanged
  EXPECT_EQ(columns[11], "t7_state_ns");
  EXPECT_EQ(columns[12], "state_time_s");
  // Appended (#324): the steps of the preprocessing, between t2 and t3
  EXPECT_EQ(columns[13], "t3a_begin_ns");
  EXPECT_EQ(columns[14], "t3b_downsampled_ns");
  EXPECT_EQ(columns[15], "t3c_filtered_ns");
  ASSERT_TRUE(std::getline(in, line));
  const auto f = split(line);
  ASSERT_EQ(f.size(), columns.size());
  EXPECT_DOUBLE_EQ(std::stod(f[0]), 10.5);
  EXPECT_DOUBLE_EQ(std::stod(f[1]), 10.6);
  EXPECT_EQ(f[2], "100");
  EXPECT_EQ(f[3], "150");
  EXPECT_EQ(f[4], "400");
  EXPECT_EQ(f[5], "") << "t5";
  EXPECT_EQ(f[6], "900");
  EXPECT_EQ(f[7], "950");
  EXPECT_EQ(f[8], "") << "t11";
  EXPECT_DOUBLE_EQ(std::stod(f[9]), 0.02);
  EXPECT_DOUBLE_EQ(std::stod(f[10]), 0.025);
  EXPECT_EQ(f[11], "850");
  EXPECT_DOUBLE_EQ(std::stod(f[12]), 0.021);
  EXPECT_EQ(f[13], "200");
  EXPECT_EQ(f[14], "300");
  EXPECT_EQ(f[15], "350");
  EXPECT_FALSE(std::getline(in, line)) << "one row, one line";
  std::filesystem::remove(path);
}

TEST(StageTrace, CsvLeavesTheStateFieldsEmptyWithoutAState) {
  const std::string path = temp_path("no_state.csv");
  StageTrace trace(path);
  trace.begin(1.0, 100, 150);
  trace.status(1.0, 0.02, 0.025, 900);
  ASSERT_TRUE(trace.write());
  std::ifstream in(path);
  std::string line;
  ASSERT_TRUE(std::getline(in, line));
  ASSERT_TRUE(std::getline(in, line));
  const auto f = split(line);
  ASSERT_EQ(f.size(), 16u);
  EXPECT_EQ(f[11], "") << "t7";
  EXPECT_EQ(f[12], "") << "state_time";
  EXPECT_EQ(f[13], "") << "t3a";
  EXPECT_EQ(f[14], "") << "t3b";
  EXPECT_EQ(f[15], "") << "t3c";
  std::filesystem::remove(path);
}

TEST(StageTrace, PreprocessStepsJoinTheRowAndKeepAnUnsetStepEmpty) {
  const std::string path = temp_path("steps.csv");
  StageTrace trace(path);
  trace.begin(2.0, 100, 150);
  trace.preprocessed(2.0, 2.1, 400);
  // A callback that did not fire leaves its step unset (the node resets the probe per frame)
  trace.preprocess_steps(2.0, 200, StageRow::kUnset, 350);
  trace.preprocess_steps(9.0, 1, 2, 3);  // no row: a miss, as for the other marks
  EXPECT_EQ(trace.missed(), 1u);
  const auto rows = trace.rows();
  ASSERT_EQ(rows.size(), 1u);
  EXPECT_EQ(rows[0].t3a_begin, 200);
  EXPECT_EQ(rows[0].t3b_downsampled, StageRow::kUnset);
  EXPECT_EQ(rows[0].t3c_filtered, 350);
  EXPECT_EQ(rows[0].t3_pre, 400) << "the steps do not move t3";
  ASSERT_TRUE(trace.write());
  std::ifstream in(path);
  std::string line;
  ASSERT_TRUE(std::getline(in, line));
  ASSERT_TRUE(std::getline(in, line));
  const auto f = split(line);
  ASSERT_EQ(f.size(), 16u);
  EXPECT_EQ(f[13], "200");
  EXPECT_EQ(f[14], "") << "t3b";
  EXPECT_EQ(f[15], "350");
  std::filesystem::remove(path);
}

TEST(StageTrace, WriteReportsAnUnwritablePath) {
  StageTrace trace("/nonexistent_dir_for_stage_trace/out.csv");
  std::string error;
  EXPECT_FALSE(trace.write(&error));
  EXPECT_NE(error.find("cannot open"), std::string::npos);
}

// The callback thread begins and preprocesses the frames and feeds IMU samples; the odometry thread
// marks the later stages once the frame is in the queue. Every row must come out complete and in
// order, whatever the interleaving.
TEST(StageTrace, TwoThreadsJoinEveryRow) {
  constexpr int kFrames = 2000;
  StageTrace trace("unused");
  std::atomic<int> queued{0};  // frames handed over to the odometry thread
  std::atomic<int> done{0};    // frames the odometry thread has finished
  std::atomic<int> imu_sent{0};  // IMU samples handed over

  std::thread odometry([&] {
      for (int k = 0; k < kFrames; ++k) {
        while (queued.load(std::memory_order_acquire) <= k) {
          std::this_thread::yield();
        }
        const double stamp = 1.0 + 0.1 * k;
        // The order of the odometry thread since #325: state, pose, status, last
        trace.state(stamp, 0.01, 0.0105);
        trace.mark(stamp, StageMark::POSE);
        trace.status(stamp, 0.01, 0.011, StageTrace::now_ns());
        trace.mark(stamp, StageMark::LAST);
        done.store(k + 1, std::memory_order_release);
      }
    });
  std::thread imu([&] {
      for (int k = 0; k < kFrames * 5; ++k) {
        trace.on_imu(1.0 + 0.02 * k + 0.1);
        imu_sent.store(k + 1, std::memory_order_release);
      }
    });
  for (int k = 0; k < kFrames; ++k) {
    // The odometry thread is at most a few frames behind (a mark searches the newest rows only)
    while (k - done.load(std::memory_order_acquire) > 100) {
      std::this_thread::yield();
    }
    // The IMU thread is at most a few frames behind too (on_imu closes the newest rows only).
    // Frame k needs the sample 5 k + 5; 5 samples per frame.
    while (k - imu_sent.load(std::memory_order_acquire) / 5 > 100) {
      std::this_thread::yield();
    }
    const double stamp = 1.0 + 0.1 * k;
    const int64_t in = StageTrace::now_ns();
    trace.begin(stamp, in, StageTrace::now_ns());
    trace.preprocessed(stamp, stamp + 0.1);
    queued.store(k + 1, std::memory_order_release);
  }
  imu.join();
  odometry.join();

  const auto rows = trace.rows();
  ASSERT_EQ(rows.size(), static_cast<size_t>(kFrames));
  EXPECT_EQ(trace.missed(), 0u);
  for (const auto & row : rows) {
    ASSERT_NE(row.t5_imu, StageRow::kUnset) << row.stamp;
    ASSERT_LE(row.t1_in, row.t2_convert) << row.stamp;
    ASSERT_LE(row.t2_convert, row.t3_pre) << row.stamp;
    ASSERT_LE(row.t3_pre, row.t7_state) << row.stamp;
    ASSERT_LE(row.t7_state, row.t9_pose) << row.stamp;
    ASSERT_LE(row.t9_pose, row.t8_status) << row.stamp;
    ASSERT_LE(row.t8_status, row.t11_last) << row.stamp;
    EXPECT_DOUBLE_EQ(row.processing_time, 0.01);
    EXPECT_DOUBLE_EQ(row.state_time, 0.0105);
    EXPECT_DOUBLE_EQ(row.finish_time, 0.011);
  }
}
