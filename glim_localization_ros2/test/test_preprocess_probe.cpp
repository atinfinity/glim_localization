// Copyright (c) 2026 atinfinity
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

// PreprocessProbe, the steps of GLIM's preprocessing for the stage trace (#324): nothing is
// registered before install(), the steps are in order between the call and the return of
// preprocess(), each thread has its own slots, and the preprocessed frame is unchanged. GLIM's
// preprocessor on a synthetic cloud. The tests run in order in one process: the first one runs
// before install(), which cannot be undone.
#include <gtest/gtest.h>

#include <cmath>
#include <memory>
#include <thread>
#include <vector>

#include "glim/preprocess/callbacks.hpp"
#include "glim/preprocess/cloud_preprocessor.hpp"
#include "glim/util/config.hpp"
#include "glim_localization_ros2/preprocess_probe.hpp"
#include "glim_localization_ros2/stage_trace.hpp"

using glim_localization_ros2::PreprocessProbe;
using glim_localization_ros2::PreprocessSteps;
using glim_localization_ros2::StageRow;
using glim_localization_ros2::StageTrace;

namespace
{

/// A scan of 20000 points on a cylinder of walls 2..40 m away, times over 0.1 s
glim::RawPoints::ConstPtr make_scan()
{
  auto raw = std::make_shared<glim::RawPoints>();
  raw->stamp = 100.0;
  const int n = 20000;
  for (int i = 0; i < n; ++i) {
    const double a = 2.0 * M_PI * i / n;
    const double r = 2.0 + 38.0 * (0.5 + 0.5 * std::sin(7.0 * a));
    const double z = -1.0 + 2.0 * ((i * 37) % 100) / 100.0;
    raw->points.emplace_back(r * std::cos(a), r * std::sin(a), z, 1.0);
    raw->times.push_back(0.1 * i / n);
    raw->intensities.push_back(i % 255);
  }
  return raw;
}

/// GLIM's preprocessor with the R2 config. One thread for the frames that are compared: with
/// more, the random grid sampling and the kNN of gtsam_points do not give the same output twice.
std::unique_ptr<glim::CloudPreprocessor> make_preprocessor(int num_threads = 0)
{
  glim::CloudPreprocessorParams params;
  if (num_threads > 0) {
    params.num_threads = num_threads;
  }
  return std::make_unique<glim::CloudPreprocessor>(params);
}

/// The frame of a fresh preprocessor before install(), to compare with one after it
glim::PreprocessedFrame::Ptr frame_before_install;

class PreprocessProbeTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    // The preprocessing settings of R2 (shared with R1)
    glim::GlobalConfig::instance(GLIM_LOCALIZATION_ROS2_CONFIG_DIR, true);
  }
};

}  // namespace

TEST_F(PreprocessProbeTest, NothingIsRegisteredBeforeInstall) {
  ASSERT_FALSE(PreprocessProbe::installed());
  EXPECT_FALSE(static_cast<bool>(glim::PreprocessCallbacks::on_preprocessing_begin));
  EXPECT_FALSE(static_cast<bool>(glim::PreprocessCallbacks::on_downsampling_finished));
  EXPECT_FALSE(static_cast<bool>(glim::PreprocessCallbacks::on_filtering_finished));
  PreprocessProbe::reset();
  frame_before_install = make_preprocessor(1)->preprocess(make_scan());
  const PreprocessSteps steps = PreprocessProbe::take();
  EXPECT_EQ(steps.begin, StageRow::kUnset);
  EXPECT_EQ(steps.downsampled, StageRow::kUnset);
  EXPECT_EQ(steps.filtered, StageRow::kUnset);
}

TEST_F(PreprocessProbeTest, TheStepsAreInOrderInsideThePreprocessing) {
  PreprocessProbe::install();
  PreprocessProbe::install();  // a second activation of the node: nothing more
  ASSERT_TRUE(PreprocessProbe::installed());
  auto preprocessor = make_preprocessor();
  const auto scan = make_scan();
  for (int k = 0; k < 3; ++k) {
    PreprocessProbe::reset();
    const int64_t t2 = StageTrace::now_ns();
    const auto frame = preprocessor->preprocess(scan);
    const int64_t t3 = StageTrace::now_ns();
    const PreprocessSteps s = PreprocessProbe::take();
    ASSERT_GT(frame->size(), 100u);
    ASSERT_NE(s.begin, StageRow::kUnset);
    ASSERT_NE(s.downsampled, StageRow::kUnset);
    ASSERT_NE(s.filtered, StageRow::kUnset);
    EXPECT_LE(t2, s.begin);
    EXPECT_LE(s.begin, s.downsampled);
    EXPECT_LE(s.downsampled, s.filtered);
    EXPECT_LE(s.filtered, t3);
  }
  PreprocessProbe::reset();
  const PreprocessSteps cleared = PreprocessProbe::take();
  EXPECT_EQ(cleared.begin, StageRow::kUnset);
  EXPECT_EQ(cleared.downsampled, StageRow::kUnset);
  EXPECT_EQ(cleared.filtered, StageRow::kUnset);
}

TEST_F(PreprocessProbeTest, EachThreadHasItsOwnSlots) {
  PreprocessProbe::install();
  PreprocessProbe::reset();
  PreprocessSteps other;
  std::thread worker([&other] {
      PreprocessProbe::reset();
      make_preprocessor()->preprocess(make_scan());
      other = PreprocessProbe::take();
    });
  worker.join();
  EXPECT_NE(other.begin, StageRow::kUnset);
  EXPECT_NE(other.filtered, StageRow::kUnset);
  const PreprocessSteps mine = PreprocessProbe::take();
  EXPECT_EQ(mine.begin, StageRow::kUnset) << "the preprocessing of another thread is not this one";
  EXPECT_EQ(mine.downsampled, StageRow::kUnset);
  EXPECT_EQ(mine.filtered, StageRow::kUnset);
}

TEST_F(PreprocessProbeTest, ThePreprocessedFrameIsUnchanged) {
  // The probe only reads the clock: a fresh single-threaded preprocessor (the same seed of its
  // sampling) gives the frame it gave before install()
  ASSERT_TRUE(frame_before_install);
  PreprocessProbe::install();
  const auto a = frame_before_install;
  const auto b = make_preprocessor(1)->preprocess(make_scan());
  ASSERT_EQ(a->size(), b->size());
  for (size_t i = 0; i < a->size(); ++i) {
    ASSERT_EQ(a->points[i], b->points[i]) << i;
    ASSERT_EQ(a->times[i], b->times[i]) << i;
  }
  EXPECT_EQ(a->neighbors, b->neighbors);
}
