// Copyright (c) 2026 atinfinity
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include "glim_localization_ros2/preprocess_probe.hpp"

#include <atomic>
#include <mutex>

#include "glim/preprocess/callbacks.hpp"

namespace glim_localization_ros2
{

namespace
{

thread_local PreprocessSteps slots;
std::once_flag install_once;
std::atomic<bool> is_installed{false};

}  // namespace

void PreprocessProbe::install()
{
  std::call_once(install_once, [] {
      // The points are not touched: the callbacks only read the clock
      glim::PreprocessCallbacks::on_preprocessing_begin.add(
        [](gtsam_points::PointCloudCPU::Ptr &) {slots.begin = StageTrace::now_ns();});
      glim::PreprocessCallbacks::on_downsampling_finished.add(
        [](gtsam_points::PointCloudCPU::Ptr &) {slots.downsampled = StageTrace::now_ns();});
      glim::PreprocessCallbacks::on_filtering_finished.add(
        [](gtsam_points::PointCloudCPU::Ptr &) {slots.filtered = StageTrace::now_ns();});
      is_installed = true;
    });
}

bool PreprocessProbe::installed()
{
  return is_installed;
}

void PreprocessProbe::reset()
{
  slots = PreprocessSteps();
}

PreprocessSteps PreprocessProbe::take()
{
  return slots;
}

}  // namespace glim_localization_ros2
