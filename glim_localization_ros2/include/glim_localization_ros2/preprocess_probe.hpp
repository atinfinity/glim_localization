// Copyright (c) 2026 atinfinity
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#pragma once

#include <cstdint>

#include "glim_localization_ros2/stage_trace.hpp"

namespace glim_localization_ros2
{

/// The steps of one preprocessing (#324), steady-clock ns (StageTrace::now_ns); StageRow::kUnset
/// when the step was not reached.
struct PreprocessSteps
{
  /// glim::PreprocessCallbacks::on_preprocessing_begin: after the copy-in of the points
  int64_t begin = StageRow::kUnset;
  /// on_downsampling_finished: after the random grid sampling
  int64_t downsampled = StageRow::kUnset;
  /// on_filtering_finished: after the distance filter, the sort by time and the sampling
  int64_t filtered = StageRow::kUnset;
};

/// Timestamps the steps of glim::CloudPreprocessor::preprocess for the stage trace, through the
/// process-wide glim::PreprocessCallbacks. The callbacks carry no stamp of the frame, but GLIM
/// calls them synchronously on the thread that runs the preprocessing (GLIM's TBB arena, which
/// could move it to another thread, is not built: GTSAM_POINTS_USE_TBB is off), so each thread has
/// its own slots: reset() them, preprocess, take() them, on the same thread. A step whose callback
/// did not fire on this thread stays unset, never takes the time of another frame.
///
/// install() registers the three callbacks once per process (later calls do nothing). GLIM's
/// CallbackSlot is not thread-safe, so it must run before any preprocessing of the process starts:
/// the R2 node calls it while activating with the trace on, before it subscribes to the clouds.
/// Without install() nothing is registered and preprocess() is unchanged.
class PreprocessProbe
{
public:
  static void install();
  /// Whether install() has registered the callbacks
  static bool installed();
  /// Unset the slots of this thread
  static void reset();
  /// The slots of this thread
  static PreprocessSteps take();
};

}  // namespace glim_localization_ros2
