// Copyright (c) 2026 atinfinity
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.
#pragma once

#include <chrono>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace glim_localization {

/// @brief A per-frame section timer for the GPU odometry module, off unless an environment variable names a CSV file.
///
/// The module holds a null pointer when the variable is unset, so a disabled trace costs one branch per site and no
/// allocation. Rows stay in memory and are written by flush() or by the destructor; nothing touches the disk while
/// frames are processed. The class is CUDA-free (the module passes the tile cache counters in), so it is built and
/// tested without a GPU.
///
/// The sections are wall-clock times on the calling thread. GPU work is asynchronous: it is attributed to wherever
/// it is synchronized (for example the tile upload to t_acquire_ms, the linearization to the rest of the total), and
/// the trace adds no synchronization of its own. The part of t_total_ms that no section covers is computed offline.
///
/// Columns: frame_id,t_total_ms,t_clone_ms,t_select_ms,t_acquire_ms,t_factors_ms,t_quality_ms,uploads,misses,
/// prefetch_waits. The three counters are the change of the tile cache counters during the frame.
class GpuFrameTrace {
public:
  /// The environment variable that holds the CSV path.
  static constexpr const char* kEnvVar = "GLIM_LOCALIZATION_GPU_FRAME_TRACE";
  /// Rows kept at most; later frames are counted and reported at flush.
  static constexpr size_t kMaxRows = 1u << 20;

  enum class Section { CLONE, SELECT, ACQUIRE, FACTORS, QUALITY };

  struct Counters {
    uint64_t uploads = 0;
    uint64_t misses = 0;
    uint64_t prefetch_waits = 0;
  };

  struct Row {
    int64_t frame_id = 0;
    double total_ms = 0.0;
    double clone_ms = 0.0;
    double select_ms = 0.0;
    double acquire_ms = 0.0;
    double factors_ms = 0.0;
    double quality_ms = 0.0;
    Counters counters;  ///< Deltas over the frame
  };

  using Clock = std::chrono::steady_clock;

  /// @brief The trace named by the environment: null if the variable is unset or empty. If the file cannot be created
  /// a warning is logged and null is returned (the run goes on without a trace).
  static std::unique_ptr<GpuFrameTrace> from_env();
  /// @brief As from_env() for an explicit value (null for a null or empty value).
  static std::unique_ptr<GpuFrameTrace> from_value(const char* path);

  /// The column names, comma separated (no newline).
  static const char* header();

  explicit GpuFrameTrace(std::string path);
  /// Writes the rows; a failure is logged as a warning, never thrown.
  ~GpuFrameTrace();
  GpuFrameTrace(const GpuFrameTrace&) = delete;
  GpuFrameTrace& operator=(const GpuFrameTrace&) = delete;

  /// Start a frame: clear the sections and remember the counters.
  void begin_frame(const Counters& counters);
  /// Add a section time [ms] to the current frame.
  void add(Section section, double ms);
  /// Finish the frame and store its row.
  void end_frame(int64_t frame_id, double total_ms, const Counters& counters);

  /// Write the CSV (header and every row) to the path, replacing it. @return false and fill error on failure
  bool flush(std::string* error = nullptr) const;

  const std::vector<Row>& rows() const { return rows_; }
  const std::string& path() const { return path_; }
  size_t dropped() const { return dropped_; }

  /// Times a section of the current frame; does nothing (no clock read) for a null trace.
  class Scope {
  public:
    Scope(GpuFrameTrace* trace, Section section) : trace_(trace), section_(section) {
      if (trace_) {
        start_ = Clock::now();
      }
    }
    ~Scope() {
      if (trace_) {
        trace_->add(section_, std::chrono::duration<double, std::milli>(Clock::now() - start_).count());
      }
    }
    Scope(const Scope&) = delete;
    Scope& operator=(const Scope&) = delete;

  private:
    GpuFrameTrace* trace_;
    Section section_;
    Clock::time_point start_;
  };

private:
  std::string path_;
  std::vector<Row> rows_;
  Row current_;
  Counters begin_counters_;
  size_t dropped_ = 0;
};

}  // namespace glim_localization
