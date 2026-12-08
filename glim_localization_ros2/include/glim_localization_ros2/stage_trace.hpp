// Copyright (c) 2026 atinfinity
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace glim_localization_ros2
{

/// A boundary of the node's latency path that StageTrace timestamps (stages: docs/progress).
enum class StageMark
{
  PREPROCESSED,  ///< t3: after the preprocessing, before the frame enters GLIM's queue
  STATUS,        ///< t8: the status of the frame reaches the publisher (the odometry has finished)
  POSE,          ///< t9: ~/pose has been published (after t7; since #325 before t8)
  LAST           ///< t11: the last publish of the frame (up to ~/status, /diagnostics) returned
};

/// One frame of the trace. A mark that was not taken is kUnset. Times are steady-clock ns.
struct StageRow
{
  static constexpr int64_t kUnset = 0;
  double stamp = 0.0;           ///< The frame stamp (after TimeKeeper), the key of the row
  double scan_end = 0.0;        ///< The scan end time of the frame, for the IMU wait
  int64_t t1_in = kUnset;       ///< on_points entry
  int64_t t2_convert = kUnset;  ///< before the preprocessing
  int64_t t3_pre = kUnset;
  int64_t t5_imu = kUnset;      ///< The first IMU sample at or after scan_end was inserted
  int64_t t8_status = kUnset;
  int64_t t9_pose = kUnset;
  int64_t t11_last = kUnset;
  double processing_time = -1.0;  ///< [s] from the status; negative when not taken
  /// [s] from the status: processing_time plus the status evaluation; negative when not taken
  double finish_time = -1.0;
  int64_t t7_state = kUnset;  ///< The state of the frame reached the publisher (#325)
  /// [s] from the state: processing_time plus the inlier ratio, up to t7; negative when not taken
  double state_time = -1.0;
  /// The steps of the preprocessing between t2 and t3 (#324), from glim::PreprocessCallbacks
  int64_t t3a_begin = kUnset;        ///< The points are copied in: the preprocessing begins
  int64_t t3b_downsampled = kUnset;  ///< The downsampling has finished
  int64_t t3c_filtered = kUnset;     ///< Distance filter, sort by time and sampling have finished
};

/// Opt-in per-frame timestamps of the R2 node (env GLIM_LOCALIZATION_STAGE_TRACE=<csv path>), to
/// be joined offline with the benchmark recorder's receipt times. Off means a null pointer: the
/// callers check it and do nothing else.
///
/// Threads: the node's callback threads write the first marks (begin, preprocessed,
/// preprocess_steps, on_imu: the IMU and cloud subscriptions may run on different executor
/// threads), and the odometry thread of GLIM writes the later ones (state, pose, status, last).
/// One mutex guards the rows, so a row is consistent whichever thread wrote which mark; nothing is
/// allocated or written to disk on that path (rows are reserved at construction; the file is
/// written by write(), at stop).
/// Bounded: past the capacity new frames are counted in dropped() and not traced. ROS-free.
class StageTrace
{
public:
  static constexpr const char * kEnvVar = "GLIM_LOCALIZATION_STAGE_TRACE";
  static constexpr size_t kDefaultCapacity = 1 << 16;
  /// How many of the newest rows a mark searches for its stamp
  static constexpr size_t kSearchDepth = 256;
  /// The first line of the CSV; the columns are the fields of StageRow, in this order
  static const char * header();

  /// The steady clock [ns]: CLOCK_MONOTONIC on Linux, which is what Python's time.monotonic_ns()
  /// reads, so the recorder and the node can be subtracted inside one container. Never 0.
  static int64_t now_ns();

  /// A trace writing to the path in the environment value: null when it is null or empty (off).
  static std::shared_ptr<StageTrace> from_env_value(const char * value);

  explicit StageTrace(std::string path, size_t capacity = kDefaultCapacity);

  /// A frame enters: t1 (on_points entry) and t2 (before the preprocessing), after the node has
  /// accepted it into the queue path. A repeated stamp starts a new row.
  void begin(double stamp, int64_t t1_ns, int64_t t2_ns);
  /// t3 of the frame, and its scan end time (the IMU wait ends at the first sample at or after it).
  /// Call it before the frame is inserted into GLIM's queue.
  void preprocessed(double stamp, double scan_end, int64_t ns = now_ns());
  /// An IMU sample with this stamp has been inserted into GLIM's queue at ns: it is t5 of every
  /// open row whose scan end is not after the stamp.
  void on_imu(double imu_stamp, int64_t ns = now_ns());
  /// t8 with the processing time and the finish time [s] of the status of the frame
  void status(double stamp, double processing_time, double finish_time, int64_t ns = now_ns());
  /// The signature before finish_time: a call written for it must not bind its ns to finish_time
  void status(double stamp, double processing_time, int64_t ns) = delete;
  /// t7 with the processing time and the state time [s] of the state of the frame
  void state(double stamp, double processing_time, double state_time, int64_t ns = now_ns());
  /// The steps of the preprocessing of the frame (#324): an unset one (kUnset) stays unset. Call it
  /// after preprocessed(), so that t3 is taken as soon as the preprocessing returns.
  void preprocess_steps(
    double stamp, int64_t begin_ns, int64_t downsampled_ns, int64_t filtered_ns);
  /// t9 or t11 of the frame
  void mark(double stamp, StageMark which, int64_t ns = now_ns());

  /// Write the CSV (the header and one line per row, an unset mark is an empty field). It rewrites
  /// the file. False, with the reason in error, when the file cannot be written.
  bool write(std::string * error = nullptr) const;

  std::vector<StageRow> rows() const;
  /// Frames not traced because the capacity was reached
  size_t dropped() const;
  /// Marks whose frame was not found among the newest rows (not those of the frames past the cap)
  size_t missed() const;
  /// Marks of frames that were not traced because of the capacity (see dropped())
  size_t capped_marks() const;
  const std::string & path() const {return path_;}

private:
  StageRow * find(double stamp);  // mutex_ held

  const std::string path_;
  const size_t capacity_;
  mutable std::mutex mutex_;
  std::vector<StageRow> rows_;
  size_t first_open_ = 0;  ///< Rows before it have their t5
  double last_imu_stamp_ = -1.0;
  int64_t last_imu_ns_ = 0;
  bool has_imu_ = false;
  size_t dropped_ = 0;
  size_t missed_ = 0;
  size_t capped_marks_ = 0;
};

}  // namespace glim_localization_ros2
