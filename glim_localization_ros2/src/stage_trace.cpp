// Copyright (c) 2026 atinfinity
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include "glim_localization_ros2/stage_trace.hpp"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <string>
#include <utility>

namespace glim_localization_ros2
{

const char * StageTrace::header()
{
  return "stamp,scan_end,t1_in_ns,t2_convert_ns,t3_pre_ns,t5_imu_ns,t8_status_ns,t9_pose_ns,"
         "t11_last_ns,processing_time_s,finish_time_s,t7_state_ns,state_time_s,t3a_begin_ns,"
         "t3b_downsampled_ns,t3c_filtered_ns";
}

int64_t StageTrace::now_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

std::shared_ptr<StageTrace> StageTrace::from_env_value(const char * value)
{
  if (value == nullptr || value[0] == '\0') {
    return nullptr;
  }
  return std::make_shared<StageTrace>(value);
}

StageTrace::StageTrace(std::string path, size_t capacity)
: path_(std::move(path)), capacity_(capacity)
{
  rows_.reserve(capacity_);
}

StageRow * StageTrace::find(double stamp)
{
  const size_t n = rows_.size();
  const size_t depth = std::min(n, kSearchDepth);
  for (size_t k = 1; k <= depth; ++k) {
    StageRow & row = rows_[n - k];
    if (row.stamp == stamp) {
      return &row;
    }
  }
  // A stamp newer than every stored row is a frame past the capacity, not a real miss
  if (dropped_ > 0 && (n == 0 || stamp > rows_[n - 1].stamp)) {
    ++capped_marks_;
  } else {
    ++missed_;
  }
  return nullptr;
}

void StageTrace::begin(double stamp, int64_t t1_ns, int64_t t2_ns)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (rows_.size() >= capacity_) {
    ++dropped_;
    return;
  }
  StageRow row;
  row.stamp = stamp;
  row.t1_in = t1_ns;
  row.t2_convert = t2_ns;
  rows_.push_back(row);
}

void StageTrace::preprocessed(double stamp, double scan_end, int64_t ns)
{
  std::lock_guard<std::mutex> lock(mutex_);
  StageRow * row = find(stamp);
  if (row == nullptr) {
    return;
  }
  row->t3_pre = ns;
  row->scan_end = scan_end;
  // The IMU data may already be there: then the wait ended with that sample
  if (has_imu_ && last_imu_stamp_ >= scan_end) {
    row->t5_imu = last_imu_ns_;
  }
}

void StageTrace::on_imu(double imu_stamp, int64_t ns)
{
  std::lock_guard<std::mutex> lock(mutex_);
  has_imu_ = true;
  last_imu_stamp_ = imu_stamp;
  last_imu_ns_ = ns;
  // Rows are opened in order, and a row closes at the first sample at or after its scan end
  while (first_open_ < rows_.size() && rows_[first_open_].t5_imu != StageRow::kUnset) {
    ++first_open_;
  }
  // Only the newest kSearchDepth rows: a row whose scan end is never reached (a clock that stepped
  // back) must not make every sample scan the rest of the rows under the mutex
  const size_t n = rows_.size();
  const size_t newest = n > kSearchDepth ? n - kSearchDepth : 0;
  for (size_t k = std::max(first_open_, newest); k < n; ++k) {
    StageRow & row = rows_[k];
    if (row.t3_pre != StageRow::kUnset && row.t5_imu == StageRow::kUnset &&
      row.scan_end <= imu_stamp)
    {
      row.t5_imu = ns;
    }
  }
}

void StageTrace::status(double stamp, double processing_time, double finish_time, int64_t ns)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (StageRow * row = find(stamp)) {
    row->t8_status = ns;
    row->processing_time = processing_time;
    row->finish_time = finish_time;
  }
}

void StageTrace::state(double stamp, double processing_time, double state_time, int64_t ns)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (StageRow * row = find(stamp)) {
    row->t7_state = ns;
    row->processing_time = processing_time;
    row->state_time = state_time;
  }
}

void StageTrace::preprocess_steps(
  double stamp, int64_t begin_ns, int64_t downsampled_ns, int64_t filtered_ns)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (StageRow * row = find(stamp)) {
    row->t3a_begin = begin_ns;
    row->t3b_downsampled = downsampled_ns;
    row->t3c_filtered = filtered_ns;
  }
}

void StageTrace::mark(double stamp, StageMark which, int64_t ns)
{
  std::lock_guard<std::mutex> lock(mutex_);
  StageRow * row = find(stamp);
  if (row == nullptr) {
    return;
  }
  switch (which) {
    case StageMark::PREPROCESSED:
      row->t3_pre = ns;
      break;
    case StageMark::STATUS:
      row->t8_status = ns;
      break;
    case StageMark::POSE:
      row->t9_pose = ns;
      break;
    case StageMark::LAST:
      row->t11_last = ns;
      break;
  }
}

std::vector<StageRow> StageTrace::rows() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return rows_;
}

size_t StageTrace::dropped() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return dropped_;
}

size_t StageTrace::missed() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return missed_;
}

size_t StageTrace::capped_marks() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return capped_marks_;
}

bool StageTrace::write(std::string * error) const
{
  const std::vector<StageRow> snapshot = rows();
  std::FILE * file = std::fopen(path_.c_str(), "w");
  if (file == nullptr) {
    if (error) {
      *error = "cannot open " + path_;
    }
    return false;
  }
  std::fprintf(file, "%s\n", header());
  const auto field = [file](int64_t ns, char sep) {
      if (ns != StageRow::kUnset) {
        std::fputs(std::to_string(ns).c_str(), file);
      }
      std::fputc(sep, file);
    };
  for (const StageRow & row : snapshot) {
    std::fprintf(file, "%.9f,%.9f,", row.stamp, row.scan_end);
    field(row.t1_in, ',');
    field(row.t2_convert, ',');
    field(row.t3_pre, ',');
    field(row.t5_imu, ',');
    field(row.t8_status, ',');
    field(row.t9_pose, ',');
    field(row.t11_last, ',');
    if (row.processing_time >= 0.0) {
      std::fprintf(file, "%.9f", row.processing_time);
    }
    std::fputc(',', file);
    if (row.finish_time >= 0.0) {
      std::fprintf(file, "%.9f", row.finish_time);
    }
    std::fputc(',', file);
    field(row.t7_state, ',');
    if (row.state_time >= 0.0) {
      std::fprintf(file, "%.9f", row.state_time);
    }
    std::fputc(',', file);
    field(row.t3a_begin, ',');
    field(row.t3b_downsampled, ',');
    field(row.t3c_filtered, '\n');
  }
  const bool ok = std::fclose(file) == 0;
  if (!ok && error) {
    *error = "cannot write " + path_;
  }
  return ok;
}

}  // namespace glim_localization_ros2
