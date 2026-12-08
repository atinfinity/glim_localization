// Copyright (c) 2026 atinfinity
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <glim_localization/util/gpu_frame_trace.hpp>

#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <utility>

#include <spdlog/spdlog.h>

namespace glim_localization {

const char* GpuFrameTrace::header() {
  return "frame_id,t_total_ms,t_clone_ms,t_select_ms,t_acquire_ms,t_factors_ms,t_quality_ms,uploads,misses,prefetch_waits";
}

std::unique_ptr<GpuFrameTrace> GpuFrameTrace::from_env() {
  return from_value(std::getenv(kEnvVar));
}

std::unique_ptr<GpuFrameTrace> GpuFrameTrace::from_value(const char* path) {
  if (path == nullptr || path[0] == '\0') {
    return nullptr;
  }
  auto trace = std::make_unique<GpuFrameTrace>(path);
  // Fail early, not after the run: create (and truncate) the file now.
  std::string error;
  if (!trace->flush(&error)) {
    spdlog::warn("{}: {}; the GPU frame trace is off", kEnvVar, error);
    return nullptr;
  }
  return trace;
}

GpuFrameTrace::GpuFrameTrace(std::string path) : path_(std::move(path)) {}

GpuFrameTrace::~GpuFrameTrace() {
  std::string error;
  if (!flush(&error)) {
    spdlog::warn("GPU frame trace not written: {}", error);
  }
}

void GpuFrameTrace::begin_frame(const Counters& counters) {
  current_ = Row();
  begin_counters_ = counters;
}

void GpuFrameTrace::add(Section section, double ms) {
  switch (section) {
    case Section::CLONE:
      current_.clone_ms += ms;
      break;
    case Section::SELECT:
      current_.select_ms += ms;
      break;
    case Section::ACQUIRE:
      current_.acquire_ms += ms;
      break;
    case Section::FACTORS:
      current_.factors_ms += ms;
      break;
    case Section::QUALITY:
      current_.quality_ms += ms;
      break;
  }
}

void GpuFrameTrace::end_frame(int64_t frame_id, double total_ms, const Counters& counters) {
  if (rows_.size() >= kMaxRows) {
    ++dropped_;
    return;
  }
  Row row = current_;
  row.frame_id = frame_id;
  row.total_ms = total_ms;
  row.counters.uploads = counters.uploads - begin_counters_.uploads;
  row.counters.misses = counters.misses - begin_counters_.misses;
  row.counters.prefetch_waits = counters.prefetch_waits - begin_counters_.prefetch_waits;
  rows_.push_back(row);
}

bool GpuFrameTrace::flush(std::string* error) const {
  std::FILE* file = std::fopen(path_.c_str(), "w");
  if (file == nullptr) {
    if (error) {
      *error = "cannot open " + path_ + ": " + std::strerror(errno);
    }
    return false;
  }
  std::fprintf(file, "%s\n", header());
  for (const Row& row : rows_) {
    std::fprintf(
      file,
      "%lld,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%llu,%llu,%llu\n",
      static_cast<long long>(row.frame_id),
      row.total_ms,
      row.clone_ms,
      row.select_ms,
      row.acquire_ms,
      row.factors_ms,
      row.quality_ms,
      static_cast<unsigned long long>(row.counters.uploads),
      static_cast<unsigned long long>(row.counters.misses),
      static_cast<unsigned long long>(row.counters.prefetch_waits));
  }
  const bool ok = std::fclose(file) == 0;
  if (!ok && error) {
    *error = "cannot write " + path_ + ": " + std::strerror(errno);
  }
  if (ok && dropped_ > 0) {
    spdlog::warn("GPU frame trace: {} frames after the first {} were not recorded", dropped_, kMaxRows);
  }
  return ok;
}

}  // namespace glim_localization
