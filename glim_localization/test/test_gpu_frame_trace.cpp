// Copyright (c) 2026 atinfinity
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <gtest/gtest.h>
#include <unistd.h>

#include <glim_localization/util/gpu_frame_trace.hpp>

namespace fs = std::filesystem;
using glim_localization::GpuFrameTrace;

namespace {

fs::path temp_dir() {
  const fs::path dir = fs::temp_directory_path() / ("gpu_frame_trace_" + std::to_string(::getpid()));
  fs::create_directories(dir);
  return dir;
}

std::vector<std::string> read_lines(const fs::path& path) {
  std::ifstream in(path);
  std::vector<std::string> lines;
  for (std::string line; std::getline(in, line);) {
    lines.push_back(line);
  }
  return lines;
}

TEST(GpuFrameTrace, UnsetOrEmptyEnvGivesNoTraceAndNoFile) {
  const fs::path dir = temp_dir();
  ::unsetenv(GpuFrameTrace::kEnvVar);
  EXPECT_EQ(GpuFrameTrace::from_env(), nullptr);
  ::setenv(GpuFrameTrace::kEnvVar, "", 1);
  EXPECT_EQ(GpuFrameTrace::from_env(), nullptr);
  ::unsetenv(GpuFrameTrace::kEnvVar);
  EXPECT_TRUE(fs::is_empty(dir));
  fs::remove_all(dir);
}

TEST(GpuFrameTrace, WritesHeaderAndOneRowPerFrameAtDestruction) {
  const fs::path dir = temp_dir();
  const fs::path path = dir / "trace.csv";
  ::setenv(GpuFrameTrace::kEnvVar, path.c_str(), 1);
  {
    auto trace = GpuFrameTrace::from_env();
    ASSERT_NE(trace, nullptr);
    EXPECT_TRUE(fs::exists(path));  // created at once, so a bad path shows at the start

    GpuFrameTrace::Counters c;
    c.uploads = 10;
    c.misses = 4;
    trace->begin_frame(c);
    // Every section and counter has its own value, so a swap of two columns changes the row
    trace->add(GpuFrameTrace::Section::CLONE, 1.25);
    trace->add(GpuFrameTrace::Section::SELECT, 2.5);
    trace->add(GpuFrameTrace::Section::ACQUIRE, 3.75);
    trace->add(GpuFrameTrace::Section::FACTORS, 5.0);
    trace->add(GpuFrameTrace::Section::QUALITY, 6.25);
    c.uploads = 17;
    c.misses = 9;
    c.prefetch_waits = 3;
    trace->end_frame(7, 12.5, c);

    // The second frame's counters are deltas again, and its sections start from zero
    trace->begin_frame(c);
    trace->end_frame(8, 3.0, c);
    ASSERT_EQ(trace->rows().size(), 2u);
    EXPECT_EQ(trace->rows()[0].counters.uploads, 7u);
    EXPECT_EQ(trace->rows()[0].counters.misses, 5u);
    EXPECT_EQ(trace->rows()[0].counters.prefetch_waits, 3u);
    EXPECT_DOUBLE_EQ(trace->rows()[1].acquire_ms, 0.0);
    EXPECT_EQ(trace->rows()[1].counters.uploads, 0u);
  }
  ::unsetenv(GpuFrameTrace::kEnvVar);

  const auto lines = read_lines(path);
  ASSERT_EQ(lines.size(), 3u);
  EXPECT_EQ(lines[0], GpuFrameTrace::header());
  EXPECT_EQ(lines[0], "frame_id,t_total_ms,t_clone_ms,t_select_ms,t_acquire_ms,t_factors_ms,t_quality_ms,uploads,misses,prefetch_waits");
  EXPECT_EQ(lines[1], "7,12.5000,1.2500,2.5000,3.7500,5.0000,6.2500,7,5,3");
  EXPECT_EQ(lines[2], "8,3.0000,0.0000,0.0000,0.0000,0.0000,0.0000,0,0,0");
  fs::remove_all(dir);
}

TEST(GpuFrameTrace, NullTraceScopeDoesNothing) {
  GpuFrameTrace::Scope scope(nullptr, GpuFrameTrace::Section::QUALITY);
}

TEST(GpuFrameTrace, ScopeAddsItsTimeToItsSection) {
  const fs::path path = temp_dir() / "scope.csv";
  {
    GpuFrameTrace trace(path.string());
    trace.begin_frame({});
    {
      GpuFrameTrace::Scope scope(&trace, GpuFrameTrace::Section::CLONE);
      // sleep_for waits at least this long, so the lower bound below cannot flake.
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    trace.end_frame(0, 10.0, {});
    ASSERT_EQ(trace.rows().size(), 1u);
    const auto& row = trace.rows()[0];
    EXPECT_GE(row.clone_ms, 2.0);
    EXPECT_DOUBLE_EQ(row.select_ms, 0.0);
    EXPECT_DOUBLE_EQ(row.acquire_ms, 0.0);
    EXPECT_DOUBLE_EQ(row.factors_ms, 0.0);
    EXPECT_DOUBLE_EQ(row.quality_ms, 0.0);
  }
  fs::remove(path);
}

TEST(GpuFrameTrace, RowsStopAtTheLimitAndTheRestIsCounted) {
  const fs::path dir = temp_dir();
  {
    auto trace = GpuFrameTrace::from_value((dir / "limit.csv").c_str());
    ASSERT_NE(trace, nullptr);
    for (size_t i = 0; i < GpuFrameTrace::kMaxRows + 2; i++) {
      trace->begin_frame({});
      trace->end_frame(static_cast<int64_t>(i), 1.0, {});
    }
    EXPECT_EQ(trace->rows().size(), GpuFrameTrace::kMaxRows);
    EXPECT_EQ(trace->dropped(), 2u);
    EXPECT_EQ(trace->rows().back().frame_id, static_cast<int64_t>(GpuFrameTrace::kMaxRows) - 1);
  }
  fs::remove_all(dir);
}

TEST(GpuFrameTrace, BadPathWarnsAndGivesNoTraceInsteadOfThrowing) {
  const fs::path dir = temp_dir();
  const std::string path = (dir / "missing_dir" / "trace.csv").string();
  EXPECT_NO_THROW({
    EXPECT_EQ(GpuFrameTrace::from_value(path.c_str()), nullptr);
  });
  EXPECT_FALSE(fs::exists(path));

  // An explicit flush reports the reason
  GpuFrameTrace trace(path);
  std::string error;
  EXPECT_FALSE(trace.flush(&error));
  EXPECT_NE(error.find("cannot open"), std::string::npos) << error;
  fs::remove_all(dir);
}

}  // namespace
