// Copyright (c) 2026 atinfinity
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

// The route and the status parser of the measurement harness, and a 10 s smoke run of both of its
// processes on a small synthetic map (see test/local_map_measure.cpp).
#include <gtest/gtest.h>
#include <sys/wait.h>
#include <unistd.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#define LOCAL_MAP_MEASURE_NO_MAIN
#include "local_map_measure.cpp"  // NOLINT(build/include)

#include "glim_localization/map/map_io.hpp"
#include "glim_localization/map/pcd_map.hpp"

namespace fs = std::filesystem;

TEST(Route, IsTheFixed800MeterDiagonalAtTwoMetersPerSecondThenStands) {
  const auto route = lmm::make_route(460.0, 60.0);
  ASSERT_EQ(route.size(), 4601u);
  EXPECT_NEAR(route.front().position.x(), -282.84, 1e-9);
  EXPECT_NEAR(route.front().position.y(), -282.84, 1e-9);
  EXPECT_NEAR(route.back().position.x(), 282.845, 0.01);
  EXPECT_NEAR(route.back().position.y(), 282.845, 0.01);
  EXPECT_NEAR((route[400 * 10].position - route.front().position).norm(), 800.0, 1e-6);
  EXPECT_NEAR((route[1].position - route[0].position).norm(), 0.2, 1e-9);  // 2 m/s at 10 Hz
  double length = 0.0;
  for (size_t k = 1; k < route.size(); k++) {
    EXPECT_NEAR(route[k].t - route[k - 1].t, 0.1, 1e-9);
    EXPECT_NEAR(route[k].position.x(), route[k].position.y(), 1e-9);  // heading 45 deg, z = 0
    EXPECT_EQ(route[k].position.z(), 0.0);
    const double step = (route[k].position - route[k - 1].position).norm();
    EXPECT_EQ(route[k].standing, route[k].t >= 400.0 - 1e-9);
    EXPECT_TRUE(step < 1e-9 || std::abs(step - 0.2) < 1e-9) << k;
    length += step;
  }
  EXPECT_NEAR(length, 800.0, 1e-6);
  EXPECT_FALSE(route[3999].standing);
  EXPECT_TRUE(route[4000].standing);
  EXPECT_EQ((route[4000].position - route.back().position).norm(), 0.0);  // 60 s without moving
}

TEST(Status, ReadsVmHwmAndNotVmRss) {
  const std::string status = "Name:\tx\nVmPeak:\t 9000 kB\nVmHWM:\t  1234 kB\nVmRSS:\t   999 kB\n";
  EXPECT_EQ(lmm::status_kb(status, "VmHWM"), 1234);
  EXPECT_EQ(lmm::status_kb(status, "VmRSS"), 999);
  EXPECT_FALSE(lmm::status_kb(status, "VmSwap").has_value());
}

TEST(Status, PeakRssKeepsTheHighWaterMarkAfterTheMemoryIsFreed) {
  {
    std::vector<char> big(200 * 1024 * 1024, 1);  // touched, then freed
    ASSERT_EQ(big.back(), 1);
  }
  const auto rss = lmm::status_kb(lmm::read_file("/proc/self/status"), "VmRSS").value_or(0);
  EXPECT_GE(lmm::peak_rss_kb(), 200 * 1024);
  EXPECT_GT(lmm::peak_rss_kb(), rss + 100 * 1024);
}

namespace
{

pid_t spawn(const std::vector<std::string> & args)
{
  const pid_t pid = fork();
  if (pid == 0) {
    std::vector<char *> argv;
    for (const auto & a : args) {
      argv.push_back(const_cast<char *>(a.c_str()));
    }
    argv.push_back(nullptr);
    execv(argv[0], argv.data());
    _exit(127);
  }
  return pid;
}

int wait_for(pid_t pid)
{
  int status = 0;
  waitpid(pid, &status, 0);
  return WIFEXITED(status) ? WEXITSTATUS(status) : -1;
}

std::vector<std::vector<std::string>> read_csv(const std::string & path, const std::string & header)
{
  std::ifstream in(path);
  std::string line;
  std::vector<std::vector<std::string>> rows;
  EXPECT_TRUE(std::getline(in, line)) << path;
  EXPECT_EQ(line, header);
  while (std::getline(in, line)) {
    std::vector<std::string> row;
    std::stringstream ss(line);
    for (std::string cell; std::getline(ss, cell, ','); ) {
      row.push_back(cell);
    }
    rows.push_back(row);
  }
  return rows;
}

/// A rolling 50 m x 50 m patch around the start of the route (nine tiles of 20 m), compiled to
/// <path>; the number of tiles, 0 on a failure
size_t make_map(const fs::path & path)
{
  glim_localization::PcdPoints points;
  for (double x = -300.0; x < -250.0; x += 1.0) {
    for (double y = -300.0; y < -250.0; y += 1.0) {
      points.emplace_back(x, y, 0.1 * std::sin(0.7 * x) * std::cos(0.9 * y), 1.0);
    }
  }
  glim_localization::LoadedSubmaps submaps;
  if (!glim_localization::build_pcd_submaps(points, glim_localization::PcdMapParams(), submaps) ||
    !glim_localization::save_compiled_map(path.string(), submaps, "pcd"))
  {
    return 0;
  }
  return submaps.size();
}

/// Replaces the one value of "<key>": in a config_ros.json text
bool set_key(std::string & text, const std::string & key, const std::string & value)
{
  const std::string tag = "\"" + key + "\": ";
  const size_t pos = text.find(tag);
  if (pos == std::string::npos || text.find(tag, pos + 1) != std::string::npos) {
    return false;
  }
  const size_t begin = pos + tag.size();
  text.replace(begin, text.find_first_of(",\n}", begin) - begin, value);
  return true;
}

}  // namespace

TEST(Config, TheLocalizationRosKeysOfTheConfigReachRunJsonAndAnOptionOverridesThem) {
  // The mode local_map_measure.sh uses: a copy of the shipped config tree (r2 reads ../r1)
  const fs::path dir = fs::temp_directory_path() /
    ("local_map_measure_config_" + std::to_string(getpid()));
  fs::remove_all(dir);
  ASSERT_GT(make_map(dir / "map"), 0u);
  fs::copy(LOCAL_MAP_MEASURE_CONFIG, dir / "config", fs::copy_options::recursive);
  const std::string ros_path = (dir / "config/r2/config_ros.json").string();
  std::string text = lmm::read_file(ros_path);
  for (const auto & [key, value] : std::vector<std::pair<std::string, std::string>>{
    {"publish_map", "false"}, {"map_cloud_voxel", "2.0"}, {"publish_local_map", "true"},
    {"local_map_radius", "33.0"}, {"local_map_voxel", "0.3"}, {"local_map_max_tiles", "7"},
    {"local_map_update_distance", "1.5"}, {"local_map_min_period", "0.25"}})
  {
    ASSERT_TRUE(set_key(text, key, value)) << key;
  }
  std::ofstream(ros_path) << text;

  const pid_t driver = spawn({LOCAL_MAP_MEASURE_EXE, "drive", "--map", (dir / "map").string(),
        "--out", (dir / "drive").string(), "--arm", "config", "--node-name", "lmm_config",
        "--config", (dir / "config/r2").string(), "--local-radius", "12", "--duration", "1",
        "--stand", "1"});
  ASSERT_EQ(wait_for(driver), 0);
  const std::string run = lmm::read_file((dir / "drive/run.json").string());
  EXPECT_NE(run.find("\"values\": {\"publish_map\": 0, \"map_cloud_voxel\": 2, "
    "\"publish_local_map\": 1, \"local_map_voxel\": 0.3, \"local_map_radius\": 12, "
    "\"local_map_max_tiles\": 7, \"local_map_update_distance\": 1.5, "
    "\"local_map_min_period\": 0.25}"), std::string::npos) << run;
  EXPECT_NE(run.find("\"published_map_points\": 0,"), std::string::npos) << run;
  EXPECT_NE(run.find("\"pose_count\": 11,"), std::string::npos) << run;
  fs::remove_all(dir);
}

TEST(Smoke, ACloudArrivesAtTheViewerAndNothingIsBuiltWhileStanding) {
  const fs::path dir = fs::temp_directory_path() /
    ("local_map_measure_" + std::to_string(getpid()));
  fs::remove_all(dir);
  const size_t num_tiles = make_map(dir / "map");
  ASSERT_GT(num_tiles, 0u);

  const std::string exe = LOCAL_MAP_MEASURE_EXE;
  const pid_t driver = spawn({exe, "drive", "--map", (dir / "map").string(), "--out",
        (dir / "drive").string(),
        "--arm", "smoke", "--node-name", "lmm_smoke", "--publish-map", "1", "--map-voxel", "0",
        "--publish-local-map", "1", "--local-voxel", "0", "--local-radius", "15",
        "--local-update-distance", "2",
        "--local-min-period", "0.1", "--duration", "10", "--stand", "4", "--wait-subscribers",
        "1"});
  // The viewer joins after the map was published: ~/map must still arrive (transient local)
  std::this_thread::sleep_for(std::chrono::seconds(3));
  const pid_t viewer = spawn({exe, "view", "--map-topic", "/lmm_smoke/map", "--local-topic",
        "/lmm_smoke/local_map",
        "--out", (dir / "view").string(), "--duration", "13"});
  ASSERT_EQ(wait_for(driver), 0);
  ASSERT_EQ(wait_for(viewer), 0);

  const auto builds = read_csv((dir / "drive/builds.csv").string(),
      "query_start_ns,publish_start_ns,publish_end_ns,points,data_bytes");
  const auto messages = read_csv((dir / "view/messages.csv").string(),
    "recv_ns,topic,points,serialized_bytes");
  const std::string run = lmm::read_file((dir / "drive/run.json").string());
  const auto field = [&](const std::string & key) {
      const auto pos = run.find("\"" + key + "\": ");
      return pos == std::string::npos ?
             int64_t(-1) : int64_t(std::atoll(run.c_str() + pos + key.size() + 4));
    };
  EXPECT_NE(run.find("\"arm\": \"smoke\""), std::string::npos);
  EXPECT_EQ(field("pose_count"), 101);
  EXPECT_EQ(field("map_tiles"), static_cast<int64_t>(num_tiles));
  EXPECT_GT(field("vm_hwm_kb"), 0);
  ASSERT_GE(builds.size(), 1u);
  EXPECT_EQ(field("build_count"), static_cast<int64_t>(builds.size()));
  const int64_t standing = field("standing_start_ns");
  EXPECT_GT(standing, field("start_ns"));
  for (const auto & b : builds) {
    ASSERT_EQ(b.size(), 5u);
    const int64_t q = std::atoll(b[0].c_str());
    const int64_t p0 = std::atoll(b[1].c_str());
    const int64_t p1 = std::atoll(b[2].c_str());
    EXPECT_LE(q, p0);
    EXPECT_LE(p0, p1);
    EXPECT_GT(std::atoll(b[3].c_str()), 0);
    EXPECT_GT(std::atoll(b[4].c_str()), 0);
    EXPECT_LT(q, standing + 300'000'000) << "a cloud was built while standing";
  }
  size_t maps = 0, locals = 0;
  for (const auto & m : messages) {
    ASSERT_EQ(m.size(), 4u);
    EXPECT_GT(std::atoll(m[3].c_str()), 0);
    maps += m[1] == "/lmm_smoke/map";
    locals += m[1] == "/lmm_smoke/local_map";
  }
  EXPECT_EQ(maps, 1u);
  EXPECT_GE(locals, 1u);
  EXPECT_LE(locals, builds.size());
  fs::remove_all(dir);
}
