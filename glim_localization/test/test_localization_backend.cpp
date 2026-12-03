#include <algorithm>
#include <filesystem>
#include <fstream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <spdlog/sinks/ostream_sink.h>
#include <spdlog/spdlog.h>
#include <unistd.h>

#include <glim/util/config.hpp>

#include <glim_localization/map/map_io.hpp>
#include <glim_localization/map/map_manager.hpp>
#include <glim_localization/map/pcd_map.hpp>
#include <glim_localization/odometry/localization_backend.hpp>
#include <glim_localization/odometry/odometry_estimation_localization_cpu.hpp>

#include "synthetic/synthetic_map.hpp"

namespace fs = std::filesystem;
using namespace glim_localization;
using namespace glim_localization::test;

TEST(LocalizationBackendTest, ShippedConfigsSelectTheirBackend) {
  glim::GlobalConfig::instance(GLIM_LOCALIZATION_CONFIG_DIR, true);
  EXPECT_EQ(localization_backend_from_config(), LocalizationBackend::CPU);
  glim::GlobalConfig::instance((fs::path(GLIM_LOCALIZATION_CONFIG_DIR) / "gpu").string(), true);
  EXPECT_EQ(localization_backend_from_config(), LocalizationBackend::GPU);
  EXPECT_EQ(to_string(LocalizationBackend::CPU), "cpu");
  EXPECT_EQ(to_string(LocalizationBackend::GPU), "gpu");
}

TEST(LocalizationBackendTest, RejectsOtherModules) {
  const fs::path dir = fs::temp_directory_path() / ("glim_loc_backend_" + std::to_string(::getpid()));
  fs::remove_all(dir);
  fs::create_directories(dir);
  std::ofstream(dir / "config.json") << R"({"global": {"config_odometry": "config_odometry.json"}})";
  std::ofstream(dir / "config_odometry.json") << R"({"odometry_estimation": {"so_name": "libodometry_estimation_cpu.so"}})";
  glim::GlobalConfig::instance(dir.string(), true);
  EXPECT_THROW(localization_backend_from_config(), std::runtime_error);
  fs::remove_all(dir);
}

TEST(LocalizationBackendTest, CreatesTheCpuModule) {
  glim::GlobalConfig::instance(GLIM_LOCALIZATION_CONFIG_DIR, true);
  const fs::path dir = fs::temp_directory_path() / ("glim_loc_backend_map_" + std::to_string(::getpid()));
  fs::remove_all(dir);
  SyntheticMapParams map_params;
  map_params.num_submaps = 2;
  write_synthetic_dump(dir.string(), map_params);
  auto map = std::make_shared<MapManager>();
  ASSERT_TRUE(map->load(dir.string()));

  const auto params = make_localization_params(LocalizationBackend::CPU);
  ASSERT_TRUE(dynamic_cast<OdometryEstimationLocalizationCPU::Params*>(params.get()));
  const auto odometry = make_localization_odometry(*params, map);
  ASSERT_TRUE(dynamic_cast<OdometryEstimationLocalizationCPU*>(odometry.get()));
  EXPECT_STREQ(odometry->backend_name(), "cpu");
  EXPECT_EQ(odometry->map(), map);
  fs::remove_all(dir);
}

// The map parameters that the module, the R2 node and the replay tool all build their MapManager with (#189)
TEST(LocalizationMapParamsTest, CarryMapVoxelResolutionsToTheLoadedMap) {
  glim::GlobalConfig::instance(GLIM_LOCALIZATION_CONFIG_DIR, true);
  const fs::path dir = fs::temp_directory_path() / ("glim_loc_map_params_" + std::to_string(::getpid()));
  fs::remove_all(dir);
  SyntheticMapParams map_params;
  map_params.num_submaps = 2;
  write_synthetic_dump(dir.string(), map_params);

  OdometryEstimationLocalizationCPU::Params params;
  EXPECT_EQ(localization_map_params(params).voxel_resolutions, (std::vector<double>{0.5, 1.0, 2.0}));
  params.map_path = dir.string();
  for (const std::vector<double>& resolutions : {std::vector<double>{1.0}, std::vector<double>{0.25, 0.5, 1.0}}) {
    params.map_voxel_resolutions = resolutions;
    EXPECT_EQ(localization_map_params(params).voxel_resolutions, resolutions);
    // As the replay tool loads it, and as the module does
    MapManager replay_map(localization_map_params(params));
    ASSERT_TRUE(replay_map.load(params.map_path));
    const auto module_map = load_localization_map(params);
    for (const auto* map : {static_cast<const MapManager*>(&replay_map), module_map.get()}) {
      ASSERT_GT(map->size(), 0u);
      for (const auto& tile : map->tiles()) {
        ASSERT_EQ(tile->voxelmaps.size(), resolutions.size());
        for (size_t i = 0; i < resolutions.size(); i++) {
          EXPECT_DOUBLE_EQ(tile->voxelmaps[i]->voxel_resolution(), resolutions[i]) << "tile " << tile->id << " level " << i;
        }
      }
    }
  }
  fs::remove_all(dir);
}

TEST(LocalizationBackendTest, GpuNeedsACudaBuild) {
  glim::GlobalConfig::instance((fs::path(GLIM_LOCALIZATION_CONFIG_DIR) / "gpu").string(), true);
  if (gpu_backend_available()) {
    GTEST_SKIP() << "CUDA build: covered by test_localization_odometry_gpu";
  }
  EXPECT_THROW(make_localization_params(LocalizationBackend::GPU), std::runtime_error);
}

// The warning for more disjoint tiles within the search radius than map_max_submaps, at the load of the module's own map
class TileCountWarningTest : public testing::Test {
protected:
  void SetUp() override {
    glim::GlobalConfig::instance(GLIM_LOCALIZATION_CONFIG_DIR, true);
    dir_ = fs::temp_directory_path() / ("glim_loc_tile_warning_" + std::to_string(::getpid()) + "_" +
                                        ::testing::UnitTest::GetInstance()->current_test_info()->name());
    fs::remove_all(dir_);
    sink_ = std::make_shared<spdlog::sinks::ostream_sink_mt>(log_);
    spdlog::default_logger()->sinks().push_back(sink_);
  }
  void TearDown() override {
    auto& sinks = spdlog::default_logger()->sinks();
    sinks.erase(std::remove(sinks.begin(), sinks.end(), sink_), sinks.end());
    fs::remove_all(dir_);
  }

  /// A compiled map of n x n disjoint tiles; each holds points over almost its whole cell.
  std::string write_map(int n, double grid_size, const std::string& source) {
    PcdPoints points;
    for (int i = 0; i < n; i++) {
      for (int j = 0; j < n; j++) {
        for (const double x : {0.0, 0.5 * grid_size, grid_size - 0.5}) {
          for (const double y : {0.0, 0.5 * grid_size, grid_size - 0.5}) {
            for (const double z : {0.0, 0.5}) {
              points.emplace_back(i * grid_size + x, j * grid_size + y, z, 1.0);
            }
          }
        }
      }
    }
    PcdMapParams params;
    params.grid_size = grid_size;
    LoadedSubmaps submaps;
    EXPECT_TRUE(build_pcd_submaps(points, params, submaps));
    EXPECT_EQ(submaps.size(), static_cast<size_t>(n * n));
    const std::string path = (dir_ / ("map" + std::to_string(count_++))).string();
    EXPECT_TRUE(save_compiled_map(path, submaps, source));
    return path;
  }

  OdometryEstimationLocalizationCPU::Params params(const std::string& map_path, int max_submaps = 5) const {
    OdometryEstimationLocalizationCPU::Params p;
    EXPECT_EQ(p.map_factors.max_submaps, 5);
    EXPECT_EQ(p.map_factors.search_radius, 60.0);
    p.map_path = map_path;
    p.map_factors.max_submaps = max_submaps;
    return p;
  }

  /// The warnings about the tile count logged since the last call
  std::vector<std::string> warnings() {
    std::vector<std::string> result;
    std::istringstream lines(log_.str());
    for (std::string line; std::getline(lines, line);) {
      if (line.find("[warning]") != std::string::npos && line.find("map_max_submaps") != std::string::npos) {
        result.push_back(line);
      }
    }
    log_.str("");
    return result;
  }

  fs::path dir_;
  int count_ = 0;
  std::ostringstream log_;
  std::shared_ptr<spdlog::sinks::ostream_sink_mt> sink_;
};

TEST_F(TileCountWarningTest, WarnsOnceWhenDisjointTilesExceedTheLimit) {
  for (const std::string source : {"pcd", "ply"}) {
    const OdometryEstimationLocalizationCPU odometry(params(write_map(7, 20.0, source)));
    const auto found = warnings();
    ASSERT_EQ(found.size(), 1u) << source;
    EXPECT_NE(found[0].find("up to 45 map tiles"), std::string::npos) << found[0];
    EXPECT_NE(found[0].find("(60 m)"), std::string::npos) << found[0];
    EXPECT_NE(found[0].find("the nearest 5 (map_max_submaps)"), std::string::npos) << found[0];
    EXPECT_NE(found[0].find("--grid-size"), std::string::npos) << found[0];

    // A module that is given a map leaves the warning to whoever loaded it (the R2 node at configure, not per activation)
    const OdometryEstimationLocalizationCPU second(params(""), odometry.map());
    EXPECT_TRUE(warnings().empty());
  }
}

TEST_F(TileCountWarningTest, TheLimitItselfIsEnough) {
  const std::string map = write_map(7, 20.0, "pcd");
  load_localization_map(params(map, 45));
  EXPECT_TRUE(warnings().empty());
  load_localization_map(params(map, 44));
  EXPECT_EQ(warnings().size(), 1u);
}

TEST_F(TileCountWarningTest, QuietForOverlappingOrUnknownSourcesAndSmallMaps) {
  for (const std::string source : {"glim_dump", "unknown"}) {
    load_localization_map(params(write_map(7, 20.0, source)));
    EXPECT_TRUE(warnings().empty()) << source;
  }
  load_localization_map(params(write_map(2, 50.0, "pcd")));
  EXPECT_TRUE(warnings().empty());
}
