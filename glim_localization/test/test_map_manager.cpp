#include <algorithm>
#include <cmath>
#include <filesystem>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <tuple>
#include <utility>
#include <vector>

#include <gtest/gtest.h>
#include <unistd.h>

#include <glim_localization/map/map_io.hpp>
#include <glim_localization/map/map_manager.hpp>
#include <glim_localization/map/pcd_map.hpp>

#include "synthetic/synthetic_map.hpp"

namespace fs = std::filesystem;
using namespace glim_localization;
using namespace glim_localization::test;

namespace {

std::vector<int> ids(const std::vector<MapTile::ConstPtr>& tiles) {
  std::vector<int> result;
  for (const auto& tile : tiles) {
    result.push_back(tile->id);
  }
  return result;
}

Eigen::Isometry3d pose_at(double x) {
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.translation() = Eigen::Vector3d(x, 0.0, 1.0);
  return T;
}

}  // namespace

class MapManagerTest : public testing::Test {
protected:
  static void SetUpTestSuite() {
    dir_ = new fs::path(fs::temp_directory_path() / ("glim_loc_map_manager_" + std::to_string(::getpid())));
    fs::remove_all(*dir_);
    SyntheticMapParams params;
    params.point_spacing = 0.4;
    truth_ = new SyntheticMap(write_synthetic_dump(dir_->string(), params));
    manager_ = new MapManager();
    ASSERT_TRUE(manager_->load(dir_->string()));
  }
  static void TearDownTestSuite() {
    delete manager_;
    delete truth_;
    fs::remove_all(*dir_);
    delete dir_;
  }

  static fs::path* dir_;
  static SyntheticMap* truth_;
  static MapManager* manager_;
};

fs::path* MapManagerTest::dir_ = nullptr;
SyntheticMap* MapManagerTest::truth_ = nullptr;
MapManager* MapManagerTest::manager_ = nullptr;

TEST_F(MapManagerTest, BuildsTilesWithVoxelmaps) {
  ASSERT_EQ(manager_->size(), 8u);
  for (const auto& truth : truth_->submaps) {
    const auto tile = manager_->tile(truth.id);
    ASSERT_NE(tile, nullptr);
    EXPECT_EQ(tile->points->size(), truth.num_points);
    ASSERT_EQ(tile->voxelmaps.size(), 3u);
    EXPECT_DOUBLE_EQ(tile->voxelmaps[0]->voxel_resolution(), 0.5);
    EXPECT_DOUBLE_EQ(tile->voxelmaps[1]->voxel_resolution(), 1.0);
    EXPECT_DOUBLE_EQ(tile->voxelmaps[2]->voxel_resolution(), 2.0);
    EXPECT_TRUE((tile->bbox_min.array() <= tile->T_world_origin.translation().array()).all());
    EXPECT_TRUE((tile->bbox_max.array() >= tile->T_world_origin.translation().array()).all());
  }
  EXPECT_EQ(manager_->tile(99), nullptr);
}

TEST_F(MapManagerTest, TilesListsEveryTileById) {
  const auto tiles = manager_->tiles();
  ASSERT_EQ(tiles.size(), truth_->submaps.size());
  for (size_t i = 0; i < tiles.size(); i++) {
    EXPECT_EQ(tiles[i], manager_->tile(tiles[i]->id));
    if (i > 0) {
      EXPECT_LT(tiles[i - 1]->id, tiles[i]->id);
    }
  }
  EXPECT_TRUE(MapManager().tiles().empty());
}

// Tile k of the fixture has its origin at x = 10 k and holds the points within 15 m of it, so its box spans about
// x in [10 k - 14.8, 10 k + 14.8], y in [-5, 5] and z in [0, 3]. The extents depend on the noise by about 0.2 m
// (for example -14.82 to 14.81 for tile 0), so the tests with hand-computed values use margins larger than that.
TEST_F(MapManagerTest, QueryOrdersByBoxDistanceThenOriginDistanceThenId) {
  // At x = 30 the boxes of tiles 2, 3 and 4 contain the pose (distance 0), ordered by origin distance 0, 10, 10 and
  // then by id. Tiles 1 and 5 are about 5.0 and 5.2 m from the pose (more than 4, less than 12), tiles 0 and 6 about 15.2 m.
  EXPECT_EQ(ids(manager_->query(pose_at(30.0), 25.0, 5)), (std::vector<int>{3, 2, 4, 1, 5}));
  // Radius 12 reaches the boxes of tiles 1 and 5 (about 5.0 and 5.2 m), which the origins (20 m away) did not
  EXPECT_EQ(ids(manager_->query(pose_at(30.0), 12.0, 5)), (std::vector<int>{3, 2, 4, 1, 5}));
  EXPECT_EQ(ids(manager_->query(pose_at(30.0), 4.0, 5)), (std::vector<int>{3, 2, 4}));
  EXPECT_EQ(ids(manager_->query(pose_at(30.0), 25.0, 2)), (std::vector<int>{3, 2}));
  // At x = 32 tiles 2, 3 and 4 still contain the pose; origin distances 12, 2, 8
  EXPECT_EQ(ids(manager_->query(pose_at(32.0), 25.0, 2)), (std::vector<int>{3, 4}));
}

TEST_F(MapManagerTest, QueryHandlesLimits) {
  EXPECT_TRUE(manager_->query(pose_at(1000.0), 25.0, 5).empty());
  EXPECT_EQ(manager_->query(pose_at(30.0), 1000.0, 100).size(), 8u);
  EXPECT_TRUE(manager_->query(pose_at(30.0), 0.0, 5).empty());
  EXPECT_TRUE(manager_->query(pose_at(30.0), -1.0, 5).empty());
  EXPECT_TRUE(manager_->query(pose_at(30.0), 25.0, 0).empty());
}

TEST_F(MapManagerTest, ConcurrentQueriesAgree) {
  const auto expected = ids(manager_->query(pose_at(30.0), 25.0, 5));
  std::vector<std::vector<int>> results(4);
  std::vector<std::thread> threads;
  for (int t = 0; t < 4; t++) {
    threads.emplace_back([&results, t] {
      for (int i = 0; i < 200; i++) {
        results[t] = ids(manager_->query(pose_at(30.0), 25.0, 5));
      }
    });
  }
  for (auto& thread : threads) {
    thread.join();
  }
  for (const auto& result : results) {
    EXPECT_EQ(result, expected);
  }
}

TEST_F(MapManagerTest, FailedLoadKeepsCurrentMap) {
  MapManager manager;
  ASSERT_TRUE(manager.load(dir_->string()));
  const auto held = manager.tile(3);
  EXPECT_FALSE(manager.load((*dir_ / "does_not_exist").string()));
  EXPECT_EQ(manager.size(), 8u);
  EXPECT_EQ(ids(manager.query(pose_at(30.0), 12.0, 1)), (std::vector<int>{3}));
  EXPECT_EQ(manager.tile(3), held);
}

// Along the fixture path, at several radii and tile limits, query equals a recomputation from the tile boxes and origins
// (box distance within the radius, then origin distance, then id). It repeats the formula of query over the same boxes,
// so it does not catch a dropped z term or a shifted box on its own; the hand-computed BlockMapTest cases are the
// independent check. It does cover the ranking and the cut to k at many poses, including the tiles that contain the pose.
TEST_F(MapManagerTest, QueryMatchesTheBoxRankingAlongThePath) {
  const auto tiles = manager_->tiles();
  ASSERT_EQ(tiles.size(), 8u);
  int poses = 0;
  int containing_checked = 0;
  for (const double radius : {12.0, 25.0, 60.0}) {
    for (const int k : {2, 5, 8}) {
      for (const double y : {0.0, 7.0}) {
        for (double x = 0.0; x <= 70.0; x += 1.0, poses++) {
          Eigen::Isometry3d pose = pose_at(x);
          pose.translation().y() = y;
          const Eigen::Vector3d p = pose.translation();

          struct Ranked {
            double box, origin;
            int id;
            bool contains;
          };
          std::vector<Ranked> ranked;
          for (const auto& tile : tiles) {
            const Eigen::Vector3d outside = (tile->bbox_min - p).cwiseMax(p - tile->bbox_max).cwiseMax(0.0);
            if (outside.norm() <= radius) {
              const double origin = (tile->T_world_origin.translation() - p).norm();
              ranked.push_back({outside.norm(), origin, tile->id, outside.norm() == 0.0});
            }
          }
          std::sort(ranked.begin(), ranked.end(), [](const Ranked& a, const Ranked& b) {
            return std::tie(a.box, a.origin, a.id) < std::tie(b.box, b.origin, b.id);
          });
          std::vector<int> expected;
          for (size_t i = 0; i < ranked.size() && i < static_cast<size_t>(k); i++) {
            expected.push_back(ranked[i].id);
            if (ranked[i].contains) {
              containing_checked++;
            }
          }
          const auto result = ids(manager_->query(pose, radius, k));
          EXPECT_EQ(result, expected) << "radius " << radius << " k " << k << " at (" << x << ", " << y << ")";
        }
      }
    }
  }
  EXPECT_EQ(poses, 3 * 3 * 2 * 71);
  // The containing tiles are in the expected results, so the comparison above covers them (not an empty check)
  EXPECT_GT(containing_checked, 500);
}

TEST(MapManagerEmpty, QueriesReturnNothing) {
  MapManager manager;
  EXPECT_EQ(manager.size(), 0u);
  EXPECT_EQ(manager.tile(0), nullptr);
  EXPECT_TRUE(manager.query(Eigen::Isometry3d::Identity(), 10.0, 3).empty());
}

TEST(MapManagerParams, RejectsInvalidResolution) {
  MapManagerParams params;
  params.voxel_resolutions = {0.5, 0.0};
  MapManager manager(params);
  EXPECT_FALSE(manager.load("/nonexistent"));
}

// On a loadable map, so that the resolutions are the only reason for a failure
TEST_F(MapManagerTest, RejectsResolutionsThatAreNotPositiveOrNotStrictlyAscending) {
  const double inf = std::numeric_limits<double>::infinity();
  const std::vector<std::vector<double>> rejected = {
    {},                                            // Empty
    {0.5, 0.0},                                    // Zero
    {-1.0, 1.0},                                   // Negative
    {0.5, std::numeric_limits<double>::quiet_NaN()},  // NaN
    {0.5, inf},                                    // Infinite
    {2.0, 1.0, 0.5},                               // Descending
    {0.5, 0.5, 1.0},                               // Duplicate
    {1.0, 1.0},                                    // Duplicate only
    {0.5, 2.0, 1.0},                               // Unsorted
    {1.0, 0.5, 2.0},                               // Unsorted, first above second
  };
  for (const auto& resolutions : rejected) {
    MapManagerParams params;
    params.voxel_resolutions = resolutions;
    MapManager manager(params);
    EXPECT_FALSE(manager.load(dir_->string())) << ::testing::PrintToString(resolutions);
    EXPECT_EQ(manager.size(), 0u) << ::testing::PrintToString(resolutions);
  }
}

TEST_F(MapManagerTest, AcceptsStrictlyAscendingResolutionsInTheGivenOrder) {
  const std::vector<std::vector<double>> accepted = {{1.0}, {0.25, 4.0}, {0.5, 0.75, 1.0, 3.0}};
  for (const auto& resolutions : accepted) {
    MapManagerParams params;
    params.voxel_resolutions = resolutions;
    MapManager manager(params);
    ASSERT_TRUE(manager.load(dir_->string())) << ::testing::PrintToString(resolutions);
    ASSERT_EQ(manager.size(), 8u);
    for (const auto& tile : manager.tiles()) {
      ASSERT_EQ(tile->voxelmaps.size(), resolutions.size());
      for (size_t i = 0; i < resolutions.size(); i++) {
        // Level 0 is the finest: map factors and the inlier ratio rely on that order
        EXPECT_DOUBLE_EQ(tile->voxelmaps[i]->voxel_resolution(), resolutions[i]) << "tile " << tile->id << " level " << i;
      }
    }
  }
}

// Maps made of axis-aligned blocks of points, so the tile boxes are known exactly. PCD maps become tiles by 20 m
// cell in x and y with the origin at the centroid and ids in (x, y) cell order.
namespace {

struct Block {
  std::vector<double> xs, ys, zs;  // The points are the grid of these values (dyadic, so boxes and centroids are exact)
};

class BlockMapTest : public testing::Test {
protected:
  void SetUp() override {
    const std::string test_name = ::testing::UnitTest::GetInstance()->current_test_info()->name();
    dir_ = fs::temp_directory_path() / ("glim_loc_block_map_" + std::to_string(::getpid()) + "_" + test_name);
    fs::remove_all(dir_);
    fs::create_directories(dir_);
  }
  void TearDown() override { fs::remove_all(dir_); }

  /// Write the blocks as one PCD and load it. Each block must stay inside one 20 m cell.
  void load(const std::vector<Block>& blocks, MapManager& manager) {
    PcdPoints points;
    for (const auto& block : blocks) {
      for (const double x : block.xs) {
        for (const double y : block.ys) {
          for (const double z : block.zs) {
            points.emplace_back(x, y, z, 1.0);
          }
        }
      }
    }
    LoadedSubmaps submaps;
    ASSERT_TRUE(build_pcd_submaps(points, PcdMapParams(), submaps));
    const fs::path map = dir_ / ("map" + std::to_string(count_++));
    ASSERT_TRUE(save_compiled_map(map.string(), submaps, "pcd"));
    ASSERT_TRUE(manager.load(map.string()));
    ASSERT_EQ(manager.size(), blocks.size());
  }

  static Eigen::Isometry3d at(double x, double y, double z) {
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
    T.translation() = Eigen::Vector3d(x, y, z);
    return T;
  }

  static std::vector<double> range(double lo, double step, int n) {
    std::vector<double> values;
    for (int i = 0; i < n; i++) {
      values.push_back(lo + step * i);
    }
    return values;
  }

  fs::path dir_;
  int count_ = 0;
};

}  // namespace

// A tile that contains the pose comes first, although the origin of a tile outside its box is nearer
TEST_F(BlockMapTest, ATileContainingThePoseIsFirst) {
  // Tile 0: x 0 to 19.5 (origin x = 9.75). Tile 1: x 20 to 20.5 (origin x = 20.25)
  MapManager manager;
  load({{range(0.0, 0.5, 40), range(5.0, 1.0, 10), {0.0, 1.0}}, {range(20.0, 0.5, 2), range(5.0, 1.0, 10), {0.0, 1.0}}}, manager);
  const auto pose = at(19.0, 10.0, 0.5);

  const auto t0 = manager.tile(0);
  const auto t1 = manager.tile(1);
  ASSERT_TRUE(t0 && t1);
  // The preconditions: tile 1 has the nearer origin, tile 0 contains the pose, tile 1 does not
  const auto origin_distance = [&](const MapTile::ConstPtr& t) { return (t->T_world_origin.translation() - pose.translation()).norm(); };
  EXPECT_LT(origin_distance(t1), origin_distance(t0));
  EXPECT_TRUE((t0->bbox_min.array() <= pose.translation().array()).all() &&
              (t0->bbox_max.array() >= pose.translation().array()).all());
  EXPECT_GT(t1->bbox_min.x(), pose.translation().x());

  EXPECT_EQ(ids(manager.query(pose, 10.0, 2)), (std::vector<int>{0, 1}));
  EXPECT_EQ(ids(manager.query(pose, 10.0, 1)), (std::vector<int>{0}));
  // Radius 5: the origin of tile 0 is 9.25 m away, but its box contains the pose; tile 1 is 1 m away
  EXPECT_EQ(ids(manager.query(pose, 5.0, 2)), (std::vector<int>{0, 1}));
}

// A tile enters exactly when the distance to its box crosses the radius, on each axis and in 3D
TEST_F(BlockMapTest, TheBoxDistanceDecidesPerAxisAndInThreeDimensions) {
  const std::vector<double> s = range(0.0, 1.0, 6);
  const auto expect_enters_at = [&](const std::vector<Block>& blocks, double radius, const Eigen::Vector3d& near_pose,
                                    const Eigen::Vector3d& far_pose) {
    MapManager manager;
    load(blocks, manager);
    ASSERT_EQ(manager.size(), 1u);
    EXPECT_EQ(ids(manager.query(at(near_pose.x(), near_pose.y(), near_pose.z()), radius, 5)), (std::vector<int>{0}));
    EXPECT_TRUE(manager.query(at(far_pose.x(), far_pose.y(), far_pose.z()), radius, 5).empty());
  };
  // The box is x, y in [0, 5] and z in [30, 35] (the PCD tile holds all z; it is cell (0, 0) for x, y in [0, 20)).
  const Block box = {s, s, range(30.0, 1.0, 6)};
  // z only: 9.9 m below the box against 10.1 m
  expect_enters_at({box}, 10.0, Eigen::Vector3d(2.5, 2.5, 20.1), Eigen::Vector3d(2.5, 2.5, 19.9));
  // z above the box too
  expect_enters_at({box}, 10.0, Eigen::Vector3d(2.5, 2.5, 44.9), Eigen::Vector3d(2.5, 2.5, 45.1));
  // y only
  expect_enters_at({{s, range(30.0, 1.0, 6), s}}, 10.0, Eigen::Vector3d(2.5, 20.1, 2.5), Eigen::Vector3d(2.5, 19.9, 2.5));
  // x only
  expect_enters_at({{range(30.0, 1.0, 6), s, s}}, 10.0, Eigen::Vector3d(20.1, 2.5, 2.5), Eigen::Vector3d(19.9, 2.5, 2.5));
  // All three at once: the offsets 6, 6, 6 give 10.39, within 10.5 and outside 10. A box distance by axis (the
  // largest offset) would accept it at 10.
  expect_enters_at({{range(30.0, 1.0, 6), range(30.0, 1.0, 6), range(30.0, 1.0, 6)}}, 10.5, Eigen::Vector3d(24.0, 24.0, 24.0),
                   Eigen::Vector3d(23.9, 23.9, 23.9));
  MapManager corner;
  load({{range(30.0, 1.0, 6), range(30.0, 1.0, 6), range(30.0, 1.0, 6)}}, corner);
  EXPECT_TRUE(corner.query(at(24.0, 24.0, 24.0), 10.0, 5).empty());
}

// The radius is inclusive: a box exactly radius away is a candidate, the next smaller radius excludes it
TEST_F(BlockMapTest, ABoxExactlyAtTheRadiusIsACandidate) {
  MapManager manager;
  load({{range(0.0, 0.5, 4), range(30.0, 0.5, 4), {0.0, 1.0}}}, manager);
  const auto tile = manager.tile(0);
  ASSERT_NE(tile, nullptr);
  // The pose is inside the box in x and z, so the distance is the y term alone, computed the way query computes it
  const Eigen::Isometry3d pose = at(0.5, 20.0, 0.5);
  const double radius = tile->bbox_min.y() - pose.translation().y();
  ASSERT_GT(radius, 9.0);
  ASSERT_LT(radius, 11.0);
  EXPECT_EQ(ids(manager.query(pose, radius, 5)), (std::vector<int>{0}));
  EXPECT_TRUE(manager.query(pose, std::nextafter(radius, 0.0), 5).empty());
}

// Equal box distance: the nearer origin first. Equal in both: the lower id.
TEST_F(BlockMapTest, TiesGoByOriginDistanceThenId) {
  const std::vector<double> xs = range(0.0, 0.5, 4);     // 0 to 1.5, centroid 0.75 in the cell
  const std::vector<double> xs1 = range(20.0, 0.5, 4);   // 20 to 21.5, centroid 20.75
  const std::vector<double> zs = {0.0, 0.5};
  {
    // Mirrored tiles (the tie-break direction is checked here; a missing tie-break is not, because libstdc++'s
    // libstdc++'s std::sort of so few elements keeps the load order, which is the id order).
    // The pose at x = 10.75 is 9.25 m from both boxes and 10 m from both origins.
    MapManager manager;
    load({{xs, range(5.0, 0.5, 4), zs}, {xs1, range(5.0, 0.5, 4), zs}}, manager);
    const auto pose = at(10.75, 5.75, 0.25);
    ASSERT_TRUE(manager.tile(0) && manager.tile(1));
    const auto origin_distance = [&](int id) { return (manager.tile(id)->T_world_origin.translation() - pose.translation()).norm(); };
    EXPECT_EQ(origin_distance(0), origin_distance(1));
    EXPECT_EQ(pose.translation().x() - manager.tile(0)->bbox_max.x(), manager.tile(1)->bbox_min.x() - pose.translation().x());
    EXPECT_EQ(ids(manager.query(pose, 20.0, 2)), (std::vector<int>{0, 1}));
    EXPECT_EQ(ids(manager.query(pose, 20.0, 1)), (std::vector<int>{0}));
  }
  {
    // Tile 0 is stretched in y (y = 5, 5.5, 6, 9.5; centroid 6.5), so its origin is farther from the pose than the
    // origin of tile 1 (y centroid 5.75). Both boxes are 9.25 m away. Tile 1 first although its id is higher.
    MapManager manager;
    load({{xs, {5.0, 5.5, 6.0, 9.5}, zs}, {xs1, range(5.0, 0.5, 4), zs}}, manager);
    const auto pose = at(10.75, 5.75, 0.25);
    EXPECT_EQ(pose.translation().x() - manager.tile(0)->bbox_max.x(), manager.tile(1)->bbox_min.x() - pose.translation().x());
    const auto origin_distance = [&](int id) { return (manager.tile(id)->T_world_origin.translation() - pose.translation()).norm(); };
    EXPECT_GT(origin_distance(0), origin_distance(1));
    EXPECT_EQ(ids(manager.query(pose, 20.0, 2)), (std::vector<int>{1, 0}));
    EXPECT_EQ(ids(manager.query(pose, 20.0, 1)), (std::vector<int>{1}));
  }
}

// Many tiles with the same box and the same origin: only the id decides. libstdc++'s std::sort keeps the order of 16 elements or
// fewer whatever the comparator says (insertion sort), so a missing id tie-break shows only with more tiles than that.
TEST_F(BlockMapTest, ManyTilesAtTheSameDistanceComeBackById) {
  PcdPoints points;
  for (const double x : range(0.0, 0.5, 4)) {
    for (const double y : range(5.0, 0.5, 4)) {
      for (const double z : {0.0, 0.5}) {
        points.emplace_back(x, y, z, 1.0);
      }
    }
  }
  LoadedSubmaps one;
  ASSERT_TRUE(build_pcd_submaps(points, PcdMapParams(), one));
  ASSERT_EQ(one.size(), 1u);

  const int num_tiles = 40;
  LoadedSubmaps submaps;
  for (int i = 0; i < num_tiles; i++) {
    submaps.push_back(one.front());
    submaps.back().id = i;
  }
  const fs::path map = dir_ / "copies";
  ASSERT_TRUE(save_compiled_map(map.string(), submaps, "pcd"));
  MapManager manager;
  ASSERT_TRUE(manager.load(map.string()));
  ASSERT_EQ(manager.size(), static_cast<size_t>(num_tiles));
  ASSERT_GT(num_tiles, 16);

  std::vector<int> all(num_tiles);
  for (int i = 0; i < num_tiles; i++) {
    all[i] = i;
  }
  EXPECT_EQ(ids(manager.query(at(10.0, 5.75, 0.25), 20.0, num_tiles)), all);
  EXPECT_EQ(ids(manager.query(at(10.0, 5.75, 0.25), 20.0, 5)), (std::vector<int>{0, 1, 2, 3, 4}));
}

namespace {

/// A tile of which only the box and the origin (the box centre) are set
MapTile::ConstPtr box_tile(int id, const Eigen::Vector3d& min, const Eigen::Vector3d& max) {
  auto tile = std::make_shared<MapTile>();
  tile->id = id;
  tile->T_world_origin = Eigen::Isometry3d::Identity();
  tile->T_world_origin.translation() = 0.5 * (min + max);
  tile->bbox_min = min;
  tile->bbox_max = max;
  return tile;
}

/// nx x ny disjoint square tiles of `size`, 4 m high
std::vector<MapTile::ConstPtr> tile_grid(int nx, int ny, double size) {
  std::vector<MapTile::ConstPtr> tiles;
  for (int i = 0; i < nx; i++) {
    for (int j = 0; j < ny; j++) {
      tiles.push_back(box_tile(i * ny + j, Eigen::Vector3d(i * size, j * size, 0.0), Eigen::Vector3d((i + 1) * size, (j + 1) * size, 4.0)));
    }
  }
  return tiles;
}

}  // namespace

TEST(MaxTilesWithinTest, CountsTheBoxesAroundTheBestTileCentre) {
  EXPECT_EQ(max_tiles_within(tile_grid(7, 7, 20.0), 60.0), 45);  // The four corner tiles are 70.7 m away
  EXPECT_EQ(max_tiles_within(tile_grid(9, 9, 50.0), 60.0), 9);
  EXPECT_EQ(max_tiles_within(tile_grid(9, 9, 100.0), 60.0), 5);
  EXPECT_EQ(max_tiles_within(tile_grid(2, 2, 50.0), 60.0), 4);
  EXPECT_EQ(max_tiles_within(tile_grid(15, 1, 20.0), 60.0), 7);  // A corridor
  EXPECT_EQ(max_tiles_within(tile_grid(1, 1, 20.0), 60.0), 1);
  EXPECT_EQ(max_tiles_within({}, 60.0), 0);
  for (const double radius : {0.0, -1.0, std::numeric_limits<double>::infinity(), std::numeric_limits<double>::quiet_NaN()}) {
    EXPECT_EQ(max_tiles_within(tile_grid(2, 2, 50.0), radius), 0) << radius;
  }
}

TEST(MaxTilesWithinTest, ABoxExactlyAtTheRadiusCounts) {
  // From the centre (5, 5, 2) of tile 0, the box of tile 1 starts 10 m away in x; from tile 1's centre, tile 0 is 13 m away
  const std::vector<MapTile::ConstPtr> tiles = {
    box_tile(0, Eigen::Vector3d(0.0, 0.0, 0.0), Eigen::Vector3d(10.0, 10.0, 4.0)),
    box_tile(1, Eigen::Vector3d(15.0, 0.0, 0.0), Eigen::Vector3d(31.0, 10.0, 4.0))};
  EXPECT_EQ(max_tiles_within(tiles, 10.0), 2);
  EXPECT_EQ(max_tiles_within(tiles, std::nextafter(10.0, 0.0)), 1);
}

// Tiles of unequal size: the 1 m strips left over by a 100 m grid count as tiles too
TEST(MaxTilesWithinTest, CountsTinyTilesNextToLargeOnes) {
  auto tiles = tile_grid(2, 1, 100.0);
  tiles.push_back(box_tile(2, Eigen::Vector3d(200.0, 0.0, 0.0), Eigen::Vector3d(201.0, 100.0, 4.0)));
  tiles.push_back(box_tile(3, Eigen::Vector3d(0.0, 100.0, 0.0), Eigen::Vector3d(100.0, 101.0, 4.0)));
  tiles.push_back(box_tile(4, Eigen::Vector3d(100.0, 100.0, 0.0), Eigen::Vector3d(200.0, 101.0, 4.0)));
  tiles.push_back(box_tile(5, Eigen::Vector3d(200.0, 100.0, 0.0), Eigen::Vector3d(201.0, 101.0, 4.0)));
  // From the centre (150, 100.5) of tile 4 all six are within 50.002 m
  EXPECT_EQ(max_tiles_within(tiles, 60.0), 6);
}

// Above 2000 tiles only a part of the centres is tested: in a uniform map that changes nothing, and a cluster that
// spans more tiles than the sampling step is still found wherever it is in the order.
TEST(MaxTilesWithinTest, SamplesTheCentresOfLargeMaps) {
  auto tiles = tile_grid(4500, 1, 20.0);
  EXPECT_EQ(max_tiles_within(tiles, 60.0), 7);
  for (int i = 0; i < 10; i++) {
    const Eigen::Vector3d min(1e6 + i, 0.0, 0.0);
    tiles.push_back(box_tile(4500 + i, min, min + Eigen::Vector3d(1.0, 1.0, 1.0)));
  }
  EXPECT_EQ(max_tiles_within(tiles, 60.0), 10);
}

TEST_F(MapManagerTest, MaxTilesWithinAgreesWithQuery) {
  const auto tiles = manager_->tiles();
  for (const double radius : {4.0, 12.0, 25.0, 60.0}) {
    size_t most = 0;
    for (const auto& tile : tiles) {
      Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
      pose.translation() = 0.5 * (tile->bbox_min + tile->bbox_max);
      most = std::max(most, manager_->query(pose, radius, 100).size());
    }
    EXPECT_EQ(max_tiles_within(tiles, radius), static_cast<int>(most)) << radius;
  }
}

TEST_F(MapManagerTest, SourceIsTheOneOfTheLoadedMap) {
  MapManager manager;
  EXPECT_EQ(manager.source(), "");
  ASSERT_TRUE(manager.load(dir_->string()));
  EXPECT_EQ(manager.source(), "glim_dump");
  EXPECT_FALSE(manager.load((*dir_ / "does_not_exist").string()));
  EXPECT_EQ(manager.source(), "glim_dump");
}
