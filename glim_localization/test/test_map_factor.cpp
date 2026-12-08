#include <algorithm>
#include <cmath>
#include <filesystem>
#include <memory>
#include <random>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include <gtest/gtest.h>
#include <unistd.h>

#include <gtsam/geometry/Pose3.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/linear/HessianFactor.h>
#include <gtsam/nonlinear/Values.h>

#include <gtsam_points/factors/integrated_vgicp_factor.hpp>
#include <gtsam_points/features/covariance_estimation.hpp>
#include <gtsam_points/optimizers/levenberg_marquardt_ext.hpp>
#include <gtsam_points/types/gaussian_voxelmap_cpu.hpp>
#include <gtsam_points/types/point_cloud_cpu.hpp>

#include <glim_localization/map/map_manager.hpp>
#include <glim_localization/map/tile_prefetch.hpp>
#include <glim_localization/odometry/map_factor_builder.hpp>
#include <glim_localization/odometry/weighted_factor.hpp>

#include "synthetic/synthetic_map.hpp"
#include "synthetic/synthetic_scene.hpp"
#include "synthetic/synthetic_sensor.hpp"

namespace fs = std::filesystem;
using namespace glim_localization;
using namespace glim_localization::test;
using gtsam::symbol_shorthand::X;

namespace {

constexpr double kScanTime = 6.0;

Eigen::Isometry3d perturbation(double tx, double ty, double tz, double yaw_deg, double pitch_deg) {
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.translation() = Eigen::Vector3d(tx, ty, tz);
  T.linear() = (Eigen::AngleAxisd(yaw_deg * M_PI / 180.0, Eigen::Vector3d::UnitZ()) *
                Eigen::AngleAxisd(pitch_deg * M_PI / 180.0, Eigen::Vector3d::UnitY()))
                 .toRotationMatrix();
  return T;
}

}  // namespace

class MapFactorTest : public testing::Test {
protected:
  static void SetUpTestSuite() {
    dir_ = new fs::path(fs::temp_directory_path() / ("glim_loc_map_factor_" + std::to_string(::getpid())));
    fs::remove_all(*dir_);
    SyntheticMapParams params;
    params.num_submaps = 5;
    write_synthetic_dump(dir_->string(), params);
    manager_ = new MapManager();
    ASSERT_TRUE(manager_->load(dir_->string()));

    const auto scans = make_synthetic_scans(make_scene_boxes(params), kScanTime, kScanTime);
    auto cloud = std::make_shared<gtsam_points::PointCloudCPU>(scans.front()->points);
    cloud->add_covs(gtsam_points::estimate_covariances(cloud->points, cloud->size()));
    frame_ = new gtsam_points::PointCloud::ConstPtr(cloud);
  }

  static void TearDownTestSuite() {
    delete frame_;
    delete manager_;
    fs::remove_all(*dir_);
    delete dir_;
  }

  static fs::path* dir_;
  static MapManager* manager_;
  static gtsam_points::PointCloud::ConstPtr* frame_;
};

fs::path* MapFactorTest::dir_ = nullptr;
MapManager* MapFactorTest::manager_ = nullptr;
gtsam_points::PointCloud::ConstPtr* MapFactorTest::frame_ = nullptr;

TEST_F(MapFactorTest, ConvergesFromPerturbedPose) {
  const Eigen::Isometry3d T_truth = synthetic_T_world_imu(kScanTime);
  const Eigen::Isometry3d T_init = T_truth * perturbation(0.3, -0.2, 0.1, 3.0, 0.5);

  const auto map_factors = create_map_factors(*manager_, X(0), *frame_, T_init, MapFactorParams());
  ASSERT_FALSE(map_factors.tiles.empty());
  EXPECT_EQ(map_factors.factors.size(), map_factors.tiles.size() * 3);

  gtsam::Values values;
  values.insert(X(0), gtsam::Pose3(T_init.matrix()));
  gtsam_points::LevenbergMarquardtExtParams lm_params;
  lm_params.setMaxIterations(30);
  values = gtsam_points::LevenbergMarquardtOptimizerExt(map_factors.factors, values, lm_params).optimize();

  const Eigen::Isometry3d T_estimate(values.at<gtsam::Pose3>(X(0)).matrix());
  const Eigen::Isometry3d error = T_truth.inverse() * T_estimate;
  EXPECT_LT(error.translation().norm(), 0.05);
  EXPECT_LT(Eigen::AngleAxisd(error.linear()).angle(), 0.5 * M_PI / 180.0);
  EXPECT_GT(map_inlier_ratio(map_factors.tiles, *frame_, T_estimate), 0.9);
}

TEST_F(MapFactorTest, NoFactorsAwayFromMap) {
  Eigen::Isometry3d T_far = Eigen::Isometry3d::Identity();
  T_far.translation() = Eigen::Vector3d(1000.0, 1000.0, 0.0);
  const auto outside_radius = create_map_factors(*manager_, X(0), *frame_, T_far, MapFactorParams());
  EXPECT_TRUE(outside_radius.tiles.empty());
  EXPECT_TRUE(outside_radius.factors.empty());
  EXPECT_DOUBLE_EQ(map_inlier_ratio(outside_radius.tiles, *frame_, T_far), 0.0);

  // Within the search radius, but the scan does not touch the tiles.
  Eigen::Isometry3d T_side = Eigen::Isometry3d::Identity();
  T_side.translation() = Eigen::Vector3d(20.0, 45.0, 1.0);
  MapFactorParams params;
  params.search_radius = 100.0;
  ASSERT_FALSE(manager_->query(T_side, params.search_radius, params.max_submaps).empty());
  EXPECT_TRUE(create_map_factors(*manager_, X(0), *frame_, T_side, params).tiles.empty());
}

TEST_F(MapFactorTest, NonPositiveWeightCreatesNoFactors) {
  const Eigen::Isometry3d T = synthetic_T_world_imu(kScanTime);
  EXPECT_TRUE(create_map_factors(*manager_, X(0), *frame_, T, MapFactorParams(), 0.0).factors.empty());
  EXPECT_TRUE(create_map_factors(*manager_, X(0), *frame_, T, MapFactorParams(), -1.0).factors.empty());
}

TEST_F(MapFactorTest, WeightScalesInformation) {
  const Eigen::Isometry3d T = synthetic_T_world_imu(kScanTime) * perturbation(0.05, 0.02, 0.01, 0.5, 0.1);
  const auto plain = create_map_factors(*manager_, X(0), *frame_, T, MapFactorParams(), 1.0);
  const auto weighted = create_map_factors(*manager_, X(0), *frame_, T, MapFactorParams(), 0.5);
  ASSERT_FALSE(plain.factors.empty());
  ASSERT_EQ(plain.factors.size(), weighted.factors.size());

  gtsam::Values values;
  values.insert(X(0), gtsam::Pose3(T.matrix()));
  const auto H_plain = std::dynamic_pointer_cast<gtsam::HessianFactor>(plain.factors[0]->linearize(values));
  const auto H_weighted = std::dynamic_pointer_cast<gtsam::HessianFactor>(weighted.factors[0]->linearize(values));
  ASSERT_TRUE(H_plain);
  ASSERT_TRUE(H_weighted);

  const gtsam::Matrix G_plain = H_plain->information();
  EXPECT_TRUE(H_weighted->information().isApprox(0.5 * G_plain, 1e-9));
  const gtsam::Vector g_plain = H_plain->linearTerm();
  const gtsam::Vector g_weighted = H_weighted->linearTerm();
  EXPECT_TRUE(g_weighted.isApprox(0.5 * g_plain, 1e-9));
  EXPECT_NEAR(weighted.factors[0]->error(values), 0.5 * plain.factors[0]->error(values), 1e-6);
}

// The inlier ratio is read at the finest level of 0.5 m or coarser, or at the coarsest level if every level is
// finer (#200), so a finer level added below 0.5 m does not change it.
TEST_F(MapFactorTest, InlierRatioReadsAFixedLevel) {
  const Eigen::Isometry3d T = synthetic_T_world_imu(kScanTime);
  const auto ratio = [&](const std::vector<double>& resolutions) {
    MapManagerParams params;
    params.voxel_resolutions = resolutions;
    MapManager manager(params);
    EXPECT_TRUE(manager.load(dir_->string())) << ::testing::PrintToString(resolutions);
    return map_inlier_ratio(manager.tiles(), *frame_, T);
  };

  const double at_05 = ratio({0.5});
  EXPECT_GT(at_05, 0.5);
  // The default list reads its 0.5 m level, not a coarser one.
  EXPECT_DOUBLE_EQ(ratio({0.5, 1.0, 2.0}), at_05);
  EXPECT_DOUBLE_EQ(ratio({0.25, 0.5}), at_05);
  EXPECT_DOUBLE_EQ(ratio({0.3, 0.5}), at_05);
  EXPECT_DOUBLE_EQ(ratio({0.25, 0.5, 1.0, 2.0}), ratio({0.5, 1.0, 2.0}));
  // The 0.25 m and 1.0 m levels alone give other ratios, so the equalities above are not trivial.
  EXPECT_LT(ratio({0.25}), at_05 - 0.01);
  EXPECT_NE(ratio({1.0}), at_05);

  // Every level finer than 0.5 m: the coarsest one is read.
  const double at_03 = ratio({0.3});
  EXPECT_DOUBLE_EQ(ratio({0.2, 0.3}), at_03);
  EXPECT_LT(ratio({0.2}), at_03 - 0.01);
}

namespace {

using Cpu = gtsam_points::GaussianVoxelMapCPU;

/// The definition of the overlap, written out without bounds: a point counts when the voxel of its transformed
/// position is occupied. The fast path must give this count exactly.
int reference_count(const Cpu& voxelmap, const gtsam_points::PointCloud& frame, const Eigen::Isometry3d& T_target_source) {
  int count = 0;
  for (size_t i = 0; i < frame.size(); i++) {
    const Eigen::Vector4d p = T_target_source * frame.points[i];
    if (voxelmap.lookup_voxel_index(voxelmap.voxel_coord(p)) >= 0) {
      count++;
    }
  }
  return count;
}

/// 200 world poses of the IMU: near the scan pose, at the tile borders, 30 m outside the map, and rotated
std::vector<Eigen::Isometry3d> oracle_poses(const std::vector<MapTile::ConstPtr>& tiles) {
  std::mt19937 rng(271);
  const auto uniform = [&](double lo, double hi) { return std::uniform_real_distribution<double>(lo, hi)(rng); };
  const Eigen::Isometry3d T_truth = synthetic_T_world_imu(kScanTime);

  std::vector<Eigen::Isometry3d> poses;
  while (poses.size() < 200) {
    const auto& tile = tiles[poses.size() % tiles.size()];
    Eigen::Isometry3d T = T_truth;
    switch (poses.size() % 5) {
      case 0:  // Inside: near the scan pose
        T = T_truth * perturbation(uniform(-1.0, 1.0), uniform(-1.0, 1.0), uniform(-0.5, 0.5), uniform(-5.0, 5.0), uniform(-2.0, 2.0));
        break;
      case 1:  // On a border of a tile box, scan pose height
        T.translation() = Eigen::Vector3d(tile->bbox_min.x(), uniform(tile->bbox_min.y(), tile->bbox_max.y()), T_truth.translation().z());
        break;
      case 2:  // On the other border
        T.translation() = Eigen::Vector3d(uniform(tile->bbox_min.x(), tile->bbox_max.x()), tile->bbox_max.y(), T_truth.translation().z());
        break;
      case 3:  // 30 m outside the map
        T.translation() = T_truth.translation() + Eigen::Vector3d(0.0, (poses.size() % 2 == 0 ? 1.0 : -1.0) * (30.0 + uniform(0.0, 5.0)), uniform(0.0, 3.0));
        break;
      default:  // Rotated by 0 to 180 degrees about z, near the scan pose
        T = T_truth * perturbation(uniform(-2.0, 2.0), uniform(-2.0, 2.0), 0.0, uniform(0.0, 180.0), 0.0);
        break;
    }
    poses.push_back(T);
  }
  return poses;
}

}  // namespace

TEST_F(MapFactorTest, OverlapIsALookupOfTheTransformedVoxel) {
  const auto& tiles = manager_->tiles();
  ASSERT_GE(tiles.size(), 3u);
  size_t nonzero = 0;
  size_t partial = 0;
  for (const auto& T_world_imu : oracle_poses(tiles)) {
    std::vector<gtsam_points::GaussianVoxelMap::ConstPtr> voxelmaps;
    std::vector<Eigen::Isometry3d> transforms;
    for (const auto& tile : tiles) {
      const Eigen::Isometry3d T_origin_imu = tile->T_world_origin.inverse() * T_world_imu;
      const auto voxelmap = std::dynamic_pointer_cast<const Cpu>(tile->voxelmaps.back());
      ASSERT_TRUE(voxelmap);
      const double expected = static_cast<double>(reference_count(*voxelmap, **frame_, T_origin_imu)) / (*frame_)->size();
      EXPECT_EQ(gtsam_points::overlap(tile->voxelmaps.back(), *frame_, T_origin_imu), expected);
      voxelmaps.push_back(tile->voxelmaps.back());
      transforms.push_back(T_origin_imu);
    }
    const double multi = gtsam_points::overlap(voxelmaps, *frame_, transforms);
    nonzero += multi > 0.0;
    partial += multi > 0.0 && multi < 1.0;
  }
  // The poses reach both the occupied and the empty voxels, so the equalities above are not trivial.
  EXPECT_GT(nonzero, 50u);
  EXPECT_GT(partial, 20u);
}

namespace {

/// The ratio of the multi-target overlap of gtsam_points at the level map_inlier_ratio reads (the 0.5 m level of the
/// default list, the first)
double reference_inlier_ratio(const std::vector<MapTile::ConstPtr>& tiles, const gtsam_points::PointCloud::ConstPtr& frame, const Eigen::Isometry3d& T_world_imu) {
  std::vector<gtsam_points::GaussianVoxelMap::ConstPtr> voxelmaps;
  std::vector<Eigen::Isometry3d> transforms;
  for (const auto& tile : tiles) {
    voxelmaps.push_back(tile->voxelmaps.front());
    transforms.push_back(tile->T_world_origin.inverse() * T_world_imu);
  }
  return gtsam_points::overlap(voxelmaps, frame, transforms);
}

/// select_map_tiles as it was before the prefilter
std::vector<int> reference_selection(const MapManager& map, const gtsam_points::PointCloud::ConstPtr& frame, const Eigen::Isometry3d& T_world_imu, const MapFactorParams& params) {
  std::vector<int> ids;
  for (const auto& tile : map.query(T_world_imu, params.search_radius, params.max_submaps)) {
    if (gtsam_points::overlap(tile->voxelmaps.back(), frame, tile->T_world_origin.inverse() * T_world_imu) >= params.min_overlap) {
      ids.push_back(tile->id);
    }
  }
  return ids;
}

std::vector<int> ids_of(const std::vector<MapTile::ConstPtr>& tiles) {
  std::vector<int> ids;
  for (const auto& tile : tiles) {
    ids.push_back(tile->id);
  }
  return ids;
}

/// A tile with the same voxelmaps and no bounds
MapTile::ConstPtr without_bounds(const MapTile& tile) {
  auto copy = std::make_shared<MapTile>(tile);
  copy->voxel_bounds.clear();
  return copy;
}

/// Reads the occupied voxel coordinates, which the voxelmap keeps protected
struct OpenVoxelMap : Cpu {
  using Cpu::Cpu;
  std::vector<Eigen::Vector3i> occupied() const {
    std::vector<Eigen::Vector3i> coords;
    for (const auto& voxel : flat_voxels) {
      coords.push_back(voxel->first.coord);
    }
    return coords;
  }
};

}  // namespace

TEST_F(MapFactorTest, InlierRatioEqualsTheOverlapOfGtsamPoints) {
  const auto& tiles = manager_->tiles();
  ASSERT_EQ(tiles[0]->voxel_bounds.size(), tiles[0]->voxelmaps.size());
  size_t partial = 0;
  for (const auto& T_world_imu : oracle_poses(tiles)) {
    const double all = reference_inlier_ratio(tiles, *frame_, T_world_imu);
    EXPECT_EQ(map_inlier_ratio(tiles, *frame_, T_world_imu), all);
    partial += all > 0.0 && all < 1.0;
    for (const auto& tile : tiles) {
      EXPECT_EQ(map_inlier_ratio({tile}, *frame_, T_world_imu), reference_inlier_ratio({tile}, *frame_, T_world_imu));
    }
  }
  EXPECT_GT(partial, 20u);
  EXPECT_EQ(map_inlier_ratio({}, *frame_, Eigen::Isometry3d::Identity()), 0.0);
}

// The residual of the map quality skips the Jacobians. It must read the same error and inliers as linearize() then
// error(), which is what it replaced. One thread only: the shipped thread count is covered by the replay runs of the
// rule on the issue. On a fresh factor the VGICP evaluation updates the correspondences itself (gtsam_points 1.2.2), so
// dropping the explicit update in map_residual_sums does not change these values.
TEST_F(MapFactorTest, ResidualSumsEqualLinearizeThenError) {
  const auto& tiles = manager_->tiles();
  ASSERT_GE(tiles.size(), 2u);
  const gtsam::Key key = X(7);
  const auto reference = [&](const std::vector<MapTile::ConstPtr>& used, const Eigen::Isometry3d& T_world_imu) {
    MapResidualSums sums;
    gtsam::Values values;
    values.insert(key, gtsam::Pose3(T_world_imu.matrix()));
    for (const auto& tile : used) {
      gtsam_points::IntegratedVGICPFactor factor(gtsam::Pose3(tile->T_world_origin.matrix()), key, tile->voxelmaps.front(), *frame_);
      factor.set_num_threads(1);
      factor.linearize(values);
      sums.error += factor.error(values);
      sums.num_inliers += factor.num_inliers();
    }
    return sums;
  };

  const Eigen::Isometry3d T_exact = synthetic_T_world_imu(kScanTime);
  const Eigen::Isometry3d T_offset = T_exact * perturbation(0.4, -0.3, 0.1, 3.0, 1.5);
  const Eigen::Isometry3d T_other = T_exact * perturbation(-0.6, 0.5, -0.2, -4.0, 2.0);
  const std::vector<std::vector<MapTile::ConstPtr>> selections = {{tiles[0]}, {tiles[1]}, tiles};
  for (const auto& used : selections) {
    for (const auto& T : {T_exact, T_offset, T_other}) {
      const MapResidualSums expected = reference(used, T);
      const MapResidualSums actual = map_residual_sums(used, *frame_, T, key, 1);
      EXPECT_GT(expected.num_inliers, 0);
      EXPECT_GT(expected.error, 0.0);
      EXPECT_EQ(actual.error, expected.error);
      EXPECT_EQ(actual.num_inliers, expected.num_inliers);
    }
  }
  // The offsets change the result, so the equalities above do not hold for a pose that is ignored
  EXPECT_NE(reference(tiles, T_exact).error, reference(tiles, T_offset).error);
  EXPECT_NE(reference(tiles, T_offset).error, reference(tiles, T_other).error);
  EXPECT_EQ(map_residual_sums({}, *frame_, T_exact, key, 1).num_inliers, 0);
}

TEST_F(MapFactorTest, SelectionKeepsTheTilesAndTheirOrder) {
  std::set<size_t> sizes;
  for (const auto& T_world_imu : oracle_poses(manager_->tiles())) {
    for (const double min_overlap : {0.0, 0.1, 0.3, 0.6}) {
      MapFactorParams params;
      params.min_overlap = min_overlap;
      params.search_radius = 100.0;
      params.max_submaps = 5;
      const auto expected = reference_selection(*manager_, *frame_, T_world_imu, params);
      EXPECT_EQ(ids_of(select_map_tiles(*manager_, *frame_, T_world_imu, params)), expected);
      sizes.insert(expected.size());
    }
  }
  // Some poses select none, some a few, some every tile
  EXPECT_GE(sizes.size(), 3u);
  EXPECT_TRUE(select_map_tiles(*manager_, nullptr, Eigen::Isometry3d::Identity(), MapFactorParams()).empty());
}

// The GPU module uploads select_warmup_tiles at the initial pose before frame 0; the tiles that frame 0 selects at that
// pose must be among them, or frame 0 uploads again.
TEST_F(MapFactorTest, WarmupTilesContainTheSelectedTiles) {
  size_t selected = 0;
  for (const auto& T_world_imu : oracle_poses(manager_->tiles())) {
    for (const int max_submaps : {1, 2, 5}) {
      MapFactorParams params;
      params.min_overlap = 0.0;
      params.search_radius = 100.0;
      params.max_submaps = max_submaps;
      const auto warmup = ids_of(select_warmup_tiles(*manager_, T_world_imu, params.search_radius, params.max_submaps));
      for (const int id : ids_of(select_map_tiles(*manager_, *frame_, T_world_imu, params))) {
        EXPECT_NE(std::find(warmup.begin(), warmup.end(), id), warmup.end()) << id;
        selected++;
      }
    }
  }
  EXPECT_GT(selected, 0u);  // Not vacuous
}

TEST_F(MapFactorTest, TilesWithoutBoundsGiveTheSameResults) {
  std::vector<MapTile::ConstPtr> plain;
  for (const auto& tile : manager_->tiles()) {
    plain.push_back(without_bounds(*tile));
    EXPECT_TRUE(plain.back()->voxel_bounds.empty());
  }
  for (const auto& T_world_imu : oracle_poses(plain)) {
    EXPECT_EQ(map_inlier_ratio(plain, *frame_, T_world_imu), reference_inlier_ratio(plain, *frame_, T_world_imu));
    EXPECT_EQ(map_inlier_ratio(plain, *frame_, T_world_imu), map_inlier_ratio(manager_->tiles(), *frame_, T_world_imu));
  }
}

TEST_F(MapFactorTest, RotatedTilesGiveTheSameResults) {
  // Two tiles whose origins are turned and moved, so the transform to the origin frame is not a translation
  std::vector<MapTile::ConstPtr> tiles;
  for (const auto& source : manager_->tiles()) {
    auto tile = std::make_shared<MapTile>(*source);
    const Eigen::Isometry3d turn = Eigen::Translation3d(0.0, 0.5 * tile->id, 0.0) * Eigen::AngleAxisd((30.0 + 40.0 * tile->id) * M_PI / 180.0, Eigen::Vector3d::UnitZ());
    tile->T_world_origin = source->T_world_origin * turn;
    tiles.push_back(tile);
  }
  size_t partial = 0;
  for (const auto& T_world_imu : oracle_poses(tiles)) {
    const double expected = reference_inlier_ratio(tiles, *frame_, T_world_imu);
    EXPECT_EQ(map_inlier_ratio(tiles, *frame_, T_world_imu), expected);
    partial += expected > 0.0 && expected < 1.0;
  }
  EXPECT_GT(partial, 10u);
}

TEST_F(MapFactorTest, VoxelBoundsHoldEveryOccupiedVoxel) {
  for (const auto& tile : manager_->tiles()) {
    ASSERT_EQ(tile->voxel_bounds.size(), tile->voxelmaps.size());
    for (size_t level = 0; level < tile->voxelmaps.size(); level++) {
      OpenVoxelMap voxelmap(tile->voxelmaps[level]->voxel_resolution());
      voxelmap.insert(*tile->points);
      const auto occupied = voxelmap.occupied();
      ASSERT_FALSE(occupied.empty());
      Eigen::Vector3i min = occupied.front();
      Eigen::Vector3i max = occupied.front();
      for (const auto& coord : occupied) {
        min = min.cwiseMin(coord);
        max = max.cwiseMax(coord);
        EXPECT_TRUE((coord.array() >= tile->voxel_bounds[level].min.array()).all() && (coord.array() <= tile->voxel_bounds[level].max.array()).all());
      }
      // The box is also tight, so the prefilter removes what it can
      EXPECT_EQ(tile->voxel_bounds[level].min, min);
      EXPECT_EQ(tile->voxel_bounds[level].max, max);
    }
  }
}

TEST(VoxelBoundsTest, AnEmptyLevelContainsNothingAndNoPointsLeaveNoBounds) {
  MapTile tile;
  tile.points = std::make_shared<gtsam_points::PointCloudCPU>();
  tile.voxelmaps.push_back(std::make_shared<Cpu>(0.5));
  compute_voxel_bounds(tile);
  ASSERT_EQ(tile.voxel_bounds.size(), 1u);
  EXPECT_TRUE((tile.voxel_bounds[0].min.array() > tile.voxel_bounds[0].max.array()).all());
  // No points: nothing to bound
  tile.points = nullptr;
  compute_voxel_bounds(tile);
  EXPECT_TRUE(tile.voxel_bounds.empty());
}

namespace {

/// A cloud with covariances, sampled every 0.1 m on the axis-aligned faces given by (axis, offset) of a square of
/// half size `half` centred on the origin
gtsam_points::PointCloud::ConstPtr faces(const std::vector<std::pair<int, double>>& planes, double half) {
  std::vector<Eigen::Vector4d> points;
  for (const auto& [axis, offset] : planes) {
    for (double u = -half; u <= half + 1e-9; u += 0.1) {
      for (double v = -half; v <= half + 1e-9; v += 0.1) {
        Eigen::Vector4d p(0.0, 0.0, 0.0, 1.0);
        p[axis] = offset;
        p[(axis + 1) % 3] = u;
        p[(axis + 2) % 3] = v;
        points.push_back(p);
      }
    }
  }
  auto cloud = std::make_shared<gtsam_points::PointCloudCPU>(points);
  cloud->add_covs(gtsam_points::estimate_covariances(cloud->points, cloud->size()));
  return cloud;
}

/// One tile at the origin with the 0.5 / 1.0 / 2.0 m levels of the default config
MapTile::ConstPtr tile_of(const gtsam_points::PointCloud::ConstPtr& cloud) {
  auto tile = std::make_shared<MapTile>();
  tile->id = 0;
  tile->points = cloud;
  for (const double resolution : {0.5, 1.0, 2.0}) {
    auto voxelmap = std::make_shared<gtsam_points::GaussianVoxelMapCPU>(resolution);
    voxelmap->insert(*cloud);
    tile->voxelmaps.push_back(voxelmap);
  }
  compute_voxel_bounds(*tile);
  return tile;
}

}  // namespace

// A plane holds only the translation along its normal; the six faces of a box hold every direction alike (#205).
TEST(MapConditioningTest, PlaneIsNearZeroAndBoxIsNearOne) {
  const auto plane = faces({{2, 0.0}}, 10.0);
  const double plane_ratio = map_conditioning_ratio({tile_of(plane)}, plane, Eigen::Isometry3d::Identity());
  EXPECT_GE(plane_ratio, 0.0);
  EXPECT_LT(plane_ratio, 0.01);

  const auto box = faces({{0, -5.0}, {0, 5.0}, {1, -5.0}, {1, 5.0}, {2, -5.0}, {2, 5.0}}, 5.0);
  const auto box_tile = tile_of(box);
  const double box_ratio = map_conditioning_ratio({box_tile}, box, Eigen::Isometry3d::Identity());
  EXPECT_GT(box_ratio, 0.8);
  EXPECT_LE(box_ratio, 1.0);
}

// A corridor (two walls and a floor) holds every rotation but not the translation along it: the translation
// block reads near 0 where the rotation block would not.
TEST(MapConditioningTest, CorridorIsNearZero) {
  const auto corridor = faces({{1, -5.0}, {1, 5.0}, {2, 0.0}}, 10.0);
  EXPECT_LT(map_conditioning_ratio({tile_of(corridor)}, corridor, Eigen::Isometry3d::Identity()), 0.01);
}

// The box split over two tiles (floor and ceiling in one, the walls in the other): every tile counts.
TEST(MapConditioningTest, BoxOverTwoTilesIsNearOne) {
  const auto box = faces({{0, -5.0}, {0, 5.0}, {1, -5.0}, {1, 5.0}, {2, -5.0}, {2, 5.0}}, 5.0);
  const double ratio = map_conditioning_ratio(
    {tile_of(faces({{2, -5.0}, {2, 5.0}}, 5.0)), tile_of(faces({{0, -5.0}, {0, 5.0}, {1, -5.0}, {1, 5.0}}, 5.0))}, box,
    Eigen::Isometry3d::Identity());
  EXPECT_GT(ratio, 0.8);
  EXPECT_LE(ratio, 1.0);
}

// A lopsided scene (a corridor closed at one end) seen from a pose turned by 30 deg about z: the frame cloud is
// given in that pose's frame, so the ratio must match the one at the identity, and it must use the given pose.
TEST(MapConditioningTest, LopsidedSceneAtATurnedPose) {
  // Shifted off the voxel boundaries, so that rounding in the turn cannot move a point to the next voxel.
  Eigen::Isometry3d T_shift = Eigen::Isometry3d::Identity();
  T_shift.translation() = Eigen::Vector3d(0.033, 0.021, 0.017);
  const auto scene = gtsam_points::transform(faces({{0, 5.0}, {1, -5.0}, {1, 5.0}, {2, 0.0}}, 10.0), T_shift);
  const auto tile = tile_of(scene);
  const double ratio = map_conditioning_ratio({tile}, scene, Eigen::Isometry3d::Identity());
  EXPECT_GT(ratio, 0.01);
  EXPECT_LT(ratio, 0.8);

  Eigen::Isometry3d T_turn = Eigen::Isometry3d::Identity();
  T_turn.linear() = Eigen::AngleAxisd(M_PI / 6.0, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  T_turn.translation() = Eigen::Vector3d(1.0, 0.5, 0.0);
  const auto frame = gtsam_points::transform(scene, T_turn.inverse());
  const double turned = map_conditioning_ratio({tile}, frame, T_turn);
  EXPECT_NEAR(turned, ratio, 0.02 * ratio);
}

TEST(MapConditioningTest, NanWithoutTilesOrPoints) {
  const auto plane = faces({{2, 0.0}}, 2.0);
  EXPECT_TRUE(std::isnan(map_conditioning_ratio({}, plane, Eigen::Isometry3d::Identity())));
  EXPECT_TRUE(std::isnan(map_conditioning_ratio({tile_of(plane)}, nullptr, Eigen::Isometry3d::Identity())));
  // No correspondence at all: no information
  Eigen::Isometry3d T_far = Eigen::Isometry3d::Identity();
  T_far.translation() = Eigen::Vector3d(100.0, 0.0, 0.0);
  EXPECT_TRUE(std::isnan(map_conditioning_ratio({tile_of(plane)}, plane, T_far)));
}

TEST(WeightedFactorTest, RejectsInvalidArguments) {
  EXPECT_THROW(WeightedFactor(nullptr, 1.0), std::invalid_argument);
}
