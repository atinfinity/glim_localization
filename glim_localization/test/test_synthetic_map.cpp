#include <algorithm>
#include <cmath>
#include <filesystem>
#include <set>
#include <string>

#include <boost/format.hpp>
#include <gtest/gtest.h>
#include <unistd.h>

#include <glim/mapping/sub_map.hpp>

#include "synthetic/synthetic_map.hpp"
#include "synthetic/synthetic_replay.hpp"
#include "synthetic/synthetic_scene.hpp"

namespace fs = std::filesystem;
using namespace glim_localization::test;

class SyntheticMapTest : public testing::Test {
protected:
  void SetUp() override {
    dir_ = fs::temp_directory_path() / ("glim_loc_synthetic_" + std::to_string(::getpid()));
    fs::remove_all(dir_);
  }
  void TearDown() override { fs::remove_all(dir_); }

  fs::path dir_;
};

TEST_F(SyntheticMapTest, UpstreamLoaderReadsDump) {
  SyntheticMapParams params;
  params.num_submaps = 3;
  params.point_spacing = 0.4;
  const auto map = write_synthetic_dump(dir_.string(), params);

  ASSERT_EQ(map.submaps.size(), 3u);
  EXPECT_TRUE(fs::exists(dir_ / "graph.txt"));
  EXPECT_TRUE(fs::exists(dir_ / "values.bin"));

  for (const auto& truth : map.submaps) {
    const auto path = (boost::format("%s/%06d") % dir_.string() % truth.id).str();
    const auto submap = glim::SubMap::load(path);
    ASSERT_NE(submap, nullptr);
    EXPECT_EQ(submap->id, truth.id);
    ASSERT_GT(truth.num_points, 0u);
    EXPECT_EQ(submap->frame->size(), truth.num_points);
    EXPECT_TRUE(submap->frame->has_covs());
    EXPECT_EQ(submap->frames.size(), 1u);
    EXPECT_TRUE(submap->T_world_origin.matrix().isApprox(truth.T_world_origin.matrix(), 1e-4));
  }
}

TEST_F(SyntheticMapTest, SameSeedGivesSamePointCounts) {
  SyntheticMapParams params;
  params.num_submaps = 2;
  params.point_spacing = 0.5;
  const auto first = write_synthetic_dump((dir_ / "a").string(), params);
  const auto second = write_synthetic_dump((dir_ / "b").string(), params);
  ASSERT_EQ(first.submaps.size(), second.submaps.size());
  for (size_t i = 0; i < first.submaps.size(); i++) {
    EXPECT_EQ(first.submaps[i].num_points, second.submaps[i].num_points);
  }
}

namespace {

struct Digest {
  size_t count = 0;
  Eigen::Vector3d sum = Eigen::Vector3d::Zero();
  Eigen::Vector3d sum_sq = Eigen::Vector3d::Zero();
};

Digest digest(const SyntheticPoints& points) {
  Digest d;
  for (const auto& p : points) {
    d.count++;
    d.sum += p.head<3>();
    d.sum_sq += p.head<3>().cwiseAbs2();
  }
  return d;
}

Digest digest(const std::vector<SceneBox>& boxes) {
  Digest d;
  for (const auto& b : boxes) {
    d.count++;
    d.sum += b.min + b.max;
    d.sum_sq += b.min.cwiseAbs2() + b.max.cwiseAbs2();
  }
  return d;
}

// Each component on its own, so that a small change in y or z cannot hide behind a large x. The recorded values have
// six decimals; the relative term absorbs the summation's rounding in the 1e8 sums. A 0.1 mm shift of one point
// changes a sum by at least 1e-4.
void expect_components(const Eigen::Vector3d& actual, const Eigen::Vector3d& expected, double tolerance, const char* name) {
  for (int i = 0; i < 3; i++) {
    EXPECT_NEAR(actual[i], expected[i], tolerance + 1e-12 * std::abs(expected[i])) << name << "[" << i << "]";
  }
}

// The scene without its noise. normal_distribution needs a positive sigma; 1e-12 m moves no sum by more than 1e-7.
SyntheticMapParams noise_free(SyntheticMapParams params) {
  params.noise_sigma = 1e-12;
  return params;
}

SyntheticMapParams asymmetric_params() {
  auto params = replay_map_params();
  params.asymmetric = true;
  return params;
}

}  // namespace

// The corridor without the asymmetric flag, as it was before the flag: the map points and the raycast boxes of the
// localization tests (replay_map_params) and of the default params.
//
// The structure is checked per component on the scene without noise, and the noisy scene by its count and its sums.
// The generator draws the noise x, y, z in a fixed order (it once relied on the unspecified order of function
// arguments, which GCC reverses between amd64 and arm64), so the noisy sums are the same on both. The noisy sums
// were recorded on arm64; digest() adds in one sequential order, so the tolerance only covers the recorded decimals.
TEST(SyntheticSceneTest, SymmetricSceneIsUnchanged) {
  const Digest points = digest(make_synthetic_world_points(noise_free(replay_map_params())));
  const Digest boxes = digest(make_scene_boxes(replay_map_params()));
  const Digest default_points = digest(make_synthetic_world_points(noise_free(SyntheticMapParams())));
  const Digest noisy = digest(make_synthetic_world_points(replay_map_params()));
  const Digest default_noisy = digest(make_synthetic_world_points());
  // Recorded on the code before the flag (origin/main at 0a09bd7)
  EXPECT_EQ(points.count, 44264u);
  expect_components(points.sum, Eigen::Vector3d(893976.6, 1874.78, 35203.2), 1e-5, "points.sum");
  expect_components(points.sum_sq, Eigen::Vector3d(41510351.272855, 629108.329031, 71571.232), 1e-5, "points.sum_sq");
  EXPECT_EQ(boxes.count, 34u);
  expect_components(boxes.sum, Eigen::Vector3d(1463.75, 18.0, 88.5), 1e-9, "boxes.sum");
  expect_components(boxes.sum_sq, Eigen::Vector3d(73648.0675, 987.677, 256.05), 1e-9, "boxes.sum_sq");
  EXPECT_EQ(default_points.count, 48832u);
  expect_components(default_points.sum, Eigen::Vector3d(1702743.2, -1118.5, 30557.4), 1e-5, "default_points.sum");
  expect_components(default_points.sum_sq, Eigen::Vector3d(107956076.217146, 689393.5742, 59992.364), 1e-5, "default_points.sum_sq");

  EXPECT_EQ(noisy.count, 44264u);
  EXPECT_NEAR(noisy.sum.y(), 1876.815445, 1e-5);
  EXPECT_NEAR(noisy.sum_sq.y(), 629133.619723, 1e-5);
  EXPECT_NEAR(noisy.sum.x(), 893977.212478, 1e-5 + 1e-12 * 893977.212478);
  EXPECT_NEAR(noisy.sum.z(), 35203.526263, 1e-5 + 1e-12 * 35203.526263);
  EXPECT_EQ(default_noisy.count, 48832u);
  EXPECT_NEAR(default_noisy.sum.y(), -1115.495792, 1e-5);
  EXPECT_NEAR(default_noisy.sum_sq.y(), 689421.842397, 1e-5);
  EXPECT_NEAR(default_noisy.sum.x(), 1702744.978930, 1e-5 + 1e-12 * 1702744.978930);
  EXPECT_NEAR(default_noisy.sum.z(), 30557.360711, 1e-5 + 1e-12 * 30557.360711);
}

// The noisy asymmetric scene, recorded on arm64 at the generator before the fixed draw order (the same bytes after it)
TEST(SyntheticSceneTest, AsymmetricNoisySums) {
  const Digest noisy = digest(make_synthetic_world_points(asymmetric_params()));
  EXPECT_EQ(noisy.count, 67098u);
  expect_components(noisy.sum, Eigen::Vector3d(1335600.317076, -91727.042067, 47573.951953), 1e-5, "noisy.sum");
}

// Side walls at y = +5 and -8, none at y = -5 (the symmetric corridor's wall)
TEST(SyntheticSceneTest, AsymmetricSideWalls) {
  const auto params = asymmetric_params();
  const auto points = make_synthetic_world_points(params);
  size_t at_pos = 0, at_neg = 0, at_minus5 = 0;
  double min_y = 0.0, max_y = 0.0;
  for (const auto& p : points) {
    min_y = std::min(min_y, p.y());
    max_y = std::max(max_y, p.y());
    // Wall points above the boxes (boxes are at most 3 m high, so take the floor-free band z in [0.3, 3])
    if (p.z() < 0.3) {
      continue;
    }
    at_pos += std::abs(p.y() - 5.0) < 0.05;
    at_neg += std::abs(p.y() + 8.0) < 0.05;
    at_minus5 += std::abs(p.y() + 5.0) < 0.05 && p.x() > 0.0 && p.x() < 40.0;
  }
  EXPECT_GT(at_pos, 5000u);
  EXPECT_GT(at_neg, 5000u);
  EXPECT_LT(at_minus5, at_neg / 20);  // Only box faces may pass y = -5
  EXPECT_NEAR(max_y, 5.0, 0.05);
  EXPECT_NEAR(min_y, -13.0, 0.05);  // The branch end wall

  const auto boxes = make_scene_boxes(params);
  int walls = 0;
  for (const auto& b : boxes) {
    if (b.min.y() == b.max.y() && b.max.z() > 0.0) {
      walls++;
      EXPECT_TRUE(b.min.y() == 5.0 || b.min.y() == -8.0 || b.min.y() == -13.0) << b.min.y();
    }
  }
  EXPECT_EQ(walls, 4);  // +5, -8 on both sides of the branch, the branch end
}

// The y = -8 wall has a gap at the branch, and the branch walls close it off at y = -13
TEST(SyntheticSceneTest, AsymmetricBranch) {
  const auto points = make_synthetic_world_points(asymmetric_params());
  size_t in_gap = 0, beside_gap = 0, branch = 0;
  for (const auto& p : points) {
    if (p.z() > 0.3 && std::abs(p.y() + 8.0) < 0.05) {
      in_gap += p.x() > 19.3 && p.x() < 22.2;
      beside_gap += (p.x() > 15.0 && p.x() < 18.0) || (p.x() > 23.5 && p.x() < 26.5);
    }
    branch += p.y() < -8.3 && p.x() > 18.9 && p.x() < 22.6;
  }
  EXPECT_EQ(in_gap, 0u);
  EXPECT_GT(beside_gap, 300u);
  EXPECT_GT(branch, 1000u);

  // No box blocks the view into the branch
  for (const auto& b : make_scene_boxes(asymmetric_params())) {
    if ((b.max - b.min).minCoeff() > 0.0 && b.max.y() < 0.0) {  // Boxes, not the rectangles
      EXPECT_TRUE(b.max.x() <= 18.0 + 1e-9 || b.min.x() >= 23.5 - 1e-9) << b.min.x() << " " << b.max.x();
    }
  }
}

// Boxes on both sides, clear of the path and of the walls, with sizes and gaps that do not repeat
TEST(SyntheticSceneTest, AsymmetricBoxesDoNotRepeat) {
  const auto params = asymmetric_params();
  std::vector<SceneBox> pos, neg;
  for (const auto& b : make_scene_boxes(params)) {
    const Eigen::Vector3d e = b.max - b.min;
    if (e.minCoeff() <= 0.0) {
      continue;  // Floor and walls
    }
    EXPECT_DOUBLE_EQ(b.min.z(), 0.0);
    EXPECT_GE(std::min(std::abs(b.min.y()), std::abs(b.max.y())), 1.8 - 1e-9);
    EXPECT_LE(b.max.y(), 5.0 - 0.3 + 1e-9);
    EXPECT_GE(b.min.y(), -8.0 + 0.3 - 1e-9);
    EXPECT_GE(b.min.x(), -20.0);
    EXPECT_LE(b.max.x(), 60.0 - 1.0 + 1e-9);
    (b.min.y() > 0.0 ? pos : neg).push_back(b);
  }
  EXPECT_GE(pos.size(), 15u);
  EXPECT_GE(neg.size(), 10u);
  for (auto* side : {&pos, &neg}) {
    std::sort(side->begin(), side->end(), [](const SceneBox& a, const SceneBox& b) { return a.min.x() < b.min.x(); });
    std::set<long> sizes, gaps;
    for (size_t i = 0; i < side->size(); i++) {
      const Eigen::Vector3d e = (*side)[i].max - (*side)[i].min;
      EXPECT_TRUE(sizes.insert(std::lround(e.x() * 1000.0) * 1000000 + std::lround(e.z() * 1000.0)).second) << "box " << i;
      if (i > 0) {
        const double gap = (*side)[i].min.x() - (*side)[i - 1].max.x();
        EXPECT_GE(gap, 0.8 - 1e-9);
        EXPECT_TRUE(gaps.insert(std::lround(gap * 1000.0)).second) << "gap " << i;
      }
    }
  }
}

// The flag changes the scene: no pillar or cross wall of the symmetric corridor remains
TEST(SyntheticSceneTest, AsymmetricDiffersFromSymmetric) {
  const auto symmetric = make_synthetic_world_points(replay_map_params());
  const auto asymmetric = make_synthetic_world_points(asymmetric_params());
  EXPECT_NE(symmetric.size(), asymmetric.size());
  const auto same_seed = make_synthetic_world_points(asymmetric_params());
  ASSERT_EQ(same_seed.size(), asymmetric.size());
  for (size_t i = 0; i < asymmetric.size(); i += 997) {
    EXPECT_EQ(same_seed[i], asymmetric[i]);
  }
}

namespace {

SyntheticMapParams plain_params() {
  auto params = replay_map_params();  // Sets cross_walls, which the plain scene ignores
  params.plain = true;
  return params;
}

}  // namespace

// The plain corridor: the floor and the two side walls, nothing that constrains x
TEST(SyntheticSceneTest, PlainHasNoStructureAlongX) {
  const auto params = plain_params();
  const auto points = make_synthetic_world_points(noise_free(params));
  double min_x = 1e9, max_x = -1e9;
  for (const auto& p : points) {
    min_x = std::min(min_x, p.x());
    max_x = std::max(max_x, p.x());
    if (p.z() > 0.1) {  // Not the floor: the point is on a side wall
      EXPECT_NEAR(std::abs(p.y()), 5.0, 1e-6) << p.transpose();
    } else {
      EXPECT_LE(std::abs(p.y()), 5.0 + 1e-6);
    }
  }
  EXPECT_NEAR(min_x, -20.0, 1e-6);
  const double x_end = (params.num_submaps - 1) * params.submap_spacing + 20.0;
  EXPECT_NEAR(max_x, x_end, 0.25);  // The full length of the corridor, as for the other scenes

  // The rectangles for the raycast: the floor and two walls
  const auto boxes = make_scene_boxes(params);
  ASSERT_EQ(boxes.size(), 3u);
  for (const auto& b : boxes) {
    EXPECT_EQ((b.max - b.min).minCoeff(), 0.0);  // Rectangles only, no box
    EXPECT_DOUBLE_EQ(b.min.x(), -20.0);
    EXPECT_DOUBLE_EQ(b.max.x(), x_end);
  }

  // The profile of the points does not depend on x: the same number of points per 10 m slice, to within the step of
  // the grid (the x of the floor accumulates the step)
  size_t first = 0;
  for (int slice = 0; slice < 5; slice++) {
    size_t n = 0;
    for (const auto& p : points) {
      n += p.x() >= slice * 10.0 && p.x() < (slice + 1) * 10.0;
    }
    if (slice == 0) {
      first = n;
    }
    EXPECT_NEAR(static_cast<double>(n), static_cast<double>(first), 0.02 * first) << "slice " << slice;
  }
}

// A long corridor (the --submaps 16 of the long runs): still nothing along x from -15 to 164 m
TEST(SyntheticSceneTest, PlainWithSixteenSubmapsHasNoStructureAlongX) {
  auto params = plain_params();
  params.num_submaps = 16;
  const auto points = make_synthetic_world_points(noise_free(params));
  double min_x = 1e9, max_x = -1e9;
  for (const auto& p : points) {
    min_x = std::min(min_x, p.x());
    max_x = std::max(max_x, p.x());
    if (p.z() > 0.1) {
      EXPECT_NEAR(std::abs(p.y()), 5.0, 1e-6) << p.transpose();
    }
  }
  EXPECT_NEAR(min_x, -20.0, 1e-6);
  EXPECT_NEAR(max_x, 15 * params.submap_spacing + 20.0, 0.25);
  EXPECT_LE(min_x, -15.0);
  EXPECT_GE(max_x, 164.0);

  // 10 m slices from -10 to 160: the same number of points in each, within the step of the grid
  size_t first = 0;
  for (int slice = 0; slice < 17; slice++) {
    const double x0 = -10.0 + slice * 10.0;
    size_t n = 0;
    for (const auto& p : points) {
      n += p.x() >= x0 && p.x() < x0 + 10.0;
    }
    if (slice == 0) {
      first = n;
    }
    EXPECT_NEAR(static_cast<double>(n), static_cast<double>(first), 0.02 * first) << "slice " << slice;
  }
  // No box: three rectangles over the whole length
  const auto boxes = make_scene_boxes(params);
  ASSERT_EQ(boxes.size(), 3u);
  for (const auto& b : boxes) {
    EXPECT_NEAR(b.max.x(), 15 * params.submap_spacing + 20.0, 1e-9);
  }
}

// asymmetric takes precedence: with both flags the scene is the asymmetric one
TEST(SyntheticSceneTest, PlainIsIgnoredWhenAsymmetric) {
  auto both = asymmetric_params();
  both.plain = true;
  const auto expected = make_synthetic_world_points(asymmetric_params());
  const auto actual = make_synthetic_world_points(both);
  ASSERT_EQ(actual.size(), expected.size());
  for (size_t i = 0; i < actual.size(); i++) {
    EXPECT_EQ(actual[i], expected[i]);
  }
  const auto expected_boxes = make_scene_boxes(asymmetric_params());
  const auto actual_boxes = make_scene_boxes(both);
  ASSERT_EQ(actual_boxes.size(), expected_boxes.size());
  for (size_t i = 0; i < actual_boxes.size(); i++) {
    EXPECT_EQ(actual_boxes[i].min, expected_boxes[i].min);
    EXPECT_EQ(actual_boxes[i].max, expected_boxes[i].max);
  }
}

// The flag off keeps the replay corridor: plain is a strict subset of it
TEST(SyntheticSceneTest, PlainIsTheCorridorWithoutObstacles) {
  const auto plain = make_synthetic_world_points(noise_free(plain_params()));
  const auto symmetric = make_synthetic_world_points(noise_free(replay_map_params()));
  EXPECT_LT(plain.size(), symmetric.size());
  EXPECT_FALSE(SyntheticMapParams().plain);
  EXPECT_FALSE(replay_map_params().plain);
  // The same floor and walls, in the same order, ahead of the obstacles
  for (size_t i = 0; i < plain.size(); i += 101) {
    EXPECT_EQ(plain[i].head<3>(), symmetric[i].head<3>());
  }
}

// Recorded on arm64. The noise draws x, y, z in a fixed order, so the sums are the same on amd64.
TEST(SyntheticSceneTest, PlainSums) {
  const Digest clean = digest(make_synthetic_world_points(noise_free(plain_params())));
  const Digest noisy = digest(make_synthetic_world_points(plain_params()));
  EXPECT_EQ(clean.count, 31200u);
  expect_components(clean.sum, Eigen::Vector3d(620880.0, -2000.0, 16800.0), 1e-5, "clean.sum");
  expect_components(clean.sum_sq, Eigen::Vector3d(28995408.0, 446800.0, 32480.0), 1e-5, "clean.sum_sq");
  EXPECT_EQ(noisy.count, 31200u);
  expect_components(noisy.sum, Eigen::Vector3d(620879.197958, -1997.928898, 16800.171471), 1e-5, "noisy.sum");
  expect_components(noisy.sum_sq, Eigen::Vector3d(28995248.878660, 446825.444040, 32481.145694), 1e-5, "noisy.sum_sq");
}
