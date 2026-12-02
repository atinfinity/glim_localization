#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstring>
#include <limits>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include <gtsam_points/types/point_cloud_cpu.hpp>

#include <glim_localization/map/voxel_grid.hpp>

using namespace glim_localization;

namespace {

constexpr int kThreadCounts[] = {1, 2, 8};

/// gtsam_points::voxelgrid_sampling with one thread: the bytes the copy must give at every thread count.
PcdPoints upstream_one_thread(const PcdPoints& points, double voxel_size) {
  const auto cloud = gtsam_points::voxelgrid_sampling(std::make_shared<gtsam_points::PointCloudCPU>(points), voxel_size, 1);
  return PcdPoints(cloud->points, cloud->points + cloud->size());
}

/// Byte equality (memcmp, so NaN payloads and signed zeros count).
::testing::AssertionResult same_bytes(const PcdPoints& expected, const PcdPoints& actual) {
  if (expected.size() != actual.size()) {
    return ::testing::AssertionFailure() << "size " << actual.size() << ", expected " << expected.size();
  }
  for (size_t i = 0; i < expected.size(); i++) {
    if (std::memcmp(expected[i].data(), actual[i].data(), sizeof(Eigen::Vector4d)) != 0) {
      return ::testing::AssertionFailure() << "point " << i << " of " << expected.size() << " differs: " << actual[i].transpose()
                                           << ", expected " << expected[i].transpose();
    }
  }
  return ::testing::AssertionSuccess();
}

/// The copy equals upstream with one thread at 1, 2 and 8 threads. Returns the reference.
PcdPoints expect_equal_to_upstream(const PcdPoints& points, double voxel_size) {
  const PcdPoints expected = upstream_one_thread(points, voxel_size);
  for (const int threads : kThreadCounts) {
    EXPECT_TRUE(same_bytes(expected, voxel_grid_downsample(points, voxel_size, threads))) << threads << " thread(s)";
  }
  return expected;
}

PcdPoints random_cloud(size_t n, double half_extent, unsigned seed) {
  std::mt19937 mt(seed);
  std::uniform_real_distribution<double> u(-half_extent, half_extent);
  PcdPoints points(n);
  for (auto& p : points) {
    p << u(mt), u(mt), u(mt), 1.0;
  }
  return points;
}

/// One point at the centre of voxel (x, 0, 0) of size 1 per entry of `counts`, voxels along +x so the sorted order is
/// the order of `counts`. Inside a voxel the points differ slightly, so the summation order matters.
PcdPoints voxels_along_x(const std::vector<int>& counts) {
  PcdPoints points;
  for (size_t x = 0; x < counts.size(); x++) {
    for (int k = 0; k < counts[x]; k++) {
      points.emplace_back(x + 0.5 + 1e-3 * k / (counts[x] + 1), 0.5 - 1e-4 * k, 0.5, 1.0);
    }
  }
  return points;
}

}  // namespace

TEST(VoxelGridTest, RandomCloudMatchesUpstream) {
  // 0.5 m: about 25 points per voxel; 0.1 m: mostly one or two.
  const PcdPoints points = random_cloud(200000, 5.0, 148);
  for (const double voxel_size : {0.1, 0.5}) {
    SCOPED_TRACE(voxel_size);
    const PcdPoints expected = expect_equal_to_upstream(points, voxel_size);
    EXPECT_LT(expected.size(), points.size());
  }
}

TEST(VoxelGridTest, VariedWMatchesUpstream) {
  // w is not 1: it is averaged like x, y and z, and it enters the key range check (a w beyond 2^20 voxels makes the
  // point invalid). Upstream and the copy must still give the same bytes.
  std::mt19937 mt(1480);
  std::uniform_real_distribution<double> w(-3.0, 3.0);
  PcdPoints points = random_cloud(50000, 5.0, 149);
  for (auto& p : points) {
    p.w() = w(mt);
  }
  for (size_t i = 0; i < points.size(); i += 997) {
    points[i].w() = (i % 2 ? 1.0 : -1.0) * 1e6;  // Beyond 2^20 voxels of 0.5 m
  }
  for (const double voxel_size : {0.1, 0.5}) {
    SCOPED_TRACE(voxel_size);
    const PcdPoints expected = expect_equal_to_upstream(points, voxel_size);
    EXPECT_LT(expected.size(), points.size());
  }
}

TEST(VoxelGridTest, NegativeCoordinatesAndVoxelFacesMatchUpstream) {
  // Coordinates on the faces of 0.5 m voxels (exact multiples), negative ones included, with several points per face.
  std::mt19937 mt(7);
  std::uniform_int_distribution<int> face(-40, 40);
  std::uniform_real_distribution<double> u(-20.0, 0.0);
  PcdPoints points;
  for (int i = 0; i < 30000; i++) {
    const int kind = i % 3;
    Eigen::Vector4d p(u(mt), u(mt), u(mt), 1.0);
    p[kind] = face(mt) * 0.5;
    points.push_back(p);
  }
  for (int i = -10; i <= 10; i++) {
    points.emplace_back(i * 0.5, i * 0.5, i * 0.5, 1.0);
    points.emplace_back(-0.0, i * 0.5, 0.0, 1.0);
  }
  expect_equal_to_upstream(points, 0.5);
  expect_equal_to_upstream(points, 0.25);
}

TEST(VoxelGridTest, EmptyAndOnePoint) {
  for (const int threads : kThreadCounts) {
    EXPECT_TRUE(voxel_grid_downsample({}, 0.1, threads).empty());
  }
  const PcdPoints one = {Eigen::Vector4d(1.23, -4.56, 7.89, 1.0)};
  const PcdPoints expected = expect_equal_to_upstream(one, 0.1);
  ASSERT_EQ(expected.size(), 1u);
}

TEST(VoxelGridTest, OneVoxelKeepsTheBlockSplit) {
  // 5000 points in one voxel span five blocks of 1024 sorted points, and each block gives its own point.
  std::mt19937 mt(5000);
  std::uniform_real_distribution<double> u(0.01, 0.99);
  PcdPoints points(5000);
  for (auto& p : points) {
    p << u(mt), u(mt), u(mt), 1.0;
  }
  const PcdPoints expected = expect_equal_to_upstream(points, 1.0);
  EXPECT_EQ(expected.size(), 5u);
}

TEST(VoxelGridTest, BlockSizedCloudsMatchUpstream) {
  for (const size_t n : {1023, 1024, 1025, 2047, 2048, 2049}) {
    SCOPED_TRACE(n);
    // Dense enough that voxels hold several points and some cross a block edge.
    expect_equal_to_upstream(random_cloud(n, 0.5, static_cast<unsigned>(n)), 0.25);
  }
}

TEST(VoxelGridTest, VoxelAcrossTheBlockEdgeGivesTwoPoints) {
  // 1020 voxels of one point, a voxel of 10 points at sorted indices 1020..1029 (across 1023/1024), then 80 voxels of
  // one point: 1101 voxels, 1102 output points.
  std::vector<int> counts(1020, 1);
  counts.push_back(10);
  counts.insert(counts.end(), 80, 1);
  const PcdPoints points = voxels_along_x(counts);
  const PcdPoints expected = expect_equal_to_upstream(points, 1.0);
  ASSERT_EQ(expected.size(), counts.size() + 1);
}

TEST(VoxelGridTest, InvalidPointsMatchUpstream) {
  // Non-finite and out-of-range points share the largest key and are averaged per block at the end of the sorted
  // order (NaN results, compared by their bytes). 1500 of them span a block edge.
  PcdPoints points = random_cloud(5000, 2.0, 63);
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  const double far = 1.1 * (1 << 20);  // Voxels from the origin at voxel size 1
  for (int i = 0; i < 1500; i++) {
    switch (i % 5) {
      case 0: points.emplace_back(nan, 0.1 * i, 0.0, 1.0); break;
      case 1: points.emplace_back(0.1 * i, inf, 0.0, 1.0); break;
      case 2: points.emplace_back(0.0, 0.1 * i, -inf, 1.0); break;
      case 3: points.emplace_back(0.01 * i, 0.0, 0.0, 1.0); break;
      default: points.emplace_back(i % 2 ? far : -far, 0.0, 0.1 * i, 1.0); break;
    }
  }
  // Mix them in.
  std::shuffle(points.begin(), points.end(), std::mt19937(64));
  const PcdPoints expected = expect_equal_to_upstream(points, 1.0);
  ASSERT_FALSE(expected.empty());
  EXPECT_FALSE(expected.back().allFinite());

  // A few out-of-range points only (the voxel range check, without NaN).
  PcdPoints few = random_cloud(3000, 2.0, 65);
  few.emplace_back(far, 0.0, 0.0, 1.0);
  few.emplace_back(0.0, -far, 0.0, 1.0);
  few.emplace_back(0.0, 0.0, far, 1.0);
  std::shuffle(few.begin(), few.end(), std::mt19937(66));
  expect_equal_to_upstream(few, 1.0);
}

TEST(VoxelGridTest, RepeatedCallsGiveOneResult) {
  const PcdPoints points = random_cloud(200000, 5.0, 20);
  const PcdPoints expected = upstream_one_thread(points, 0.5);
  for (int i = 0; i < 20; i++) {
    ASSERT_TRUE(same_bytes(expected, voxel_grid_downsample(points, 0.5, 8))) << "call " << i;
  }
}
