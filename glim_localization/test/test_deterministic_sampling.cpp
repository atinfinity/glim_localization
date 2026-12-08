// The random grid sampling of GLIM's preprocessing with third_party/patches/glim/0001 (#349): the same scan, seed
// and parameters give the same points and the same RNG state after the call at 1, 2 and 4 threads.
#include <cmath>
#include <cstddef>
#include <limits>
#include <memory>
#include <random>
#include <vector>

#include <gtest/gtest.h>

#include <gtsam_points/types/point_cloud_cpu.hpp>

#include <glim/preprocess/cloud_preprocessor.hpp>
#include <glim/preprocess/deterministic_randomgrid_sampling.hpp>

#include "synthetic/spinning_scan.hpp"

using glim_localization::test::make_spinning_scan;

namespace {

const std::vector<int> kThreads = {1, 2, 4};
constexpr int kRepeats = 5;

/// The scan, with every 97th point NaN when with_invalid
gtsam_points::PointCloudCPU::Ptr make_cloud(bool with_invalid = false) {
  const auto raw = make_spinning_scan();
  if (with_invalid) {
    for (size_t i = 0; i < raw->points.size(); i += 97) {
      raw->points[i].x() = std::numeric_limits<double>::quiet_NaN();
    }
  }
  auto cloud = std::make_shared<gtsam_points::PointCloudCPU>(raw->points);
  cloud->add_times(raw->times);
  cloud->add_intensities(raw->intensities);
  return cloud;
}

void expect_same_points(const gtsam_points::PointCloud& a, const gtsam_points::PointCloud& b) {
  ASSERT_EQ(a.size(), b.size());
  for (size_t i = 0; i < a.size(); ++i) {
    ASSERT_EQ(a.points[i], b.points[i]) << i;
    ASSERT_EQ(a.times[i], b.times[i]) << i;
    ASSERT_EQ(a.intensities[i], b.intensities[i]) << i;
  }
}

struct Case {
  double resolution;
  double rate;
  bool capped;  ///< Whether the voxels give more than 1.2x the target, so that the cap samples the result
};

/// Samples at every thread count, several times each, from the same seed: one result and one RNG state, with the
/// (voxel, index) pairs packed into one integer or not.
void check_case(const Case& c, bool with_invalid = false) {
  const auto cloud = make_cloud(with_invalid);
  const size_t max_num_points = cloud->size() * c.rate * 1.2;

  std::mt19937 mt_ref(42);
  const auto ref = glim::deterministic_randomgrid_sampling(cloud, c.resolution, c.rate, mt_ref, 1);
  ASSERT_GT(ref->size(), 100u);
  if (c.capped) {
    EXPECT_EQ(ref->size(), max_num_points);
  } else {
    EXPECT_LT(ref->size(), max_num_points);
  }

  // The number of points is upstream's: each voxel of each block keeps min(size, points per voxel) points, and the
  // cap keeps 1.2x the target. Only which points are kept differs.
  std::mt19937 mt_upstream(42);
  EXPECT_EQ(gtsam_points::randomgrid_sampling(cloud, c.resolution, c.rate, mt_upstream, 1)->size(), ref->size());

  for (const int threads : kThreads) {
    for (int k = 0; k < kRepeats; ++k) {
      SCOPED_TRACE(testing::Message() << "threads " << threads << ", repeat " << k);
      std::mt19937 mt(42);
      const auto sampled = glim::deterministic_randomgrid_sampling(cloud, c.resolution, c.rate, mt, threads);
      expect_same_points(*ref, *sampled);
      EXPECT_TRUE(mt == mt_ref) << "the RNG state after the call";

      std::mt19937 mt_pairs(42);
      const auto pairs = glim::deterministic_randomgrid_detail::randomgrid_sampling(cloud, c.resolution, c.rate, mt_pairs, threads, false);
      expect_same_points(*ref, *pairs);
      EXPECT_TRUE(mt_pairs == mt_ref) << "the RNG state after the call, pairs";
    }
  }
}

}  // namespace

TEST(DeterministicSampling, SameAtAnyThreadCountWithoutTheCap) {
  // The R2 settings: 1 m voxels, a target of 10000 points
  check_case({1.0, 10000.0 / 32768.0, false});
}

TEST(DeterministicSampling, SameAtAnyThreadCountWithTheCap) {
  // Voxels of 5 cm hold about one point each, so every voxel keeps one: far more than 1.2x a rate of 0.3
  check_case({0.05, 0.3, true});
}

TEST(DeterministicSampling, SameAtAnyThreadCountWithInvalidPoints) {
  check_case({1.0, 10000.0 / 32768.0, false}, true);
}

TEST(DeterministicSampling, SameAtAnyThreadCountWhenTheKeysDoNotFit) {
  // Voxels of 0.2 mm over the 40 x 30 x 8 m scan: the voxel range needs 52 bits, which with 15 bits of index and the
  // invalid bit does not fit in 64, so the sampler sorts (voxel, index) pairs
  const double resolution = 0.0002;
  const auto cloud = make_cloud();
  Eigen::Array4d lo = cloud->points[0], hi = cloud->points[0];
  for (size_t i = 0; i < cloud->size(); ++i) {
    lo = lo.min(cloud->points[i].array()), hi = hi.max(cloud->points[i].array());
  }
  const Eigen::Array3d extent = (hi - lo).head<3>() / resolution;
  const double bits = std::ceil(std::log2(extent.x() + 1)) + std::ceil(std::log2(extent.y() + 1)) + std::ceil(std::log2(extent.z() + 1));
  ASSERT_GT(1 + bits + 15, 64);
  check_case({resolution, 0.3, true});
}

/// num_points points inside the 1 m cube [0, 1)^3, so in one voxel of 1 m
gtsam_points::PointCloudCPU::Ptr make_one_voxel_cloud(int num_points) {
  std::vector<Eigen::Vector4d> points(num_points);
  std::vector<double> times(num_points);
  std::vector<float> intensities(num_points);
  for (int i = 0; i < num_points; ++i) {
    points[i] << 0.1 + 0.8 * i / num_points, 0.1 + 0.8 * ((i * 37) % num_points) / num_points, 0.5, 1.0;
    times[i] = 1e-5 * i;
    intensities[i] = static_cast<float>(i % 256);
  }
  auto cloud = std::make_shared<gtsam_points::PointCloudCPU>(points);
  cloud->add_times(times);
  cloud->add_intensities(intensities);
  return cloud;
}

/// Samples the one-voxel cloud at every thread count: the expected size, the same points and the same RNG state
void check_one_voxel(int num_points, size_t expected_size) {
  const auto cloud = make_one_voxel_cloud(num_points);
  for (size_t i = 0; i < cloud->size(); ++i) {
    ASSERT_EQ(cloud->points[i].head<3>().array().floor().matrix(), Eigen::Vector3d::Zero()) << "not one voxel: " << i;
  }
  std::mt19937 mt_ref(42);
  const auto ref = glim::deterministic_randomgrid_sampling(cloud, 1.0, 0.3, mt_ref, 1);
  EXPECT_EQ(ref->size(), expected_size);
  for (const int threads : kThreads) {
    for (int k = 0; k < kRepeats; ++k) {
      SCOPED_TRACE(testing::Message() << "threads " << threads << ", repeat " << k);
      std::mt19937 mt(42);
      const auto sampled = glim::deterministic_randomgrid_sampling(cloud, 1.0, 0.3, mt, threads);
      expect_same_points(*ref, *sampled);
      EXPECT_TRUE(mt == mt_ref) << "the RNG state after the call";
    }
  }
}

TEST(DeterministicSampling, OneVoxelIsNotEmptyAndSameAtAnyThreadCount) {
  // All points in one voxel: no voxel change is counted, so the voxel count is zero. Upstream then converts
  // rate * N / 0 to size_t (undefined behavior; an empty frame in the amd64 image); this divides by 1, so each block
  // of 1024 sorted points keeps min(its size, ceil(rate * N)) points, and the cap of 1.2x the target applies after.
  // 1050 points: blocks of 1024 and 26 keep ceil(0.3 * 1050) = 315 and 26, 341 in all, under the cap of 378.
  check_one_voxel(1050, 341);
  // 4096 points: four blocks of 1024 keep all their points (1024 < ceil(0.3 * 4096) = 1229), 4096 in all, so the cap
  // gives size_t(4096 * 0.3 * 1.2) = 1474.
  check_one_voxel(4096, 1474);
}

TEST(DeterministicSampling, ConsecutiveCallsDiffer) {
  // The sampling stays random: the second call from the same RNG picks other points
  const auto cloud = make_cloud();
  std::mt19937 mt(42);
  const auto first = glim::deterministic_randomgrid_sampling(cloud, 1.0, 0.3, mt, 2);
  const auto second = glim::deterministic_randomgrid_sampling(cloud, 1.0, 0.3, mt, 2);
  ASSERT_EQ(first->size(), second->size());
  size_t differ = 0;
  for (size_t i = 0; i < first->size(); ++i) {
    differ += first->points[i] != second->points[i];
  }
  EXPECT_GT(differ, 0u);
}

TEST(DeterministicSampling, NoSamplingAtAFullRate) {
  const auto cloud = make_cloud();
  std::mt19937 mt(42);
  const std::mt19937 before = mt;
  const auto sampled = glim::deterministic_randomgrid_sampling(cloud, 1.0, 0.995, mt, 4);
  expect_same_points(*cloud, *sampled);
  EXPECT_TRUE(mt == before);
}

TEST(DeterministicSampling, PreprocessedFrameIsSameAtAnyThreadCount) {
  const auto scan = make_spinning_scan();
  const auto preprocess = [&scan](int threads) {
    glim::CloudPreprocessorParams params;
    params.use_random_grid_downsampling = true;
    params.downsample_resolution = 1.0;
    params.downsample_target = 10000;
    params.num_threads = threads;
    glim::CloudPreprocessor preprocessor(params);
    // Two frames from one preprocessor: the second uses the RNG state the first left
    return std::vector<glim::PreprocessedFrame::Ptr>{preprocessor.preprocess(scan), preprocessor.preprocess(scan)};
  };

  const auto ref = preprocess(1);
  ASSERT_GT(ref[0]->size(), 100u);
  for (const int threads : kThreads) {
    for (int k = 0; k < 3; ++k) {
      SCOPED_TRACE(testing::Message() << "threads " << threads << ", repeat " << k);
      const auto frames = preprocess(threads);
      for (size_t f = 0; f < frames.size(); ++f) {
        ASSERT_EQ(ref[f]->size(), frames[f]->size()) << "frame " << f;
        for (size_t i = 0; i < ref[f]->size(); ++i) {
          ASSERT_EQ(ref[f]->points[i], frames[f]->points[i]) << "frame " << f << ", point " << i;
          ASSERT_EQ(ref[f]->times[i], frames[f]->times[i]) << "frame " << f << ", point " << i;
          ASSERT_EQ(ref[f]->intensities[i], frames[f]->intensities[i]) << "frame " << f << ", point " << i;
        }
        EXPECT_EQ(ref[f]->neighbors, frames[f]->neighbors) << "frame " << f;
      }
    }
  }
}
