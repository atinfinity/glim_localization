#include <cmath>
#include <cstring>
#include <limits>
#include <memory>
#include <stdexcept>
#include <vector>

#include <gtest/gtest.h>

#include <gtsam/geometry/Pose3.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/linear/HessianFactor.h>
#include <gtsam/linear/JacobianFactor.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam_points/factors/integrated_vgicp_factor.hpp>
#include <gtsam_points/types/gaussian_voxelmap_cpu.hpp>
#include <gtsam_points/types/point_cloud_cpu.hpp>

#include <glim_localization/odometry/cached_factor.hpp>
#include <glim_localization/odometry/weighted_factor.hpp>

using namespace glim_localization;
using gtsam::symbol_shorthand::X;

namespace {

// Counts its calls. The Hessian depends on every translation bit, and on the number of the call (the last term), so a
// repeated result must come from the cache.
class CountingFactor : public gtsam::NonlinearFactor {
public:
  explicit CountingFactor(const gtsam::KeyVector& keys = {X(0)}) : gtsam::NonlinearFactor(keys) {}
  size_t dim() const override { return 6; }
  double error(const gtsam::Values&) const override { return 0.5 * state; }
  gtsam::GaussianFactor::shared_ptr linearize(const gtsam::Values& values) const override {
    calls++;
    if (fail) {
      throw std::runtime_error("linearize");
    }
    state = values.at<gtsam::Pose3>(keys()[0]).translation().sum();
    if (jacobian) {
      return std::make_shared<gtsam::JacobianFactor>(keys()[0], gtsam::Matrix66::Identity(), gtsam::Vector6::Ones());
    }
    const gtsam::Vector6 g = gtsam::Vector6::Constant(state);
    return std::make_shared<gtsam::HessianFactor>(keys()[0], gtsam::Matrix66::Identity(), g, static_cast<double>(calls));
  }
  gtsam::NonlinearFactor::shared_ptr clone() const override { return std::make_shared<CountingFactor>(*this); }

  mutable int calls = 0;
  mutable double state = 0.0;
  bool fail = false;
  bool jacobian = false;
};

gtsam::Values values_at(const gtsam::Pose3& pose) {
  gtsam::Values values;
  values.insert(X(0), pose);
  return values;
}

gtsam::Pose3 test_pose(double x = 1.5) {
  return gtsam::Pose3(gtsam::Rot3::Ypr(0.3, -0.1, 0.2), gtsam::Point3(x, -2.0, 0.7));
}

bool same_bits(const gtsam::GaussianFactor::shared_ptr& a, const gtsam::GaussianFactor::shared_ptr& b) {
  const gtsam::Matrix A = a->augmentedInformation();
  const gtsam::Matrix B = b->augmentedInformation();
  return A.size() == B.size() && std::memcmp(A.data(), B.data(), sizeof(double) * A.size()) == 0;
}

}  // namespace

TEST(CachedFactorTest, HitReturnsTheSameHessianWithoutCallingTheFactor) {
  auto inner = std::make_shared<CountingFactor>();
  const CachedFactor cached(inner);
  EXPECT_EQ(cached.keys(), inner->keys());
  EXPECT_EQ(cached.dim(), 6u);
  const auto first = cached.linearize(values_at(test_pose()));
  const auto second = cached.linearize(values_at(test_pose()));
  EXPECT_EQ(inner->calls, 1);
  EXPECT_TRUE(same_bits(first, second));
  EXPECT_EQ(cached.hits(), 1u);
  EXPECT_EQ(cached.misses(), 1u);
  // The inner factor was left at this pose, so the error after a hit is the error of this pose
  EXPECT_EQ(cached.error(values_at(test_pose())), 0.5 * inner->state);
}

TEST(CachedFactorTest, OneBitOfThePoseMisses) {
  auto inner = std::make_shared<CountingFactor>();
  const CachedFactor cached(inner);
  cached.linearize(values_at(test_pose()));
  const double next = std::nextafter(1.5, 2.0);
  const auto moved = cached.linearize(values_at(test_pose(next)));
  EXPECT_EQ(inner->calls, 2);
  EXPECT_EQ(std::dynamic_pointer_cast<gtsam::HessianFactor>(moved)->constantTerm(), 2.0);
  // The key moved with it: the new pose hits, the old one does not
  cached.linearize(values_at(test_pose(next)));
  EXPECT_EQ(inner->calls, 2);
  cached.linearize(values_at(test_pose()));
  EXPECT_EQ(inner->calls, 3);

  EXPECT_EQ(cached.hits(), 1u);
}

// Every double of the key, one at a time: the rotation elements (column by column), then the translation
TEST(CachedFactorTest, OneBitOfAnyPoseElementMisses) {
  const auto stored = [](const gtsam::Pose3& pose) {
    const gtsam::Matrix3 R = pose.rotation().matrix();
    const gtsam::Vector3 t = pose.translation();
    std::vector<double> elements(R.data(), R.data() + 9);
    elements.insert(elements.end(), t.data(), t.data() + 3);
    return elements;
  };
  for (int i = 0; i < 12; i++) {
    gtsam::Matrix3 R = test_pose().rotation().matrix();
    gtsam::Point3 t = test_pose().translation();
    const gtsam::Pose3 pose(gtsam::Rot3(R), t);
    double& element = i < 9 ? R.data()[i] : t.data()[i - 9];
    element = std::nextafter(element, 10.0);
    const gtsam::Pose3 moved(gtsam::Rot3(R), t);
    const auto a = stored(pose);
    const auto b = stored(moved);
    for (int k = 0; k < 12; k++) {
      ASSERT_EQ(a[k] != b[k], k == i) << "the pose must store the changed bit and nothing else, element " << i;
    }

    auto inner = std::make_shared<CountingFactor>();
    const CachedFactor cached(inner);
    cached.linearize(values_at(pose));
    cached.linearize(values_at(pose));
    ASSERT_EQ(inner->calls, 1) << "element " << i;
    cached.linearize(values_at(moved));
    EXPECT_EQ(inner->calls, 2) << "element " << i;
    EXPECT_EQ(cached.hits(), 1u) << "element " << i;
  }
}

TEST(CachedFactorTest, NonFinitePoseNeverHits) {
  for (const double bad : {std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()}) {
    auto inner = std::make_shared<CountingFactor>();
    const CachedFactor cached(inner);
    cached.linearize(values_at(test_pose(bad)));
    cached.linearize(values_at(test_pose(bad)));
    EXPECT_EQ(inner->calls, 2);
    EXPECT_EQ(cached.hits(), 0u);
  }
}

TEST(CachedFactorTest, NonFinitePoseOrAnExceptionEmptiesTheCache) {
  auto inner = std::make_shared<CountingFactor>();
  const CachedFactor cached(inner);
  cached.linearize(values_at(test_pose()));
  cached.linearize(values_at(test_pose(std::numeric_limits<double>::quiet_NaN())));
  cached.linearize(values_at(test_pose()));
  EXPECT_EQ(inner->calls, 3);  // The inner factor had left the pose
  inner->fail = true;
  EXPECT_THROW(cached.linearize(values_at(test_pose(2.0))), std::runtime_error);
  inner->fail = false;
  cached.linearize(values_at(test_pose()));
  EXPECT_EQ(inner->calls, 5);
  EXPECT_EQ(cached.hits(), 0u);
}

TEST(CachedFactorTest, ReturnedHessiansAreCopies) {
  auto inner = std::make_shared<CountingFactor>();
  const CachedFactor cached(inner);
  std::vector<gtsam::HessianFactor::shared_ptr> results;
  for (int i = 0; i < 3; i++) {
    results.push_back(std::dynamic_pointer_cast<gtsam::HessianFactor>(cached.linearize(values_at(test_pose()))));
    ASSERT_TRUE(results.back());
    EXPECT_EQ(results.back()->constantTerm(), 1.0);
    results.back()->constantTerm() = -100.0;  // Must not reach the cache, neither from the miss nor from a hit
  }
  EXPECT_EQ(inner->calls, 1);
}

TEST(CachedFactorTest, CloneStartsEmptyAndIsIndependent) {
  auto inner = std::make_shared<CountingFactor>();
  const CachedFactor cached(inner);
  cached.linearize(values_at(test_pose()));
  const auto copy = std::dynamic_pointer_cast<CachedFactor>(cached.clone());
  ASSERT_TRUE(copy);
  EXPECT_NE(copy->factor(), cached.factor());
  EXPECT_EQ(copy->misses(), 0u);
  copy->linearize(values_at(test_pose()));
  EXPECT_EQ(copy->hits(), 0u);
  EXPECT_EQ(copy->misses(), 1u);
  copy->linearize(values_at(test_pose(2.0)));
  cached.linearize(values_at(test_pose()));  // Still kept here
  EXPECT_EQ(inner->calls, 1);
}

TEST(CachedFactorTest, OtherGaussianFactorsAreNotKept) {
  auto inner = std::make_shared<CountingFactor>();
  inner->jacobian = true;
  const CachedFactor cached(inner);
  cached.linearize(values_at(test_pose()));
  EXPECT_TRUE(std::dynamic_pointer_cast<gtsam::JacobianFactor>(cached.linearize(values_at(test_pose()))));
  EXPECT_EQ(inner->calls, 2);
}

TEST(CachedFactorTest, RejectsInvalidFactors) {
  EXPECT_THROW(CachedFactor(nullptr), std::invalid_argument);
  EXPECT_THROW(CachedFactor(std::make_shared<CountingFactor>(gtsam::KeyVector{X(0), X(1)})), std::invalid_argument);
}

// The real factor with a weight, one thread: Hessian and error after a hit are those of a factor that does the work again
TEST(CachedFactorTest, MatchesTheVgicpFactor) {
  std::vector<Eigen::Vector4d> points;
  std::vector<Eigen::Matrix4d> covs;
  for (int i = 0; i < 400; i++) {
    points.emplace_back(0.2 * (i % 20), 0.2 * (i / 20), 0.3 * std::sin(0.7 * i), 1.0);
    Eigen::Matrix4d cov = Eigen::Matrix4d::Zero();
    cov.diagonal() << 0.02, 0.02, 0.001, 0.0;
    covs.push_back(cov);
  }
  auto cloud = std::make_shared<gtsam_points::PointCloudCPU>(points);
  cloud->add_covs(covs);
  auto voxels = std::make_shared<gtsam_points::GaussianVoxelMapCPU>(0.5);
  voxels->insert(*cloud);
  const auto make = [&]() -> gtsam::NonlinearFactor::shared_ptr {
    auto factor = gtsam::make_shared<gtsam_points::IntegratedVGICPFactor>(gtsam::Pose3(), X(0), voxels, cloud);
    factor->set_num_threads(1);
    return std::make_shared<WeightedFactor>(factor, 0.1);
  };
  const CachedFactor cached(make());
  const auto plain = make();
  const auto a = values_at(gtsam::Pose3(gtsam::Rot3::Ypr(0.05, 0.01, 0.02), gtsam::Point3(0.1, -0.05, 0.03)));
  const auto b = values_at(gtsam::Pose3(gtsam::Rot3::Ypr(-0.02, 0.0, 0.01), gtsam::Point3(-0.3, 0.2, 0.0)));
  int step = 0;
  for (const auto* values : {&a, &a, &b, &b, &a, &a}) {
    EXPECT_TRUE(same_bits(cached.linearize(*values), plain->linearize(*values))) << "step " << step;
    EXPECT_EQ(cached.error(a), plain->error(a)) << "step " << step;
    EXPECT_EQ(cached.error(b), plain->error(b)) << "step " << step;
    step++;
  }
  EXPECT_EQ(cached.hits(), 3u);
  EXPECT_EQ(cached.misses(), 3u);
}
