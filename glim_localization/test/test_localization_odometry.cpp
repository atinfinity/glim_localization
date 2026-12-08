#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <iostream>
#include <memory>
#include <limits>
#include <string>
#include <thread>
#include <vector>

#include <Eigen/Dense>
#include <gtest/gtest.h>
#include <unistd.h>

#include <gtsam/inference/Symbol.h>
#include <gtsam/linear/linearExceptions.h>

#include <gtsam_points/features/covariance_estimation.hpp>
#include <gtsam_points/types/gaussian_voxelmap_cpu.hpp>
#include <gtsam_points/types/point_cloud_cpu.hpp>
#include <glim/common/imu_integration.hpp>
#include <glim/odometry/callbacks.hpp>
#include <glim/preprocess/cloud_preprocessor.hpp>
#include <glim/util/config.hpp>

#include <glim_localization/map/map_manager.hpp>
#include <glim_localization/odometry/cached_factor.hpp>
#include <glim_localization/odometry/odometry_estimation_localization_cpu.hpp>
#include <glim_localization/odometry/weighted_factor.hpp>

#include "synthetic/synthetic_map.hpp"
#include "synthetic/synthetic_scene.hpp"
#include "synthetic/synthetic_sensor.hpp"

namespace fs = std::filesystem;
using namespace glim_localization;
using namespace glim_localization::test;

namespace {

constexpr double kEndTime = 12.0;
constexpr double kSettleTime = 3.0;
constexpr double kMaxTranslationError = 0.1;
constexpr double kMaxRotationErrorDeg = 1.0;

Eigen::Isometry3d initial_error() {
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.translation() = Eigen::Vector3d(0.3, -0.2, 0.1);
  T.linear() = (Eigen::AngleAxisd(3.0 * M_PI / 180.0, Eigen::Vector3d::UnitZ()) *
                Eigen::AngleAxisd(0.5 * M_PI / 180.0, Eigen::Vector3d::UnitY()))
                 .toRotationMatrix();
  return T;
}

}  // namespace

class LocalizationOdometryTest : public testing::Test {
protected:
  static void SetUpTestSuite() {
    glim::GlobalConfig::instance(GLIM_LOCALIZATION_CONFIG_DIR, true);
    dir_ = new fs::path(fs::temp_directory_path() / ("glim_loc_odometry_" + std::to_string(::getpid())));
    fs::remove_all(*dir_);
    SyntheticMapParams map_params;
    map_params.num_submaps = 5;
    map_params.cross_walls = true;  // The plain corridor is nearly degenerate along x
    write_synthetic_dump(dir_->string(), map_params);
    auto map = std::make_shared<MapManager>();
    ASSERT_TRUE(map->load(dir_->string()));
    map_ = new std::shared_ptr<const MapManager>(map);

    glim::CloudPreprocessorParams preprocess_params;
    preprocess_params.global_shutter = true;
    glim::CloudPreprocessor preprocessor(preprocess_params);
    frames_ = new std::vector<glim::PreprocessedFrame::Ptr>();
    for (const auto& scan : make_synthetic_scans(make_scene_boxes(map_params), 0.0, kEndTime)) {
      frames_->push_back(preprocessor.preprocess(scan));
    }
    imu_ = new std::vector<SyntheticImuSample>(make_synthetic_imu(0.0, kEndTime + 0.05));
  }

  static void TearDownTestSuite() {
    delete imu_;
    delete frames_;
    delete map_;
    fs::remove_all(*dir_);
    delete dir_;
  }

  static fs::path* dir_;
  static std::shared_ptr<const MapManager>* map_;
  static std::vector<glim::PreprocessedFrame::Ptr>* frames_;
  static std::vector<SyntheticImuSample>* imu_;
};

fs::path* LocalizationOdometryTest::dir_ = nullptr;
std::shared_ptr<const MapManager>* LocalizationOdometryTest::map_ = nullptr;
std::vector<glim::PreprocessedFrame::Ptr>* LocalizationOdometryTest::frames_ = nullptr;
std::vector<SyntheticImuSample>* LocalizationOdometryTest::imu_ = nullptr;

TEST_F(LocalizationOdometryTest, ConvergesFromPerturbedInitialPose) {
  OdometryEstimationLocalizationCPU::Params params;
  params.estimate_init_state = false;
  params.init_T_world_imu = synthetic_T_world_imu(0.0) * initial_error();
  params.init_v_world_imu.setZero();
  params.num_threads = 2;
  params.map_factors.num_threads = 2;
  // Below the 5 tiles of the map, which are all within the search radius: the cap on the work per frame must bite
  params.map_factors.max_submaps = 3;

  OdometryEstimationLocalizationCPU odometry(params, *map_);

  const auto start = std::chrono::steady_clock::now();
  size_t imu_cursor = 0;
  double max_translation = 0.0;
  double max_rotation_deg = 0.0;
  double sum_sq_translation = 0.0;
  int num_tail = 0;
  std::vector<double> latencies;
  int max_map_factors = 0;

  for (const auto& frame : *frames_) {
    while (imu_cursor < imu_->size() && (*imu_)[imu_cursor].stamp <= frame->stamp + 0.02) {
      const auto& sample = (*imu_)[imu_cursor++];
      odometry.insert_imu(sample.stamp, sample.linear_acc, sample.angular_vel);
    }

    std::vector<glim::EstimationFrame::ConstPtr> marginalized;
    const auto estimate = odometry.insert_frame(frame, marginalized);
    ASSERT_TRUE(estimate) << "t=" << frame->stamp;
    ASSERT_TRUE(estimate->T_world_imu.matrix().allFinite()) << "t=" << frame->stamp;
    latencies.push_back(odometry.status().processing_time);
    max_map_factors = std::max(max_map_factors, odometry.status().num_map_factors);

    const Eigen::Isometry3d error = synthetic_T_world_imu(frame->stamp).inverse() * estimate->T_world_imu;
    const double translation = error.translation().norm();
    const double rotation_deg = Eigen::AngleAxisd(error.linear()).angle() * 180.0 / M_PI;
    if (frame->stamp >= kSettleTime) {
      max_translation = std::max(max_translation, translation);
      max_rotation_deg = std::max(max_rotation_deg, rotation_deg);
      EXPECT_LT(translation, kMaxTranslationError) << "t=" << frame->stamp;
      EXPECT_LT(rotation_deg, kMaxRotationErrorDeg) << "t=" << frame->stamp;
    }
    if (frame->stamp >= kEndTime - 2.0) {
      sum_sq_translation += translation * translation;
      num_tail++;
    }
  }

  const double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
  const auto status = odometry.status();
  std::cout << "max_translation=" << max_translation << " m, max_rotation=" << max_rotation_deg
            << " deg, tail_rms=" << std::sqrt(sum_sq_translation / std::max(num_tail, 1)) << " m, inlier_ratio=" << status.inlier_ratio
            << ", residual=" << status.residual << ", elapsed=" << elapsed << " s" << std::endl;
  // Per-frame latency of insert_frame, to compare with the GPU module (test_localization_odometry_gpu)
  double mean_latency = 0.0;
  for (const double t : latencies) {
    mean_latency += t;
  }
  mean_latency /= std::max<size_t>(latencies.size(), 1);
  std::sort(latencies.begin(), latencies.end());
  const double p95_latency = latencies.empty() ? 0.0 : latencies[std::min(latencies.size() - 1, latencies.size() * 95 / 100)];
  std::cout << "cpu: latency_mean=" << mean_latency * 1e3 << " ms, latency_p95=" << p95_latency * 1e3 << " ms, frames=" << latencies.size()
            << std::endl;

  EXPECT_EQ(status.state, LocalizationState::TRACKING) << to_string(status.state);
  EXPECT_GT(status.inlier_ratio, 0.5);
  EXPECT_GT(status.num_map_factors, 0);
  // No wall-clock bound: it depends on the machine and on what runs beside the test, so it either flakes or checks
  // nothing. The elapsed time and latencies above are printed for comparison, and ctest's TIMEOUT catches a hang. The
  // work per frame is bounded instead: at most one factor per level of each of max_submaps tiles. The cap is below the
  // tile count and reached, so a query or a tile selection that ignores max_submaps fails here.
  const auto tiles = (*map_)->tiles();
  ASSERT_GT(static_cast<int>(tiles.size()), params.map_factors.max_submaps);
  EXPECT_EQ(max_map_factors, params.map_factors.max_submaps * static_cast<int>(tiles.front()->voxelmaps.size()));
}

namespace {

OdometryEstimationLocalizationCPU::Params reset_test_params() {
  OdometryEstimationLocalizationCPU::Params params;
  params.estimate_init_state = true;  // No configured pose: wait for reset()
  params.num_threads = 2;
  params.map_factors.num_threads = 2;
  return params;
}

void feed_imu(OdometryEstimationLocalizationCPU& odometry, const std::vector<SyntheticImuSample>& imu, size_t& cursor, double stamp) {
  while (cursor < imu.size() && imu[cursor].stamp <= stamp + 0.02) {
    odometry.insert_imu(imu[cursor].stamp, imu[cursor].linear_acc, imu[cursor].angular_vel);
    cursor++;
  }
}

double translation_error(const glim::EstimationFrame::ConstPtr& estimate) {
  return (synthetic_T_world_imu(estimate->stamp).inverse() * estimate->T_world_imu).translation().norm();
}

double rotation_error_deg(const glim::EstimationFrame::ConstPtr& estimate) {
  const Eigen::Isometry3d error = synthetic_T_world_imu(estimate->stamp).inverse() * estimate->T_world_imu;
  return Eigen::AngleAxisd(error.linear()).angle() * 180.0 / M_PI;
}

}  // namespace

TEST_F(LocalizationOdometryTest, WaitsForInitialPoseThenConverges) {
  OdometryEstimationLocalizationCPU odometry(reset_test_params(), *map_);
  size_t imu_cursor = 0;
  std::vector<glim::EstimationFrame::ConstPtr> marginalized;

  constexpr size_t kResetIndex = 5;  // The sensor is still at rest
  EXPECT_FALSE(odometry.last_input_frame_stamp());
  for (size_t i = 0; i < kResetIndex; i++) {
    feed_imu(odometry, *imu_, imu_cursor, (*frames_)[i]->stamp);
    EXPECT_FALSE(odometry.insert_frame((*frames_)[i], marginalized));
    // Dropped frames count too: the late-pose check of R2 relies on it before the first pose
    ASSERT_TRUE(odometry.last_input_frame_stamp());
    EXPECT_EQ(*odometry.last_input_frame_stamp(), (*frames_)[i]->stamp);
  }
  EXPECT_EQ(odometry.status().state, LocalizationState::INITIALIZING);
  EXPECT_EQ(odometry.status().reset_count, 0);

  const double reset_stamp = (*frames_)[kResetIndex]->stamp;
  EXPECT_FALSE(odometry.reset_pending());
  odometry.reset(synthetic_T_world_imu(reset_stamp) * initial_error(), Eigen::Vector3d::Zero(), reset_stamp);
  EXPECT_TRUE(odometry.reset_pending());
  for (size_t i = kResetIndex; i < frames_->size(); i++) {
    feed_imu(odometry, *imu_, imu_cursor, (*frames_)[i]->stamp);
    const auto estimate = odometry.insert_frame((*frames_)[i], marginalized);
    ASSERT_TRUE(estimate) << "t=" << (*frames_)[i]->stamp;
    EXPECT_FALSE(odometry.reset_pending());
    if (estimate->stamp >= reset_stamp + kSettleTime) {
      EXPECT_LT(translation_error(estimate), kMaxTranslationError) << "t=" << estimate->stamp;
      EXPECT_LT(rotation_error_deg(estimate), kMaxRotationErrorDeg) << "t=" << estimate->stamp;
    }
  }
  EXPECT_EQ(odometry.status().state, LocalizationState::TRACKING);
  EXPECT_EQ(odometry.status().reset_count, 1);
}

TEST_F(LocalizationOdometryTest, ResetsWhileRunning) {
  auto params = reset_test_params();
  params.estimate_init_state = false;
  params.init_T_world_imu = synthetic_T_world_imu(0.0);
  params.init_v_world_imu.setZero();
  OdometryEstimationLocalizationCPU odometry(params, *map_);
  size_t imu_cursor = 0;
  std::vector<glim::EstimationFrame::ConstPtr> marginalized;

  const size_t reset_index = frames_->size() / 2;
  const double reset_stamp = (*frames_)[reset_index]->stamp;
  for (size_t i = 0; i < frames_->size(); i++) {
    if (i == reset_index) {
      // A pose request carries no velocity, so restart from zero while moving.
      odometry.reset(synthetic_T_world_imu(reset_stamp) * initial_error(), Eigen::Vector3d::Zero(), reset_stamp);
    }
    feed_imu(odometry, *imu_, imu_cursor, (*frames_)[i]->stamp);
    const auto estimate = odometry.insert_frame((*frames_)[i], marginalized);
    ASSERT_TRUE(estimate) << "t=" << (*frames_)[i]->stamp;
    ASSERT_TRUE(estimate->T_world_imu.matrix().allFinite()) << "t=" << estimate->stamp;
    if (i == reset_index) {
      EXPECT_EQ(estimate->id, 0);
    }
    if (estimate->stamp >= reset_stamp + kSettleTime) {
      EXPECT_LT(translation_error(estimate), kMaxTranslationError) << "t=" << estimate->stamp;
      EXPECT_LT(rotation_error_deg(estimate), kMaxRotationErrorDeg) << "t=" << estimate->stamp;
    }
  }
  EXPECT_EQ(odometry.status().state, LocalizationState::TRACKING);
  EXPECT_EQ(odometry.status().reset_count, 1);
}

TEST_F(LocalizationOdometryTest, RelocalizesFromTheNewestEstimate) {
  auto params = reset_test_params();
  params.estimate_init_state = false;
  params.init_T_world_imu = synthetic_T_world_imu(0.0);
  params.init_v_world_imu.setZero();
  OdometryEstimationLocalizationCPU odometry(params, *map_);
  size_t imu_cursor = 0;
  std::vector<glim::EstimationFrame::ConstPtr> marginalized;

  EXPECT_NE(odometry.relocalize(0.2), "");  // No estimate yet
  const size_t relocalize_index = frames_->size() / 2;
  for (size_t i = 0; i < frames_->size(); i++) {
    if (i == relocalize_index) {
      ASSERT_EQ(odometry.status().state, LocalizationState::TRACKING);
      EXPECT_EQ(odometry.relocalize(0.2), "");
      EXPECT_TRUE(odometry.reset_pending());
      EXPECT_EQ(odometry.relocalize(0.2), "a reset is pending");
    }
    feed_imu(odometry, *imu_, imu_cursor, (*frames_)[i]->stamp);
    const auto estimate = odometry.insert_frame((*frames_)[i], marginalized);
    ASSERT_TRUE(estimate) << "t=" << (*frames_)[i]->stamp;
    if (i == relocalize_index) {
      EXPECT_EQ(estimate->id, 0);
      // Moved and turned to this frame: as good as tracking, unlike a restart from the previous frame's pose
      EXPECT_LT(translation_error(estimate), kMaxTranslationError) << "t=" << estimate->stamp;
      EXPECT_LT(rotation_error_deg(estimate), kMaxRotationErrorDeg) << "t=" << estimate->stamp;
    }
    if (i >= relocalize_index && estimate->stamp >= (*frames_)[relocalize_index]->stamp + kSettleTime) {
      EXPECT_LT(translation_error(estimate), kMaxTranslationError) << "t=" << estimate->stamp;
      EXPECT_LT(rotation_error_deg(estimate), kMaxRotationErrorDeg) << "t=" << estimate->stamp;
    }
  }
  EXPECT_EQ(odometry.status().reset_count, 1);
  EXPECT_EQ(odometry.status().last_reset_reason, ResetReason::EXTERNAL);
  EXPECT_EQ(odometry.relocalizations_ignored(), 0u) << "an applied request is not counted";
  // An estimate older than max_age before the last input frame is refused
  EXPECT_NE(odometry.relocalize(-1.0), "");
}

TEST_F(LocalizationOdometryTest, RelocalizeIsDroppedAfterAStall) {
  auto params = reset_test_params();
  params.estimate_init_state = false;
  params.init_T_world_imu = synthetic_T_world_imu(0.0);
  params.init_v_world_imu.setZero();
  OdometryEstimationLocalizationCPU odometry(params, *map_);
  size_t imu_cursor = 0;
  std::vector<glim::EstimationFrame::ConstPtr> marginalized;

  const size_t request_index = frames_->size() / 2;
  constexpr size_t kSkipped = 5;  // 0.6 s from the newest estimate to the next frame, max_age 0.2 s
  for (size_t i = 0; i < frames_->size(); i++) {
    if (i == request_index) {
      ASSERT_EQ(odometry.status().state, LocalizationState::TRACKING);
      ASSERT_EQ(odometry.relocalize(0.2), "");
    }
    if (i >= request_index && i < request_index + kSkipped) {
      continue;  // The LiDAR stalls; the IMU does not, so there is no IMU gap
    }
    feed_imu(odometry, *imu_, imu_cursor, (*frames_)[i]->stamp);
    const auto estimate = odometry.insert_frame((*frames_)[i], marginalized);
    ASSERT_TRUE(estimate) << "t=" << (*frames_)[i]->stamp;
    if (i == 0) {
      // R2-F4: the first frames are INITIALIZING, and relocalize is refused there
      ASSERT_EQ(odometry.status().state, LocalizationState::INITIALIZING);
      EXPECT_EQ(odometry.relocalize(0.2), "the state is INITIALIZING, not TRACKING or DEGRADED");
    }
    if (i == request_index + kSkipped) {
      EXPECT_FALSE(odometry.reset_pending());
      EXPECT_NE(estimate->id, 0) << "the relocalization was applied after the stall";
    }
  }
  EXPECT_EQ(odometry.status().reset_count, 0);
  EXPECT_EQ(odometry.relocalizations_ignored(), 1u) << "the stalled request is counted once";
}

TEST_F(LocalizationOdometryTest, RelocalizeIsDroppedWhenLostBeforeItApplies) {
  auto params = reset_test_params();
  params.estimate_init_state = false;
  params.init_T_world_imu = synthetic_T_world_imu(0.0);
  params.init_v_world_imu.setZero();
  OdometryEstimationLocalizationCPU odometry(params, *map_);
  size_t imu_cursor = 0;
  std::vector<glim::EstimationFrame::ConstPtr> marginalized;

  const size_t request_index = frames_->size() / 2;
  for (size_t i = 0; i < request_index; i++) {
    feed_imu(odometry, *imu_, imu_cursor, (*frames_)[i]->stamp);
    ASSERT_TRUE(odometry.insert_frame((*frames_)[i], marginalized));
  }
  ASSERT_EQ(odometry.status().state, LocalizationState::TRACKING);
  ASSERT_EQ(odometry.relocalize(0.2), "");

  // An IMU fault before the next frame: repeated stamps make the odometry LOST
  ASSERT_GT(imu_cursor, 0u);
  const auto& repeated = (*imu_)[imu_cursor - 1];
  for (int k = 0; k < 5; k++) {
    odometry.insert_imu(repeated.stamp, repeated.linear_acc, repeated.angular_vel);
  }
  ASSERT_EQ(odometry.status().state, LocalizationState::LOST);

  for (size_t i = request_index; i < request_index + 5; i++) {
    feed_imu(odometry, *imu_, imu_cursor, (*frames_)[i]->stamp);
    EXPECT_FALSE(odometry.insert_frame((*frames_)[i], marginalized)) << "the relocalization cleared LOST at t=" << (*frames_)[i]->stamp;
    EXPECT_FALSE(odometry.reset_pending());
  }
  EXPECT_EQ(odometry.status().state, LocalizationState::LOST);
  EXPECT_EQ(odometry.status().reset_count, 0);
  EXPECT_EQ(odometry.relocalizations_ignored(), 1u) << "the request dropped while LOST is counted once";
  // R2-F4: refused while LOST
  EXPECT_EQ(odometry.relocalize(0.2), "the state is LOST, not TRACKING or DEGRADED");
}

TEST_F(LocalizationOdometryTest, RelocalizeIsDroppedForAFrameBeforeTheNewestEstimate) {
  auto params = reset_test_params();
  params.estimate_init_state = false;
  params.init_T_world_imu = synthetic_T_world_imu(0.0);
  params.init_v_world_imu.setZero();
  OdometryEstimationLocalizationCPU odometry(params, *map_);
  size_t imu_cursor = 0;
  std::vector<glim::EstimationFrame::ConstPtr> marginalized;
  constexpr size_t kFrames = 40;
  for (size_t i = 0; i < kFrames; i++) {
    feed_imu(odometry, *imu_, imu_cursor, (*frames_)[i]->stamp);
    odometry.insert_frame((*frames_)[i], marginalized);
  }
  ASSERT_EQ(odometry.status().state, LocalizationState::TRACKING);
  ASSERT_EQ(odometry.relocalize(0.2), "");
  odometry.insert_frame((*frames_)[kFrames - 2], marginalized);  // older than the newest estimate
  EXPECT_FALSE(odometry.reset_pending());
  EXPECT_EQ(odometry.relocalizations_ignored(), 1u) << "no estimate before the frame: counted once";
  EXPECT_EQ(odometry.status().reset_count, 0);
}

TEST_F(LocalizationOdometryTest, RelocalizeIsDroppedWhenTheNewestEstimateIsNotValid) {
  auto params = reset_test_params();
  params.estimate_init_state = false;
  params.init_T_world_imu = synthetic_T_world_imu(0.0);
  params.init_v_world_imu.setZero();
  OdometryEstimationLocalizationCPU odometry(params, *map_);
  size_t imu_cursor = 0;
  std::vector<glim::EstimationFrame::ConstPtr> marginalized;
  constexpr size_t kFrames = 40;
  for (size_t i = 0; i < kFrames; i++) {
    feed_imu(odometry, *imu_, imu_cursor, (*frames_)[i]->stamp);
    odometry.insert_frame((*frames_)[i], marginalized);
  }
  ASSERT_EQ(odometry.status().state, LocalizationState::TRACKING);
  // An acceleration spike after the last frame: the next estimate has an absurd velocity (above kMaxResetSpeed)
  // but the state is still TRACKING, so relocalize() accepts, and the reset of that estimate is not valid
  auto imu = *imu_;
  for (auto& sample : imu) {
    if (sample.stamp > (*frames_)[kFrames - 1]->stamp) {
      sample.linear_acc.x() += 5000.0;
    }
  }
  feed_imu(odometry, imu, imu_cursor, (*frames_)[kFrames]->stamp);
  const auto spiked = odometry.insert_frame((*frames_)[kFrames], marginalized);
  ASSERT_TRUE(spiked);
  ASSERT_EQ(odometry.status().state, LocalizationState::TRACKING);
  ASSERT_GT(spiked->v_world_imu.norm(), 100.0);
  ASSERT_EQ(odometry.relocalize(0.2), "");
  feed_imu(odometry, imu, imu_cursor, (*frames_)[kFrames + 1]->stamp);
  odometry.insert_frame((*frames_)[kFrames + 1], marginalized);
  EXPECT_FALSE(odometry.reset_pending());
  EXPECT_EQ(odometry.relocalizations_ignored(), 1u) << "an invalid estimate: counted once";
  EXPECT_EQ(odometry.status().reset_count, 0);
}

TEST_F(LocalizationOdometryTest, ARelocalizeReplacedByAResetIsNotCountedAsIgnored) {
  auto params = reset_test_params();
  params.estimate_init_state = false;
  params.init_T_world_imu = synthetic_T_world_imu(0.0);
  params.init_v_world_imu.setZero();
  OdometryEstimationLocalizationCPU odometry(params, *map_);
  size_t imu_cursor = 0;
  std::vector<glim::EstimationFrame::ConstPtr> marginalized;
  constexpr size_t kFrames = 40;
  for (size_t i = 0; i < kFrames; i++) {
    feed_imu(odometry, *imu_, imu_cursor, (*frames_)[i]->stamp);
    odometry.insert_frame((*frames_)[i], marginalized);
  }
  ASSERT_EQ(odometry.relocalize(0.2), "");
  EXPECT_EQ(odometry.relocalize(0.2), "a reset is pending");  // a second one is refused
  ASSERT_TRUE(odometry.reset(synthetic_T_world_imu((*frames_)[kFrames]->stamp)));  // the caller's newer request
  feed_imu(odometry, *imu_, imu_cursor, (*frames_)[kFrames]->stamp);
  odometry.insert_frame((*frames_)[kFrames], marginalized);
  EXPECT_EQ(odometry.relocalizations_ignored(), 0u);
  EXPECT_EQ(odometry.status().reset_count, 1);
}

TEST_F(LocalizationOdometryTest, DropsFramesBeforeMinStamp) {
  OdometryEstimationLocalizationCPU odometry(reset_test_params(), *map_);
  size_t imu_cursor = 0;
  std::vector<glim::EstimationFrame::ConstPtr> marginalized;

  constexpr size_t kFirstAccepted = 3;
  odometry.reset(synthetic_T_world_imu(0.0), Eigen::Vector3d::Zero(), (*frames_)[kFirstAccepted]->stamp);
  for (size_t i = 0; i <= kFirstAccepted; i++) {
    feed_imu(odometry, *imu_, imu_cursor, (*frames_)[i]->stamp);
    const auto estimate = odometry.insert_frame((*frames_)[i], marginalized);
    EXPECT_EQ(static_cast<bool>(estimate), i == kFirstAccepted) << "i=" << i;
  }
}

TEST_F(LocalizationOdometryTest, ResetCallbackAndStatusNotification) {
  OdometryEstimationLocalizationCPU odometry(reset_test_params(), *map_);
  std::vector<LocalizationStatus> statuses;
  const int callback_id = LocalizationCallbacks::on_status.add([&](const LocalizationStatus& status) { statuses.push_back(status); });

  size_t imu_cursor = 0;
  std::vector<glim::EstimationFrame::ConstPtr> marginalized;
  LocalizationCallbacks::request_reset(synthetic_T_world_imu(0.0), Eigen::Vector3d::Zero(), 0.0);
  for (size_t i = 0; i < 3; i++) {
    feed_imu(odometry, *imu_, imu_cursor, (*frames_)[i]->stamp);
    EXPECT_TRUE(odometry.insert_frame((*frames_)[i], marginalized));
  }
  LocalizationCallbacks::on_status.remove(callback_id);

  ASSERT_EQ(statuses.size(), 4u);  // The reset, then one per frame
  EXPECT_EQ(statuses.front().state, LocalizationState::INITIALIZING);
  EXPECT_EQ(statuses.front().frame_id, -1);
  EXPECT_EQ(statuses.back().frame_id, 2);
  EXPECT_EQ(statuses.back().reset_count, 1);
  EXPECT_EQ(statuses.front().processing_time, 0.0);
  EXPECT_EQ(statuses.front().finish_time, 0.0);
  for (size_t i = 1; i < statuses.size(); i++) {
    EXPECT_GT(statuses[i].processing_time, 0.0) << i;
    EXPECT_GE(statuses[i].finish_time, statuses[i].processing_time) << i;
  }
}

// Sleeps in the map fit step (residual, conditioning), which runs after processing_time is taken, after the state of
// the frame is handed out and before the status is
class SlowQuality : public OdometryEstimationLocalizationCPU {
public:
  using OdometryEstimationLocalizationCPU::OdometryEstimationLocalizationCPU;
  static constexpr double kSleep = 0.02;

protected:
  MapFit evaluate_map_fit(const glim::EstimationFrame::ConstPtr& frame) override {
    std::this_thread::sleep_for(std::chrono::duration<double>(kSleep));
    return OdometryEstimationLocalizationCPU::evaluate_map_fit(frame);
  }
};

TEST_F(LocalizationOdometryTest, FinishTimeCoversTheStatusEvaluationAndProcessingTimeDoesNot) {
  SlowQuality odometry(reset_test_params(), *map_);
  std::vector<LocalizationStatus> statuses;
  std::vector<LocalizationFrameState> states;
  const int callback_id = LocalizationCallbacks::on_status.add([&](const LocalizationStatus& status) { statuses.push_back(status); });
  const int state_id = LocalizationCallbacks::on_frame_state.add([&](const LocalizationFrameState& state) { states.push_back(state); });

  size_t imu_cursor = 0;
  std::vector<glim::EstimationFrame::ConstPtr> marginalized;
  LocalizationCallbacks::request_reset(synthetic_T_world_imu(0.0), Eigen::Vector3d::Zero(), 0.0);
  for (size_t i = 0; i < 3; i++) {
    feed_imu(odometry, *imu_, imu_cursor, (*frames_)[i]->stamp);
    EXPECT_TRUE(odometry.insert_frame((*frames_)[i], marginalized));
  }
  LocalizationCallbacks::on_status.remove(callback_id);
  LocalizationCallbacks::on_frame_state.remove(state_id);

  ASSERT_EQ(statuses.size(), 4u);
  ASSERT_EQ(states.size(), 3u);  // None for the reset
  for (size_t i = 1; i < statuses.size(); i++) {
    // The whole sleep lies between the two marks: it is in finish_time and not in processing_time
    EXPECT_GE(statuses[i].finish_time - statuses[i].processing_time, SlowQuality::kSleep) << i;
    // and after the state of the frame was handed out: the pose does not wait for it (#325)
    const LocalizationFrameState& state = states[i - 1];
    EXPECT_EQ(state.processing_time, statuses[i].processing_time) << i;
    EXPECT_GE(state.state_time, state.processing_time) << i;
    EXPECT_GE(statuses[i].finish_time - state.state_time, SlowQuality::kSleep) << i;
    EXPECT_LT(state.state_time - state.processing_time, SlowQuality::kSleep) << i;
  }
}

TEST_F(LocalizationOdometryTest, LoadedMapIsTheMapOfTheOldestLiveInstance) {
  EXPECT_EQ(LocalizationCallbacks::loaded_map(), nullptr);
  auto other_map = std::make_shared<MapManager>();
  {
    auto first = std::make_unique<OdometryEstimationLocalizationCPU>(reset_test_params(), *map_);
    EXPECT_EQ(first->map(), *map_);
    EXPECT_EQ(LocalizationCallbacks::loaded_map(), *map_);
    OdometryEstimationLocalizationCPU second(reset_test_params(), other_map);
    EXPECT_EQ(LocalizationCallbacks::loaded_map(), *map_);
    first.reset();
    EXPECT_EQ(LocalizationCallbacks::loaded_map(), other_map);
  }
  EXPECT_EQ(LocalizationCallbacks::loaded_map(), nullptr);
}

TEST_F(LocalizationOdometryTest, WheelOdometryIsForwardedToLiveInstances) {
  const Eigen::Vector3d linear(1.0, 0.0, 0.0);
  const Eigen::Vector3d angular = Eigen::Vector3d::Zero();
  EXPECT_FALSE(LocalizationCallbacks::wheel_odom_enabled());
  EXPECT_FALSE(LocalizationCallbacks::insert_wheel_odom(1.0, linear, angular));
  {
    OdometryEstimationLocalizationCPU disabled(reset_test_params(), *map_);
    EXPECT_FALSE(LocalizationCallbacks::wheel_odom_enabled());
    EXPECT_FALSE(LocalizationCallbacks::insert_wheel_odom(1.0, linear, angular));
    auto params = reset_test_params();
    params.wheel_odom.enabled = true;
    OdometryEstimationLocalizationCPU enabled(params, *map_);
    EXPECT_TRUE(LocalizationCallbacks::wheel_odom_enabled());
    EXPECT_TRUE(LocalizationCallbacks::insert_wheel_odom(1.0, linear, angular));
    // The instance dropped this one (not newer than the last), so none took it
    EXPECT_FALSE(LocalizationCallbacks::insert_wheel_odom(1.0, linear, angular));
    EXPECT_TRUE(LocalizationCallbacks::insert_wheel_odom(1.1, linear, angular));
  }
  EXPECT_FALSE(LocalizationCallbacks::wheel_odom_enabled());
  EXPECT_FALSE(LocalizationCallbacks::insert_wheel_odom(2.0, linear, angular));
}

TEST_F(LocalizationOdometryTest, BecomesLostWhenMapIsFarAway) {
  const fs::path far_dir = fs::temp_directory_path() / ("glim_loc_odometry_far_" + std::to_string(::getpid()));
  fs::remove_all(far_dir);
  SyntheticMapParams map_params;
  map_params.num_submaps = 5;
  map_params.cross_walls = true;
  map_params.world_offset = Eigen::Vector3d(1000.0, 0.0, 0.0);
  write_synthetic_dump(far_dir.string(), map_params);
  auto far_map = std::make_shared<MapManager>();
  ASSERT_TRUE(far_map->load(far_dir.string()));

  auto params = reset_test_params();
  params.quality.lost_frames = 10;
  OdometryEstimationLocalizationCPU odometry(params, far_map);
  odometry.reset(synthetic_T_world_imu(0.0));

  size_t imu_cursor = 0;
  std::vector<glim::EstimationFrame::ConstPtr> marginalized;
  for (size_t i = 0; i < 15; i++) {
    feed_imu(odometry, *imu_, imu_cursor, (*frames_)[i]->stamp);
    const auto estimate = odometry.insert_frame((*frames_)[i], marginalized);
    ASSERT_TRUE(estimate);
    ASSERT_TRUE(estimate->T_world_imu.matrix().allFinite());
    EXPECT_EQ(odometry.status().state == LocalizationState::LOST, i >= 9) << "i=" << i;
  }
  EXPECT_EQ(odometry.status().num_map_factors, 0);
  EXPECT_DOUBLE_EQ(odometry.status().inlier_ratio, 0.0);
  fs::remove_all(far_dir);
}

namespace {

// The frame with `copies` copies of its points raised by 10, 20, ... m in the world: static structure above the map, as
// a scene that grew since the map was made. The copies hold no map points, so the inlier ratio falls to about
// 1 / (copies + 1), while the original points still overlap the map and keep the map factors.
glim::PreprocessedFrame::Ptr with_structure_off_the_map(const glim::PreprocessedFrame::ConstPtr& frame, int copies) {
  auto result = std::make_shared<glim::PreprocessedFrame>(*frame);
  const size_t n = frame->points.size();
  // Global shutter: every point is at the scan stamp
  const Eigen::Matrix3d R_imu_world = synthetic_T_world_imu(frame->stamp).linear().transpose();
  for (int c = 1; c <= copies; c++) {
    const Eigen::Vector3d offset = R_imu_world * Eigen::Vector3d(0.0, 0.0, 10.0 * c);
    for (size_t i = 0; i < n; i++) {
      result->points.push_back(frame->points[i] + (Eigen::Vector4d() << offset, 0.0).finished());
      result->times.push_back(frame->times[i]);
      if (!frame->intensities.empty()) {
        result->intensities.push_back(frame->intensities[i]);
      }
    }
    for (size_t i = 0; i < frame->neighbors.size(); i++) {
      result->neighbors.push_back(frame->neighbors[i] + static_cast<int>(c * n));
    }
  }
  return result;
}

// Exposes the protected map factors built for the newest frame
class FactorProbe : public OdometryEstimationLocalizationCPU {
public:
  using OdometryEstimationLocalizationCPU::OdometryEstimationLocalizationCPU;
  using OdometryEstimationLocalizationCPU::current_map_factors_;
};

// The weight of every map factor in the graph (inside its CachedFactor): 1 for a bare factor (create_map_factors wraps
// only a weight other than 1), the WeightedFactor weight otherwise. -1 if the factors disagree or the graph is empty.
double map_factor_weight_of(const gtsam::NonlinearFactorGraph& factors) {
  double weight = -1.0;
  for (const auto& factor : factors) {
    const auto cached = std::dynamic_pointer_cast<CachedFactor>(factor);
    const auto weighted = std::dynamic_pointer_cast<WeightedFactor>(cached ? cached->factor() : factor);
    const double w = weighted ? weighted->weight() : 1.0;
    if (weight >= 0.0 && w != weight) {
      return -1.0;
    }
    weight = w;
  }
  return weight;
}

}  // namespace

TEST_F(LocalizationOdometryTest, EntersAndRecoversFromDegraded) {
  auto params = reset_test_params();
  params.estimate_init_state = false;
  params.init_T_world_imu = synthetic_T_world_imu(0.0);
  params.init_v_world_imu.setZero();
  const QualityMonitorParams quality = params.quality;
  ASSERT_LT(quality.degraded_frames, quality.lost_frames);
  FactorProbe odometry(params, *map_);

  // The bad window starts 1 s after kSettleTime (t = 4 s), so the estimate has settled at full map weight before the
  // weight drops, and the error bound below is checked on a settled estimate under the 0.1 weight, not on the tail of
  // the convergence.
  constexpr size_t kBadBegin = 40;
  constexpr size_t kBadEnd = 55;  // 15 bad frames: DEGRADED after degraded_frames of them, far from lost_frames
  constexpr size_t kEnd = 80;
  ASSERT_LE(kEnd, frames_->size());
  ASSERT_LT(kBadEnd - kBadBegin, static_cast<size_t>(quality.lost_frames));

  size_t imu_cursor = 0;
  std::vector<glim::EstimationFrame::ConstPtr> marginalized;
  bool degraded_seen = false;
  LocalizationState previous = LocalizationState::INITIALIZING;
  for (size_t i = 0; i < kEnd; i++) {
    const bool bad = i >= kBadBegin && i < kBadEnd;
    const auto frame = bad ? with_structure_off_the_map((*frames_)[i], 4) : (*frames_)[i];
    feed_imu(odometry, *imu_, imu_cursor, frame->stamp);
    const auto estimate = odometry.insert_frame(frame, marginalized);
    ASSERT_TRUE(estimate) << "i=" << i;
    ASSERT_TRUE(estimate->T_world_imu.matrix().allFinite()) << "i=" << i;
    const auto status = odometry.status();

    // Each frame must be on the intended side of the threshold, or the expected states below do not follow
    if (bad) {
      ASSERT_LT(status.inlier_ratio, quality.degraded_inlier_ratio) << "i=" << i;
      ASSERT_GT(status.num_map_factors, 0) << "i=" << i << ": the original points must still reach the map";
    } else {
      ASSERT_GE(status.inlier_ratio, quality.degraded_inlier_ratio) << "i=" << i;
    }

    const size_t tracking_frames = static_cast<size_t>(quality.tracking_frames);
    const size_t degraded_frames = static_cast<size_t>(quality.degraded_frames);
    LocalizationState expected = LocalizationState::TRACKING;
    if (i + 1 < tracking_frames) {
      expected = LocalizationState::INITIALIZING;
    } else if (i + 1 >= kBadBegin + degraded_frames && i + 1 < kBadEnd + tracking_frames) {
      expected = LocalizationState::DEGRADED;  // From the degraded_frames-th bad frame to before the tracking_frames-th good one
    }
    EXPECT_EQ(status.state, expected) << "i=" << i << ": " << to_string(status.state) << ", inlier_ratio=" << status.inlier_ratio;
    degraded_seen |= status.state == LocalizationState::DEGRADED;

    // The factors of this frame were built under the state of the previous one: DEGRADED wraps them at
    // degraded_weight_scale, and TRACKING (or INITIALIZING) leaves them bare at the full weight
    const bool reduced = previous == LocalizationState::DEGRADED;
    ASSERT_FALSE(odometry.current_map_factors_.factors.empty()) << "i=" << i;
    EXPECT_DOUBLE_EQ(map_factor_weight_of(odometry.current_map_factors_.factors), params.map_factor_weight * (reduced ? params.degraded_weight_scale : 1.0))
      << "i=" << i << ", previous state " << to_string(previous);
    previous = status.state;

    // The odometry and the weaker map factors carry the pose through DEGRADED, and it stays accurate after it
    if (frame->stamp >= kSettleTime) {
      EXPECT_LT(translation_error(estimate), kMaxTranslationError) << "i=" << i;
      EXPECT_LT(rotation_error_deg(estimate), kMaxRotationErrorDeg) << "i=" << i;
    }
  }
  EXPECT_TRUE(degraded_seen);
  EXPECT_EQ(odometry.status().state, LocalizationState::TRACKING);
  EXPECT_EQ(odometry.status().reset_count, 0);  // Recovered by itself, without a reset
}

namespace {

// Exposes the protected map state, to recompute the inlier ratio of a frame as the status had it before #325
class QualityProbe : public OdometryEstimationLocalizationCPU {
public:
  using OdometryEstimationLocalizationCPU::OdometryEstimationLocalizationCPU;
  using OdometryEstimationLocalizationCPU::current_map_factors_;
  using OdometryEstimationLocalizationCPU::evaluate_map_fit;
};

}  // namespace

// The state of each estimated frame comes between the frame and its status, with the stamp, frame id and state of that
// status, on every frame that changes the state too (INITIALIZING -> TRACKING -> DEGRADED -> LOST); the status keeps
// its values
TEST_F(LocalizationOdometryTest, FrameStateComesBetweenTheFrameAndItsStatusWithTheSameState) {
  auto params = reset_test_params();
  params.estimate_init_state = false;
  params.init_T_world_imu = synthetic_T_world_imu(0.0);
  params.init_v_world_imu.setZero();
  params.quality.lost_frames = params.quality.degraded_frames + 3;
  QualityProbe odometry(params, *map_);

  struct Event {
    char kind;  // 'F' frame, 'S' frame state, 'T' status
    double stamp;
    long id;
    LocalizationState state;
  };
  std::vector<Event> events;
  std::vector<LocalizationFrameState> states;
  std::vector<LocalizationStatus> statuses;
  glim::EstimationFrame::ConstPtr newest;
  const int frame_id = glim::OdometryEstimationCallbacks::on_update_new_frame.add([&](const glim::EstimationFrame::ConstPtr& frame) {
    events.push_back({'F', frame->stamp, frame->id, LocalizationState::INITIALIZING});
    newest = frame;
  });
  const int state_id = LocalizationCallbacks::on_frame_state.add([&](const LocalizationFrameState& state) {
    events.push_back({'S', state.stamp, state.frame_id, state.state});
    states.push_back(state);
  });
  const int status_id = LocalizationCallbacks::on_status.add([&](const LocalizationStatus& status) {
    events.push_back({'T', status.stamp, status.frame_id, status.state});
    statuses.push_back(status);
    if (status.frame_id >= 0) {
      // The inlier ratio and the residual of before the split, at the same estimate and tiles
      ASSERT_TRUE(newest);
      EXPECT_EQ(status.inlier_ratio, map_inlier_ratio(odometry.current_map_factors_.tiles, newest->frame, newest->T_world_imu));
      // A threaded sum: the same up to the order of the additions
      const double residual = odometry.evaluate_map_fit(newest).residual;
      EXPECT_NEAR(status.residual, residual, 1e-9 * std::max(1.0, std::abs(residual)));
    }
  });

  constexpr size_t kBadBegin = 20;
  const size_t bad_end = kBadBegin + static_cast<size_t>(params.quality.lost_frames) + 2;
  size_t imu_cursor = 0;
  std::vector<glim::EstimationFrame::ConstPtr> marginalized;
  for (size_t i = 0; i < bad_end; i++) {
    const bool bad = i >= kBadBegin;
    const auto frame = bad ? with_structure_off_the_map((*frames_)[i], 4) : (*frames_)[i];
    feed_imu(odometry, *imu_, imu_cursor, frame->stamp);
    ASSERT_TRUE(odometry.insert_frame(frame, marginalized)) << "i=" << i;
    // status() after insert_frame is the status of the frame
    EXPECT_EQ(odometry.status().state, statuses.back().state) << "i=" << i;
    EXPECT_EQ(odometry.status().frame_id, statuses.back().frame_id) << "i=" << i;
  }
  glim::OdometryEstimationCallbacks::on_update_new_frame.remove(frame_id);
  LocalizationCallbacks::on_frame_state.remove(state_id);
  LocalizationCallbacks::on_status.remove(status_id);

  // F, S, T per frame, in this order, all three with the stamp and id of the frame; S and T with the same state
  ASSERT_EQ(events.size(), 3 * bad_end);
  ASSERT_EQ(states.size(), bad_end);
  ASSERT_EQ(statuses.size(), bad_end);
  std::vector<LocalizationState> seen;
  for (size_t i = 0; i < bad_end; i++) {
    const Event& f = events[3 * i];
    const Event& s = events[3 * i + 1];
    const Event& t = events[3 * i + 2];
    EXPECT_EQ(f.kind, 'F') << i;
    EXPECT_EQ(s.kind, 'S') << i;
    EXPECT_EQ(t.kind, 'T') << i;
    EXPECT_EQ(s.stamp, f.stamp) << i;
    EXPECT_EQ(t.stamp, f.stamp) << i;
    EXPECT_EQ(s.id, f.id) << i;
    EXPECT_EQ(t.id, f.id) << i;
    EXPECT_EQ(s.state, t.state) << i << ": " << to_string(s.state) << " vs " << to_string(t.state);
    EXPECT_EQ(states[i].processing_time, statuses[i].processing_time) << i;
    EXPECT_GE(states[i].state_time, states[i].processing_time) << i;
    EXPECT_LE(states[i].state_time, statuses[i].finish_time) << i;
    if (seen.empty() || seen.back() != t.state) {
      seen.push_back(t.state);
    }
  }
  const std::vector<LocalizationState> expected = {
    LocalizationState::INITIALIZING, LocalizationState::TRACKING, LocalizationState::DEGRADED, LocalizationState::LOST};
  EXPECT_EQ(seen, expected);
}

// One thread: the cache of the map factors must not change one bit, with a reduced weight (DEGRADED) on the way
TEST_F(LocalizationOdometryTest, CachedMapFactorsDoNotChangeTheResult) {
  struct Run {
    std::vector<double> bits;
    size_t factors = 0;
    size_t hits = 0;
    size_t misses = 0;
    bool degraded = false;
  };
  const auto run = [&](bool cache) {
    auto params = reset_test_params();
    params.estimate_init_state = false;
    params.init_T_world_imu = synthetic_T_world_imu(0.0) * initial_error();
    params.init_v_world_imu.setZero();
    params.num_threads = 1;
    params.map_factors.num_threads = 1;
    EXPECT_TRUE(params.cache_map_factors);  // The default
    params.cache_map_factors = cache;
    FactorProbe odometry(params, *map_);
    Run result;
    std::vector<std::shared_ptr<CachedFactor>> kept;
    size_t imu_cursor = 0;
    std::vector<glim::EstimationFrame::ConstPtr> marginalized;
    for (size_t i = 0; i < frames_->size(); i++) {
      const auto frame = i >= 40 && i < 55 ? with_structure_off_the_map((*frames_)[i], 4) : (*frames_)[i];
      feed_imu(odometry, *imu_, imu_cursor, frame->stamp);
      const auto estimate = odometry.insert_frame(frame, marginalized);
      if (!estimate) {
        ADD_FAILURE() << "i=" << i;
        return result;
      }
      const auto add = [&](const auto& matrix) { result.bits.insert(result.bits.end(), matrix.data(), matrix.data() + matrix.size()); };
      add(estimate->T_world_imu.matrix());
      add(estimate->v_world_imu);
      add(estimate->imu_bias);
      const auto status = odometry.status();
      result.bits.push_back(status.inlier_ratio);
      result.bits.push_back(status.residual);
      result.bits.push_back(status.num_map_factors);
      result.degraded |= status.state == LocalizationState::DEGRADED;
      for (const auto& factor : odometry.current_map_factors_.factors) {
        result.factors++;
        if (const auto cached = std::dynamic_pointer_cast<CachedFactor>(factor)) {
          kept.push_back(cached);
        }
      }
    }
    EXPECT_EQ(kept.size(), cache ? result.factors : 0u);
    for (const auto& factor : kept) {
      result.hits += factor->hits();
      result.misses += factor->misses();
    }
    return result;
  };
  const Run on = run(true);
  const Run off = run(false);
  ASSERT_FALSE(off.bits.empty());
  ASSERT_EQ(on.bits.size(), off.bits.size());
  EXPECT_EQ(std::memcmp(on.bits.data(), off.bits.data(), sizeof(double) * on.bits.size()), 0);
  EXPECT_TRUE(on.degraded);
  std::cout << "factors=" << on.factors << ", hits=" << on.hits << ", misses=" << on.misses << std::endl;
  EXPECT_GT(on.hits, 0u);
  EXPECT_GT(on.misses, on.factors) << "the first frames must be linearized again at a changed pose, or only hits are compared";
}

TEST_F(LocalizationOdometryTest, ConvergesWithLocalModel) {
  auto params = reset_test_params();
  params.use_keyframes = true;
  params.estimate_init_state = false;
  params.init_T_world_imu = synthetic_T_world_imu(0.0) * initial_error();
  params.init_v_world_imu.setZero();
  OdometryEstimationLocalizationCPU odometry(params, *map_);

  size_t imu_cursor = 0;
  std::vector<glim::EstimationFrame::ConstPtr> marginalized;
  for (const auto& frame : *frames_) {
    feed_imu(odometry, *imu_, imu_cursor, frame->stamp);
    const auto estimate = odometry.insert_frame(frame, marginalized);
    ASSERT_TRUE(estimate) << "t=" << frame->stamp;
    ASSERT_TRUE(estimate->T_world_imu.matrix().allFinite()) << "t=" << frame->stamp;
    if (estimate->stamp >= kSettleTime) {
      EXPECT_LT(translation_error(estimate), kMaxTranslationError) << "t=" << estimate->stamp;
      EXPECT_LT(rotation_error_deg(estimate), kMaxRotationErrorDeg) << "t=" << estimate->stamp;
    }
  }
  EXPECT_EQ(odometry.status().state, LocalizationState::TRACKING);
}

TEST_F(LocalizationOdometryTest, ResetsWhileRunningWithLocalModel) {
  auto params = reset_test_params();
  params.use_keyframes = true;
  params.estimate_init_state = false;
  params.init_T_world_imu = synthetic_T_world_imu(0.0);
  params.init_v_world_imu.setZero();
  OdometryEstimationLocalizationCPU odometry(params, *map_);

  size_t imu_cursor = 0;
  std::vector<glim::EstimationFrame::ConstPtr> marginalized;
  const size_t reset_index = frames_->size() / 2;
  const double reset_stamp = (*frames_)[reset_index]->stamp;
  for (size_t i = 0; i < frames_->size(); i++) {
    if (i == reset_index) {
      odometry.reset(synthetic_T_world_imu(reset_stamp) * initial_error(), Eigen::Vector3d::Zero(), reset_stamp);
    }
    feed_imu(odometry, *imu_, imu_cursor, (*frames_)[i]->stamp);
    const auto estimate = odometry.insert_frame((*frames_)[i], marginalized);
    ASSERT_TRUE(estimate) << "t=" << (*frames_)[i]->stamp;
    ASSERT_TRUE(estimate->T_world_imu.matrix().allFinite()) << "t=" << estimate->stamp;
    if (estimate->stamp >= reset_stamp + kSettleTime) {
      EXPECT_LT(translation_error(estimate), kMaxTranslationError) << "t=" << estimate->stamp;
      EXPECT_LT(rotation_error_deg(estimate), kMaxRotationErrorDeg) << "t=" << estimate->stamp;
    }
  }
  EXPECT_EQ(odometry.status().state, LocalizationState::TRACKING);
  EXPECT_EQ(odometry.status().reset_count, 1);
}

TEST_F(LocalizationOdometryTest, RejectsInvalidLocalModelParams) {
  auto params = reset_test_params();
  params.use_keyframes = true;
  params.vgicp_voxelmap_levels = 0;
  EXPECT_THROW(OdometryEstimationLocalizationCPU(params, *map_), std::invalid_argument);
}

TEST_F(LocalizationOdometryTest, RejectsInvalidResetRequests) {
  auto params = reset_test_params();
  params.estimate_init_state = false;
  params.init_T_world_imu = synthetic_T_world_imu(0.0);
  params.init_v_world_imu.setZero();
  OdometryEstimationLocalizationCPU odometry(params, *map_);

  const double nan = std::numeric_limits<double>::quiet_NaN();
  Eigen::Isometry3d non_finite = Eigen::Isometry3d::Identity();
  non_finite.translation().x() = nan;
  Eigen::Isometry3d scaled = Eigen::Isometry3d::Identity();
  scaled.linear() *= 2.0;
  Eigen::Isometry3d mirrored = Eigen::Isometry3d::Identity();
  mirrored.linear()(2, 2) = -1.0;

  EXPECT_FALSE(odometry.reset(non_finite));
  EXPECT_FALSE(odometry.reset(scaled));
  EXPECT_FALSE(odometry.reset(mirrored));
  EXPECT_FALSE(odometry.reset(Eigen::Isometry3d::Identity(), Eigen::Vector3d::Constant(nan)));
  EXPECT_FALSE(odometry.reset(Eigen::Isometry3d::Identity(), Eigen::Vector3d::Zero(), nan));
  // Finite but huge velocities made the smoother throw IndeterminantLinearSystemException and abort the process
  EXPECT_FALSE(odometry.reset(Eigen::Isometry3d::Identity(), Eigen::Vector3d(1e50, 0.0, 0.0)));
  EXPECT_FALSE(odometry.reset(Eigen::Isometry3d::Identity(), Eigen::Vector3d(0.0, 0.0, OdometryEstimationLocalization::kMaxResetSpeed + 1.0)));
  EXPECT_FALSE(odometry.reset_pending());

  size_t imu_cursor = 0;
  std::vector<glim::EstimationFrame::ConstPtr> marginalized;
  feed_imu(odometry, *imu_, imu_cursor, (*frames_)[0]->stamp);
  EXPECT_TRUE(odometry.insert_frame((*frames_)[0], marginalized));
  EXPECT_EQ(odometry.status().reset_count, 0);
}

TEST_F(LocalizationOdometryTest, ImuQueueStaysBoundedWhileWaiting) {
  struct Probe : public OdometryEstimationLocalizationCPU {
    using OdometryEstimationLocalizationCPU::OdometryEstimationLocalizationCPU;
    double queue_span() const {
      const auto& queue = imu_integration->imu_data_in_queue();
      return queue.empty() ? 0.0 : queue.back()[0] - queue.front()[0];
    }
  };
  Probe odometry(reset_test_params(), *map_);

  size_t imu_cursor = 0;
  std::vector<glim::EstimationFrame::ConstPtr> marginalized;
  for (const auto& frame : *frames_) {
    feed_imu(odometry, *imu_, imu_cursor, frame->stamp);
    EXPECT_FALSE(odometry.insert_frame(frame, marginalized));
    EXPECT_LT(odometry.queue_span(), 1.5) << "t=" << frame->stamp;
  }
}

TEST_F(LocalizationOdometryTest, RequestResetIsSafeDuringInstanceLifetime) {
  std::atomic<bool> done{false};
  std::thread requester([&] {
    while (!done) {
      LocalizationCallbacks::request_reset(synthetic_T_world_imu(0.0), Eigen::Vector3d::Zero(), 0.0);
    }
  });
  const auto params = reset_test_params();
  for (int i = 0; i < 200; i++) {
    OdometryEstimationLocalizationCPU odometry(params, *map_);
  }
  done = true;
  requester.join();
}

TEST_F(LocalizationOdometryTest, ResidualDoesNotScaleWithTileCount) {
  const auto final_residual = [&](int max_submaps) {
    auto params = reset_test_params();
    params.estimate_init_state = false;
    params.init_T_world_imu = synthetic_T_world_imu(0.0);
    params.init_v_world_imu.setZero();
    params.map_factors.max_submaps = max_submaps;
    OdometryEstimationLocalizationCPU odometry(params, *map_);
    size_t imu_cursor = 0;
    std::vector<glim::EstimationFrame::ConstPtr> marginalized;
    for (size_t i = 0; i < 40; i++) {
      feed_imu(odometry, *imu_, imu_cursor, (*frames_)[i]->stamp);
      odometry.insert_frame((*frames_)[i], marginalized);
    }
    EXPECT_EQ(odometry.status().num_tiles, max_submaps);
    return odometry.status().residual;
  };
  const double one = final_residual(1);
  const double three = final_residual(3);
  std::cout << "residual one_tile=" << one << " three_tiles=" << three << std::endl;
  EXPECT_GT(one, 0.0);
  EXPECT_LT(std::abs(three - one), 0.3 * one);
}

TEST_F(LocalizationOdometryTest, RejectsNonPositiveDegradedWeight) {
  auto params = reset_test_params();
  params.degraded_weight_scale = 0.0;
  EXPECT_THROW(OdometryEstimationLocalizationCPU(params, *map_), std::invalid_argument);
}

TEST_F(LocalizationOdometryTest, AcceptsAResetAtTheSpeedLimit) {
  OdometryEstimationLocalizationCPU odometry(reset_test_params(), *map_);
  const double stamp = (*frames_)[0]->stamp;
  EXPECT_TRUE(odometry.reset(synthetic_T_world_imu(stamp), Eigen::Vector3d(OdometryEstimationLocalization::kMaxResetSpeed, 0.0, 0.0), stamp));
  EXPECT_TRUE(odometry.reset_pending());

  // The limit itself must be safe to apply: the smoother solves the first frames without throwing
  size_t imu_cursor = 0;
  std::vector<glim::EstimationFrame::ConstPtr> marginalized;
  for (size_t i = 0; i < 3; i++) {
    feed_imu(odometry, *imu_, imu_cursor, (*frames_)[i]->stamp);
    const auto estimate = odometry.insert_frame((*frames_)[i], marginalized);
    ASSERT_TRUE(estimate) << "i=" << i;
    EXPECT_TRUE(estimate->T_world_imu.matrix().allFinite()) << "i=" << i;
  }
  EXPECT_EQ(odometry.status().reset_count, 1);
}

TEST_F(LocalizationOdometryTest, RejectsInvalidConfiguredInitialState) {
  {
    auto params = reset_test_params();
    params.init_v_without_pose = true;  // Upstream would start at the identity pose in the map
    EXPECT_THROW(OdometryEstimationLocalizationCPU(params, *map_), std::invalid_argument);
  }
  {
    auto params = reset_test_params();
    params.estimate_init_state = false;
    params.init_T_world_imu = synthetic_T_world_imu(0.0);
    params.init_v_world_imu = Eigen::Vector3d(1e50, 0.0, 0.0);
    EXPECT_THROW(OdometryEstimationLocalizationCPU(params, *map_), std::invalid_argument);
  }
  {
    auto params = reset_test_params();
    params.estimate_init_state = false;
    params.init_T_world_imu = synthetic_T_world_imu(0.0);
    params.init_T_world_imu.linear() *= 2.0;
    params.init_v_world_imu.setZero();
    EXPECT_THROW(OdometryEstimationLocalizationCPU(params, *map_), std::invalid_argument);
  }
}

TEST_F(LocalizationOdometryTest, SecondResetBeforeAnyFrameKeepsTheEstimatedBias) {
  auto params = reset_test_params();
  params.estimate_init_state = false;
  params.init_T_world_imu = synthetic_T_world_imu(0.0);
  params.init_v_world_imu.setZero();
  params.imu_bias.setZero();
  params.imu_bias[0] = 0.02;  // A small wrong accelerometer bias, so the estimate moves away from it
  const Eigen::Matrix<double, 6, 1> configured = params.imu_bias;
  OdometryEstimationLocalizationCPU odometry(params, *map_);
  EXPECT_EQ(odometry.start_imu_bias(), configured);
  size_t imu_cursor = 0;
  std::vector<glim::EstimationFrame::ConstPtr> marginalized;

  constexpr size_t kFirstReset = 30;
  for (size_t i = 0; i < kFirstReset; i++) {
    feed_imu(odometry, *imu_, imu_cursor, (*frames_)[i]->stamp);
    ASSERT_TRUE(odometry.insert_frame((*frames_)[i], marginalized)) << "i=" << i;
  }

  // The first reset applies at the next frame, which it drops (min_stamp is later): no frame of the new run is estimated
  const double second_stamp = (*frames_)[kFirstReset + 1]->stamp;
  ASSERT_TRUE(odometry.reset(synthetic_T_world_imu(second_stamp), Eigen::Vector3d::Zero(), second_stamp + 1e-3));
  feed_imu(odometry, *imu_, imu_cursor, (*frames_)[kFirstReset]->stamp);
  EXPECT_FALSE(odometry.insert_frame((*frames_)[kFirstReset], marginalized));
  EXPECT_EQ(odometry.status().reset_count, 1);
  const Eigen::Matrix<double, 6, 1> estimated = odometry.start_imu_bias();
  ASSERT_TRUE(estimated.allFinite());
  EXPECT_GT((estimated - configured).norm(), 1e-9) << "the first run did not move the bias, so this test checks nothing";

  // The second reset comes before any frame of the first one's run: it must not fall back to the configured bias
  ASSERT_TRUE(odometry.reset(synthetic_T_world_imu(second_stamp), Eigen::Vector3d::Zero(), second_stamp));
  feed_imu(odometry, *imu_, imu_cursor, second_stamp);
  const auto estimate = odometry.insert_frame((*frames_)[kFirstReset + 1], marginalized);
  ASSERT_TRUE(estimate);
  EXPECT_EQ(odometry.status().reset_count, 2);
  EXPECT_EQ(odometry.start_imu_bias(), estimated);
  // The smoother starts from it too: the first estimate of the new run is near the carried bias, not the configured one
  EXPECT_LT((estimate->imu_bias - estimated).norm(), (estimate->imu_bias - configured).norm());
}

TEST_F(LocalizationOdometryTest, RejectsNullMap) {
  OdometryEstimationLocalizationCPU::Params params;
  EXPECT_THROW(OdometryEstimationLocalizationCPU(params, nullptr), std::invalid_argument);
}

TEST_F(LocalizationOdometryTest, RejectsMissingMapPath) {
  OdometryEstimationLocalizationCPU::Params params;
  params.map_path = (*dir_ / "does_not_exist").string();
  EXPECT_THROW(OdometryEstimationLocalizationCPU{params}, std::runtime_error);
}

namespace {

// A smoother whose marginal query fails for the variables of one symbol (0: for none): the singular system of a real
// smoother, which throws IndeterminantLinearSystemException
class SingularMarginalProbe : public OdometryEstimationLocalizationCPU {
public:
  using OdometryEstimationLocalizationCPU::OdometryEstimationLocalizationCPU;
  char failing_symbol = 0;
  mutable Eigen::MatrixXd last_x, last_v;  ///< The marginals that were returned for the last frame

protected:
  Eigen::MatrixXd marginal_covariance(gtsam::Key key) const override {
    if (failing_symbol != 0 && gtsam::Symbol(key).chr() == failing_symbol) {
      throw gtsam::IndeterminantLinearSystemException(key);
    }
    Eigen::MatrixXd marginal = OdometryEstimationLocalizationCPU::marginal_covariance(key);
    (gtsam::Symbol(key).chr() == 'x' ? last_x : last_v) = marginal;
    return marginal;
  }
};

bool is_positive_definite(const Eigen::MatrixXd& m) {
  return m.allFinite() && (m - m.transpose()).norm() <= 1e-12 * std::max(1.0, m.norm()) && Eigen::LLT<Eigen::MatrixXd>(m).info() == Eigen::Success;
}

}  // namespace

// estimate_covariance reads the smoother after its update: no estimate changes, bit for bit (#262, L2 in miniature)
TEST_F(LocalizationOdometryTest, EstimateCovarianceChangesNoEstimateAndGivesPositiveDefiniteCovariances) {
  struct Run {
    std::vector<double> bits;
    std::vector<LocalizationStatus, Eigen::aligned_allocator<LocalizationStatus>> statuses;
  };
  const auto run = [&](bool estimate_covariance) {
    auto params = reset_test_params();
    params.estimate_init_state = false;
    params.init_T_world_imu = synthetic_T_world_imu(0.0) * initial_error();
    params.init_v_world_imu.setZero();
    params.num_threads = 1;
    params.map_factors.num_threads = 1;
    EXPECT_FALSE(params.estimate_covariance);  // The default
    params.estimate_covariance = estimate_covariance;
    OdometryEstimationLocalizationCPU odometry(params, *map_);
    Run result;
    size_t imu_cursor = 0;
    std::vector<glim::EstimationFrame::ConstPtr> marginalized;
    for (size_t i = 0; i < 40; i++) {
      feed_imu(odometry, *imu_, imu_cursor, (*frames_)[i]->stamp);
      const auto estimate = odometry.insert_frame((*frames_)[i], marginalized);
      if (!estimate) {
        ADD_FAILURE() << "i=" << i;
        return result;
      }
      const auto add = [&](const auto& matrix) { result.bits.insert(result.bits.end(), matrix.data(), matrix.data() + matrix.size()); };
      add(estimate->T_world_imu.matrix());
      add(estimate->v_world_imu);
      add(estimate->imu_bias);
      result.statuses.push_back(odometry.status());
    }
    return result;
  };
  const Run off = run(false);
  const Run on = run(true);
  ASSERT_EQ(off.statuses.size(), 40u);
  ASSERT_EQ(on.bits.size(), off.bits.size());
  EXPECT_EQ(std::memcmp(on.bits.data(), off.bits.data(), sizeof(double) * on.bits.size()), 0);

  for (size_t i = 0; i < off.statuses.size(); i++) {
    const auto& without = off.statuses[i];
    EXPECT_TRUE(std::isnan(without.pose_covariance(0, 0)) && std::isnan(without.twist_linear_covariance(0, 0)) && std::isnan(without.effective_points(0)) &&
                std::isnan(without.degenerate_axis(0)))
      << "key off, i=" << i;

    const auto& s = on.statuses[i];
    EXPECT_TRUE(is_positive_definite(s.pose_covariance)) << "i=" << i << "\n" << s.pose_covariance;
    EXPECT_TRUE(is_positive_definite(s.twist_linear_covariance)) << "i=" << i << "\n" << s.twist_linear_covariance;
    ASSERT_TRUE(s.effective_points.allFinite()) << "i=" << i;
    EXPECT_GE(s.effective_points(0), 0.0) << "i=" << i;
    EXPECT_LE(s.effective_points(0), s.effective_points(1)) << "i=" << i;
    EXPECT_LE(s.effective_points(1), s.effective_points(2)) << "i=" << i;
    EXPECT_NEAR(s.degenerate_axis.norm(), 1.0, 1e-9) << "i=" << i;  // Written in every frame, flagged or not
  }
}

// A singular system gives "no estimate" for the frame, not an exception out of insert_frame (#262). The observability does
// not depend on the marginal.
TEST_F(LocalizationOdometryTest, SingularMarginalGivesNoCovarianceEstimateAndNoThrow) {
  for (const char failing : {'x', 'v'}) {  // The pose marginal, and only the velocity one
    auto params = reset_test_params();
    params.estimate_init_state = false;
    params.init_T_world_imu = synthetic_T_world_imu(0.0);
    params.init_v_world_imu.setZero();
    params.estimate_covariance = true;
    SingularMarginalProbe odometry(params, *map_);
    odometry.failing_symbol = failing;
    size_t imu_cursor = 0;
    std::vector<glim::EstimationFrame::ConstPtr> marginalized;
    for (size_t i = 0; i < 10; i++) {
      feed_imu(odometry, *imu_, imu_cursor, (*frames_)[i]->stamp);
      glim::EstimationFrame::ConstPtr estimate;
      ASSERT_NO_THROW(estimate = odometry.insert_frame((*frames_)[i], marginalized)) << failing << " i=" << i;
      ASSERT_TRUE(estimate) << failing << " i=" << i;
      const auto status = odometry.status();
      EXPECT_TRUE(status.pose_covariance.array().isNaN().all()) << failing << " i=" << i;
      EXPECT_TRUE(status.twist_linear_covariance.array().isNaN().all()) << failing << " i=" << i;
      EXPECT_TRUE(status.effective_points.allFinite()) << failing << " i=" << i;
      EXPECT_NEAR(status.degenerate_axis.norm(), 1.0, 1e-9) << failing << " i=" << i;
    }
  }
}

// The recorded covariance is the marginal of the smoother as it is, in the ROS order: scale 1, no floor, no inflation (#262:
// the NEES of the rule uses it raw and calibrates its scale from it)
TEST_F(LocalizationOdometryTest, RecordedCovarianceIsTheRawMarginalInTheRosOrder) {
  auto params = reset_test_params();
  params.estimate_init_state = false;
  params.init_T_world_imu = synthetic_T_world_imu(0.0);
  params.init_v_world_imu.setZero();
  params.estimate_covariance = true;
  SingularMarginalProbe odometry(params, *map_);
  size_t imu_cursor = 0;
  std::vector<glim::EstimationFrame::ConstPtr> marginalized;
  for (size_t i = 0; i < 20; i++) {
    feed_imu(odometry, *imu_, imu_cursor, (*frames_)[i]->stamp);
    const auto estimate = odometry.insert_frame((*frames_)[i], marginalized);
    ASSERT_TRUE(estimate) << "i=" << i;
    const auto status = odometry.status();
    ASSERT_EQ(odometry.last_x.rows(), 6);
    ASSERT_EQ(odometry.last_v.rows(), 3);

    const Matrix6d J = pose_covariance_jacobian(estimate->T_world_imu, Eigen::Isometry3d::Identity());
    const Matrix6d expected = J * odometry.last_x * J.transpose();
    EXPECT_LE((status.pose_covariance - expected).norm(), 1e-9 * expected.norm()) << "i=" << i << "\n" << status.pose_covariance << "\nexpected\n" << expected;
    const Eigen::Matrix3d expected_twist = twist_linear_covariance(
      estimate->T_world_imu.linear(), Eigen::Matrix3d::Identity(), estimate->v_world_imu, odometry.last_v, odometry.last_x.topLeftCorner<3, 3>());
    EXPECT_LE((status.twist_linear_covariance - expected_twist).norm(), 1e-9 * expected_twist.norm()) << "i=" << i;
  }
}

namespace {

// A plain corridor (floor and two walls along x, nothing across it) in tiles whose origins are rotated about z by
// different angles and that overlap. Only the observability wiring is looked at, so the scene has one weak direction by
// construction: the map frame x.
class ObservabilityWiringTest : public testing::Test {
protected:
  static void SetUpTestSuite() {
    glim::GlobalConfig::instance(GLIM_LOCALIZATION_CONFIG_DIR, true);
    dir_ = new fs::path(fs::temp_directory_path() / ("glim_loc_obs_wiring_" + std::to_string(::getpid())));
    fs::remove_all(*dir_);
    SyntheticMapParams map_params;
    map_params.num_submaps = 5;  // Origins turn by 0.1 rad each, from -0.3 rad; the radius of 15 m overlaps neighbours
    map_params.plain = true;
    write_synthetic_dump(dir_->string(), map_params);
    auto map = std::make_shared<MapManager>();
    ASSERT_TRUE(map->load(dir_->string()));
    map_ = new std::shared_ptr<const MapManager>(map);

    glim::CloudPreprocessorParams preprocess_params;
    preprocess_params.global_shutter = true;
    glim::CloudPreprocessor preprocessor(preprocess_params);
    frames_ = new std::vector<glim::PreprocessedFrame::Ptr>();
    for (const auto& scan : make_synthetic_scans(make_scene_boxes(map_params), 0.0, kEndTime)) {
      frames_->push_back(preprocessor.preprocess(scan));
    }
    imu_ = new std::vector<SyntheticImuSample>(make_synthetic_imu(0.0, kEndTime + 0.05));
  }

  static void TearDownTestSuite() {
    delete imu_;
    delete frames_;
    delete map_;
    fs::remove_all(*dir_);
    delete dir_;
  }

  static fs::path* dir_;
  static std::shared_ptr<const MapManager>* map_;
  static std::vector<glim::PreprocessedFrame::Ptr>* frames_;
  static std::vector<SyntheticImuSample>* imu_;
};

fs::path* ObservabilityWiringTest::dir_ = nullptr;
std::shared_ptr<const MapManager>* ObservabilityWiringTest::map_ = nullptr;
std::vector<glim::PreprocessedFrame::Ptr>* ObservabilityWiringTest::frames_ = nullptr;
std::vector<SyntheticImuSample>* ObservabilityWiringTest::imu_ = nullptr;

}  // namespace

// The weakest direction follows the corridor and its count is small, with the tile frame, the finest level, the rotation
// back to the map frame and the once-per-point rule all in play (#262: the L4 numbers depend on this wiring)
TEST_F(ObservabilityWiringTest, WeakestAxisFollowsTheCorridorThroughRotatedOverlappingTiles) {
  auto params = reset_test_params();
  params.estimate_init_state = false;
  params.init_T_world_imu = synthetic_T_world_imu(0.0);
  params.init_v_world_imu.setZero();
  params.estimate_covariance = true;
  OdometryEstimationLocalizationCPU odometry(params, *map_);
  size_t imu_cursor = 0;
  std::vector<glim::EstimationFrame::ConstPtr> marginalized;
  for (size_t i = 0; i < 15; i++) {
    feed_imu(odometry, *imu_, imu_cursor, (*frames_)[i]->stamp);
    const auto estimate = odometry.insert_frame((*frames_)[i], marginalized);
    ASSERT_TRUE(estimate) << "i=" << i;
    const auto status = odometry.status();
    const Eigen::Vector3d n = status.effective_points;
    ASSERT_TRUE(n.allFinite()) << "i=" << i;
    const double num_points = static_cast<double>(estimate->frame->size());

    // The corridor runs along the map x axis, though no tile frame is aligned with it: the weak axis is x, within 3 degrees
    EXPECT_GT(std::abs(status.degenerate_axis.x()), std::cos(3.0 * M_PI / 180.0)) << "i=" << i << " axis " << status.degenerate_axis.transpose();
    // and much weaker than the two others (this map gives about 1 against 1600 and 2200)
    EXPECT_LT(n(0), 0.01 * n(1)) << "i=" << i << " n " << n.transpose();
    EXPECT_GT(n(1), 0.25 * num_points) << "i=" << i << " n " << n.transpose();
    // Each point adds at most 1 to the trace: a point counted in two overlapping tiles would push it above the cloud, and a
    // lookup that misses the voxels would drop it far below the 0.93 of this scene
    EXPECT_LE(n.sum(), num_points) << "i=" << i << " n " << n.transpose();
    EXPECT_GT(n.sum(), 0.8 * num_points) << "i=" << i << " n " << n.transpose();
  }
}

namespace {

MapTile::ConstPtr voxel_tile(int id, const Eigen::Isometry3d& T_world_origin, const std::vector<Eigen::Vector4d, Eigen::aligned_allocator<Eigen::Vector4d>>& points) {
  auto cloud = std::make_shared<gtsam_points::PointCloudCPU>(points);
  cloud->add_covs(gtsam_points::estimate_covariances(cloud->points, cloud->size()));
  auto tile = std::make_shared<MapTile>();
  tile->id = id;
  tile->T_world_origin = T_world_origin;
  tile->points = cloud;
  auto voxelmap = std::make_shared<gtsam_points::GaussianVoxelMapCPU>(0.5);
  voxelmap->insert(*cloud);
  tile->voxelmaps.push_back(voxelmap);
  return tile;
}

}  // namespace

// The first tile in used order has an isotropic (non-planar) voxel where the points fall and the second one a plane there:
// the points count, once, with the normal of the second tile in the world frame (#262, the once-per-point rule)
TEST(ObservabilityWiring, PointCountsInTheFirstTileWithAPlanarVoxel) {
  using Points = std::vector<Eigen::Vector4d, Eigen::aligned_allocator<Eigen::Vector4d>>;
  Points cube;  // A lattice filling the voxels around the points
  for (int ix = 0; ix <= 30; ix++) {
    for (int iy = 0; iy <= 30; iy++) {
      for (int iz = -10; iz <= 10; iz++) {
        cube.emplace_back(0.1 * ix, 0.1 * iy, 0.1 * iz + 0.25, 1.0);
      }
    }
  }
  Points plane;  // z = 0.25, in a frame turned about z
  for (int ix = -60; ix <= 60; ix++) {
    for (int iy = -60; iy <= 60; iy++) {
      plane.emplace_back(0.05 * ix, 0.05 * iy, 0.25, 1.0);
    }
  }
  Eigen::Isometry3d T_turned = Eigen::Isometry3d::Identity();
  T_turned.linear() = Eigen::AngleAxisd(0.3, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  const auto isotropic = voxel_tile(0, Eigen::Isometry3d::Identity(), cube);
  const auto planar = voxel_tile(1, T_turned, plane);

  Points scan;
  for (int ix = 0; ix < 4; ix++) {
    for (int iy = 0; iy < 4; iy++) {
      scan.emplace_back(0.5 + 0.5 * ix, 0.5 + 0.5 * iy, 0.25, 1.0);
    }
  }
  gtsam_points::PointCloudCPU cloud(scan);

  for (const auto& tiles : {std::vector<MapTile::ConstPtr>{isotropic, planar}, std::vector<MapTile::ConstPtr>{planar, isotropic}}) {
    const auto points = planar_map_points(tiles, cloud, Eigen::Isometry3d::Identity());
    ASSERT_EQ(points.size(), scan.size()) << "first tile " << tiles.front()->id;  // Once each, in either order
    for (const auto& p : points) {
      EXPECT_NEAR(std::abs(p.normal.z()), 1.0, 1e-6);
    }
  }
  EXPECT_TRUE(planar_map_points({isotropic}, cloud, Eigen::Isometry3d::Identity()).empty());  // The cube alone is no plane
}
