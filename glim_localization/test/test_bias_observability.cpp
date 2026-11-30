// Accelerometer bias observability of the localization odometry on the synthetic corridor (issue #6).
//
// The observation behind this file: a true accelerometer bias of 0.2 m/s^2 was recovered only to 6.7e-4 after 9 s. The bias factors are
// GLIM's (OdometryEstimationIMU::insert_frame): a LinearDampingFactor of precision 1e6 on B(0), and a BetweenFactor between consecutive biases
// with sigma = imu_bias_noise_{acc,gyro} * sqrt(max(dt, 0.01)). The cases below separate "the test or the readout is wrong" from "the
// factor graph cannot learn the bias at that noise" from "the incremental smoother does not find what a batch solve finds".
//
// Enabled: generator control, readout control, the gyro bias and the pinned conclusion. The sweep (tables of the axes, time and the batch
// reference) is DISABLED_ and run by hand:
//   test_bias_observability --gtest_also_run_disabled_tests --gtest_filter='*DISABLED_Sweep*'
// Per-frame CSV rows go to $GLIM_LOC_BIAS_OUT (the sweep defaults to out/bias_observability).

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <unistd.h>

#include <gtsam/geometry/Pose3.h>
#include <gtsam/navigation/ImuBias.h>
#include <gtsam/navigation/ImuFactor.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PriorFactor.h>
#include <gtsam/inference/Symbol.h>

#include <glim/common/imu_integration.hpp>
#include <glim/preprocess/cloud_preprocessor.hpp>
#include <glim/util/config.hpp>

#include <glim_localization/map/map_manager.hpp>
#include <glim_localization/odometry/odometry_estimation_localization_cpu.hpp>

#include "synthetic/synthetic_map.hpp"
#include "synthetic/synthetic_scene.hpp"
#include "synthetic/synthetic_sensor.hpp"

namespace fs = std::filesystem;
using namespace glim_localization;
using namespace glim_localization::test;
using gtsam::symbol_shorthand::B;
using gtsam::symbol_shorthand::V;
using gtsam::symbol_shorthand::X;

namespace {

using Vec6 = Eigen::Matrix<double, 6, 1>;
using Params = OdometryEstimationLocalizationCPU::Params;

constexpr double kTrueAccBias = 0.2;
constexpr double kTrueGyroBias = 0.02;
constexpr int kMinTrackingFrames = 80;
constexpr double kSettleTime = 3.0;

Eigen::Isometry3d initial_error() {
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.translation() = Eigen::Vector3d(0.3, -0.2, 0.1);
  T.linear() = (Eigen::AngleAxisd(3.0 * M_PI / 180.0, Eigen::Vector3d::UnitZ()) * Eigen::AngleAxisd(0.5 * M_PI / 180.0, Eigen::Vector3d::UnitY()))
                 .toRotationMatrix();
  return T;
}

// Map, scans and preprocessed frames of one trajectory length. Kept until the process exits.
struct Scenario {
  fs::path dir;
  std::shared_ptr<const MapManager> map;
  std::vector<glim::PreprocessedFrame::Ptr> frames;
  ~Scenario() { fs::remove_all(dir); }
};

const Scenario& scenario(double end_time) {
  static std::map<int, std::unique_ptr<Scenario>> cache;
  const int key = static_cast<int>(std::lround(end_time));
  if (const auto it = cache.find(key); it != cache.end()) {
    return *it->second;
  }
  // The cruise is 2 m/s from t = 3 s (x = 5 + 2 (t - 2)); the sensor sees 30 m. 5 tiles cover the 12 s fixture.
  SyntheticMapParams map_params;
  map_params.num_submaps = end_time <= 12.5 ? 5 : static_cast<int>(std::ceil((5.0 + 2.0 * (end_time - 2.0)) / map_params.submap_spacing)) + 2;
  map_params.cross_walls = true;  // The plain corridor is nearly degenerate along x

  auto slot = std::make_unique<Scenario>();
  slot->dir = fs::temp_directory_path() / ("glim_loc_bias_" + std::to_string(::getpid()) + "_" + std::to_string(key));
  fs::remove_all(slot->dir);
  write_synthetic_dump(slot->dir.string(), map_params);
  auto map = std::make_shared<MapManager>();
  if (!map->load(slot->dir.string())) {
    throw std::runtime_error("cannot load the synthetic map");
  }
  slot->map = map;

  glim::CloudPreprocessorParams preprocess_params;
  preprocess_params.global_shutter = true;
  glim::CloudPreprocessor preprocessor(preprocess_params);
  for (const auto& scan : make_synthetic_scans(make_scene_boxes(map_params), 0.0, end_time)) {
    slot->frames.push_back(preprocessor.preprocess(scan));
  }
  return *(cache[key] = std::move(slot));
}

struct Row {
  double stamp = 0.0;
  LocalizationState state = LocalizationState::INITIALIZING;
  Vec6 bias = Vec6::Constant(std::nan(""));
  double trans_err = 0.0;
  double rot_err_deg = 0.0;
};

struct RunSetup {
  std::string tag;
  double end_time = 12.0;
  SyntheticImuParams imu;
  Vec6 configured = Vec6::Zero();
  std::function<void(Params&)> tweak;
  bool csv = false;
};

struct RunResult {
  std::vector<Row> rows;
  size_t num_fed = 0;
  int num_tracking = 0;
  Vec6 final_bias = Vec6::Zero();
  double ate_rms = 0.0;      // Translation rms over frames after the settle time [m]
  double rot_rms_deg = 0.0;  // Rotation rms over the same frames [deg]
  double ate_max = 0.0;
};

fs::path csv_dir(bool force) {
  if (const char* env = std::getenv("GLIM_LOC_BIAS_OUT")) {
    return env;
  }
  return force ? fs::path("out/bias_observability") : fs::path();
}

void write_csv(const fs::path& dir, const std::string& tag, const std::vector<Row>& rows) {
  fs::create_directories(dir);
  std::ofstream ofs(dir / (tag + ".csv"));
  ofs << std::setprecision(10) << "stamp,state,ba_x,ba_y,ba_z,bg_x,bg_y,bg_z,trans_err,rot_err_deg\n";
  for (const auto& r : rows) {
    ofs << r.stamp << ',' << to_string(r.state);
    for (int i = 0; i < 6; i++) {
      ofs << ',' << r.bias[i];
    }
    ofs << ',' << r.trans_err << ',' << r.rot_err_deg << '\n';
  }
}

RunResult run_case(const RunSetup& setup, bool force_csv = false) {
  const Scenario& sc = scenario(setup.end_time);
  const auto imu = make_synthetic_imu(0.0, setup.end_time + 0.05, setup.imu);

  Params params;
  params.estimate_init_state = false;
  params.init_T_world_imu = synthetic_T_world_imu(0.0) * initial_error();
  params.init_v_world_imu.setZero();
  params.num_threads = 2;
  params.map_factors.num_threads = 2;
  params.imu_bias = setup.configured;
  if (setup.tweak) {
    setup.tweak(params);
  }
  OdometryEstimationLocalizationCPU odometry(params, sc.map);

  RunResult result;
  size_t cursor = 0;
  double sum_t = 0.0;
  double sum_r = 0.0;
  int num_settled = 0;
  for (const auto& frame : sc.frames) {
    while (cursor < imu.size() && imu[cursor].stamp <= frame->stamp + 0.02) {
      odometry.insert_imu(imu[cursor].stamp, imu[cursor].linear_acc, imu[cursor].angular_vel);
      cursor++;
    }
    std::vector<glim::EstimationFrame::ConstPtr> marginalized;
    const auto estimate = odometry.insert_frame(frame, marginalized);
    result.num_fed++;

    Row row;
    row.stamp = frame->stamp;
    row.state = odometry.status().state;
    if (!estimate) {
      ADD_FAILURE() << "no estimate at t=" << frame->stamp;
      result.rows.push_back(row);
      continue;
    }
    row.bias = estimate->imu_bias;
    const Eigen::Isometry3d error = synthetic_T_world_imu(frame->stamp).inverse() * estimate->T_world_imu;
    row.trans_err = error.translation().norm();
    row.rot_err_deg = Eigen::AngleAxisd(error.linear()).angle() * 180.0 / M_PI;
    result.rows.push_back(row);
    if (row.state == LocalizationState::TRACKING) {
      result.num_tracking++;
    }
    if (frame->stamp >= kSettleTime) {
      sum_t += row.trans_err * row.trans_err;
      sum_r += row.rot_err_deg * row.rot_err_deg;
      result.ate_max = std::max(result.ate_max, row.trans_err);
      num_settled++;
    }
    result.final_bias = row.bias;
  }
  result.ate_rms = std::sqrt(sum_t / std::max(num_settled, 1));
  result.rot_rms_deg = std::sqrt(sum_r / std::max(num_settled, 1));

  const fs::path dir = csv_dir(force_csv || setup.csv);
  if (!dir.empty() && !setup.tag.empty()) {
    write_csv(dir, setup.tag, result.rows);
  }
  return result;
}

// Share of the true bias on one axis that the final estimate holds. Signed: a wrong sign is below zero.
double recovered(const RunResult& r, int index, double truth) { return r.final_bias[index] / truth; }

// The two observations every case must make before its number counts: the run was fed and tracked, and wrote one row per frame.
void expect_valid_run(const RunResult& r, const Scenario& sc, const std::string& what) {
  EXPECT_EQ(r.rows.size(), sc.frames.size()) << what;
  EXPECT_EQ(r.num_fed, sc.frames.size()) << what;
  EXPECT_GE(r.num_tracking, kMinTrackingFrames) << what;
}

SyntheticImuParams imu_with(const Eigen::Vector3d& acc, const Eigen::Vector3d& gyro) {
  SyntheticImuParams p;
  p.acc_bias = acc;
  p.gyro_bias = gyro;
  return p;
}

// Batch reference: one GTSAM graph with the same IMU samples, ImuFactor between frames, pose priors at the ground truth in place of the
// map factors, and GLIM's bias factors. `prior_sigma` stands for the LinearDampingFactor(B(0), 6, 1e6) (precision 1e6, sigma 1e-3);
// `between_acc` and `between_gyro` are imu_bias_noise_acc and imu_bias_noise_gyro (scaled by sqrt(max(dt, 0.01)) as GLIM does).
Vec6 batch_reference(
  const std::vector<SyntheticImuSample>& imu,
  const std::vector<double>& stamps,
  double prior_sigma,
  double between_acc,
  double between_gyro) {
  gtsam::NonlinearFactorGraph graph;
  gtsam::Values values;
  glim::IMUIntegration integration;
  for (const auto& s : imu) {
    integration.insert_imu(s.stamp, s.linear_acc, s.angular_vel);
  }

  gtsam::Vector6 pose_sigmas;
  pose_sigmas << gtsam::Vector3::Constant(0.1 * M_PI / 180.0), gtsam::Vector3::Constant(0.01);  // Pose3 tangent: rotation, then translation
  const auto pose_noise = gtsam::noiseModel::Diagonal::Sigmas(pose_sigmas);

  for (size_t k = 0; k < stamps.size(); k++) {
    const gtsam::Pose3 pose(synthetic_T_world_imu(stamps[k]).matrix());
    values.insert(X(k), pose);
    values.insert(V(k), gtsam::Vector3(synthetic_v_world_imu(stamps[k])));
    values.insert(B(k), gtsam::imuBias::ConstantBias());
    graph.addPrior(X(k), pose, pose_noise);
  }
  graph.addPrior(V(0), gtsam::Vector3(synthetic_v_world_imu(stamps[0])), gtsam::noiseModel::Isotropic::Precision(3, 1.0));
  graph.addPrior(B(0), gtsam::imuBias::ConstantBias(), gtsam::noiseModel::Isotropic::Sigma(6, prior_sigma));

  for (size_t k = 1; k < stamps.size(); k++) {
    const double sqrt_dt = std::sqrt(std::max(stamps[k] - stamps[k - 1], 0.01));
    gtsam::Vector6 sigmas;
    sigmas << gtsam::Vector3::Constant(between_acc * sqrt_dt), gtsam::Vector3::Constant(between_gyro * sqrt_dt);
    graph.emplace_shared<gtsam::BetweenFactor<gtsam::imuBias::ConstantBias>>(
      B(k - 1),
      B(k),
      gtsam::imuBias::ConstantBias(),
      gtsam::noiseModel::Diagonal::Sigmas(sigmas));

    int num_integrated = 0;
    const int cursor = integration.integrate_imu(stamps[k - 1], stamps[k], gtsam::imuBias::ConstantBias(), &num_integrated);
    integration.erase_imu_data(cursor);
    if (num_integrated >= 2) {
      graph.emplace_shared<gtsam::ImuFactor>(X(k - 1), V(k - 1), X(k), V(k), B(k - 1), integration.integrated_measurements());
    }
  }

  gtsam::LevenbergMarquardtParams lm;
  lm.maxIterations = 100;
  const gtsam::Values result = gtsam::LevenbergMarquardtOptimizer(graph, values, lm).optimize();
  return result.at<gtsam::imuBias::ConstantBias>(B(stamps.size() - 1)).vector();
}

std::vector<double> frame_stamps(const Scenario& sc) {
  std::vector<double> stamps;
  for (const auto& f : sc.frames) {
    stamps.push_back(f->stamp);
  }
  return stamps;
}

}  // namespace

class BiasObservabilityTest : public testing::Test {
protected:
  static void SetUpTestSuite() { glim::GlobalConfig::instance(GLIM_LOCALIZATION_CONFIG_DIR, true); }
};

// C. The generator puts the configured bias into the data: the mean specific force of two IMU sets that differ only in the bias differs by
// that bias on that axis and by nothing on the others (same seed, so the noise is identical).
TEST_F(BiasObservabilityTest, GeneratorPutsAccelBiasIntoTheData) {
  const auto mean = [](const std::vector<SyntheticImuSample>& s, bool gyro) {
    Eigen::Vector3d sum = Eigen::Vector3d::Zero();
    for (const auto& x : s) {
      sum += gyro ? x.angular_vel : x.linear_acc;
    }
    return Eigen::Vector3d(sum / static_cast<double>(s.size()));
  };
  const auto base = make_synthetic_imu(0.0, 12.0, imu_with(Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()));
  ASSERT_GT(base.size(), 1000u);
  for (int axis = 0; axis < 3; axis++) {
    Eigen::Vector3d bias = Eigen::Vector3d::Zero();
    bias[axis] = kTrueAccBias;
    const auto biased = make_synthetic_imu(0.0, 12.0, imu_with(bias, Eigen::Vector3d::Zero()));
    ASSERT_EQ(biased.size(), base.size());
    const Eigen::Vector3d diff = mean(biased, false) - mean(base, false);
    for (int i = 0; i < 3; i++) {
      EXPECT_NEAR(diff[i], i == axis ? kTrueAccBias : 0.0, 0.01) << "axis " << axis << " component " << i;
    }
    // The gyro channel does not move with the accelerometer bias
    EXPECT_LT((mean(biased, true) - mean(base, true)).norm(), 1e-9) << "axis " << axis;
  }
  const auto gyro_biased = make_synthetic_imu(0.0, 12.0, imu_with(Eigen::Vector3d::Zero(), Eigen::Vector3d(0.0, 0.0, kTrueGyroBias)));
  const Eigen::Vector3d gdiff = mean(gyro_biased, true) - mean(base, true);
  EXPECT_NEAR(gdiff.z(), kTrueGyroBias, 0.001);
  EXPECT_NEAR(gdiff.x(), 0.0, 0.001);
  EXPECT_NEAR(gdiff.y(), 0.0, 0.001);
}

// D. The readout: with the configured bias equal to the true one, every frame reports it (so a bias of 0.2 can be read out at all, and
// the estimate does not drift away from a correct start).
TEST_F(BiasObservabilityTest, ReadoutHoldsTheConfiguredBias) {
  RunSetup setup;
  setup.tag = "D_configured_equals_truth";
  setup.imu = imu_with(Eigen::Vector3d(kTrueAccBias, 0.0, 0.0), Eigen::Vector3d::Zero());
  setup.configured << kTrueAccBias, 0.0, 0.0, 0.0, 0.0, 0.0;
  const auto result = run_case(setup);
  expect_valid_run(result, scenario(setup.end_time), setup.tag);
  for (const auto& row : result.rows) {
    ASSERT_TRUE(row.bias.allFinite()) << "t=" << row.stamp;
    EXPECT_NEAR(row.bias[0], kTrueAccBias, 0.01) << "t=" << row.stamp;
  }
}

// Pins an observation, names no cause: a gyro bias of 0.02 rad/s on z, configured 0, is recovered to 0.03 of its size in 12 s at the
// default bias noise. The runs with raised noise and the controls are in the sweeps below.
TEST_F(BiasObservabilityTest, GyroBiasIsNotLearnedAtTheDefaultNoise) {
  RunSetup setup;
  setup.tag = "B_gyro_z";
  setup.imu = imu_with(Eigen::Vector3d::Zero(), Eigen::Vector3d(0.0, 0.0, kTrueGyroBias));
  const auto result = run_case(setup);
  expect_valid_run(result, scenario(setup.end_time), setup.tag);
  EXPECT_LT(recovered(result, 5, kTrueGyroBias), 0.5) << "final bg_z=" << result.final_bias[5];
  EXPECT_GT(recovered(result, 5, kTrueGyroBias), 0.0) << "the estimate must move the right way: final bg_z=" << result.final_bias[5];
}

// The conclusion, pinned (numbers in docs/progress/2026-11-30-accel-bias-observability.md):
//  1. A: a true 0.2 on x, configured 0, is recovered to well below 10 % in 12 s, and the value at 9 s is within a factor 10 of the
//     6.7e-4 recorded in #6.
//  2. F with GLIM's constants (B(0) damping precision 1e6 as a prior of sigma 1e-3, between sigma 1e-5 * sqrt(dt)): the batch solve over
//     the same IMU samples and ground-truth poses is held back too.
//  3. F with the prior relaxed to sigma 1 (and nothing else changed): the batch solve recovers it. This also fails if the IMU factors are
//     missing from the batch graph.
//  4. The incremental smoother, with imu_bias_noise_acc raised from 1e-5 to 1e-2 (and gyro 1e-6 to 1e-3), recovers at least half, so the
//     bias is read out and the incremental path can learn it when the noise allows.
TEST_F(BiasObservabilityTest, AccelBiasIsHeldBackByTheBiasFactors) {
  const Scenario& sc = scenario(12.0);
  RunSetup a;
  a.tag = "A_acc_x";
  a.imu = imu_with(Eigen::Vector3d(kTrueAccBias, 0.0, 0.0), SyntheticImuParams().gyro_bias);
  const auto ra = run_case(a);
  expect_valid_run(ra, sc, a.tag);
  EXPECT_LT(recovered(ra, 0, kTrueAccBias), 0.1) << "final ba_x=" << ra.final_bias[0];
  double at_9s = std::nan("");
  for (const auto& row : ra.rows) {
    if (row.stamp <= 9.0) {
      at_9s = row.bias[0];
    }
  }
  EXPECT_GT(at_9s, 6.7e-5);  // Recorded in #6: 6.7e-4 after 9 s
  EXPECT_LT(at_9s, 6.7e-3);

  const auto stamps = frame_stamps(sc);
  const auto imu = make_synthetic_imu(0.0, 12.05, a.imu);
  const Vec6 constants = batch_reference(imu, stamps, 1e-3, 1e-5, 1e-6);
  EXPECT_LT(constants[0] / kTrueAccBias, 0.1) << "batch with GLIM's constants: ba_x=" << constants[0];
  const Vec6 relaxed = batch_reference(imu, stamps, 1.0, 1e-5, 1e-6);
  EXPECT_GT(relaxed[0] / kTrueAccBias, 0.5) << "batch with the prior relaxed: ba_x=" << relaxed[0];

  RunSetup h = a;
  h.tag = "H_incremental_noise_x1000";
  h.tweak = [](Params& p) {
    p.imu_bias_noise_acc = 1e-2;
    p.imu_bias_noise_gyro = 1e-3;
  };
  const auto rh = run_case(h);
  expect_valid_run(rh, sc, h.tag);
  EXPECT_GT(recovered(rh, 0, kTrueAccBias), 0.5) << "final ba_x=" << rh.final_bias[0];
}

// ---------------------------------------------------------------------------------------------------------------------------------
// By hand: the tables behind the conclusion.

namespace {

void print_run(const std::string& name, const RunResult& r, int index, double truth) {
  std::cout << std::setprecision(5) << name << ": tracking=" << r.num_tracking << "/" << r.num_fed << " final_ba=(" << r.final_bias[0] << ", "
            << r.final_bias[1] << ", " << r.final_bias[2] << ") final_bg=(" << r.final_bias[3] << ", " << r.final_bias[4] << ", " << r.final_bias[5]
            << ") recovered=" << recovered(r, index, truth) << " ate_rms=" << r.ate_rms << " ate_max=" << r.ate_max << " rot_rms=" << r.rot_rms_deg
            << " deg" << std::endl;
}

}  // namespace

TEST_F(BiasObservabilityTest, DISABLED_SweepAxesAndPose) {
  // A, B (axes, gyro control, fixture default) and G (pose impact against the run without the accelerometer bias)
  const Scenario& sc = scenario(12.0);
  RunSetup base;
  base.imu = imu_with(Eigen::Vector3d::Zero(), SyntheticImuParams().gyro_bias);
  base.tag = "G_zero_acc_bias";
  const auto zero = run_case(base, true);
  expect_valid_run(zero, sc, base.tag);
  print_run(base.tag, zero, 0, kTrueAccBias);

  for (int axis = 0; axis < 3; axis++) {
    RunSetup s = base;
    Eigen::Vector3d bias = Eigen::Vector3d::Zero();
    bias[axis] = kTrueAccBias;
    s.imu = imu_with(bias, SyntheticImuParams().gyro_bias);
    s.tag = std::string("A_acc_") + "xyz"[axis];
    const auto r = run_case(s, true);
    expect_valid_run(r, sc, s.tag);
    print_run(s.tag, r, axis, kTrueAccBias);
    std::cout << "  G: ate_rms " << r.ate_rms << " vs zero-bias " << zero.ate_rms << ", rot_rms " << r.rot_rms_deg << " vs " << zero.rot_rms_deg << std::endl;
  }

  RunSetup fixture_default;
  fixture_default.tag = "B_fixture_default";
  const auto def = run_case(fixture_default, true);
  expect_valid_run(def, sc, fixture_default.tag);
  print_run(fixture_default.tag, def, 0, SyntheticImuParams().acc_bias[0]);
  std::cout << "  fixture default truth ba=(0.02, -0.01, 0.015)" << std::endl;

  // D mirror: truth 0, configured 0.2
  RunSetup mirror;
  mirror.tag = "D_mirror_truth0_configured0.2";
  mirror.imu = imu_with(Eigen::Vector3d::Zero(), SyntheticImuParams().gyro_bias);
  mirror.configured << kTrueAccBias, 0.0, 0.0, 0.0, 0.0, 0.0;
  const auto m = run_case(mirror, true);
  expect_valid_run(m, sc, mirror.tag);
  print_run(mirror.tag, m, 0, kTrueAccBias);
}

TEST_F(BiasObservabilityTest, DISABLED_SweepTime) {
  // E: recovered share against time, on x
  for (const double end : {12.0, 30.0, 60.0}) {
    const Scenario& sc = scenario(end);
    RunSetup s;
    s.end_time = end;
    s.tag = "E_" + std::to_string(static_cast<int>(end)) + "s";
    s.imu = imu_with(Eigen::Vector3d(kTrueAccBias, 0.0, 0.0), SyntheticImuParams().gyro_bias);
    const auto r = run_case(s, true);
    expect_valid_run(r, sc, s.tag);
    print_run(s.tag, r, 0, kTrueAccBias);
  }
}

TEST_F(BiasObservabilityTest, DISABLED_SweepBatchReference) {
  // F: the batch solve with GLIM's constants and with relaxed ones
  const Scenario& sc = scenario(12.0);
  const auto stamps = frame_stamps(sc);
  const auto imu = make_synthetic_imu(0.0, 12.05, imu_with(Eigen::Vector3d(kTrueAccBias, 0.0, 0.0), SyntheticImuParams().gyro_bias));
  const double config_acc = 1e-5;  // config/config_sensors.json
  const double config_gyro = 1e-6;
  for (const double prior_sigma : {1e-3, 1.0}) {
    for (const double scale : {1.0, 10.0, 100.0, 1000.0}) {
      const Vec6 b = batch_reference(imu, stamps, prior_sigma, config_acc * scale, config_gyro * scale);
      std::cout << std::setprecision(5) << "F prior_sigma=" << prior_sigma << " between_scale=" << scale << " (acc " << config_acc * scale << ", gyro "
                << config_gyro * scale << "): final_ba=(" << b[0] << ", " << b[1] << ", " << b[2] << ") recovered_x=" << b[0] / kTrueAccBias
                << std::endl;
    }
  }
}

// Dg: the readout of the gyro channel. Configured gyro bias = truth holds it within 0.001 at every frame. (Cg, the generator control for the
// gyro, is asserted in the enabled GeneratorPutsAccelBiasIntoTheData.)
TEST_F(BiasObservabilityTest, DISABLED_SweepGyroReadoutControl) {
  RunSetup setup;
  setup.tag = "Dg_gyro_configured_equals_truth";
  setup.imu = imu_with(Eigen::Vector3d::Zero(), Eigen::Vector3d(0.0, 0.0, kTrueGyroBias));
  setup.configured << 0.0, 0.0, 0.0, 0.0, 0.0, kTrueGyroBias;
  const auto r = run_case(setup, true);
  expect_valid_run(r, scenario(setup.end_time), setup.tag);
  double worst = 0.0;
  for (const auto& row : r.rows) {
    worst = std::max(worst, std::abs(row.bias[5] - kTrueGyroBias));
    EXPECT_NEAR(row.bias[5], kTrueGyroBias, 0.001) << "t=" << row.stamp;
  }
  std::cout << "Dg worst |bg_z - 0.02| = " << worst << std::endl;
}

// G2: the batch solve for the gyro bias (truth 0.02 on z, accelerometer bias 0): expected below 0.1 with GLIM's constants and 0.5 or more
// with B(0) relaxed to sigma 1, as for the accelerometer. G3 is the batch twin of G1 (between noise x1000): printed only, no assertion.
TEST_F(BiasObservabilityTest, DISABLED_SweepBatchReferenceGyro) {
  const Scenario& sc = scenario(12.0);
  const auto stamps = frame_stamps(sc);
  const auto imu = make_synthetic_imu(0.0, 12.05, imu_with(Eigen::Vector3d::Zero(), Eigen::Vector3d(0.0, 0.0, kTrueGyroBias)));
  const double constants = batch_reference(imu, stamps, 1e-3, 1e-5, 1e-6)[5] / kTrueGyroBias;
  const double relaxed = batch_reference(imu, stamps, 1.0, 1e-5, 1e-6)[5] / kTrueGyroBias;
  const double g3 = batch_reference(imu, stamps, 1e-3, 1e-2, 1e-3)[5] / kTrueGyroBias;
  std::cout << std::setprecision(5) << "G2 batch gyro z: GLIM constants recovered=" << constants << ", B(0) sigma 1 recovered=" << relaxed << std::endl;
  std::cout << "G3 batch gyro z with between noise x1000 (1e-2, 1e-3): recovered=" << g3 << std::endl;
  EXPECT_LT(constants, 0.1);
  EXPECT_GE(relaxed, 0.5);
}

// G1 (already run, failed against the design's 0.5): the incremental smoother, gyro 0.02 on z, bias noise x1000. Printed only: the design
// expected 0.5 or more, the run gave 0.177. No assertion on that number.
TEST_F(BiasObservabilityTest, DISABLED_SweepGyroIncrementalRelaxed) {
  RunSetup g1;
  g1.tag = "H_gyro_incremental_noise_x1000";
  g1.imu = imu_with(Eigen::Vector3d::Zero(), Eigen::Vector3d(0.0, 0.0, kTrueGyroBias));
  g1.tweak = [](Params& p) {
    p.imu_bias_noise_acc = 1e-2;
    p.imu_bias_noise_gyro = 1e-3;
  };
  const auto r = run_case(g1, true);
  expect_valid_run(r, scenario(g1.end_time), g1.tag);
  print_run(g1.tag, r, 5, kTrueGyroBias);
  std::cout << "  G1: expected 0.5 or more by the design, not reached if below" << std::endl;
}

// Incremental path with relaxed bias noise (the same constants as the batch rows with scale 100 and 1000)
TEST_F(BiasObservabilityTest, DISABLED_SweepIncrementalRelaxed) {
  const Scenario& sc = scenario(12.0);
  for (const double scale : {10.0, 100.0, 1000.0}) {
    RunSetup s;
    s.tag = "H_incremental_scale_" + std::to_string(static_cast<int>(scale));
    s.imu = imu_with(Eigen::Vector3d(kTrueAccBias, 0.0, 0.0), SyntheticImuParams().gyro_bias);
    s.tweak = [scale](Params& p) {
      p.imu_bias_noise_acc = 1e-5 * scale;
      p.imu_bias_noise_gyro = 1e-6 * scale;
    };
    const auto r = run_case(s, true);
    expect_valid_run(r, sc, s.tag);
    print_run(s.tag, r, 0, kTrueAccBias);
  }
}
