#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <functional>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <random>
#include <sstream>
#include <string>
#include <thread>
#include <tuple>
#include <vector>

#include <gtest/gtest.h>
#include <nlohmann/json.hpp>
#include <spdlog/sinks/base_sink.h>
#include <spdlog/spdlog.h>
#include <unistd.h>

#include <glim/common/imu_integration.hpp>
#include <glim/odometry/async_odometry_estimation.hpp>
#include <glim/preprocess/cloud_preprocessor.hpp>
#include <glim/util/config.hpp>

#include <glim_localization/map/map_manager.hpp>
#include <glim_localization/odometry/odometry_estimation_localization_cpu.hpp>
#include <glim_localization/relocalization/pose_candidates.hpp>
#include <glim_localization/replay/replay_runner.hpp>

#include "synthetic/synthetic_map.hpp"
#include "synthetic/synthetic_replay.hpp"
#include "synthetic/synthetic_sensor.hpp"

namespace fs = std::filesystem;
using namespace glim_localization;
using namespace glim_localization::test;

namespace {

constexpr double kEndTime = 12.0;
constexpr double kSettleTime = 3.0;
constexpr double kMaxTranslationError = 0.1;
constexpr double kMaxRotationErrorDeg = 1.0;
constexpr double kFirstPoseAfterResetMaxError = 0.1;

Eigen::Isometry3d initial_error() {
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.translation() = Eigen::Vector3d(0.3, -0.2, 0.1);
  T.linear() = (Eigen::AngleAxisd(3.0 * M_PI / 180.0, Eigen::Vector3d::UnitZ()) *
                Eigen::AngleAxisd(0.5 * M_PI / 180.0, Eigen::Vector3d::UnitY()))
                 .toRotationMatrix();
  return T;
}

using Records = std::vector<ReplayFrameRecord, Eigen::aligned_allocator<ReplayFrameRecord>>;

struct RunOutput {
  Records records;
  ReplaySummary summary;
};

OdometryEstimationLocalizationCPU::Params base_params() {
  OdometryEstimationLocalizationCPU::Params params;
  params.num_threads = 2;
  params.map_factors.num_threads = 2;
  return params;
}

/// Starts from a known pose that is off by initial_error().
OdometryEstimationLocalizationCPU::Params perturbed_start_params() {
  auto params = base_params();
  params.estimate_init_state = false;
  params.init_T_world_imu = synthetic_T_world_imu(0.0) * initial_error();
  params.init_v_world_imu.setZero();
  return params;
}

/// The real module with a way to alter the IMU and frame stamps it receives, and a view of upstream's IMU queue
class ProbeOdometry : public OdometryEstimationLocalizationCPU {
public:
  using OdometryEstimationLocalizationCPU::OdometryEstimationLocalizationCPU;
  using OdometryEstimationLocalizationCPU::set_candidate_generator;
  /// Called instead of forwarding a sample; calls `forward(stamp)` for every sample that reaches the module
  std::function<void(double stamp, const std::function<void(double)>& forward)> imu_hook;
  std::function<void(const glim::PreprocessedFrame::Ptr&)> frame_hook;

  void insert_imu(double stamp, const Eigen::Vector3d& acc, const Eigen::Vector3d& gyro) override {
    const auto forward = [&](double s) {
      fed_stamps.push_back(s);
      OdometryEstimationLocalizationCPU::insert_imu(s, acc, gyro);
    };
    if (!imu_hook) {
      forward(stamp);
      return;
    }
    imu_hook(stamp, forward);
  }

  glim::EstimationFrame::ConstPtr insert_frame(const glim::PreprocessedFrame::Ptr& original, std::vector<glim::EstimationFrame::ConstPtr>& marginalized) override {
    // The hook alters a copy: the runner keeps its own view of the frame (its stamp anchors the runner's gap check)
    auto frame = original;
    if (frame_hook) {
      frame = std::make_shared<glim::PreprocessedFrame>(*original);
      frame_hook(frame);
    }
    // Oracle, read from upstream's real queue: the largest interval upstream integrates across for (last pose, frame].
    // Written out on its own here; it does not call the production helper.
    std::optional<double> hold;
    bool covered = false;
    double reference = 0.0, interval_a = 0.0, interval_b = 0.0;  // For the trace of the frames outside H (see OutsideHFrame)
    const int resets_before = status().reset_count;
    if (!frames.empty()) {
      std::vector<double> points{frames.back()->stamp};
      for (const auto& imu : imu_integration->imu_data_in_queue()) {
        if (imu[0] > points.front() && imu[0] <= frame->stamp) {
          points.push_back(imu[0]);
        }
      }
      points.push_back(frame->stamp);
      double largest = 0.0;
      reference = frames.back()->stamp;
      for (size_t k = 1; k < points.size(); k++) {
        if (points[k] - points[k - 1] > largest) {  // The first of equal intervals
          interval_a = points[k - 1];
          interval_b = points[k];
        }
        largest = std::max(largest, points[k] - points[k - 1]);
      }
      hold = largest;
      // Covered: the queue holds a sample at or after the scan end, which is when the callers release a frame
      const auto& queue = imu_integration->imu_data_in_queue();
      covered = !queue.empty() && queue.back()[0] >= frame->scan_end_time - 1e-6;
    }
    // The stream model: the hold from the IMU stamps that were fed, not from the module's queue (see classify_frame)
    const double model_hold = stream_model_hold(frame->stamp);
    const auto result = OdometryEstimationLocalizationCPU::insert_frame(frame, marginalized);
    const bool reset_changed = status().reset_count != resets_before;
    bool oracle_flagged = false;  // The probe oracle below saw a hold above the limit integrated from the last pose
    if (result && hold && !reset_changed) {  // A pose was integrated from the last pose
      oracle_flagged = *hold > kModelMaxImuGap + 1e-6;
      if (oracle_flagged) {
        (covered ? classes.oracle_flags_covered : classes.oracle_flags_uncovered)++;
      }
      if (covered) {
        max_hold = std::max(max_hold, *hold);
        covered_integrations++;
        if (*hold > 0.05 - 1e-6) {
          boundary_holds.push_back(*hold);
        }
      } else {
        // The queue ends before the scan end (INCOMPLETE): judged with max_uncovered_hold, kept apart from max_hold
        uncovered_integrations++;
        max_uncovered_hold = std::max(max_uncovered_hold, *hold);
        if (*hold > 0.05 - 1e-6 && *hold <= 0.05 + 1e-6) {
          uncovered_boundary_holds.push_back(*hold);
        }
      }
    }
    if (oracle_flagged && !(model_hold > kModelMaxImuGap + 1e-6)) {
      (covered ? classes.outside_h_covered : classes.outside_h_uncovered)++;  // The oracle flags it, the stream model does not
      trace_outside_h(frame->stamp, *hold, model_hold, covered, reference, interval_a, interval_b);
    }
    if (model_hold > kModelMaxImuGap + 1e-6) {
      classify_frame(frame->stamp, hold, covered, reset_changed, result != nullptr, oracle_flagged);
    }
    if (result) {
      model_last_pose = frame->stamp;
      published_stamps.push_back(frame->stamp);
    }
    classes.frames++;
    if (!first_lost_frame_stamp && status().state == LocalizationState::LOST) {
      first_lost_frame_stamp = frame->stamp;
    }
    return result;
  }

  /// Test-only model of the stream (item 5 of the plan on #8). The module's policy is off, so the odometry integrates across holes.
  /// H is the set of frames where the model says a hold above max_imu_gap was integrated: the largest interval between the model's last
  /// pose and the frame stamp over the IMU stamps fed to the module (resets are ignored). It never reads the module's queue.
  /// Each frame of H goes to the first class that matches:
  ///   C1 no pose returned, C2 a pose with a changed reset_count (not integrated from the last pose),
  ///   C3 the hold on upstream's real queue is at most max_imu_gap + 1e-6 (the stream and the queue differ),
  ///   C4 uncovered (the queue ends before the scan end), real hold above the limit,
  ///   C5 covered, real hold above the limit, flagged by the probe oracle below,
  ///   C6a a pose returned although the module had no last pose to integrate from (frames empty) and reset_count did not change in this call
  ///   (the first pose after a reset applied at an earlier frame), C6 everything else (an oracle bug).
  struct HoldClasses {
    int frames = 0;      ///< Frames that reached insert_frame
    int h = 0;           ///< Frames of H
    int c[7] = {};       ///< c[1] to c[6]
    int c6a = 0;         ///< Frames of C6a
    int c6a_of_form = 0;  ///< Of those, the frames of the rule's form, counted apart from the class condition: a pose, no real hold, reset_count unchanged
    std::vector<double> c6a_stamps;  ///< Their frame stamps
    int oracle_flags_covered = 0;    ///< Integrations above the limit the probe oracle recorded, counted where it records them
    int oracle_flags_uncovered = 0;
    int outside_h_covered = 0;       ///< Of those, the frames that are not in H
    int outside_h_uncovered = 0;
    int c6_without_prior_pose = 0;  ///< Frames of C6 with no real hold at all: the module had no last pose to integrate from
    std::string first_c6;  ///< The first frame of C6
  };
  HoldClasses classes;

  /// A frame the oracle flags and the stream model does not (rule "outside-H trace", posted on #8). First match:
  ///   T1 the module's last pose stamp (`reference`) and the model's differ by more than 1e-9 s,
  ///   T2 the same reference and a fed IMU stamp lies inside the oracle's largest interval (a, b), more than 1e-9 s from both ends,
  ///   T3 anything else.
  struct OutsideHFrame {
    double stamp = 0.0;
    int t = 3;
    double reference = 0.0;
    std::optional<double> model_reference;
    double hold = 0.0;
    double model_hold = 0.0;
    bool covered = false;
    double a = 0.0, b = 0.0;
    std::optional<bool> stepped_back;  ///< The pose before the reference has a later stamp (empty if the reference is not in the published stamps)
  };
  std::vector<OutsideHFrame> outside_h_frames;
  std::vector<double> published_stamps;  ///< The stamp of every frame that got a pose, in order (this run)

  void trace_outside_h(double stamp, double hold, double model_hold, bool covered, double reference, double a, double b) {
    OutsideHFrame f;
    f.stamp = stamp;
    f.reference = reference;
    f.model_reference = model_last_pose;
    f.hold = hold;
    f.model_hold = model_hold;
    f.covered = covered;
    f.a = a;
    f.b = b;
    for (size_t k = published_stamps.size(); k-- > 0;) {
      if (std::abs(published_stamps[k] - reference) <= 1e-9) {
        f.stepped_back = k > 0 && published_stamps[k - 1] > reference;
        break;
      }
    }
    const bool fed_inside = std::any_of(fed_stamps.begin(), fed_stamps.end(), [&](double s) { return s > a + 1e-9 && s < b - 1e-9; });
    if (!model_last_pose || std::abs(*model_last_pose - reference) > 1e-9) {
      f.t = 1;
    } else if (fed_inside) {
      f.t = 2;
    } else {
      f.t = 3;
    }
    outside_h_frames.push_back(f);
  }

  std::vector<double> fed_stamps;
  std::optional<double> model_last_pose;
  std::optional<double> first_lost_frame_stamp;  ///< Stamp of the first frame that found the odometry LOST

  double max_hold = 0.0;  ///< The longest hold upstream integrated across, over the poses published so far (covered integrations only)
  int covered_integrations = 0;
  int uncovered_integrations = 0;  ///< Poses integrated while the queue ended before the scan end: not part of max_hold
  double max_uncovered_hold = 0.0;  ///< The longest hold over the uncovered integrations (also at most max_imu_gap)
  std::vector<double> uncovered_boundary_holds;  ///< Uncovered holds within 1e-6 of max_imu_gap (the tail ends exactly one interval before the frame)
  std::vector<double> boundary_holds;  ///< Covered holds within 1e-6 of max_imu_gap or above

  static constexpr double kModelMaxImuGap = 0.05;

  double stream_model_hold(double frame_stamp) const {
    if (!model_last_pose || !(frame_stamp > *model_last_pose)) {
      return 0.0;
    }
    double previous = *model_last_pose;
    double largest = 0.0;
    for (const double s : fed_stamps) {
      if (s > *model_last_pose && s <= frame_stamp) {
        largest = std::max(largest, s - previous);
        previous = s;
      }
    }
    return std::max(largest, frame_stamp - previous);
  }

  void classify_frame(double stamp, const std::optional<double>& real_hold, bool covered, bool reset_changed, bool pose, bool oracle_flagged) {
    // real_hold is empty exactly when the module has no pose to integrate from (frames is empty): after a reset applied at an earlier frame
    classes.h++;
    int k = 6;
    bool c6a = false;
    if (!pose) {
      k = 1;
    } else if (reset_changed) {
      k = 2;
    } else if (real_hold && *real_hold <= kModelMaxImuGap + 1e-6) {
      k = 3;
    } else if (oracle_flagged && !covered) {
      k = 4;
    } else if (oracle_flagged && covered) {
      k = 5;
    } else if (pose && !real_hold && !reset_changed) {
      c6a = true;
    }
    if (c6a) {
      classes.c6a++;
      classes.c6a_of_form += (pose && !real_hold.has_value() && !reset_changed) ? 1 : 0;
      classes.c6a_stamps.push_back(stamp);
    } else {
      classes.c[k]++;
    }
    if (k == 6 && !c6a) {
      classes.c6_without_prior_pose += real_hold ? 0 : 1;
      if (classes.first_c6.empty()) {
        classes.first_c6 = "frame " + std::to_string(stamp) + " s, real hold " + (real_hold ? std::to_string(*real_hold) : std::string("none")) + ", covered " + std::to_string(covered) +
                           ", reset_count " + std::to_string(status().reset_count);
      }
    }
  }

  std::vector<double> queue_stamps() const {
    std::vector<double> stamps;
    for (const auto& imu : imu_integration->imu_data_in_queue()) {
      stamps.push_back(imu[0]);
    }
    return stamps;
  }
};

/// The queue is finite and strictly ascending, and the gap history is a copy of it wherever both have data
::testing::AssertionResult queue_and_history_agree(const ProbeOdometry& odometry) {
  const auto queue = odometry.queue_stamps();
  for (size_t k = 0; k < queue.size(); k++) {
    if (!std::isfinite(queue[k]) || (k > 0 && !(queue[k] > queue[k - 1]))) {
      return ::testing::AssertionFailure() << "the IMU queue is not strictly ascending at index " << k << " (" << queue[k] << ")";
    }
  }
  const auto& history = odometry.imu_stamp_history();
  if (queue.empty() || history.empty()) {
    return ::testing::AssertionSuccess();
  }
  const double lo = std::max(queue.front(), history.front());
  std::vector<double> q, h;
  std::copy_if(queue.begin(), queue.end(), std::back_inserter(q), [&](double t) { return t >= lo; });
  std::copy_if(history.begin(), history.end(), std::back_inserter(h), [&](double t) { return t >= lo; });
  if (q != h) {
    return ::testing::AssertionFailure() << "the gap history and the IMU queue disagree from " << lo << " s: " << h.size() << " vs " << q.size() << " stamps";
  }
  return ::testing::AssertionSuccess();
}

struct Variant {
  size_t num_frames = static_cast<size_t>(-1);  ///< Number of leading frames to keep
  std::function<bool(const ReplayImu&)> keep_imu = [](const ReplayImu&) { return true; };
  double scan_span = 0.0;  ///< Per-point times are spread over [0, scan_span]
  int imu_stride = 1;      ///< Keep every n-th IMU sample
  std::function<void(ReplayImu&)> modify_imu;
  std::function<bool(size_t)> empty_frame = [](size_t) { return false; };  ///< Frames whose cloud has no points
  std::function<bool(size_t)> keep_frame = [](size_t) { return true; };    ///< Frames that are written (a recording stall drops both topics)
};

}  // namespace

class ReplayRunnerTest : public testing::Test {
protected:
  static void SetUpTestSuite() {
    glim::GlobalConfig::instance(GLIM_LOCALIZATION_CONFIG_DIR, true);
    dir_ = new fs::path(fs::temp_directory_path() / ("glim_loc_replay_runner_" + std::to_string(::getpid())));
    fs::remove_all(*dir_);
    const auto map_params = replay_map_params();
    write_synthetic_dump((*dir_ / "map").string(), map_params);
    write_synthetic_replay((*dir_ / "data").string(), kEndTime, map_params);
    map_ = new std::shared_ptr<const MapManager>();
    auto map = std::make_shared<MapManager>();
    ASSERT_TRUE(map->load((*dir_ / "map").string()));
    *map_ = map;
    dataset_ = new ReplayDataset(ReplayDataset::open((*dir_ / "data").string()));
  }

  static void TearDownTestSuite() {
    delete dataset_;
    delete map_;
    fs::remove_all(*dir_);
    delete dir_;
  }

  static RunOutput run(
    const ReplayDataset& dataset,
    const OdometryEstimationLocalizationCPU::Params& params,
    const ReplayOptions& options = ReplayOptions()) {
    glim::CloudPreprocessor preprocessor;
    OdometryEstimationLocalizationCPU odometry(params, *map_);
    ReplayRunner runner(dataset, odometry, preprocessor, options);
    RunOutput output;
    output.summary = runner.run([&](const ReplayFrameRecord& record) { output.records.push_back(record); });
    return output;
  }

  struct ProbeRun {
    Records records;
    ReplaySummary summary;
    std::unique_ptr<ProbeOdometry> odometry;
  };

  /// A run in `reset` mode through a ProbeOdometry. The runner lets every gap through, so the odometry's own policy decides.
  static ProbeRun run_probe(
    const ReplayDataset& dataset,
    const std::function<void(ProbeOdometry&)>& setup,
    const std::function<void(ProbeOdometry&, const ReplayFrameRecord&)>& on_frame = nullptr,
    const ReplayOptions& base_options = ReplayOptions(),
    const OdometryEstimationLocalizationCPU::Params& params = perturbed_start_params()) {
    ReplayOptions options = base_options;
    options.on_imu_gap = ReplayOptions::OnImuGap::RESET;
    options.imu_gap_reset_max = 1000.0;
    ProbeRun out;
    glim::CloudPreprocessor preprocessor;
    out.odometry = std::make_unique<ProbeOdometry>(params, *map_);
    setup(*out.odometry);
    ReplayRunner runner(dataset, *out.odometry, preprocessor, options);
    out.summary = runner.run([&](const ReplayFrameRecord& record) {
      out.records.push_back(record);
      if (on_frame) {
        on_frame(*out.odometry, record);
      }
    });
    return out;
  }

  /// The first pose is at `first`, the IMU restarts at `restart` (see fault_restarting_at): either no pose exists before
  /// (`external_reset` false) or an external reset() with `min_stamp` starts it while running
  static void check_gap_case(double scan, int64_t from_ns, int64_t to_ns);

  /// Two backward steps of the frame clock with reset() between them (see the tests below)
  static void check_two_backward_steps(bool through_min_stamp, double t);

  /// An IMU hole of `hole` seconds after 4.03 s with `held` frames inside it, through AsyncOdometryEstimation (see the tests below)
  static void check_wrapper_stall(double hole, int held);

  static ProbeRun run_first_frame_before_restart(const ReplayDataset& dataset, double first, double restart, bool external_reset, double min_stamp);

  struct RandomStream {
    ProbeRun run;
    bool two_old_frames = false;
  };

  /// One of the random streams (see ReplayRunnerRandomStreamsTest) with the given parameters
  static RandomStream run_random_stream(const ReplayDataset& dataset, unsigned seed, const OdometryEstimationLocalizationCPU::Params& params);

  /// Writes a modified copy of the synthetic dataset and opens it
  static ReplayDataset make_variant(const std::string& name, const Variant& variant);

  static fs::path* dir_;
  static std::shared_ptr<const MapManager>* map_;
  static ReplayDataset* dataset_;
};

fs::path* ReplayRunnerTest::dir_ = nullptr;
std::shared_ptr<const MapManager>* ReplayRunnerTest::map_ = nullptr;

ReplayDataset ReplayRunnerTest::make_variant(const std::string& name, const Variant& variant) {
  const fs::path dir = *dir_ / name;
  fs::remove_all(dir);
  {
    ReplayDatasetWriter writer(dir.string());
    const size_t count = std::min(variant.num_frames, dataset_->frames().size());
    for (size_t i = 0; i < count; i++) {
      if (!variant.keep_frame(i)) {
        continue;
      }
      const auto cloud = dataset_->load_cloud(i);
      std::vector<ReplayPoint> points;
      const size_t n = cloud->points.size();
      if (variant.empty_frame(i)) {
        // The format needs a point; this one is inside the preprocessor's near-distance filter, so nothing is left
        writer.write_cloud(dataset_->frames()[i].stamp_ns, {{0.01f, 0.0f, 0.0f, 0.0f, 0.0f}}, 0);
        continue;
      }
      for (size_t k = 0; k < n; k++) {
        const auto& p = cloud->points[k];
        const float t = variant.scan_span > 0.0 ? static_cast<float>(variant.scan_span) * static_cast<float>(k) / static_cast<float>(n - 1) : 0.0f;
        points.push_back({static_cast<float>(p.x()), static_cast<float>(p.y()), static_cast<float>(p.z()), t, 0.0f});
      }
      writer.write_cloud(dataset_->frames()[i].stamp_ns, points, variant.scan_span > 0.0 ? kReplayFlagPointTime : 0);
    }
    std::vector<ReplayImu> imu;
    size_t n = 0;
    for (const auto& sample : dataset_->imu()) {
      if (n++ % variant.imu_stride == 0 && variant.keep_imu(sample)) {
        imu.push_back(sample);
        if (variant.modify_imu) {
          variant.modify_imu(imu.back());
        }
      }
    }
    writer.write_imu(imu);
    writer.finish(variant.scan_span > 0.0);
  }
  return ReplayDataset::open(dir.string());
}
ReplayDataset* ReplayRunnerTest::dataset_ = nullptr;

TEST_F(ReplayRunnerTest, ConvergesFromPerturbedStartAndRepeats) {
  const auto first = run(*dataset_, perturbed_start_params());
  const auto second = run(*dataset_, perturbed_start_params());

  ASSERT_EQ(first.records.size(), dataset_->frames().size());
  EXPECT_EQ(first.summary.num_frames, static_cast<int>(dataset_->frames().size()));
  EXPECT_EQ(first.summary.frames_by_result.at("estimated"), static_cast<int>(dataset_->frames().size()));
  EXPECT_EQ(first.summary.frames_by_result.count("dropped"), 0u);

  double max_translation = 0.0;
  double max_rotation_deg = 0.0;
  for (const auto& record : first.records) {
    ASSERT_EQ(record.result, ReplayResult::ESTIMATED) << "stamp_ns=" << record.stamp_ns;
    ASSERT_TRUE(record.T_world_imu->matrix().allFinite());
    const double t = record.stamp_ns * 1e-9;
    const Eigen::Isometry3d error = synthetic_T_world_imu(t).inverse() * *record.T_world_imu;
    if (t >= kSettleTime) {
      max_translation = std::max(max_translation, error.translation().norm());
      max_rotation_deg = std::max(max_rotation_deg, Eigen::AngleAxisd(error.linear()).angle() * 180.0 / M_PI);
    }
  }
  std::cout << "replay accuracy after " << kSettleTime << " s: max_translation=" << max_translation << " m, max_rotation=" << max_rotation_deg
            << " deg, wall=" << first.summary.wall_seconds << " s" << std::endl;
  EXPECT_LT(max_translation, kMaxTranslationError);
  EXPECT_LT(max_rotation_deg, kMaxRotationErrorDeg);
  EXPECT_EQ(first.records.back().state, LocalizationState::TRACKING);
  EXPECT_GT(first.records.back().num_map_factors, 0);
  EXPECT_GT(first.records.back().inlier_ratio, 0.5);

  // The same input gives the same frames and, within the parallel-sum tolerance, the same poses.
  ASSERT_EQ(second.records.size(), first.records.size());
  for (size_t i = 0; i < first.records.size(); i++) {
    EXPECT_EQ(second.records[i].stamp_ns, first.records[i].stamp_ns);
    EXPECT_EQ(second.records[i].result, first.records[i].result);
    EXPECT_EQ(second.records[i].num_imu_fed, first.records[i].num_imu_fed);
    ASSERT_TRUE(first.records[i].T_world_imu && second.records[i].T_world_imu);
    EXPECT_LT((first.records[i].T_world_imu->translation() - second.records[i].T_world_imu->translation()).norm(), 1e-3) << "i=" << i;
  }
}

TEST_F(ReplayRunnerTest, FeedsImuUpToScanEndPlusOneSample) {
  ReplayOptions options;
  options.max_frames = 3;
  const auto output = run(*dataset_, perturbed_start_params(), options);
  ASSERT_EQ(output.records.size(), 3u);
  EXPECT_EQ(output.records[0].num_imu_fed, 2);  // t = 0.00 and the next sample, 0.01
  EXPECT_EQ(output.records[1].num_imu_fed, 10);
  EXPECT_EQ(output.records[2].num_imu_fed, 10);
  EXPECT_GE(output.records[0].num_points_raw, output.records[0].num_points_preprocessed);
  EXPECT_GT(output.records[0].num_points_preprocessed, 100);
  EXPECT_EQ(output.records[0].frame_id, 0);
  EXPECT_EQ(output.records[2].frame_id, 2);
}

TEST_F(ReplayRunnerTest, SelectsFramesByStartEndAndCount) {
  ReplayOptions options;
  options.start = 0.5;
  options.end = 0.9;
  options.max_frames = 3;
  const auto output = run(*dataset_, perturbed_start_params(), options);
  ASSERT_EQ(output.records.size(), 3u);
  EXPECT_EQ(output.records[0].stamp_ns, 500000000);
  EXPECT_EQ(output.records[2].stamp_ns, 700000000);
}

TEST_F(ReplayRunnerTest, DropsEveryFrameWithoutInitialPose) {
  auto params = base_params();
  params.estimate_init_state = true;
  ReplayOptions options;
  options.max_frames = 5;
  const auto output = run(*dataset_, params, options);
  ASSERT_EQ(output.records.size(), 5u);
  for (const auto& record : output.records) {
    EXPECT_EQ(record.result, ReplayResult::DROPPED);
    EXPECT_FALSE(record.T_world_imu);
  }
  EXPECT_EQ(output.summary.frames_by_result.at("dropped"), 5);
}

TEST_F(ReplayRunnerTest, DropsFramesBeforeInitialResetStamp) {
  auto params = base_params();
  params.estimate_init_state = true;
  ReplayOptions options;
  options.max_frames = 15;
  options.initial_reset = ReplayOptions::InitialReset();
  options.initial_reset->T_world_imu = synthetic_T_world_imu(1.0);
  options.initial_reset->min_stamp = 1.0;
  const auto output = run(*dataset_, params, options);
  ASSERT_EQ(output.records.size(), 15u);
  for (size_t i = 0; i < output.records.size(); i++) {
    EXPECT_EQ(output.records[i].result, i < 10 ? ReplayResult::DROPPED : ReplayResult::ESTIMATED) << "i=" << i;
  }
  EXPECT_EQ(output.records.back().reset_count, 1);
}

TEST_F(ReplayRunnerTest, RejectsInvalidInitialReset) {
  ReplayOptions options;
  options.initial_reset = ReplayOptions::InitialReset();
  options.initial_reset->T_world_imu.translation().x() = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(run(*dataset_, perturbed_start_params(), options), std::invalid_argument);
}

TEST_F(ReplayRunnerTest, SkipsFramesTheImuDoesNotCover) {
  // Keep the first 2 s of frames, but the IMU only from 0.35 s to 1.0 s.
  const fs::path short_dir = *dir_ / "short";
  {
    ReplayDatasetWriter writer(short_dir.string());
    for (size_t i = 0; i < 21; i++) {
      const auto cloud = dataset_->load_cloud(i);
      std::vector<ReplayPoint> points;
      for (const auto& p : cloud->points) {
        points.push_back({static_cast<float>(p.x()), static_cast<float>(p.y()), static_cast<float>(p.z()), 0.0f, 0.0f});
      }
      writer.write_cloud(dataset_->frames()[i].stamp_ns, points, 0);
    }
    std::vector<ReplayImu> imu;
    for (const auto& sample : dataset_->imu()) {
      if (sample.stamp_ns >= 350000000 && sample.stamp_ns <= 1000000000) {
        imu.push_back(sample);
      }
    }
    writer.write_imu(imu);
    writer.finish(false);
  }
  const auto short_dataset = ReplayDataset::open(short_dir.string());
  const auto output = run(short_dataset, perturbed_start_params());
  ASSERT_EQ(output.records.size(), 21u);
  for (size_t i = 0; i < output.records.size(); i++) {
    const bool covered = i >= 4 && i <= 10;  // stamps 0.4 s to 1.0 s
    EXPECT_EQ(output.records[i].result, covered ? ReplayResult::ESTIMATED : ReplayResult::SKIPPED_NO_IMU) << "i=" << i;
    if (!covered) {
      EXPECT_EQ(output.records[i].num_imu_fed, 0);
    }
  }
  EXPECT_EQ(output.summary.frames_by_result.at("skipped_no_imu"), 14);
}

namespace {

/// Max translation and rotation errors against the analytic trajectory after kSettleTime
struct Errors {
  double translation = 0.0;
  double rotation_deg = 0.0;
  size_t poses = 0;
};

Errors measure(const Records& records) {
  Errors errors;
  for (const auto& record : records) {
    if (!record.T_world_imu) {
      continue;
    }
    errors.poses++;
    const double t = record.stamp_ns * 1e-9;
    if (t < kSettleTime) {
      continue;
    }
    const Eigen::Isometry3d error = synthetic_T_world_imu(t).inverse() * *record.T_world_imu;
    errors.translation = std::max(errors.translation, error.translation().norm());
    errors.rotation_deg = std::max(errors.rotation_deg, Eigen::AngleAxisd(error.linear()).angle() * 180.0 / M_PI);
  }
  return errors;
}

}  // namespace

TEST_F(ReplayRunnerTest, AbortsOnImuDropoutAfterInsertedFrame) {
  // No IMU strictly between 4 s and 6 s: the first and last samples still cover the whole run.
  Variant variant;
  variant.keep_imu = [](const ReplayImu& s) { return s.stamp_ns <= 4000000000 || s.stamp_ns >= 6000000000; };
  const auto dataset = make_variant("dropout", variant);

  for (const double max_gap : {0.05, 3.0}) {  // The 2-sample rule holds even if the gap limit is raised
    ReplayOptions options;
    options.max_imu_gap = max_gap;
    Records records;
    glim::CloudPreprocessor preprocessor;
    OdometryEstimationLocalizationCPU odometry(perturbed_start_params(), *map_);
    ReplayRunner runner(dataset, odometry, preprocessor, options);
    try {
      runner.run([&](const ReplayFrameRecord& record) { records.push_back(record); });
      FAIL() << "run succeeded with max_imu_gap=" << max_gap;
    } catch (const InvalidDatasetError& e) {
      EXPECT_NE(std::string(e.what()).find("frame 4.1"), std::string::npos) << e.what();
    }
    ASSERT_FALSE(records.empty());
    EXPECT_EQ(records.back().stamp_ns, 4000000000);
    for (const auto& record : records) {
      EXPECT_EQ(record.result, ReplayResult::ESTIMATED);  // Nothing is skipped or dropped
    }
    const auto errors = measure(records);
    EXPECT_LT(errors.translation, kMaxTranslationError);
    EXPECT_LT(errors.rotation_deg, kMaxRotationErrorDeg);
  }
}

TEST_F(ReplayRunnerTest, StartAfterDropoutRuns) {
  Variant variant;
  variant.keep_imu = [](const ReplayImu& s) { return s.stamp_ns <= 4000000000 || s.stamp_ns >= 6000000000; };
  const auto dataset = make_variant("dropout_start", variant);

  ReplayOptions options;
  options.start = 6.0;
  options.initial_reset = ReplayOptions::InitialReset();
  options.initial_reset->T_world_imu = synthetic_T_world_imu(6.0) * initial_error();
  options.initial_reset->v_world_imu = synthetic_v_world_imu(6.0);
  auto params = base_params();
  params.estimate_init_state = true;
  RunOutput output;
  ASSERT_NO_THROW(output = run(dataset, params, options));
  ASSERT_FALSE(output.records.empty());
  EXPECT_EQ(output.records.front().stamp_ns, 6000000000);
  EXPECT_EQ(output.summary.frames_by_result.at("estimated"), static_cast<int>(output.records.size()));
  // Measured from 3 s after the restart
  Errors errors;
  for (const auto& record : output.records) {
    if (record.stamp_ns * 1e-9 < 6.0 + kSettleTime) {
      continue;
    }
    const Eigen::Isometry3d error = synthetic_T_world_imu(record.stamp_ns * 1e-9).inverse() * *record.T_world_imu;
    errors.translation = std::max(errors.translation, error.translation().norm());
    errors.rotation_deg = std::max(errors.rotation_deg, Eigen::AngleAxisd(error.linear()).angle() * 180.0 / M_PI);
  }
  EXPECT_LT(errors.translation, kMaxTranslationError);
  EXPECT_LT(errors.rotation_deg, kMaxRotationErrorDeg);
}

// --init-stamp (initial_reset.min_stamp) with an IMU that does not cover the frames before it
static ReplayOptions init_stamp_options(double stamp) {
  ReplayOptions options;
  options.initial_reset = ReplayOptions::InitialReset();
  options.initial_reset->T_world_imu = synthetic_T_world_imu(stamp) * initial_error();
  options.initial_reset->v_world_imu = synthetic_v_world_imu(stamp);
  options.initial_reset->min_stamp = stamp;
  return options;
}

TEST_F(ReplayRunnerTest, InitStampDropsFramesInAnImuHole) {
  auto params = base_params();
  params.estimate_init_state = true;
  for (const double stamp : {5.0, 6.0}) {
    SCOPED_TRACE(stamp);
    Variant variant;
    if (stamp == 5.0) {
      variant.keep_imu = [](const ReplayImu& s) { return s.stamp_ns >= 5000000000; };  // IMU starts at 5 s
    } else {
      variant.keep_imu = [](const ReplayImu& s) { return s.stamp_ns <= 4000000000 || s.stamp_ns >= 6000000000; };  // 4-6 s hole
    }
    const auto dataset = make_variant("init_stamp_hole", variant);
    RunOutput output;
    ASSERT_NO_THROW(output = run(dataset, params, init_stamp_options(stamp)));
    ASSERT_EQ(output.records.size(), dataset.frames().size());
    Errors errors;
    for (const auto& record : output.records) {
      const double t = record.stamp_ns * 1e-9;
      if (t < stamp - 1e-6) {
        EXPECT_EQ(record.result, ReplayResult::DROPPED) << "t=" << t;  // Not skipped_no_imu
      } else {
        EXPECT_EQ(record.result, ReplayResult::ESTIMATED) << "t=" << t;
      }
      if (record.result == ReplayResult::ESTIMATED && t >= stamp + kSettleTime) {
        const Eigen::Isometry3d error = synthetic_T_world_imu(t).inverse() * *record.T_world_imu;
        errors.translation = std::max(errors.translation, error.translation().norm());
        errors.rotation_deg = std::max(errors.rotation_deg, Eigen::AngleAxisd(error.linear()).angle() * 180.0 / M_PI);
      }
    }
    EXPECT_EQ(output.summary.frames_by_result.count("skipped_no_imu"), 0u);
    EXPECT_LT(errors.translation, kMaxTranslationError);
    EXPECT_LT(errors.rotation_deg, kMaxRotationErrorDeg);
  }
}

TEST_F(ReplayRunnerTest, GapCheckStillAppliesAfterTheInitStamp) {
  // The hole (4-6 s) is after the first inserted frame (2 s): the frames before 2 s do not anchor or hide it
  Variant variant;
  variant.keep_imu = [](const ReplayImu& s) { return s.stamp_ns <= 4000000000 || s.stamp_ns >= 6000000000; };
  const auto dataset = make_variant("init_stamp_gap", variant);
  auto params = base_params();
  params.estimate_init_state = true;
  Records records;
  glim::CloudPreprocessor preprocessor;
  OdometryEstimationLocalizationCPU odometry(params, *map_);
  ReplayRunner runner(dataset, odometry, preprocessor, init_stamp_options(2.0));
  EXPECT_THROW(runner.run([&](const ReplayFrameRecord& record) { records.push_back(record); }), InvalidDatasetError);
  ASSERT_FALSE(records.empty());
  EXPECT_EQ(records.front().result, ReplayResult::DROPPED);
  EXPECT_EQ(records.back().stamp_ns, 4000000000);
  for (const auto& record : records) {
    EXPECT_NE(record.result, ReplayResult::SKIPPED_NO_IMU);
  }
}

TEST_F(ReplayRunnerTest, LeadingImuHoleIsSkipped) {
  Variant variant;
  variant.keep_imu = [](const ReplayImu& s) { return s.stamp_ns >= 2000000000; };
  variant.num_frames = 41;  // 0 s to 4 s
  const auto dataset = make_variant("leading", variant);
  RunOutput output;
  ASSERT_NO_THROW(output = run(dataset, perturbed_start_params()));
  ASSERT_EQ(output.records.size(), 41u);
  for (size_t i = 0; i < output.records.size(); i++) {
    EXPECT_EQ(output.records[i].result == ReplayResult::SKIPPED_NO_IMU, i < 20) << "i=" << i;
  }
  EXPECT_EQ(output.records[20].result, ReplayResult::ESTIMATED);
}

TEST_F(ReplayRunnerTest, LastFrameEndingOnLastImuSampleIsEstimated) {
  // The last frame spans 1.00 s to 1.05 s as float32 times, and the last IMU sample is at 1.05 s
  Variant variant;
  variant.num_frames = 11;
  variant.keep_imu = [](const ReplayImu& s) { return s.stamp_ns <= 1050000000; };
  variant.scan_span = 0.05;
  const auto dataset = make_variant("last_sample", variant);
  const auto output = run(dataset, perturbed_start_params());
  ASSERT_EQ(output.records.size(), 11u);
  for (const auto& record : output.records) {
    EXPECT_EQ(record.result, ReplayResult::ESTIMATED) << "stamp_ns=" << record.stamp_ns;
  }
}

TEST_F(ReplayRunnerTest, LowRateImuMeetsAccuracy) {
  Variant variant;
  variant.imu_stride = 4;  // 25 Hz
  const auto dataset = make_variant("imu25", variant);
  RunOutput output;
  ASSERT_NO_THROW(output = run(dataset, perturbed_start_params()));
  const auto errors = measure(output.records);
  std::cout << "25 Hz IMU: max_translation=" << errors.translation << " m, max_rotation=" << errors.rotation_deg << " deg" << std::endl;
  EXPECT_EQ(output.summary.frames_by_result.at("estimated"), static_cast<int>(dataset.frames().size()));
  EXPECT_LT(errors.translation, kMaxTranslationError);
  EXPECT_LT(errors.rotation_deg, kMaxRotationErrorDeg);
}

TEST(ReplayEstimateTest, SanityCheck) {
  glim::EstimationFrame frame;
  frame.T_world_imu = Eigen::Isometry3d::Identity();
  frame.v_world_imu = Eigen::Vector3d(5.0, 0.0, 0.0);
  frame.imu_bias.setZero();
  EXPECT_TRUE(estimate_is_sane(frame));
  auto bad = frame;
  bad.T_world_imu.translation().y() = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(estimate_is_sane(bad));
  bad = frame;
  bad.v_world_imu.z() = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(estimate_is_sane(bad));
  bad = frame;
  bad.imu_bias(3) = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(estimate_is_sane(bad));
  bad = frame;
  bad.v_world_imu = Eigen::Vector3d(1001.0, 0.0, 0.0);
  EXPECT_FALSE(estimate_is_sane(bad));
}

TEST_F(ReplayRunnerTest, StopsOnDivergedEstimate) {
  // From 3 s the accelerometer reports a huge but finite force, which blows up the integrated velocity
  Variant variant;
  variant.num_frames = 61;
  variant.modify_imu = [](ReplayImu& s) {
    if (s.stamp_ns >= 3000000000) {
      s.acc.x() += 1e9;
    }
  };
  const auto dataset = make_variant("diverge", variant);
  Records records;
  glim::CloudPreprocessor preprocessor;
  OdometryEstimationLocalizationCPU odometry(perturbed_start_params(), *map_);
  ReplayRunner runner(dataset, odometry, preprocessor);
  EXPECT_THROW(runner.run([&](const ReplayFrameRecord& record) { records.push_back(record); }), std::runtime_error);
  ASSERT_FALSE(records.empty());
  EXPECT_EQ(records.back().result, ReplayResult::DIVERGED);
  EXPECT_FALSE(records.back().T_world_imu);
  for (const auto& record : records) {
    if (record.T_world_imu) {
      EXPECT_TRUE(record.T_world_imu->matrix().allFinite());
    }
  }
}

TEST_F(ReplayRunnerTest, WritesOutputsIncrementally) {
  const fs::path out = *dir_ / "out";
  ReplayOptions options;
  options.max_frames = 4;
  glim::CloudPreprocessor preprocessor;
  OdometryEstimationLocalizationCPU odometry(perturbed_start_params(), *map_);
  ReplayRunner runner(*dataset_, odometry, preprocessor, options);
  ReplayOutputWriter writer(out.string());
  const auto summary = runner.run([&](const ReplayFrameRecord& record) {
    writer.write(record);
    // Each frame is on disk before the next one is processed
    std::ifstream frames(out / "frames.csv");
    int lines = 0;
    std::string line;
    while (std::getline(frames, line)) {
      lines++;
    }
    EXPECT_EQ(lines, 1 + writer.num_poses());
    std::ifstream bias(out / "bias.csv");
    lines = 0;
    while (std::getline(bias, line)) {
      lines++;
    }
    EXPECT_EQ(lines, 1 + writer.num_poses());  // Every frame here is estimated
  });
  EXPECT_FALSE(fs::exists(out / "summary.json"));
  writer.write_summary(summary, 0.5);
  EXPECT_TRUE(fs::exists(out / "summary.json"));
  EXPECT_EQ(writer.num_poses(), 4);

  std::ifstream traj(out / "traj_localization.txt");
  std::string first_line;
  std::getline(traj, first_line);
  EXPECT_EQ(first_line.substr(0, 12), "0.000000000 ");
}

// Each counter goes to its own key: distinct non-zero values catch a swap that the clean runs (all 0) cannot
TEST_F(ReplayRunnerTest, WriterWritesTheGapCountersUnderTheirOwnKeys) {
  const fs::path out = *dir_ / "out";
  ReplaySummary summary;
  summary.imu_gap_resets = 2;
  summary.hold_check_trips = 3;
  summary.incomplete_drops = 5;
  ReplayOutputWriter writer(out.string());
  writer.write_summary(summary, 0.0);
  const auto json = nlohmann::json::parse(std::ifstream(out / "summary.json"));
  EXPECT_EQ(json.at("imu_gap_resets"), 2);
  EXPECT_EQ(json.at("hold_check_trips"), 3);
  EXPECT_EQ(json.at("incomplete_drops"), 5);
}

// bias.csv has a row per estimated frame with the bias of its record, exactly as printed; frames.csv keeps its columns
TEST_F(ReplayRunnerTest, WriterWritesTheBiasOfEstimatedFrames) {
  const fs::path out = *dir_ / "bias_csv";
  ReplayOutputWriter writer(out.string());
  ReplayFrameRecord dropped;
  dropped.stamp_ns = 1000000000;
  writer.write(dropped);
  ReplayFrameRecord estimated;
  estimated.stamp_ns = 1100000000;
  estimated.result = ReplayResult::ESTIMATED;
  estimated.T_world_imu = Eigen::Isometry3d::Identity();
  estimated.imu_bias = Eigen::Matrix<double, 6, 1>();
  *estimated.imu_bias << 0.1, -0.25, 1.0 / 3.0, 1e-5, -2e-4, 0.03;
  writer.write(estimated);

  std::ifstream bias(out / "bias.csv");
  std::vector<std::string> lines;
  for (std::string line; std::getline(bias, line);) {
    lines.push_back(line);
  }
  ASSERT_EQ(lines.size(), 2u);
  EXPECT_EQ(lines[0], "stamp_ns,acc_x,acc_y,acc_z,gyro_x,gyro_y,gyro_z");
  std::stringstream row(lines[1]);
  std::string field;
  std::getline(row, field, ',');
  EXPECT_EQ(field, "1100000000");
  for (int k = 0; k < 6; k++) {
    ASSERT_TRUE(static_cast<bool>(std::getline(row, field, ','))) << "column " << k;
    EXPECT_EQ(std::stod(field), (*estimated.imu_bias)[k]) << "column " << k;  // %.17g reads back exactly
  }
  EXPECT_FALSE(static_cast<bool>(std::getline(row, field, ',')));

  std::ifstream frames(out / "frames.csv");
  std::string header;
  std::getline(frames, header);
  EXPECT_EQ(
    header,
    "stamp_ns,result,frame_id,state,reset_count,num_points_raw,num_points_preprocessed,num_imu_fed,t_load_ms,t_preprocess_ms,t_odometry_ms,"
    "inlier_ratio,residual,num_map_factors,num_tiles,num_wheel_fed,wheel");
}

// The record carries the bias of the estimate in GLIM's order (acc, then gyro): at the first frame it is still the configured one
TEST_F(ReplayRunnerTest, RecordsTheBiasOfTheEstimate) {
  auto params = perturbed_start_params();
  params.imu_bias << 0.1, -0.2, 0.3, 0.01, -0.02, 0.03;
  ReplayOptions options;
  options.max_frames = 2;
  const auto output = run(*dataset_, params, options);
  ASSERT_EQ(output.records.size(), 2u);
  for (const auto& record : output.records) {
    ASSERT_EQ(record.result, ReplayResult::ESTIMATED);
    ASSERT_TRUE(record.imu_bias);
    EXPECT_TRUE(record.imu_bias->allFinite());
  }
  for (int k = 0; k < 6; k++) {
    EXPECT_NEAR((*output.records.front().imu_bias)[k], params.imu_bias[k], 5e-3) << "column " << k;
  }
}

TEST_F(ReplayRunnerTest, WriterReportsTheInitSearch) {
  const fs::path out = *dir_ / "init_search";
  ReplaySummary summary;
  ReplaySummary::InitSearch search;
  search.result = InitSearchResult::REJECTED;
  search.reason = InitSearchReason::TRUNCATED;
  search.candidates = 3;
  search.candidates_total = 24;
  search.score = 0.8;
  search.yaw_offset = M_PI / 2.0;
  search.runner_up_score = 0.4;
  search.runner_up_yaw_offset = -M_PI / 2.0;
  search.seconds = 10.0;
  summary.init_search = search;
  ReplayOutputWriter writer(out.string());
  writer.write_summary(summary, 0.5);
  const auto json = nlohmann::json::parse(std::ifstream(out / "summary.json"));
  const auto& written = json.at("init_search");
  EXPECT_EQ(written.at("result"), "REJECTED");
  EXPECT_EQ(written.at("reason"), "TRUNCATED");
  EXPECT_EQ(written.at("candidates"), 3);
  EXPECT_EQ(written.at("candidates_total"), 24);
  EXPECT_EQ(written.at("truncated"), true);
  EXPECT_NEAR(written.at("yaw_offset_deg").get<double>(), 90.0, 1e-9);
  EXPECT_NEAR(written.at("runner_up_yaw_offset_deg").get<double>(), -90.0, 1e-9);
}

TEST_F(ReplayRunnerTest, WriterRemovesStaleSummary) {
  const fs::path out = *dir_ / "stale";
  fs::create_directories(out);
  { std::ofstream(out / "summary.json") << "{}\n"; }
  ReplayOutputWriter writer(out.string());
  EXPECT_FALSE(fs::exists(out / "summary.json"));
}

// ---- IMU gap policy ----

namespace {

/// The IMU samples at 100 Hz, with the open interval (from_ns, to_ns) removed: a gap of (to - from)
Variant imu_hole(int64_t from_ns, int64_t to_ns) {
  Variant variant;
  variant.keep_imu = [=](const ReplayImu& s) { return s.stamp_ns <= from_ns || s.stamp_ns >= to_ns; };
  return variant;
}

}  // namespace

TEST(ImuCoverageTest, GapDefinitionBoundaries) {
  // 100 Hz samples with a missing stretch from 1.00 s to 1.06 s (a 0.06 s gap)
  std::vector<double> stamps;
  for (int i = 0; i <= 100; i++) {
    stamps.push_back(i * 0.01);
  }
  for (int i = 106; i <= 200; i++) {
    stamps.push_back(i * 0.01);
  }
  const auto stamp_at = [&](size_t k) { return stamps[k]; };
  const auto check = [&](std::optional<double> last, double frame, double end, double max_gap) {
    return check_imu_coverage(stamps.size(), stamp_at, last, frame, end, max_gap);
  };
  EXPECT_EQ(check(0.5, 0.6, 0.65, 0.05).kind, ImuCoverage::OK);
  const auto gap = check(0.5, 1.1, 1.15, 0.05);
  EXPECT_EQ(gap.kind, ImuCoverage::GAP);
  EXPECT_NEAR(gap.gap_seconds, 0.06, 1e-9);
  EXPECT_EQ(check(0.5, 1.1, 1.15, 0.07).kind, ImuCoverage::OK);   // Gap just under the limit
  EXPECT_EQ(check(0.5, 1.1, 1.15, 0.059).kind, ImuCoverage::GAP);  // Gap just over the limit
  EXPECT_EQ(check(0.5, 1.1, 5.0, 0.05).kind, ImuCoverage::INCOMPLETE);
  EXPECT_EQ(check(1.1, 1.1, 1.15, 0.05).kind, ImuCoverage::TOO_FEW_SAMPLES);
  EXPECT_EQ(check(std::nullopt, 0.5, 0.55, 0.05).kind, ImuCoverage::OK);
  EXPECT_EQ(check(std::nullopt, -1.0, -0.9, 0.05).kind, ImuCoverage::GAP);  // Leading hole
}

TEST(ImuCoverageTest, TheWindowEndsAtAScanEndBeforeTheStamp) {
  // Pins the current behavior for malformed input (the scan ends before the stamp), not a wish.
  // Frame stamp 1.10 s, scan end 1.00 s: the holes and the missing data after the scan end are not seen here
  const auto samples = [](int to, int hole_begin = 0, int hole_end = 0) {
    std::vector<double> stamps;
    for (int i = 0; i <= to; i++) {
      if (i <= hole_begin || i >= hole_end) {
        stamps.push_back(i * 0.01);
      }
    }
    return stamps;
  };
  const double frame = 110 * 0.01;
  const double end = 100 * 0.01;
  const auto check = [&](const std::vector<double>& stamps, std::optional<double> last) {
    return check_imu_coverage(stamps.size(), [&](size_t k) { return stamps[k]; }, last, frame, end, 0.05);
  };
  EXPECT_EQ(check(samples(200, 102, 108), 0.9).kind, ImuCoverage::OK);
  EXPECT_EQ(check(samples(200, 107, 113), 0.9).kind, ImuCoverage::OK);  // Across the stamp
  EXPECT_EQ(check(samples(105), 0.9).kind, ImuCoverage::OK);
  EXPECT_EQ(check(samples(99), 0.9).kind, ImuCoverage::INCOMPLETE);
  const auto gap = check(samples(200, 96, 102), 0.9);  // Across the scan end
  EXPECT_EQ(gap.kind, ImuCoverage::GAP);
  EXPECT_NEAR(gap.gap_seconds, 0.06, 1e-9);

  // Before the first pose (own_scan_coverage passes the stamp of the frame as the last one) and without a last pose
  EXPECT_EQ(check(samples(200, 107, 113), frame).kind, ImuCoverage::TOO_FEW_SAMPLES);
  EXPECT_EQ(check(samples(200, 107, 113), std::nullopt).kind, ImuCoverage::OK);

  // The samples are counted up to the stamp: 11 of them, 1 up to the scan end
  EXPECT_EQ(check(samples(200), 0.995).kind, ImuCoverage::OK);
}

TEST(TrackingRatioTest, GateBoundary) {
  const auto record = [](LocalizationState state, ReplayResult result = ReplayResult::ESTIMATED) {
    ReplayFrameRecord r;
    r.state = state;
    r.result = result;
    return r;
  };
  TrackingRatio at_threshold;  // 9 of 10 from the first TRACKING frame on; the start-up and non-estimates do not count
  at_threshold.add(record(LocalizationState::INITIALIZING));
  at_threshold.add(record(LocalizationState::INITIALIZING));
  at_threshold.add(record(LocalizationState::LOST, ReplayResult::DROPPED));
  for (int i = 0; i < 9; i++) {
    at_threshold.add(record(LocalizationState::TRACKING));
  }
  at_threshold.add(record(LocalizationState::DEGRADED));
  EXPECT_DOUBLE_EQ(at_threshold.ratio(), 0.9);
  EXPECT_TRUE(at_threshold.passes(0.9));

  TrackingRatio below = at_threshold;
  below.add(record(LocalizationState::INITIALIZING));  // 9 of 11
  EXPECT_LT(below.ratio(), 0.9);
  EXPECT_FALSE(below.passes(0.9));
  EXPECT_TRUE(below.passes(0.0));  // 0 disables the gate

  TrackingRatio never;
  never.add(record(LocalizationState::DEGRADED));
  EXPECT_DOUBLE_EQ(never.ratio(), 0.0);
  EXPECT_FALSE(never.passes(0.9));
  EXPECT_TRUE(never.passes(0.0));
}

TEST_F(ReplayRunnerTest, ImuGapAbortModeStopsOnAnyGapAboveTheLimit) {
  // 0.49 s and 0.51 s: the default mode aborts on both. The online self-reset limit does not apply to replay's abort.
  for (const int64_t hole_end : {4490000000, 4510000000}) {
    SCOPED_TRACE(hole_end);
    const auto dataset = make_variant("gap_abort", imu_hole(4000000000, hole_end));
    ReplayOptions options;  // OnImuGap::ABORT
    Records records;
    glim::CloudPreprocessor preprocessor;
    OdometryEstimationLocalizationCPU odometry(perturbed_start_params(), *map_);
    ReplayRunner runner(dataset, odometry, preprocessor, options);
    EXPECT_THROW(runner.run([&](const ReplayFrameRecord& record) { records.push_back(record); }), InvalidDatasetError);
    ASSERT_FALSE(records.empty());
    EXPECT_EQ(records.back().stamp_ns, 4000000000);  // The module never saw a frame in the gap
  }
}

TEST_F(ReplayRunnerTest, ImuGapResetModeRecoversFromAGapJustUnderTheLimit) {
  const auto dataset = make_variant("gap_reset_under", imu_hole(4000000000, 4490000000));
  ReplayOptions options;
  options.on_imu_gap = ReplayOptions::OnImuGap::RESET;
  RunOutput output;
  ASSERT_NO_THROW(output = run(dataset, perturbed_start_params(), options));
  EXPECT_EQ(output.summary.imu_gap_resets, 1);
  EXPECT_GE(output.summary.frames_by_result.at("skipped_no_imu"), 3);
  int skipped = 0;
  for (const auto& record : output.records) {
    const double t = record.stamp_ns * 1e-9;
    if (record.result == ReplayResult::SKIPPED_NO_IMU) {
      EXPECT_GT(t, 4.0 - 1e-6);
      EXPECT_LT(t, 4.5);
      skipped++;
    }
    EXPECT_NE(record.state, LocalizationState::LOST) << "t=" << t;
  }
  EXPECT_GE(skipped, 3);
  // The odometry sees the first clean frame as still spanning the gap (relative to its last pose): it drops it and resets at the next one
  size_t last_skipped = 0;
  for (size_t i = 0; i < output.records.size(); i++) {
    if (output.records[i].result == ReplayResult::SKIPPED_NO_IMU) {
      last_skipped = i;
    }
  }
  ASSERT_LT(last_skipped + 2, output.records.size());
  EXPECT_EQ(output.records[last_skipped + 1].result, ReplayResult::DROPPED);
  EXPECT_EQ(output.records[last_skipped + 2].result, ReplayResult::ESTIMATED);
  EXPECT_EQ(output.records[last_skipped + 2].reset_count, 1);
  // The pose restarts from the last pose moved along the last velocity, not from where it stood before the gap
  {
    const auto& first = output.records[last_skipped + 2];
    const Eigen::Isometry3d error = synthetic_T_world_imu(first.stamp_ns * 1e-9).inverse() * *first.T_world_imu;
    std::cout << "first pose after the reset: translation error " << error.translation().norm() << " m" << std::endl;
    EXPECT_LT(error.translation().norm(), kFirstPoseAfterResetMaxError);
  }
  // The reset counts, restarts the state machine, and the pose converges again
  const auto last = output.records.back();
  EXPECT_EQ(last.result, ReplayResult::ESTIMATED);
  EXPECT_EQ(last.reset_count, 1);
  EXPECT_EQ(last.state, LocalizationState::TRACKING);
  Errors errors;
  for (const auto& record : output.records) {
    if (record.T_world_imu && record.stamp_ns * 1e-9 >= 4.5 + kSettleTime) {
      const Eigen::Isometry3d error = synthetic_T_world_imu(record.stamp_ns * 1e-9).inverse() * *record.T_world_imu;
      errors.translation = std::max(errors.translation, error.translation().norm());
      errors.rotation_deg = std::max(errors.rotation_deg, Eigen::AngleAxisd(error.linear()).angle() * 180.0 / M_PI);
    }
  }
  EXPECT_LT(errors.translation, kMaxTranslationError);
  EXPECT_LT(errors.rotation_deg, kMaxRotationErrorDeg);
}

TEST_F(ReplayRunnerTest, ImuGapResetModeStillAbortsOnAGapJustOverTheLimit) {
  const auto dataset = make_variant("gap_reset_over", imu_hole(4000000000, 4510000000));
  ReplayOptions options;
  options.on_imu_gap = ReplayOptions::OnImuGap::RESET;
  Records records;
  glim::CloudPreprocessor preprocessor;
  OdometryEstimationLocalizationCPU odometry(perturbed_start_params(), *map_);
  ReplayRunner runner(dataset, odometry, preprocessor, options);
  EXPECT_THROW(runner.run([&](const ReplayFrameRecord& record) { records.push_back(record); }), InvalidDatasetError);
  ASSERT_FALSE(records.empty());
  EXPECT_EQ(records.back().stamp_ns, 4000000000);
}

TEST_F(ReplayRunnerTest, OdometryGapPolicyResetsUnderAndGoesLostOverTheLimit) {
  // The runner lets any gap through (limit 10 s) so that the odometry's own policy decides
  for (const int64_t hole_end : {4490000000, 4510000000}) {
    SCOPED_TRACE(hole_end);
    const bool over = hole_end > 4500000000;
    const auto dataset = make_variant("gap_module", imu_hole(4000000000, hole_end));
    ReplayOptions options;
    options.on_imu_gap = ReplayOptions::OnImuGap::RESET;
    options.imu_gap_reset_max = 10.0;
    const auto output = run(dataset, perturbed_start_params(), options);
    const auto last = output.records.back();
    if (over) {
      EXPECT_EQ(output.summary.imu_gap_resets, 0);
      EXPECT_EQ(last.state, LocalizationState::LOST);
      EXPECT_NE(last.result, ReplayResult::ESTIMATED);  // It stays lost: no pose until an external initialization
      EXPECT_EQ(last.reset_count, 0);
    } else {
      EXPECT_EQ(output.summary.imu_gap_resets, 1);
      EXPECT_EQ(last.result, ReplayResult::ESTIMATED);
      EXPECT_NE(last.state, LocalizationState::LOST);
    }
  }
}

TEST_F(ReplayRunnerTest, InitialPoseJustUnderTheDelayLimitIsApplied) {
  // IMU starts at 1.2 s: with min_stamp 1.01 s the first frame it covers is 0.19 s late
  const auto dataset = make_variant("late_under", [] {
    Variant v;
    v.keep_imu = [](const ReplayImu& s) { return s.stamp_ns >= 1200000000; };
    return v;
  }());
  auto params = base_params();
  params.estimate_init_state = true;
  auto options = init_stamp_options(1.01);
  RunOutput output;
  ASSERT_NO_THROW(output = run(dataset, params, options));
  for (const auto& record : output.records) {
    const double t = record.stamp_ns * 1e-9;
    if (t < 1.01) {
      EXPECT_EQ(record.result, ReplayResult::DROPPED) << t;
    } else if (t < 1.2 - 1e-6) {
      EXPECT_EQ(record.result, ReplayResult::SKIPPED_NO_IMU) << t;
    } else {
      EXPECT_EQ(record.result, ReplayResult::ESTIMATED) << t;
    }
  }
}

TEST_F(ReplayRunnerTest, InitialPoseJustOverTheDelayLimitIsRejected) {
  const auto dataset = make_variant("late_over", [] {
    Variant v;
    v.keep_imu = [](const ReplayImu& s) { return s.stamp_ns >= 1200000000; };
    return v;
  }());
  auto params = base_params();
  params.estimate_init_state = true;
  try {
    run(dataset, params, init_stamp_options(0.99));  // 0.21 s late
    FAIL() << "the late initial pose was accepted";
  } catch (const std::invalid_argument& e) {
    EXPECT_NE(std::string(e.what()).find("initial pose"), std::string::npos) << e.what();
  }
  // The limit is an option
  auto options = init_stamp_options(0.99);
  options.max_init_pose_delay = 0.25;
  EXPECT_NO_THROW(run(dataset, params, options));
}

TEST_F(ReplayRunnerTest, UnstampedInitialPoseIsNeverLate) {
  const auto dataset = make_variant("late_unstamped", [] {
    Variant v;
    v.keep_imu = [](const ReplayImu& s) { return s.stamp_ns >= 2000000000; };
    return v;
  }());
  auto params = base_params();
  params.estimate_init_state = true;
  const auto options = init_stamp_options(0.0);
  RunOutput output;
  ASSERT_NO_THROW(output = run(dataset, params, options));
  EXPECT_GT(output.summary.frames_by_result.at("skipped_no_imu"), 0);
  EXPECT_EQ(output.records.back().result, ReplayResult::ESTIMATED);
}

// ---- IMU gap edge cases: gap windows, the IMU stamp gate, resets and holds across holes ----

TEST(ImuCoverageTest, LongestGapInTheWindowDecides) {
  // 100 Hz with a 0.1 s gap (1.0 to 1.1 s) in front of a 0.6 s gap (1.11 to 1.71 s)
  std::vector<double> stamps;
  for (int i = 0; i <= 100; i++) {
    stamps.push_back(i * 0.01);
  }
  for (int i = 110; i <= 111; i++) {
    stamps.push_back(i * 0.01);
  }
  for (int i = 171; i <= 300; i++) {
    stamps.push_back(i * 0.01);
  }
  const auto result = check_imu_coverage(stamps.size(), [&](size_t k) { return stamps[k]; }, std::optional<double>(0.9), 1.2, 1.8, 0.05);
  ASSERT_EQ(result.kind, ImuCoverage::GAP);
  EXPECT_NEAR(result.gap_seconds, 0.6, 1e-9);
  EXPECT_NEAR(result.gap_begin, 1.11, 1e-9);
}

TEST_F(ReplayRunnerTest, ResetModeStillAbortsOnALongGapRightAfterARecovery) {
  // 0.2 s gap (recoverable), a clean stretch that covers the recovery frame (4.2 s) only, then 2.0 s without IMU
  Variant variant;
  variant.keep_imu = [](const ReplayImu& s) { return s.stamp_ns <= 4000000000 || (s.stamp_ns >= 4200000000 && s.stamp_ns <= 4250000000) || s.stamp_ns >= 6310000000; };
  const auto dataset = make_variant("gap_after_recovery", variant);
  ReplayOptions options;
  options.on_imu_gap = ReplayOptions::OnImuGap::RESET;
  Records records;
  glim::CloudPreprocessor preprocessor;
  OdometryEstimationLocalizationCPU odometry(perturbed_start_params(), *map_);
  ReplayRunner runner(dataset, odometry, preprocessor, options);
  EXPECT_THROW(runner.run([&](const ReplayFrameRecord& record) { records.push_back(record); }), InvalidDatasetError);
  int skipped = 0;
  for (const auto& record : records) {
    skipped += record.result == ReplayResult::SKIPPED_NO_IMU ? 1 : 0;
  }
  EXPECT_GT(skipped, 0);  // The first gap was handled; the second one was not
}

namespace {

/// IMU 0 to 4.0 s, a 0.2 s gap, 4.2 to 4.25 s, then an outage until 6.31 s. A recording stall also drops the LiDAR frames inside it.
Variant imu_outage_without_frames(const bool with_recovery_frame) {
  Variant variant;
  variant.keep_imu = [](const ReplayImu& s) { return s.stamp_ns <= 4000000000 || (s.stamp_ns >= 4200000000 && s.stamp_ns <= 4250000000) || s.stamp_ns >= 6310000000; };
  variant.keep_frame = [with_recovery_frame](size_t i) {
    const double t = static_cast<double>(i) * 0.1;
    return t <= (with_recovery_frame ? 4.2 : 4.1) + 1e-6 || t >= 6.4 - 1e-6;
  };
  return variant;
}

}  // namespace

TEST_F(ReplayRunnerTest, ResetModeAbortsOnAnOutageWithoutLidarFramesAfterARecovery) {
  const auto dataset = make_variant("stall_after_recovery", imu_outage_without_frames(true));
  ReplayOptions options;
  options.on_imu_gap = ReplayOptions::OnImuGap::RESET;
  glim::CloudPreprocessor preprocessor;
  OdometryEstimationLocalizationCPU odometry(perturbed_start_params(), *map_);
  ReplayRunner runner(dataset, odometry, preprocessor, options);
  EXPECT_THROW(runner.run(nullptr), InvalidDatasetError);
}

TEST_F(ReplayRunnerTest, ResetModeAbortsOnAnOutageWithoutLidarFramesBeforeTheRecoveryFrame) {
  // The 0.2 s gap starts an episode at 4.1 s; the next frame is 2.3 s later and clean around itself, but the outage in between is 2.06 s
  const auto dataset = make_variant("stall_in_episode", imu_outage_without_frames(false));
  ReplayOptions options;
  options.on_imu_gap = ReplayOptions::OnImuGap::RESET;
  glim::CloudPreprocessor preprocessor;
  OdometryEstimationLocalizationCPU odometry(perturbed_start_params(), *map_);
  ReplayRunner runner(dataset, odometry, preprocessor, options);
  EXPECT_THROW(runner.run(nullptr), InvalidDatasetError);
}

TEST_F(ReplayRunnerTest, OdometryGoesLostOnAnOutageWithoutLidarFrames) {
  // The runner lets the outage through (limit 10 s): the odometry's own limit (0.5 s) must see the whole interval between two frames
  for (const bool with_recovery_frame : {true, false}) {
    SCOPED_TRACE(with_recovery_frame);
    const auto dataset = make_variant("stall_module", imu_outage_without_frames(with_recovery_frame));
    ReplayOptions options;
    options.on_imu_gap = ReplayOptions::OnImuGap::RESET;
    options.imu_gap_reset_max = 10.0;
    const auto output = run(dataset, perturbed_start_params(), options);
    EXPECT_EQ(output.summary.imu_gap_resets, 0);  // It must not extrapolate the pose across 2 s
    EXPECT_EQ(output.records.back().state, LocalizationState::LOST);
    EXPECT_NE(output.records.back().result, ReplayResult::ESTIMATED);
  }
}

TEST_F(ReplayRunnerTest, ResetModeAbortsWhenAShortGapPrecedesALongOneInTheSameWindow) {
  Variant variant;
  variant.keep_imu = [](const ReplayImu& s) { return s.stamp_ns <= 4000000000 || (s.stamp_ns >= 4100000000 && s.stamp_ns <= 4110000000) || s.stamp_ns >= 4710000000; };
  const auto dataset = make_variant("short_then_long", variant);
  ReplayOptions options;
  options.on_imu_gap = ReplayOptions::OnImuGap::RESET;
  glim::CloudPreprocessor preprocessor;
  OdometryEstimationLocalizationCPU odometry(perturbed_start_params(), *map_);
  ReplayRunner runner(dataset, odometry, preprocessor, options);
  EXPECT_THROW(runner.run(nullptr), InvalidDatasetError);
}

TEST_F(ReplayRunnerTest, EmptyCloudsDoNotSatisfyTheInitialPoseDelayCheck) {
  // Frames 20 to 29 (2.0 to 2.9 s) have no points: the pose first applies to frame 30, 1.0 s after --init-stamp
  Variant variant;
  variant.empty_frame = [](size_t i) { return i >= 20 && i < 30; };
  const auto dataset = make_variant("empty_frames", variant);
  auto params = base_params();
  params.estimate_init_state = true;
  EXPECT_THROW(run(dataset, params, init_stamp_options(2.0)), std::invalid_argument);
  // Control: the same dataset with a delay that is allowed
  auto options = init_stamp_options(2.0);
  options.max_init_pose_delay = 1.5;
  EXPECT_NO_THROW(run(dataset, params, options));
}

namespace {

/// Delivers one IMU sample 0.08 s late (out of order) in an otherwise complete stream
class LateSampleOdometry : public OdometryEstimationLocalizationCPU {
public:
  using OdometryEstimationLocalizationCPU::OdometryEstimationLocalizationCPU;
  void insert_imu(double stamp, const Eigen::Vector3d& acc, const Eigen::Vector3d& gyro) override {
    OdometryEstimationLocalizationCPU::insert_imu(stamp, acc, gyro);
    if (inject && !injected_ && stamp >= 4.0) {
      injected_ = true;
      OdometryEstimationLocalizationCPU::insert_imu(stamp - 0.08, acc, gyro);
    }
  }
  bool inject = true;

private:
  bool injected_ = false;
};

/// Calls a function when a log message contains a text
class TriggerSink : public spdlog::sinks::base_sink<std::mutex> {
public:
  std::string text;
  std::function<void()> action;

protected:
  void sink_it_(const spdlog::details::log_msg& msg) override {
    if (action && std::string(msg.payload.begin(), msg.payload.end()).find(text) != std::string::npos) {
      auto fn = std::move(action);
      action = nullptr;
      fn();
    }
  }
  void flush_() override {}
};

}  // namespace

TEST_F(ReplayRunnerTest, AnOutOfOrderImuSampleIsNotAGap) {
  for (const bool inject : {false, true}) {
    SCOPED_TRACE(inject);
    ReplayOptions options;
    options.on_imu_gap = ReplayOptions::OnImuGap::RESET;
    Records records;
    glim::CloudPreprocessor preprocessor;
    LateSampleOdometry odometry(perturbed_start_params(), *map_);
    odometry.inject = inject;
    ReplayRunner runner(*dataset_, odometry, preprocessor, options);
    const auto summary = runner.run([&](const ReplayFrameRecord& record) { records.push_back(record); });
    EXPECT_EQ(summary.imu_gap_resets, 0);
    EXPECT_EQ(records.back().reset_count, 0);
    for (const auto& record : records) {
      EXPECT_EQ(record.result, ReplayResult::ESTIMATED) << record.stamp_ns;  // No frame is dropped for a gap that is not there
    }
  }
}

namespace {

/// The odometry went LOST, stayed LOST, and no pose came out after that; it never reset itself
void expect_fails_closed(const Records& records, const ReplaySummary& summary, const ProbeOdometry& odometry) {
  bool lost = false;
  for (const auto& record : records) {
    lost = lost || record.state == LocalizationState::LOST;
    if (lost) {
      EXPECT_NE(record.result, ReplayResult::ESTIMATED) << "a pose was published while LOST at " << record.stamp_ns;
    }
  }
  EXPECT_TRUE(lost);
  EXPECT_EQ(records.back().state, LocalizationState::LOST);
  EXPECT_EQ(records.back().reset_count, 0);
  EXPECT_EQ(summary.imu_gap_resets, 0);
  EXPECT_EQ(odometry.status().reset_count, 0);
}

/// Every frame is estimated: the stream is fine as far as the odometry is concerned
void expect_untouched(const Records& records, const ProbeOdometry& odometry) {
  for (const auto& record : records) {
    EXPECT_EQ(record.result, ReplayResult::ESTIMATED) << record.stamp_ns;
    EXPECT_NE(record.state, LocalizationState::LOST) << record.stamp_ns;
  }
  EXPECT_EQ(records.back().reset_count, 0);
  EXPECT_EQ(odometry.status().reset_count, 0);
}

using Forward = std::function<void(double)>;

/// Calls `act` instead of forwarding the first sample at or after 4.0 s, once
std::function<void(double, const Forward&)> at_four_seconds(std::function<void(double, const Forward&)> act) {
  auto done = std::make_shared<bool>(false);
  return [act, done](double stamp, const Forward& forward) {
    if (!*done && stamp >= 4.0) {
      *done = true;
      act(stamp, forward);
    } else {
      forward(stamp);
    }
  };
}

}  // namespace

TEST_F(ReplayRunnerTest, IMUStampGateForwardJumpGoesLostAndTheStreamRestarts) {
  const auto run = run_probe(*dataset_, [](ProbeOdometry& o) {
    o.imu_hook = at_four_seconds([](double stamp, const Forward& forward) { forward(stamp + 1000.0); });
  });
  expect_fails_closed(run.records, run.summary, *run.odometry);
  EXPECT_TRUE(queue_and_history_agree(*run.odometry));
  // The 5 real samples after the jump were rejected: that is a fault, the queue restarted on the real clock
  const auto queue = run.odometry->queue_stamps();
  ASSERT_FALSE(queue.empty());
  EXPECT_LT(queue.back(), 100.0);
  EXPECT_NEAR(queue.back(), kEndTime, 0.1);
}

TEST_F(ReplayRunnerTest, IMUStampGateBackwardStepGoesLostWithoutMovingThePose) {
  for (const double shift : {100.0, 5.0}) {
    SCOPED_TRACE(shift);
    auto stepped = std::make_shared<bool>(false);
    const auto run = run_probe(*dataset_, [&](ProbeOdometry& o) {
      o.imu_hook = [stepped, shift](double stamp, const Forward& forward) {
        *stepped = *stepped || stamp >= 4.0;
        forward(*stepped ? stamp - shift : stamp);
      };
    });
    expect_fails_closed(run.records, run.summary, *run.odometry);
    EXPECT_TRUE(queue_and_history_agree(*run.odometry));
    for (const auto& record : run.records) {
      if (record.T_world_imu) {  // The last pose is where the truth was, not moved by v * dt across the step
        EXPECT_LT((synthetic_T_world_imu(record.stamp_ns * 1e-9).inverse() * *record.T_world_imu).translation().norm(), 0.5) << record.stamp_ns;
      }
    }
  }
}

TEST_F(ReplayRunnerTest, IMUStampGateLateBatch) {
  for (const int late : {3, 90}) {
    SCOPED_TRACE(late);
    auto held = std::make_shared<std::vector<double>>();
    auto state = std::make_shared<int>(0);  // 0 before, 1 holding, 2 done
    const auto run = run_probe(*dataset_, [&](ProbeOdometry& o) {
      o.imu_hook = [held, state, late](double stamp, const Forward& forward) {
        if (*state == 0 && stamp >= 4.0) {
          *state = 1;
        }
        if (*state == 1) {
          if (static_cast<int>(held->size()) < late) {
            held->push_back(stamp);
            return;
          }
          *state = 2;
          forward(stamp);
          for (const double t : *held) {  // The held samples arrive after newer ones
            forward(t);
          }
          return;
        }
        forward(stamp);
      };
    });
    EXPECT_TRUE(queue_and_history_agree(*run.odometry));
    if (late < 5) {
      expect_untouched(run.records, *run.odometry);  // The 0.04 s hole is within the limit; the stale samples are dropped
    } else {
      expect_fails_closed(run.records, run.summary, *run.odometry);  // 0.9 s of IMU is missing
    }
  }
}

TEST_F(ReplayRunnerTest, IMUStampGateStaleStampsAreDroppedUntilTheFifthInARow) {
  for (const int count : {1, 4, 5}) {
    SCOPED_TRACE(count);
    const auto run = run_probe(*dataset_, [&](ProbeOdometry& o) {
      o.imu_hook = at_four_seconds([count](double stamp, const Forward& forward) {
        forward(stamp);
        for (int k = 0; k < count; k++) {
          forward(1.0 + k);  // Old stamps arriving right after a good sample
        }
      });
    });
    EXPECT_TRUE(queue_and_history_agree(*run.odometry));
    if (count < 5) {
      expect_untouched(run.records, *run.odometry);
    } else {
      expect_fails_closed(run.records, run.summary, *run.odometry);
    }
  }
}

TEST_F(ReplayRunnerTest, IMUStampGateRejectsNonFiniteStamps) {
  for (const double bad : {std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity()}) {
    SCOPED_TRACE(bad);
    const auto run = run_probe(*dataset_, [&](ProbeOdometry& o) {
      o.imu_hook = at_four_seconds([bad](double stamp, const Forward& forward) {
        forward(stamp);
        forward(bad);
      });
    });
    expect_untouched(run.records, *run.odometry);
    EXPECT_TRUE(queue_and_history_agree(*run.odometry));
  }
}

TEST_F(ReplayRunnerTest, IMUStampGateFiveNonFiniteStampsInARowGoLostWithoutClearingTheQueue) {
  for (const int count : {4, 5}) {
    SCOPED_TRACE(count);
    const auto run = run_probe(*dataset_, [&](ProbeOdometry& o) {
      o.imu_hook = at_four_seconds([count](double stamp, const Forward& forward) {
        forward(stamp);
        for (int k = 0; k < count; k++) {
          forward(std::numeric_limits<double>::quiet_NaN());
        }
      });
    });
    EXPECT_TRUE(queue_and_history_agree(*run.odometry));
    if (count < 5) {
      expect_untouched(run.records, *run.odometry);
    } else {
      expect_fails_closed(run.records, run.summary, *run.odometry);
      EXPECT_EQ(run.odometry->incomplete_drops(), 0u);  // The fault, not the INCOMPLETE escalation
    }
  }
}

TEST_F(ReplayRunnerTest, IMUStampGateAllNonFiniteStampsNeverGiveAPoseAfterTheFirst) {
  // Upstream's async wrapper releases every frame (scan_end > NaN is false) and no sample reaches the queue
  const auto run = run_probe(*dataset_, [](ProbeOdometry& o) {
    o.imu_hook = [](double, const Forward& forward) { forward(std::numeric_limits<double>::quiet_NaN()); };
  });
  ASSERT_FALSE(run.records.empty());
  for (size_t i = 1; i < run.records.size(); i++) {
    EXPECT_NE(run.records[i].result, ReplayResult::ESTIMATED) << run.records[i].stamp_ns;
  }
  EXPECT_EQ(run.records.back().state, LocalizationState::LOST);
  EXPECT_TRUE(run.odometry->queue_stamps().empty());
}

TEST_F(ReplayRunnerTest, IMUStampGateAnExternalResetRecoversAfterAFault) {
  const auto dataset = make_variant("imu_fault_then_reset", Variant());
  auto reset_done = std::make_shared<bool>(false);
  const auto run = run_probe(
    dataset,
    [](ProbeOdometry& o) { o.imu_hook = at_four_seconds([](double stamp, const Forward& forward) { forward(stamp + 1000.0); }); },
    [&](ProbeOdometry& odometry, const ReplayFrameRecord& record) {
      if (record.state == LocalizationState::LOST && !*reset_done) {
        const double t = record.stamp_ns * 1e-9 + 0.05;
        *reset_done = odometry.reset(synthetic_T_world_imu(t + 0.05) * initial_error(), synthetic_v_world_imu(t + 0.05), t);
      }
    });
  ASSERT_TRUE(*reset_done);
  EXPECT_EQ(run.records.back().result, ReplayResult::ESTIMATED);
  EXPECT_EQ(run.records.back().reset_count, 1);
  EXPECT_NE(run.records.back().state, LocalizationState::LOST);
  EXPECT_EQ(run.odometry->status().last_reset_reason, ResetReason::EXTERNAL);
  EXPECT_TRUE(queue_and_history_agree(*run.odometry));
  const auto& last = run.records.back();
  EXPECT_LT((synthetic_T_world_imu(last.stamp_ns * 1e-9).inverse() * *last.T_world_imu).translation().norm(), kMaxTranslationError);
}

TEST_F(ReplayRunnerTest, IMUStampGateAnEqualStampIsRejected) {
  // `stamp <= last` at the gate: a repeated stamp must not reach the queue (`<` would let it through)
  // Frames consume the queue as the run goes on, so it is checked just before the frame that follows the repeated stamp
  const auto run = run_probe(*dataset_, [](ProbeOdometry& o) {
    o.imu_hook = at_four_seconds([](double stamp, const Forward& forward) {
      forward(stamp);
      forward(stamp);
    });
    o.frame_hook = [&o](const glim::PreprocessedFrame::Ptr& frame) {
      if (frame->stamp > 4.0 - 1e-6 && frame->stamp < 4.05) {
        EXPECT_TRUE(queue_and_history_agree(o));
        EXPECT_FALSE(o.queue_stamps().empty());
      }
    };
  });
  expect_untouched(run.records, *run.odometry);
}

namespace {

/// Before the first frame at `trigger`, a +1000 s sample and then 5 stale ones make a fault; the stream restarts at `restart`.
/// The real samples up to `restart` are swallowed, as if the IMU had stalled until then.
std::function<void(double, const Forward&)> fault_restarting_at(double trigger, double restart) {
  auto started = std::make_shared<bool>(false);
  return [=](double stamp, const Forward& forward) {
    if (!*started) {
      if (stamp < trigger) {
        forward(stamp);
        return;
      }
      *started = true;
      forward(stamp + 1000.0);
      for (int k = 4; k >= 0; k--) {
        forward(restart - 0.01 * k);  // The 5th stale sample restarts the queue here
      }
      return;
    }
    if (stamp > restart + 1e-6) {
      forward(stamp);
    }
  };
}

/// No frame from `from` up to (not including) `first_pose` is estimated: the first pose is the first frame with IMU data
/// around it, and every frame from it on is estimated. A pose before it would be followed by an interval that holds the
/// first sample across the hole.
void expect_first_pose_at(const Records& records, double from, double first_pose) {
  bool saw_first = false;
  for (const auto& record : records) {
    const double t = record.stamp_ns * 1e-9;
    if (t < from - 1e-6) {
      continue;
    }
    if (t < first_pose - 1e-6) {
      EXPECT_NE(record.result, ReplayResult::ESTIMATED) << "a pose before the IMU data at " << t;
    } else {
      EXPECT_EQ(record.result, ReplayResult::ESTIMATED) << t;
      EXPECT_NE(record.state, LocalizationState::LOST) << t;
      saw_first = saw_first || std::abs(t - first_pose) < 1e-6;
    }
  }
  EXPECT_TRUE(saw_first);
}

}  // namespace

/// The first pose is at `first`, the IMU restarts at `restart`: either no pose exists before (`external_reset` false) or
/// an external reset() with min_stamp `min_stamp` starts it while running
ReplayRunnerTest::ProbeRun ReplayRunnerTest::run_first_frame_before_restart(
  const ReplayDataset& dataset, double first, double restart, bool external_reset, double min_stamp) {
  auto reset_done = std::make_shared<bool>(false);
  return run_probe(
    dataset,
    [&](ProbeOdometry& o) { o.imu_hook = fault_restarting_at(first - 0.05, restart); },
    [&](ProbeOdometry& odometry, const ReplayFrameRecord& record) {
      if (external_reset && !*reset_done && record.stamp_ns * 1e-9 > first - 0.15) {
        *reset_done = odometry.reset(synthetic_T_world_imu(min_stamp) * initial_error(), synthetic_v_world_imu(min_stamp), min_stamp);
      }
    });
}

TEST_F(ReplayRunnerTest, AFirstFrameOlderThanTheRestartedImuIsNotIntegratedAcrossTheHole) {
  // Only frames from 3.0 s on are written and none has a pose when the fault happens. The frames before the restart
  // are dropped without a pose (no reset is needed later); the first pose is the first frame with IMU data around it.
  Variant variant;
  variant.keep_frame = [this](size_t i) { return dataset_->frames()[i].stamp_ns >= 3000000000; };
  const auto dataset = make_variant("first_frame_before_restart", variant);
  for (const auto& [restart, first_pose, dropped] : {std::tuple{3.09, 3.1, 1}, std::tuple{3.44, 3.4, 4}}) {
    SCOPED_TRACE(restart);
    const auto run = run_first_frame_before_restart(dataset, 3.0, restart, false, 0.0);
    expect_first_pose_at(run.records, 3.0, first_pose);
    EXPECT_TRUE(queue_and_history_agree(*run.odometry));
    EXPECT_LE(run.odometry->max_hold, 0.05 + 1e-9);
    EXPECT_EQ(run.odometry->status().reset_count, 0);  // Was 1 (IMU_GAP) when the first frame got a pose
    EXPECT_EQ(run.odometry->first_pose_imu_drops(), static_cast<size_t>(dropped));
  }
}

TEST_F(ReplayRunnerTest, AnExternalResetBeforeTheRestartedImuIsNotIntegratedAcrossTheHole) {
  // Running; the fault comes right before the frame at 3.0 s, and reset() makes that frame the first frame of a new run
  const auto dataset = make_variant("reset_before_restart", Variant());
  for (const auto& [restart, first_pose, dropped] : {std::tuple{3.09, 3.1, 1}, std::tuple{3.44, 3.4, 4}}) {
    SCOPED_TRACE(restart);
    const auto run = run_first_frame_before_restart(dataset, 3.0, restart, true, 2.95);
    expect_first_pose_at(run.records, 3.0, first_pose);
    EXPECT_TRUE(queue_and_history_agree(*run.odometry));
    EXPECT_LE(run.odometry->max_hold, 0.05 + 1e-9);
    EXPECT_EQ(run.odometry->status().reset_count, 1);  // The external one only; was 2 (and IMU_GAP) with a pose before the hole
    EXPECT_EQ(run.odometry->status().last_reset_reason, ResetReason::EXTERNAL);
    EXPECT_EQ(run.odometry->first_pose_imu_drops(), static_cast<size_t>(dropped));
  }
}

TEST_F(ReplayRunnerTest, ARestartedImuThatStartsJustAfterTheFirstFrameIsNotAGap) {
  // Control 1: the IMU restarts 0.04 s after the first frame, within max_imu_gap (0.05): nothing is dropped
  Variant variant;
  variant.keep_frame = [this](size_t i) { return dataset_->frames()[i].stamp_ns >= 3000000000; };
  const auto dataset = make_variant("first_frame_before_close_restart", variant);
  const auto run = run_first_frame_before_restart(dataset, 3.0, 3.04, false, 0.0);
  expect_untouched(run.records, *run.odometry);
  EXPECT_TRUE(queue_and_history_agree(*run.odometry));
}

TEST_F(ReplayRunnerTest, AnExternalResetAfterTheRestartedImuNeedsNoRecovery) {
  // Control 2: min_stamp is after the restart sample, so the first frame has IMU data at or before it
  const auto dataset = make_variant("reset_after_restart", Variant());
  for (const double restart : {3.09, 3.44}) {
    SCOPED_TRACE(restart);
    const double first = restart < 3.1 ? 3.1 : 3.5;  // The first frame at or after the restart
    const auto run = run_first_frame_before_restart(dataset, 3.0, restart, true, first - 0.05);
    for (const auto& record : run.records) {
      if (record.stamp_ns * 1e-9 > first - 1e-6) {
        EXPECT_EQ(record.result, ReplayResult::ESTIMATED) << record.stamp_ns;
        EXPECT_NE(record.state, LocalizationState::LOST) << record.stamp_ns;
      }
    }
    EXPECT_EQ(run.odometry->status().reset_count, 1);
    EXPECT_EQ(run.odometry->status().last_reset_reason, ResetReason::EXTERNAL);
  }
}

// ---- Frames before the first IMU sample (#96): the first pose waits for a frame with IMU data around it ----

namespace {

/// Records the log messages while it lives
class LogCapture {
public:
  LogCapture() : sink_(std::make_shared<Sink>()) { spdlog::default_logger()->sinks().push_back(sink_); }
  ~LogCapture() {
    auto& sinks = spdlog::default_logger()->sinks();
    sinks.erase(std::remove(sinks.begin(), sinks.end(), sink_), sinks.end());
  }
  /// Messages of the given level that contain `text`
  int count(spdlog::level::level_enum level, const std::string& text) const {
    std::lock_guard<std::mutex> lock(sink_->lines_mutex);
    return static_cast<int>(std::count_if(sink_->lines.begin(), sink_->lines.end(), [&](const auto& line) {
      return line.first == level && line.second.find(text) != std::string::npos;
    }));
  }

private:
  struct Sink : public spdlog::sinks::base_sink<std::mutex> {
    std::mutex lines_mutex;
    std::vector<std::pair<spdlog::level::level_enum, std::string>> lines;
    void sink_it_(const spdlog::details::log_msg& msg) override {
      std::lock_guard<std::mutex> lock(lines_mutex);
      lines.emplace_back(msg.level, std::string(msg.payload.begin(), msg.payload.end()));
    }
    void flush_() override {}
  };
  std::shared_ptr<Sink> sink_;
};

constexpr const char* kWarnText = "before the first pose";
constexpr const char* kErrorText = "check that the LiDAR and IMU stamps share a clock";
constexpr const char* kInfoText = "first pose at";

/// The IMU starts at `first`: the samples before it never reach the module, and the first one is there before the first
/// frame is inserted, as online, where the async wrapper releases a frame only once the IMU data reaches its scan end
/// (the replay runner feeds only one sample past the scan end, which would hide the hole from the module).
std::function<void(double, const Forward&)> imu_starting_at(double first) {
  auto first_done = std::make_shared<bool>(false);
  return [=](double stamp, const Forward& forward) {
    if (!*first_done) {
      *first_done = true;
      forward(first);
      return;
    }
    if (stamp > first + 1e-4) {
      forward(stamp);
    }
  };
}

/// The samples strictly between `from` and `to` never reach the module
std::function<void(double, const Forward&)> imu_without(double from, double to) {
  return [=](double stamp, const Forward& forward) {
    if (stamp > from + 1e-4 && stamp < to - 1e-4) {
      return;
    }
    forward(stamp);
  };
}

/// Like imu_without, but the first sample after the hole reaches the module at the first lost one: online the async wrapper
/// releases a frame only once the IMU data reaches its scan end, and the runner feeds just one sample past it
std::function<void(double, const Forward&)> imu_hole_seen_from_the_start(double from, double to) {
  auto delivered = std::make_shared<bool>(false);
  return [=](double stamp, const Forward& forward) {
    if (stamp > from + 1e-4 && stamp < to - 1e-4) {
      if (!*delivered) {
        *delivered = true;
        forward(to);
      }
      return;
    }
    if (std::abs(stamp - to) < 1e-4 && *delivered) {
      return;
    }
    forward(stamp);
  };
}

const ReplayFrameRecord* record_for(const Records& records, double t) {
  for (const auto& record : records) {
    if (std::abs(record.stamp_ns * 1e-9 - t) < 1e-6) {
      return &record;
    }
  }
  return nullptr;
}

/// Frames at 3.0 s to 3.9 s only (10 Hz), per-point times spread over `scan_span`
Variant frames_from_three_seconds(const ReplayDataset& source, double scan_span = 0.0) {
  Variant variant;
  variant.num_frames = 40;
  variant.scan_span = scan_span;
  variant.keep_frame = [&source](size_t i) { return source.frames()[i].stamp_ns >= 3000000000; };
  return variant;
}

class CountingGenerator : public PoseCandidateGenerator {
public:
  CountingGenerator(std::shared_ptr<int> calls) : calls_(std::move(calls)), inner_(0.0, 15.0 * M_PI / 180.0) {}
  const char* name() const override { return "counting"; }
  PoseCandidates generate(const CandidateQuery& query) const override {
    ++*calls_;
    return inner_.generate(query);
  }

private:
  std::shared_ptr<int> calls_;
  YawCandidateGenerator inner_;
};

}  // namespace

TEST_F(ReplayRunnerTest, ALeadingFrameBeforeTheFirstImuSampleIsDroppedAndTheNextOneIsTheFirstPose) {
  // The shape of #96: the LiDAR starts before the IMU. The first sample is at 3.07 s: the frame at 3.0 s has a hole of
  // 0.07 s (limit 0.05 s) in front of it and the frame at 3.1 s has a sample at or before its stamp.
  const auto dataset = make_variant("leading_frames", frames_from_three_seconds(*dataset_));
  LogCapture log;
  const auto run = run_probe(dataset, [](ProbeOdometry& o) { o.imu_hook = imu_starting_at(3.07); });
  const auto* first = record_for(run.records, 3.0);
  ASSERT_NE(first, nullptr);
  EXPECT_EQ(first->result, ReplayResult::DROPPED);
  expect_first_pose_at(run.records, 3.0, 3.1);
  for (const auto& record : run.records) {
    EXPECT_EQ(record.reset_count, 0) << record.stamp_ns;
  }
  EXPECT_EQ(run.odometry->status().reset_count, 0);
  EXPECT_EQ(run.summary.imu_gap_resets, 0);
  EXPECT_EQ(run.odometry->first_pose_imu_drops(), 1u);
  EXPECT_LE(run.odometry->max_hold, 0.05 + 1e-9);
  EXPECT_TRUE(queue_and_history_agree(*run.odometry));
  EXPECT_EQ(log.count(spdlog::level::warn, kWarnText), 1);
  EXPECT_EQ(log.count(spdlog::level::warn, "resetting the pose"), 0);
  EXPECT_EQ(log.count(spdlog::level::info, kInfoText), 1);
  EXPECT_EQ(log.count(spdlog::level::err, kErrorText), 0);
}

TEST_F(ReplayRunnerTest, ALeadingHoleOfExactlyMaxImuGapIsNotDroppedAndOneSamplePeriodMoreIs) {
  // 1/16 s and 3 s are doubles, so the hole is exactly the limit; the assertion shows that the computed difference is
  const double kLimit = 0.0625;
  ASSERT_EQ(3.0625 - 3.0, kLimit);
  ASSERT_GT(3.0725 - 3.0, kLimit);
  auto params = perturbed_start_params();
  params.max_imu_gap = kLimit;
  const auto dataset = make_variant("leading_frames_boundary", frames_from_three_seconds(*dataset_));
  {
    SCOPED_TRACE("hole == max_imu_gap");
    const auto run = run_probe(
      dataset, [](ProbeOdometry& o) { o.imu_hook = imu_starting_at(3.0625); }, nullptr, ReplayOptions(), params);
    expect_first_pose_at(run.records, 3.0, 3.0);
    EXPECT_EQ(run.odometry->first_pose_imu_drops(), 0u);
    EXPECT_EQ(run.odometry->status().reset_count, 0);
    EXPECT_LE(run.odometry->max_hold, kLimit + 1e-9);
  }
  {
    SCOPED_TRACE("hole > max_imu_gap");
    const auto run = run_probe(
      dataset, [](ProbeOdometry& o) { o.imu_hook = imu_starting_at(3.0725); }, nullptr, ReplayOptions(), params);
    expect_first_pose_at(run.records, 3.0, 3.1);
    EXPECT_EQ(run.odometry->first_pose_imu_drops(), 1u);
    EXPECT_EQ(run.odometry->status().reset_count, 0);
  }
}

TEST_F(ReplayRunnerTest, ALeadingHoleLongerThanTheResetLimitIsNeverLostAndIsReported) {
  // The IMU starts 0.8 s after the first frame (imu_gap_reset_max 0.5 s): frames are dropped until one has a sample at or
  // before its stamp. LOST means "until initialized again", which would not help here, so it is not published.
  const auto dataset = make_variant("leading_frames_long", frames_from_three_seconds(*dataset_));
  LogCapture log;
  const auto run = run_probe(dataset, [](ProbeOdometry& o) { o.imu_hook = imu_starting_at(3.8); });
  expect_first_pose_at(run.records, 3.0, 3.8);
  for (const auto& record : run.records) {
    EXPECT_NE(record.state, LocalizationState::LOST) << record.stamp_ns;
    EXPECT_EQ(record.reset_count, 0) << record.stamp_ns;
  }
  EXPECT_EQ(run.odometry->first_pose_imu_drops(), 8u);  // 3.0 s to 3.7 s
  EXPECT_EQ(log.count(spdlog::level::warn, kWarnText), 1);  // Once per 1.0 s of frame time
  EXPECT_EQ(log.count(spdlog::level::err, kErrorText), 1);  // Once per wait, at the frame 0.6 s after the first drop
  EXPECT_EQ(log.count(spdlog::level::info, kInfoText), 1);
}

TEST_F(ReplayRunnerTest, AGapInsideTheFirstFramesScanDropsItWithoutAReset) {
  // The samples up to 3.02 s exist, but the next one is at 3.09 s and the scan runs to 3.1 s: the next frame could not
  // integrate across it. The frame at 3.1 s has a sample at its stamp and none missing up to 3.2 s.
  const auto dataset = make_variant("leading_frames_interior", frames_from_three_seconds(*dataset_, 0.1));
  std::optional<double> history_front_after_the_drop;
  const auto run = run_probe(
    dataset,
    [](ProbeOdometry& o) { o.imu_hook = imu_without(3.02, 3.09); },
    [&](ProbeOdometry& odometry, const ReplayFrameRecord& record) {
      if (record.stamp_ns == 3000000000 && !odometry.imu_stamp_history().empty()) {
        history_front_after_the_drop = odometry.imu_stamp_history().front();
      }
    });
  // The drop trims the IMU window to the last sample at or before the frame, as the other drops of a wait do
  ASSERT_TRUE(history_front_after_the_drop.has_value());
  EXPECT_NEAR(*history_front_after_the_drop, 3.0, 1e-6);
  const auto* first = record_for(run.records, 3.0);
  ASSERT_NE(first, nullptr);
  EXPECT_EQ(first->result, ReplayResult::DROPPED);
  expect_first_pose_at(run.records, 3.0, 3.1);
  EXPECT_EQ(run.odometry->status().reset_count, 0);
  EXPECT_EQ(run.odometry->first_pose_imu_drops(), 1u);
  EXPECT_LE(run.odometry->max_hold, 0.05 + 1e-9);
  EXPECT_TRUE(queue_and_history_agree(*run.odometry));
}

TEST_F(ReplayRunnerTest, AFirstFrameWhoseScanEndsBeforeAHoleAtItsStampGetsAPoseAndASelfResetFollows) {
  // Pins the current behavior for malformed input (every scan ends 0.06 s before its stamp), not a wish.
  // The hole from 2.98 s to 3.06 s starts after the scan end of the frame at 3.0 s
  const auto dataset = make_variant("leading_frames_early_end", frames_from_three_seconds(*dataset_));
  const auto run = run_probe(dataset, [](ProbeOdometry& o) {
    o.imu_hook = imu_hole_seen_from_the_start(2.98, 3.06);
    o.frame_hook = [](const glim::PreprocessedFrame::Ptr& frame) { frame->scan_end_time = frame->stamp - 0.06; };
  });
  for (const auto& record : run.records) {
    const double t = record.stamp_ns * 1e-9;
    EXPECT_NE(record.state, LocalizationState::LOST) << t;
    if (t > 3.0 - 1e-6) {
      const bool dropped = std::abs(t - 3.1) < 1e-6;
      EXPECT_EQ(record.result, dropped ? ReplayResult::DROPPED : ReplayResult::ESTIMATED) << t;
      EXPECT_EQ(record.reset_count, t > 3.15 ? 1 : 0) << t;
    }
  }
  ASSERT_NE(record_for(run.records, 3.0), nullptr);
  EXPECT_EQ(run.odometry->status().last_reset_reason, ResetReason::IMU_GAP);
  EXPECT_EQ(run.odometry->first_pose_imu_drops(), 0u);
  EXPECT_EQ(run.odometry->hold_check_trips(), 0u);
  EXPECT_LE(run.odometry->max_hold, 0.05 + 1e-6);
  EXPECT_TRUE(queue_and_history_agree(*run.odometry));
}

TEST_F(ReplayRunnerTest, AHoleBetweenAnEarlyScanEndAndTheStampGoesLostThroughTheHoldCheck) {
  // Pins the current behavior for malformed input, not a wish: the scan of the frame at 4.0 s ends at 3.94 s and no sample
  // arrives in (3.94, 4.00). The history check does not see the hole, the check on the upstream queue does
  const auto run = run_probe(*dataset_, [](ProbeOdometry& o) {
    o.imu_hook = imu_without(3.94, 4.0);
    o.frame_hook = [](const glim::PreprocessedFrame::Ptr& frame) {
      if (std::abs(frame->stamp - 4.0) < 1e-6) {
        frame->scan_end_time = 3.94;
      }
    };
  });
  ASSERT_NE(record_for(run.records, 4.0), nullptr);
  for (const auto& record : run.records) {
    if (record.stamp_ns * 1e-9 > 4.0 - 1e-6) {
      EXPECT_EQ(record.result, ReplayResult::DROPPED) << record.stamp_ns;
      EXPECT_EQ(record.state, LocalizationState::LOST) << record.stamp_ns;
    } else {
      EXPECT_NE(record.state, LocalizationState::LOST) << record.stamp_ns;
    }
  }
  EXPECT_EQ(run.odometry->hold_check_trips(), 1u);
  EXPECT_EQ(run.summary.hold_check_trips, 1);  // The summary reports the module counters
  EXPECT_EQ(run.summary.incomplete_drops, 0);
  EXPECT_EQ(run.odometry->status().reset_count, 0);
  EXPECT_LE(run.odometry->max_hold, 0.05 + 1e-6);  // No pose across the hole
  EXPECT_TRUE(queue_and_history_agree(*run.odometry));
}

TEST_F(ReplayRunnerTest, ARelocalizationAtAFrameWithAnImuGapInItsScanIsIgnoredAndTheSelfResetFollows) {
  // Without the request the gap policy drops the frames at 3.0 to 3.2 s and resets itself at 3.3 s from the last pose and
  // velocity. The request must not change that: applying it at 3.0 s would clear the estimates, move the pose to 3.0 s,
  // drop the frame and later restart from the pose unmoved (the hole times the velocity behind).
  Variant variant;
  variant.scan_span = 0.1;
  const auto dataset = make_variant("relocalize_in_hole", variant);
  std::string request;
  LogCapture log;
  const auto run = run_probe(
    dataset,
    [](ProbeOdometry& o) { o.imu_hook = imu_hole_seen_from_the_start(3.02, 3.30); },
    [&](ProbeOdometry& odometry, const ReplayFrameRecord& record) {
      if (record.stamp_ns == 2900000000) {
        request = odometry.relocalize(0.5);
      }
    });
  EXPECT_EQ(request, "");
  EXPECT_EQ(run.odometry->relocalizations_ignored(), 1u);
  EXPECT_EQ(log.count(spdlog::level::warn, "ignoring a relocalization: the frame at 3.000 s has an IMU gap"), 1);
  EXPECT_EQ(log.count(spdlog::level::warn, "resetting the pose"), 1);
  for (const auto& record : run.records) {
    if (record.stamp_ns >= 3000000000 && record.stamp_ns <= 3200000000) {
      EXPECT_NE(record.result, ReplayResult::ESTIMATED) << record.stamp_ns;
    }
    if (record.stamp_ns >= 3300000000 && record.stamp_ns <= 5000000000) {
      EXPECT_EQ(record.result, ReplayResult::ESTIMATED) << record.stamp_ns;
      EXPECT_NE(record.state, LocalizationState::LOST) << record.stamp_ns;
      ASSERT_TRUE(record.T_world_imu);
      const double t = record.stamp_ns * 1e-9;
      EXPECT_LT((synthetic_T_world_imu(t).inverse() * *record.T_world_imu).translation().norm(), 0.3) << t;
    }
  }
  EXPECT_EQ(run.odometry->status().last_reset_reason, ResetReason::IMU_GAP);
  EXPECT_EQ(run.summary.imu_gap_resets, 1);
}

TEST_F(ReplayRunnerTest, ARelocalizationAtAFrameWithAnImuGapAboveTheResetLimitStillGoesLost) {
  // As without the request: a hole above imu_gap_reset_max (0.5 s) is LOST until an external initialization.
  Variant variant;
  variant.scan_span = 0.1;
  const auto dataset = make_variant("relocalize_in_long_hole", variant);
  std::string request;
  const auto run = run_probe(
    dataset,
    [](ProbeOdometry& o) { o.imu_hook = imu_hole_seen_from_the_start(3.02, 3.80); },
    [&](ProbeOdometry& odometry, const ReplayFrameRecord& record) {
      if (record.stamp_ns == 2900000000) {
        request = odometry.relocalize(0.5);
      }
    });
  EXPECT_EQ(request, "");
  EXPECT_EQ(run.odometry->relocalizations_ignored(), 1u);
  EXPECT_EQ(run.records.back().state, LocalizationState::LOST);
  EXPECT_EQ(run.summary.imu_gap_resets, 0);
  for (const auto& record : run.records) {
    if (record.stamp_ns >= 3000000000) {
      EXPECT_NE(record.result, ReplayResult::ESTIMATED) << record.stamp_ns;
    }
  }
}

TEST_F(ReplayRunnerTest, TwoHiccupsFarApartWithCleanFramesBetweenAreNotReportedAsOneLongWait) {
  // The pose given to the odometry is rejected by the yaw search (50 m off), so no frame gets a pose and the wait
  // never ends with one. The hiccup at 3.0 s and the one at 5.0 s are two spans: the error for a wait longer than
  // imu_gap_reset_max must not fire for 2.0 s of frames, most of them clean.
  auto params = perturbed_start_params();
  params.init_yaw_search.enabled = true;
  params.init_yaw_search.time_budget = 1e6;
  params.init_T_world_imu.translation().x() += 50.0;
  auto variant = frames_from_three_seconds(*dataset_, 0.1);
  variant.num_frames = 60;
  const auto dataset = make_variant("two_hiccups", variant);
  LogCapture log;
  const auto run = run_probe(
    dataset,
    [](ProbeOdometry& o) {
      auto start = imu_starting_at(3.07);
      auto hole = imu_without(5.02, 5.09);
      o.imu_hook = [start, hole](double stamp, const Forward& forward) {
        start(stamp, [&](double s) { hole(s, forward); });
      };
    },
    nullptr,
    ReplayOptions(),
    params);
  EXPECT_EQ(run.odometry->status().init_search, InitSearchResult::REJECTED);
  EXPECT_EQ(run.odometry->first_pose_imu_drops(), 2u);
  EXPECT_EQ(log.count(spdlog::level::warn, kWarnText), 2);
  EXPECT_EQ(log.count(spdlog::level::err, kErrorText), 0);
}

TEST_F(ReplayRunnerTest, AnExternalResetWhileTheNextFrameIsLeadingAppliesOnceAtTheFirstPassingFrame) {
  // Frames at 3.0, 3.1 and 3.2 s are dropped (the IMU starts at 3.27 s). reset() arrives after the frame at 3.1 s, with and
  // without a stamp. It is applied at the frame at 3.2 s (still dropped, a new wait starts), and the pose waits for the
  // frame at 3.3 s; the yaw search runs there, once.
  const auto dataset = make_variant("leading_frames_reset", frames_from_three_seconds(*dataset_));
  for (const double min_stamp : {0.0, 3.15}) {
    SCOPED_TRACE(min_stamp);
    auto params = perturbed_start_params();
    params.init_yaw_search.enabled = true;
    params.init_yaw_search.time_budget = 1e6;
    auto calls = std::make_shared<int>(0);
    std::vector<std::pair<double, int>> calls_at;  // Generator calls after each frame
    bool requested = false;
    LogCapture log;
    const auto run = run_probe(
      dataset,
      [&](ProbeOdometry& o) {
        o.imu_hook = imu_starting_at(3.27);
        o.set_candidate_generator(std::make_unique<CountingGenerator>(calls));
      },
      [&](ProbeOdometry& odometry, const ReplayFrameRecord& record) {
        calls_at.emplace_back(record.stamp_ns * 1e-9, *calls);
        if (!requested && record.stamp_ns * 1e-9 > 3.05) {
          requested = true;
          EXPECT_TRUE(odometry.reset(synthetic_T_world_imu(3.3) * initial_error(), synthetic_v_world_imu(3.3), min_stamp));
        }
      },
      ReplayOptions(),
      params);
    expect_first_pose_at(run.records, 3.0, 3.3);
    EXPECT_EQ(run.odometry->status().reset_count, 1);
    EXPECT_EQ(run.odometry->status().last_reset_reason, ResetReason::EXTERNAL);
    EXPECT_EQ(run.odometry->status().init_search, InitSearchResult::ACCEPTED);
    EXPECT_EQ(run.odometry->first_pose_imu_drops(), 3u);  // Cumulative: the wait that the reset ended counts too
    for (const auto& [t, n] : calls_at) {
      EXPECT_EQ(n, t < 3.3 - 1e-6 ? 0 : 1) << t;
    }
    // The reset starts a new wait: the frame at 3.2 s is its first drop and is reported again
    EXPECT_EQ(log.count(spdlog::level::warn, kWarnText), 2);
    EXPECT_EQ(log.count(spdlog::level::info, kInfoText), 1);
  }
}

namespace {

/// The statuses emitted while it lives
class StatusCapture {
public:
  StatusCapture() : id_(LocalizationCallbacks::on_status.add([this](const LocalizationStatus& s) { all.push_back(s); })) {}
  ~StatusCapture() { LocalizationCallbacks::on_status.remove(id_); }
  std::vector<LocalizationStatus> all;

private:
  int id_;
};

}  // namespace

TEST_F(ReplayRunnerTest, EachFrameDroppedBeforeTheFirstPoseEmitsOneStatusWithItsStampAndTheCount) {
  // The IMU starts at 3.27 s: the frames at 3.0, 3.1 and 3.2 s are dropped and the one at 3.3 s is the first pose.
  // Later, a gap after the first pose (3.52 to 3.68 s) drops frames too, with no such status.
  const auto dataset = make_variant("wait_status", frames_from_three_seconds(*dataset_));
  StatusCapture statuses;
  std::vector<LocalizationStatus> stored;  // status() after each frame that gave no pose, before the first one
  bool posed = false;
  const auto run = run_probe(
    dataset,
    [](ProbeOdometry& o) {
      auto start = imu_starting_at(3.27);
      auto hole = imu_without(3.52, 3.68);
      o.imu_hook = [start, hole](double stamp, const Forward& forward) {
        start(stamp, [&](double s) { hole(s, forward); });
      };
    },
    [&](ProbeOdometry& odometry, const ReplayFrameRecord& record) {
      posed |= record.result == ReplayResult::ESTIMATED;
      if (!posed) {
        stored.push_back(odometry.status());
      }
    });
  const auto* first = record_for(run.records, 3.3);
  ASSERT_NE(first, nullptr);
  EXPECT_EQ(first->result, ReplayResult::ESTIMATED);

  ASSERT_GE(statuses.all.size(), 4u);
  for (int i = 0; i < 3; i++) {
    SCOPED_TRACE(i);
    const auto& status = statuses.all[i];
    EXPECT_EQ(status.state, LocalizationState::INITIALIZING);
    EXPECT_NEAR(status.stamp, 3.0 + 0.1 * i, 1e-6);
    EXPECT_EQ(status.frame_id, -1);
    EXPECT_EQ(status.first_pose_wait_drops, i + 1);
    EXPECT_EQ(status.reset_count, 0);
    EXPECT_EQ(status.num_map_factors, 0);
    EXPECT_EQ(status.processing_time, 0.0);
  }
  // The first pose has the usual status
  EXPECT_NEAR(statuses.all[3].stamp, 3.3, 1e-6);
  EXPECT_EQ(statuses.all[3].frame_id, 0);
  EXPECT_GT(statuses.all[3].processing_time, 0.0);
  // One status per pose and per reset after the wait, all with 0
  const auto poses = std::count_if(run.records.begin(), run.records.end(), [](const auto& r) { return r.result == ReplayResult::ESTIMATED; });
  EXPECT_GT(run.records.size(), static_cast<size_t>(poses) + 3u);  // The gap after the first pose dropped frames
  EXPECT_EQ(run.odometry->status().reset_count, 1);
  EXPECT_EQ(statuses.all.size(), static_cast<size_t>(poses) + 3u + 1u);
  for (size_t i = 3; i < statuses.all.size(); i++) {
    EXPECT_EQ(statuses.all[i].first_pose_wait_drops, 0) << i;
  }
  // status() keeps the stamp and the state of before the wait; only the counter is stored
  ASSERT_EQ(stored.size(), 3u);
  for (size_t i = 0; i < stored.size(); i++) {
    EXPECT_EQ(stored[i].stamp, 0.0) << i;
    EXPECT_EQ(stored[i].state, LocalizationState::INITIALIZING) << i;
    EXPECT_EQ(stored[i].frame_id, -1) << i;
    EXPECT_EQ(stored[i].first_pose_wait_drops, static_cast<int>(i) + 1) << i;
  }
}

TEST_F(ReplayRunnerTest, AnExternalResetDuringTheWaitRestartsTheCountOfTheStatus) {
  // The frames at 3.0 and 3.1 s are dropped, reset() is applied at the frame at 3.2 s, which is dropped too
  const auto dataset = make_variant("wait_status_reset", frames_from_three_seconds(*dataset_));
  StatusCapture statuses;
  double stored_stamp = 0.0;
  const auto run = run_probe(
    dataset,
    [](ProbeOdometry& o) { o.imu_hook = imu_starting_at(3.27); },
    [&](ProbeOdometry& odometry, const ReplayFrameRecord& record) {
      if (record.stamp_ns == 3100000000) {
        EXPECT_TRUE(odometry.reset(synthetic_T_world_imu(3.3) * initial_error(), synthetic_v_world_imu(3.3), 3.15));
      } else if (record.stamp_ns == 3200000000) {
        stored_stamp = odometry.status().stamp;
      }
    });
  expect_first_pose_at(run.records, 3.0, 3.3);
  ASSERT_GE(statuses.all.size(), 5u);
  std::vector<int> drops;
  for (size_t i = 0; i < 5; i++) {
    drops.push_back(statuses.all[i].first_pose_wait_drops);
  }
  EXPECT_EQ(drops, (std::vector<int>{1, 2, 0, 1, 0}));  // Two drops, the reset, one drop, the first pose
  EXPECT_NEAR(statuses.all[2].stamp, 3.15, 1e-9);
  EXPECT_EQ(statuses.all[2].reset_count, 1);
  EXPECT_NEAR(statuses.all[3].stamp, 3.2, 1e-6);
  EXPECT_EQ(statuses.all[3].reset_count, 1);
  EXPECT_EQ(statuses.all[3].last_reset_reason, ResetReason::EXTERNAL);
  EXPECT_EQ(statuses.all[4].frame_id, 0);
  EXPECT_EQ(stored_stamp, 3.15);  // Not the stamp of the dropped frame
}

TEST_F(ReplayRunnerTest, ASearchRejectedAfterAWaitAndADropAfterItReportTheState) {
  // The frame at 3.0 s is dropped, the yaw search rejects the pose (50 m off) at the one at 3.1 s, and a hole at 5.0 s
  // drops one more frame: the state stays LOST, and only the dropped frames carry the counter.
  auto params = perturbed_start_params();
  params.init_yaw_search.enabled = true;
  params.init_yaw_search.time_budget = 1e6;
  params.init_T_world_imu.translation().x() += 50.0;
  auto variant = frames_from_three_seconds(*dataset_, 0.1);
  variant.num_frames = 60;
  const auto dataset = make_variant("wait_status_rejected", variant);
  StatusCapture statuses;
  const auto run = run_probe(
    dataset,
    [](ProbeOdometry& o) {
      auto start = imu_starting_at(3.07);
      auto hole = imu_without(5.02, 5.09);
      o.imu_hook = [start, hole](double stamp, const Forward& forward) {
        start(stamp, [&](double s) { hole(s, forward); });
      };
    },
    nullptr,
    ReplayOptions(),
    params);
  ASSERT_EQ(statuses.all.size(), 3u);
  EXPECT_EQ(statuses.all[0].first_pose_wait_drops, 1);
  EXPECT_EQ(statuses.all[0].state, LocalizationState::INITIALIZING);
  EXPECT_EQ(statuses.all[1].first_pose_wait_drops, 0);
  EXPECT_EQ(statuses.all[1].state, LocalizationState::LOST);
  EXPECT_EQ(statuses.all[1].init_search, InitSearchResult::REJECTED);
  EXPECT_EQ(statuses.all[2].first_pose_wait_drops, 2);
  EXPECT_EQ(statuses.all[2].state, LocalizationState::LOST);
  EXPECT_NEAR(statuses.all[2].stamp, 5.0, 1e-6);
}

TEST_F(ReplayRunnerTest, WithoutAnyImuTheFirstFrameStillGetsAPoseAsBefore) {
  // Pins the unchanged behaviour: no history means INCOMPLETE, which is not a gap. The first frame has a pose, the next
  // ones are dropped for the missing IMU data and the odometry goes LOST once the hold exceeds imu_gap_reset_max.
  const auto dataset = make_variant("leading_frames_no_imu", frames_from_three_seconds(*dataset_));
  const auto run = run_probe(dataset, [](ProbeOdometry& o) { o.imu_hook = [](double, const Forward&) {}; });
  const auto* first = record_for(run.records, 3.0);
  ASSERT_NE(first, nullptr);
  EXPECT_EQ(first->result, ReplayResult::ESTIMATED);
  EXPECT_EQ(run.odometry->first_pose_imu_drops(), 0u);
  EXPECT_GT(run.odometry->incomplete_drops(), 0u);
  EXPECT_EQ(run.records.back().state, LocalizationState::LOST);
  EXPECT_EQ(run.records.back().result, ReplayResult::DROPPED);
}

TEST_F(ReplayRunnerTest, WithTheImuGapPolicyOffALeadingFrameStillGetsAPose) {
  // Pins the unchanged behaviour of on_imu_gap: off: no history is kept and no frame is dropped for the IMU
  auto params = perturbed_start_params();
  params.on_imu_gap = "off";
  const auto dataset = make_variant("leading_frames_off", frames_from_three_seconds(*dataset_));
  const auto run = run_probe(dataset, [](ProbeOdometry& o) { o.imu_hook = imu_starting_at(3.07); }, nullptr, ReplayOptions(), params);
  for (const auto& record : run.records) {
    EXPECT_EQ(record.result, ReplayResult::ESTIMATED) << record.stamp_ns;
  }
  EXPECT_EQ(run.odometry->first_pose_imu_drops(), 0u);
  EXPECT_EQ(run.odometry->status().reset_count, 0);
  EXPECT_EQ(run.odometry->imu_stamp_history_size(), 0u);
}

TEST_F(ReplayRunnerTest, TheRunnerSkipsLeadingFramesItselfAndTheNewDropNeverFiresOnReplayInput) {
  // The runner skips a frame older than the first sample before the module sees it, and lets through only frames with a
  // sample at or before the stamp and no gap up to the scan end, so the module's check cannot fire.
  const auto run_counting = [&](const ReplayDataset& dataset, ReplayOptions options, Records& records, ReplaySummary& summary) {
    glim::CloudPreprocessor preprocessor;
    OdometryEstimationLocalizationCPU odometry(perturbed_start_params(), *map_);
    options.on_imu_gap = ReplayOptions::OnImuGap::RESET;
    ReplayRunner runner(dataset, odometry, preprocessor, options);
    summary = runner.run([&](const ReplayFrameRecord& record) { records.push_back(record); });
    return odometry.first_pose_imu_drops();
  };
  {
    SCOPED_TRACE("stock dataset");
    ReplayOptions options;
    options.max_frames = 12;
    Records records;
    ReplaySummary summary;
    EXPECT_EQ(run_counting(*dataset_, options, records, summary), 0u);
    ASSERT_EQ(records.size(), 12u);
    for (const auto& record : records) {
      EXPECT_EQ(record.result, ReplayResult::ESTIMATED) << record.stamp_ns;
    }
  }
  {
    SCOPED_TRACE("leading frames");
    Variant variant = frames_from_three_seconds(*dataset_);
    variant.keep_imu = [](const ReplayImu& imu) { return imu.stamp_ns >= 3070000000; };
    const auto dataset = make_variant("leading_frames_runner", variant);
    Records records;
    ReplaySummary summary;
    EXPECT_EQ(run_counting(dataset, ReplayOptions(), records, summary), 0u);
    ASSERT_EQ(records.size(), 10u);
    EXPECT_EQ(records.front().result, ReplayResult::SKIPPED_NO_IMU);
    for (size_t k = 1; k < records.size(); k++) {
      EXPECT_EQ(records[k].result, ReplayResult::ESTIMATED) << records[k].stamp_ns;
      EXPECT_EQ(records[k].reset_count, 0);
    }
    EXPECT_EQ(summary.frames_by_result.at("skipped_no_imu"), 1);
  }
}

namespace {

constexpr unsigned kRandomStreams = 100;

/// Whether a frame's interval (the previous pose, this pose) overlaps the open hole (from, to) while no reset separates them
void expect_no_pose_across(const Records& records, double from, double to) {
  std::optional<double> previous;
  int previous_resets = -1;
  for (const auto& record : records) {
    if (record.result != ReplayResult::ESTIMATED) {
      continue;
    }
    const double t = record.stamp_ns * 1e-9;
    if (previous && record.reset_count == previous_resets) {
      EXPECT_FALSE(*previous < to - 1e-6 && t > from + 1e-6) << "a pose at " << t << " integrates from " << *previous << " across the hole " << from << " to " << to;
    }
    previous = t;
    previous_resets = record.reset_count;
  }
}

}  // namespace

void ReplayRunnerTest::check_gap_case(double scan, int64_t from, int64_t to) {
  Variant variant;
  variant.scan_span = scan;
  variant.num_frames = 51;  // Up to 5.0 s: the longest hole (from 4.09 s) is over by 4.6 s, the recovery two frames later
  variant.keep_frame = [](size_t i) { return dataset_->frames()[i].stamp_ns >= 3800000000; };
  variant.keep_imu = imu_hole(from, to).keep_imu;
  const auto dataset = make_variant("gap_phase", variant);
  const bool over = to - from > 500000000;

  ReplayOptions runner_options = init_stamp_options(3.8);  // The first pose at 3.8 s, the last pose before the hole at 3.9 s
  runner_options.on_imu_gap = ReplayOptions::OnImuGap::RESET;
  glim::CloudPreprocessor preprocessor;
  OdometryEstimationLocalizationCPU odometry(perturbed_start_params(), *map_);
  ReplayRunner runner(dataset, odometry, preprocessor, runner_options);
  Records runner_records;
  bool exits_3 = false;
  try {
    runner.run([&](const ReplayFrameRecord& record) { runner_records.push_back(record); });
  } catch (const InvalidDatasetError&) {
    exits_3 = true;
  }

  const auto module = run_probe(dataset, [](ProbeOdometry&) {}, nullptr, init_stamp_options(3.8));  // The runner lets the gap through: the module decides
  const bool lost = module.records.back().state == LocalizationState::LOST;
  EXPECT_EQ(exits_3, over);
  EXPECT_EQ(lost, over);
  expect_no_pose_across(runner_records, from * 1e-9, to * 1e-9);
  expect_no_pose_across(module.records, from * 1e-9, to * 1e-9);
  EXPECT_LE(module.odometry->max_hold, 0.05 + 1e-6);  // What upstream integrated across, from its real queue
  EXPECT_EQ(module.odometry->hold_check_trips(), 0u);
  EXPECT_EQ(module.odometry->uncovered_integrations, 0);
  if (over) {
    EXPECT_EQ(module.records.back().reset_count, 1);  // Only the initial pose: it never resets itself
    EXPECT_NE(module.records.back().result, ReplayResult::ESTIMATED);
  } else {
    EXPECT_EQ(module.records.back().result, ReplayResult::ESTIMATED);
    EXPECT_EQ(module.records.back().reset_count, 2);  // The initial pose, then one self-reset
    EXPECT_EQ(module.odometry->status().last_reset_reason, ResetReason::IMU_GAP);
    EXPECT_EQ(runner_records.back().reset_count, 2);
  }
}

/// The gap phase sweep, one case per (scan span in s, gap in ms): ctest runs each case as its own process, so the sweep spreads over the jobs
class ReplayRunnerGapPhaseTest : public ReplayRunnerTest, public testing::WithParamInterface<std::tuple<double, int>> {};

TEST_P(ReplayRunnerGapPhaseTest, AGapAtAnyPhaseAgainstTheFramesGetsTheSameVerdictFromTheRunnerAndTheModule) {
  // Single gaps at 5 of the 10 phases against the 10 Hz frames (even ones: the failing band of the trimmed-history regression is 3 phases wide), scan 0 and
  // 0.09 s: up to the limit the odometry resets itself and tracks, above it the runner exits 3 and the module goes LOST
  const auto [scan, gap_ms] = GetParam();
  const auto begin = std::chrono::steady_clock::now();
  for (int phase = 0; phase < 10; phase += 2) {
    SCOPED_TRACE("scan " + std::to_string(scan) + " gap " + std::to_string(gap_ms) + " ms phase " + std::to_string(phase));
    const int64_t from = 4000000000 + phase * 10000000LL;
    check_gap_case(scan, from, from + gap_ms * 1000000LL);
  }
  const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count();
  std::cout << "gap phase sweep, scan " << scan << " s, gap " << gap_ms << " ms: " << seconds << " s" << std::endl;
}

INSTANTIATE_TEST_SUITE_P(
  ScanAndGap,
  ReplayRunnerGapPhaseTest,
  testing::Combine(testing::Values(0.0, 0.09), testing::Values(300, 350, 400, 450, 490, 510)),
  [](const testing::TestParamInfo<std::tuple<double, int>>& info) {
    return "scan" + std::to_string(static_cast<int>(std::lround(std::get<0>(info.param) * 1000.0))) + "ms_gap" + std::to_string(std::get<1>(info.param)) + "ms";
  });

TEST_F(ReplayRunnerTest, AHoleFrom395To444SecondsWithScanZeroSelfResetsOnceAndExitsZero) {
  // Trimmed-history regression: the last pose is at 3.9 s, the hole is 0.49 s and does not start on a frame
  check_gap_case(0.0, 3950000000, 4440000000);
}

TEST_F(ReplayRunnerTest, AnExternalResetThenAnOlderFrameIsNotIntegratedAcrossTheConsumedData) {
  // Frames up to 4.9 s are processed. reset(min_stamp = t) then comes with a frame at t < 4.9 s (the frame clock stepped back), and the
  // frame at 5.1 s follows. Upstream has consumed the IMU up to 4.9 s, so a pose at t would be followed by a hold from t.
  Variant variant;
  variant.num_frames = 56;
  variant.keep_frame = [](size_t i) { return dataset_->frames()[i].stamp_ns >= 3800000000; };
  const auto dataset = make_variant("reset_then_older_frame", variant);
  for (const double age : {0.0, 0.02, 0.10, 0.50, 2.00}) {  // 0: the frame repeats the stamp of the newest one
    SCOPED_TRACE(age);
    const double t = 4.9 - age;
    auto reset_done = std::make_shared<bool>(false);
    auto previous = std::make_shared<double>(0.0);
    const auto run = run_probe(
      dataset,
      [&](ProbeOdometry& o) {
        o.frame_hook = [t, age, previous](const glim::PreprocessedFrame::Ptr& frame) {
          if (frame->stamp > 4.95 && frame->stamp < 5.05) {  // The frame at 5.0 s arrives as an older one
            frame->stamp = age == 0.0 ? *previous : t;
            frame->scan_end_time = frame->stamp;
          } else {
            *previous = frame->stamp;
          }
        };
      },
      [&](ProbeOdometry& odometry, const ReplayFrameRecord& record) {
        if (!*reset_done && record.stamp_ns == 4900000000) {
          *reset_done = odometry.reset(synthetic_T_world_imu(t) * initial_error(), synthetic_v_world_imu(t), t);
        }
      },
      init_stamp_options(3.8));
    ASSERT_TRUE(*reset_done);
    EXPECT_LE(run.odometry->max_hold, 0.05 + 1e-6);
    EXPECT_EQ(run.odometry->hold_check_trips(), 0u);
    EXPECT_EQ(run.odometry->uncovered_integrations, 0);
    for (const auto& record : run.records) {
      if (record.stamp_ns == 5000000000) {
        EXPECT_NE(record.result, ReplayResult::ESTIMATED) << "a pose at the older frame";
      }
      if (record.stamp_ns == 5100000000) {
        EXPECT_EQ(record.result, ReplayResult::ESTIMATED);  // The first pose after the reset
        EXPECT_EQ(record.reset_count, 2);  // The initial pose, then the reset
      }
      if (record.stamp_ns >= 5100000000) {
        EXPECT_NE(record.state, LocalizationState::LOST) << record.stamp_ns;
      }
    }
    EXPECT_EQ(run.records.back().result, ReplayResult::ESTIMATED);
    EXPECT_EQ(run.odometry->status().reset_count, 2);
  }
}

void ReplayRunnerTest::check_two_backward_steps(bool through_min_stamp, double t) {
  // Frames up to 4.9 s; the frame at 5.0 s arrives as an old one (through LOST: 2.0 s, through min_stamp: 2.5 s, below the initial
  // min_stamp 3.0 s), reset(min_stamp = t) follows, the frame at 5.1 s arrives as t, and the frame at 5.3 s is a normal one
  const double first_stamp = through_min_stamp ? 3.0 : 1.0;
  const double old_stamp = through_min_stamp ? 2.5 : 2.0;
  Variant variant;
  variant.num_frames = 56;
  variant.keep_frame = [first_stamp](size_t i) {
    const int64_t ns = dataset_->frames()[i].stamp_ns;
    return ns >= static_cast<int64_t>(first_stamp * 1e9) && ns != 5200000000;
  };
  const auto dataset = make_variant("two_backward_steps", variant);
  auto reset_done = std::make_shared<bool>(false);
  const auto run = run_probe(
    dataset,
    [&](ProbeOdometry& o) {
      o.frame_hook = [=](const glim::PreprocessedFrame::Ptr& frame) {
        if (std::abs(frame->stamp - 5.0) < 1e-6 || std::abs(frame->stamp - 5.1) < 1e-6) {
          frame->stamp = std::abs(frame->stamp - 5.0) < 1e-6 ? old_stamp : t;
          frame->scan_end_time = frame->stamp;
        }
      };
    },
    [&](ProbeOdometry& odometry, const ReplayFrameRecord& record) {
      if (!*reset_done && record.stamp_ns == 5000000000) {
        *reset_done = odometry.reset(synthetic_T_world_imu(t) * initial_error(), synthetic_v_world_imu(t), t);
      }
    },
    init_stamp_options(first_stamp));
  ASSERT_TRUE(*reset_done);
  EXPECT_LE(run.odometry->max_hold, 0.05 + 1e-6);
  EXPECT_EQ(run.odometry->hold_check_trips(), 0u);
  EXPECT_EQ(run.odometry->uncovered_integrations, 0);
  for (const auto& record : run.records) {
    if (record.stamp_ns == 5100000000) {
      EXPECT_NE(record.result, ReplayResult::ESTIMATED) << "a pose at the older frame";
    }
    if (record.stamp_ns == 5300000000) {
      EXPECT_EQ(record.result, ReplayResult::ESTIMATED);  // The first pose after the reset
      EXPECT_EQ(record.reset_count, 2);                   // The initial pose, then the reset
    }
    if (record.stamp_ns >= 5300000000) {
      EXPECT_NE(record.state, LocalizationState::LOST) << record.stamp_ns;
    }
  }
}

TEST_F(ReplayRunnerTest, TwoBackwardFrameStepsThroughLostWithAResetBetweenAreNotIntegratedAcrossTheHole) {
  for (const double t : {4.8, 4.4, 3.0}) {
    SCOPED_TRACE(t);
    check_two_backward_steps(false, t);
  }
}

TEST_F(ReplayRunnerTest, TwoBackwardFrameStepsThroughMinStampWithAResetBetweenAreNotIntegratedAcrossTheHole) {
  for (const double t : {4.8, 4.4, 3.6}) {
    SCOPED_TRACE(t);
    check_two_backward_steps(true, t);
  }
}

TEST_F(ReplayRunnerTest, AnExternalResetIntoThePastNeedsNoOlderFrameAndStillGivesAPose) {
  // Control: reset(min_stamp) in the past, and only newer frames follow: the next frame is the first pose
  const auto dataset = make_variant("reset_into_the_past", Variant());
  auto reset_done = std::make_shared<bool>(false);
  const auto run = run_probe(
    dataset,
    [](ProbeOdometry&) {},
    [&](ProbeOdometry& odometry, const ReplayFrameRecord& record) {
      if (!*reset_done && record.stamp_ns == 4900000000) {
        *reset_done = odometry.reset(synthetic_T_world_imu(5.0) * initial_error(), synthetic_v_world_imu(5.0), 4.0);
      }
    });
  ASSERT_TRUE(*reset_done);
  for (const auto& record : run.records) {
    if (record.stamp_ns >= 5000000000) {
      EXPECT_EQ(record.result, ReplayResult::ESTIMATED) << record.stamp_ns;
      EXPECT_EQ(record.reset_count, 1);
    }
  }
  EXPECT_LE(run.odometry->max_hold, 0.05 + 1e-6);
  EXPECT_EQ(run.odometry->hold_check_trips(), 0u);
  EXPECT_EQ(run.odometry->uncovered_integrations, 0);
}

TEST_F(ReplayRunnerTest, BothClocksStepBackThenAnExternalResetRecovers) {
  // Control: the IMU and the frame clock both go back 100 s while reset() is already queued. The frames after the step are older than the
  // newest one seen, until the IMU fault restarts the epoch
  const auto dataset = make_variant("both_clocks_back", Variant());
  auto reset_done = std::make_shared<bool>(false);
  const auto run = run_probe(
    dataset,
    [](ProbeOdometry& o) {
      o.imu_hook = [](double stamp, const Forward& forward) { forward(stamp >= 4.05 ? stamp - 100.0 : stamp); };
      o.frame_hook = [](const glim::PreprocessedFrame::Ptr& frame) {
        if (frame->stamp > 4.05) {
          frame->stamp -= 100.0;
          frame->scan_end_time -= 100.0;
        }
      };
    },
    [&](ProbeOdometry& odometry, const ReplayFrameRecord& record) {
      if (!*reset_done && record.stamp_ns == 4000000000) {
        *reset_done = odometry.reset(synthetic_T_world_imu(4.1) * initial_error(), synthetic_v_world_imu(4.1), -96.0);
      }
    });
  ASSERT_TRUE(*reset_done);
  EXPECT_EQ(run.records.back().result, ReplayResult::ESTIMATED);
  EXPECT_NE(run.records.back().state, LocalizationState::LOST);
  EXPECT_EQ(run.records.back().reset_count, 1);
  EXPECT_LE(run.odometry->max_hold, 0.05 + 1e-6);
  EXPECT_EQ(run.odometry->hold_check_trips(), 0u);
  EXPECT_EQ(run.odometry->uncovered_integrations, 0);
}

/// The random streams, split into kRandomStreamChunks cases so that ctest spreads them over its jobs. Case k runs the seeds s with
/// s % kRandomStreamChunks == k, so every seed from 1 to kRandomStreams runs exactly once.
constexpr unsigned kRandomStreamChunks = 10;
static_assert(kRandomStreams % kRandomStreamChunks == 0, "every case runs the same number of seeds");
/// Seeds above this always replay twice, so every case has streams that can take the two-old-frames path (they take it when
/// the reset and the second replay also happen, which the seed decides). Each case must have at least
/// kMinTwoOldFramesPerCase of them, or its two-old-frames check could fail for reasons unrelated to the code under test.
constexpr unsigned kForcedReplaySeedsAbove = 60;
constexpr unsigned kMinTwoOldFramesPerCase = 2;
static_assert((kRandomStreams - kForcedReplaySeedsAbove) / kRandomStreamChunks >= kMinTwoOldFramesPerCase,
              "every case has enough seeds that force two replays");

ReplayRunnerTest::RandomStream ReplayRunnerTest::run_random_stream(const ReplayDataset& dataset, unsigned seed, const OdometryEstimationLocalizationCPU::Params& params) {
  std::mt19937 rng(seed);
  const auto uniform = [&](double lo, double hi) { return std::uniform_real_distribution<double>(lo, hi)(rng); };
  const int holes = static_cast<int>(rng() % 3);
  std::vector<std::pair<double, double>> hole_list;
  for (int h = 0; h < holes; h++) {
    const double from = uniform(4.0, 4.6);
    hole_list.emplace_back(from, from + uniform(0.02, 0.45));
  }
  const bool do_reset = rng() % 2 == 0;
  const double reset_at = std::floor(uniform(4.0, 4.7) * 10.0) / 10.0;
  const double min_stamp = reset_at - uniform(0.0, 1.0);
  const bool replay = rng() % 2 == 0 || seed > kForcedReplaySeedsAbove;
  const double replay_at = std::floor(uniform(4.1, 4.9) * 10.0) / 10.0;
  const double age = uniform(0.02, 0.8);
  // Drawn last, so the streams above keep their values: a second old frame after the first, with a reset between the two
  const bool replay_twice = replay && (rng() % 2 == 0 || seed > kForcedReplaySeedsAbove);
  const double replay2_at = replay_at + 0.1 * static_cast<double>(1 + rng() % 3);
  const double age2 = uniform(0.02, 2.0);
  const double mid_min_stamp = replay_at + 0.1 - uniform(0.0, 2.0);
  auto mid_reset_done = std::make_shared<bool>(false);
  auto second_replayed = std::make_shared<bool>(false);
  auto reset_done = std::make_shared<bool>(false);
  auto run = run_probe(
    dataset,
    [&](ProbeOdometry& o) {
      o.imu_hook = [hole_list](double stamp, const Forward& forward) {
        for (const auto& hole : hole_list) {
          if (stamp > hole.first + 1e-9 && stamp < hole.second - 1e-9) {
            return;
          }
        }
        forward(stamp);
      };
      o.frame_hook = [=](const glim::PreprocessedFrame::Ptr& frame) {
        if (replay && std::abs(frame->stamp - replay_at) < 1e-6) {
          frame->stamp -= age;
          frame->scan_end_time = frame->stamp;
        } else if (replay_twice && std::abs(frame->stamp - replay2_at) < 1e-6) {
          frame->stamp -= age2;
          frame->scan_end_time = frame->stamp;
          *second_replayed = true;
        }
      };
    },
    [&](ProbeOdometry& odometry, const ReplayFrameRecord& record) {
      if (replay_twice && !*mid_reset_done && record.stamp_ns * 1e-9 > replay_at - 1e-6) {
        *mid_reset_done = odometry.reset(synthetic_T_world_imu(replay_at + 0.1) * initial_error(), synthetic_v_world_imu(replay_at + 0.1), mid_min_stamp);
      }
      if (do_reset && !*reset_done && record.stamp_ns * 1e-9 > reset_at - 1e-6) {
        *reset_done = odometry.reset(synthetic_T_world_imu(reset_at + 0.1) * initial_error(), synthetic_v_world_imu(reset_at + 0.1), min_stamp);
      }
    },
    init_stamp_options(3.8),
    params);
  const bool two_old_frames = replay_twice && *mid_reset_done && *second_replayed;
  return {std::move(run), two_old_frames};
}

class ReplayRunnerRandomStreamsTest : public ReplayRunnerTest, public testing::WithParamInterface<unsigned> {};

TEST_P(ReplayRunnerRandomStreamsTest, RandomGapsResetsAndReplayedFramesNeverMakeUpstreamHoldAcrossAGap) {
  // Seeded streams: legal IMU holes, reset() with min_stamp in the past, frames replayed from the past (one, or two with a reset between them). Whatever happens (LOST, resets,
  // dropped frames), no published pose may have integrated a hold above max_imu_gap, measured on upstream's real queue
  const unsigned chunk = GetParam();
  Variant variant;
  variant.num_frames = 51;
  variant.keep_frame = [](size_t i) { return dataset_->frames()[i].stamp_ns >= 3800000000; };
  const auto dataset = make_variant("random_streams", variant);
  const auto begin = std::chrono::steady_clock::now();
  int streams = 0;
  int two_old_frames = 0;
  int covered = 0;
  int uncovered = 0;
  double max_uncovered = 0.0;
  std::vector<double> boundary;
  std::vector<double> uncovered_boundary;
  for (unsigned seed = chunk == 0 ? kRandomStreamChunks : chunk; seed <= kRandomStreams; seed += kRandomStreamChunks) {
    const auto stream = run_random_stream(dataset, seed, perturbed_start_params());
    const auto& run = stream.run;
    EXPECT_LE(run.odometry->max_hold, 0.05 + 1e-6) << "seed " << seed;
    EXPECT_LE(run.odometry->max_uncovered_hold, 0.05 + 1e-6) << "seed " << seed;  // An INCOMPLETE frame gets the hold check too
    EXPECT_EQ(run.odometry->hold_check_trips(), 0u) << "seed " << seed;
    EXPECT_TRUE(queue_and_history_agree(*run.odometry)) << "seed " << seed;
    streams++;
    covered += run.odometry->covered_integrations;
    uncovered += run.odometry->uncovered_integrations;
    max_uncovered = std::max(max_uncovered, run.odometry->max_uncovered_hold);
    boundary.insert(boundary.end(), run.odometry->boundary_holds.begin(), run.odometry->boundary_holds.end());
    uncovered_boundary.insert(uncovered_boundary.end(), run.odometry->uncovered_boundary_holds.begin(), run.odometry->uncovered_boundary_holds.end());
    two_old_frames += stream.two_old_frames ? 1 : 0;
  }
  const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count();
  // Per case, so that the whole sweep still has at least 20 streams on the two-old-frames path and 3 covered integrations per stream
  EXPECT_EQ(streams, static_cast<int>(kRandomStreams / kRandomStreamChunks));
  EXPECT_GE(two_old_frames, static_cast<int>(kMinTwoOldFramesPerCase)) << "streams that took the two-old-frames path";
  EXPECT_GE(covered, 3 * streams) << "covered integrations: the oracle must not be vacuous";
  EXPECT_LE(max_uncovered, 0.05 + 1e-6);
  std::cout << "covered integrations: " << covered << ", uncovered (INCOMPLETE tail): " << uncovered << ", longest uncovered hold " << max_uncovered << " s" << std::endl;
  std::cout << std::setprecision(17);
  for (const double hold : boundary) {
    std::cout << "boundary hold (covered) " << hold << std::endl;
  }
  for (const double hold : uncovered_boundary) {
    std::cout << "boundary hold (uncovered) " << hold << std::endl;
  }
  std::cout << std::setprecision(6) << "two old frames: " << two_old_frames << ", random streams: " << streams << " in " << seconds << " s" << std::endl;
}

TEST_P(ReplayRunnerRandomStreamsTest, EveryFrameTheStreamModelFlagsFallsInExactlyOneClass) {
  // Item 5 of the plan on #8. The module's gap policy is off, so upstream integrates across the holes of the same seeded streams;
  // the stream model (ProbeOdometry::classes) lists the frames it expects a hold above max_imu_gap for and sorts them into C1 to C6.
  const unsigned chunk = GetParam();
  Variant variant;
  variant.num_frames = 51;
  variant.keep_frame = [](size_t i) { return dataset_->frames()[i].stamp_ns >= 3800000000; };
  const auto dataset = make_variant("random_streams_classes", variant);
  auto params = perturbed_start_params();
  params.on_imu_gap = "off";
  const auto begin = std::chrono::steady_clock::now();
  int streams = 0;
  int total_t[4] = {};
  int total_stepped_back = 0;
  ProbeOdometry::HoldClasses total;
  for (unsigned seed = chunk == 0 ? kRandomStreamChunks : chunk; seed <= kRandomStreams; seed += kRandomStreamChunks) {
    const auto stream = run_random_stream(dataset, seed, params);
    const auto& classes = stream.run.odometry->classes;
    int sum = 0;
    for (int k = 1; k <= 6; k++) {
      sum += classes.c[k];
      total.c[k] += classes.c[k];
    }
    EXPECT_EQ(sum + classes.c6a, classes.h) << "seed " << seed << ": every frame of H is in exactly one class";
    // Pass line of the rule (C6a, posted on #8): every frame of H in exactly one class and C6 == 0. The check of the C6 form and the two
    // checks against the probe oracle below guard the classifier's own consistency only: the probe oracle and the classes read one hold
    // measure, so they hold by construction and do not detect a fault in the module or in the oracle.
    EXPECT_EQ(classes.c[6], 0) << "seed " << seed << ": a C6 frame, first at " << classes.first_c6;
    EXPECT_EQ(classes.c[6], classes.c6_without_prior_pose) << "seed " << seed << ": a C6 frame not of the no-prior-pose form, first at " << classes.first_c6;
    total.c6_without_prior_pose += classes.c6_without_prior_pose;
    EXPECT_EQ(classes.c6a_of_form, classes.c6a) << "seed " << seed << ": a C6a frame not of the rule's form (a pose, no last pose, reset_count unchanged)";
    total.c6a += classes.c6a;
    for (const double s : classes.c6a_stamps) {
      std::cout << "C6a frame: seed " << seed << " stamp " << std::setprecision(9) << s << std::endl;
    }
    EXPECT_EQ(stream.run.odometry->hold_check_trips(), 0u) << "seed " << seed;  // Nothing is checked with the policy off
    // The classes agree with the probe oracle's own count: every integration above the limit that it recorded is in C5 (covered) or C4
    // (uncovered), or the stream model did not flag the frame (outside_h)
    EXPECT_EQ(classes.c[5] + classes.outside_h_covered, classes.oracle_flags_covered) << "seed " << seed;
    EXPECT_EQ(classes.c[4] + classes.outside_h_uncovered, classes.oracle_flags_uncovered) << "seed " << seed;
    total.outside_h_covered += classes.outside_h_covered;
    total.outside_h_uncovered += classes.outside_h_uncovered;
    // Pass line of the rule "outside-H trace" (posted on #8): every frame the oracle flags and the stream model does not is in exactly one of T1, T2, T3, and T3 = 0
    int t_count[4] = {};
    for (const auto& f : stream.run.odometry->outside_h_frames) {
      t_count[f.t]++;
      std::cout << "OUTSIDE-H seed " << seed << " stamp " << std::setprecision(9) << f.stamp << " class T" << f.t << " reference " << f.reference << " model reference "
                << (f.model_reference ? std::to_string(*f.model_reference) : std::string("none")) << " hold " << f.hold << " model hold " << f.model_hold << " covered " << f.covered
                << " interval (" << f.a << ", " << f.b << ") reference stepped back "
                << (f.stepped_back ? (*f.stepped_back ? "yes" : "no") : "unknown") << std::endl;
      total_stepped_back += f.stepped_back.value_or(false) ? 1 : 0;
    }
    EXPECT_EQ(t_count[1] + t_count[2] + t_count[3], classes.outside_h_covered + classes.outside_h_uncovered) << "seed " << seed << ": every frame outside H is in exactly one class";
    EXPECT_EQ(t_count[3], 0) << "seed " << seed << ": a T3 frame";
    total_t[1] += t_count[1];
    total_t[2] += t_count[2];
    total_t[3] += t_count[3];
    if (total.first_c6.empty()) {
      total.first_c6 = classes.first_c6;
    }
    total.frames += classes.frames;
    total.h += classes.h;
    streams++;
  }
  const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count();
  EXPECT_EQ(streams, static_cast<int>(kRandomStreams / kRandomStreamChunks));
  EXPECT_GT(total.h, 0) << "the stream model flagged nothing: the classes would be vacuous";
  std::cout << "CLASSES chunk " << chunk << ": streams " << streams << " frames " << total.frames << " H " << total.h << " C1 " << total.c[1] << " C2 " << total.c[2] << " C3 "
            << total.c[3] << " C4 " << total.c[4] << " C5 " << total.c[5] << " C6a " << total.c6a << " C6 " << total.c[6] << " outside H (covered/uncovered) " << total.outside_h_covered << "/" << total.outside_h_uncovered << " (C6 of which no prior pose " << total.c6_without_prior_pose << ", first: " << total.first_c6 << ") in " << std::setprecision(6) << seconds << " s" << std::endl;
  std::cout << "OUTSIDE-H chunk " << chunk << ": T1 " << total_t[1] << " T2 " << total_t[2] << " T3 " << total_t[3] << " (reference stepped back in " << total_stepped_back << ")" << std::endl;
}

INSTANTIATE_TEST_SUITE_P(Seeds, ReplayRunnerRandomStreamsTest, testing::Range(0u, kRandomStreamChunks), [](const testing::TestParamInfo<unsigned>& info) {
  return "seed_mod" + std::to_string(kRandomStreamChunks) + "_" + std::to_string(info.param);
});

TEST(LongestImuHold, MeasuresTheLargestIntervalUpstreamIntegratesAcross) {
  struct Case {
    const char* name;
    std::vector<double> samples;
    double last;
    double frame;
    double expected;
  };
  const std::vector<Case> cases = {
    {"clean stream", {0.02, 0.04, 0.06, 0.08, 0.10}, 0.0, 0.10, 0.02},
    {"leading hold: first sample late", {0.30, 0.32, 0.34}, 0.0, 0.34, 0.30},
    {"hole behind the front", {0.02, 0.04, 0.54, 0.56}, 0.0, 0.56, 0.50},
    {"tail: last sample far before the frame", {0.02, 0.04, 0.06}, 0.0, 0.40, 0.34},
    {"samples at or before the last pose are skipped", {-1.0, -0.5, 0.0, 0.02, 0.04}, 0.0, 0.04, 0.02},
    {"a hole before the last pose does not count", {0.10, 0.60, 0.62, 0.64}, 0.60, 0.64, 0.02},
    {"samples after the frame are not used", {0.02, 0.04, 0.90}, 0.0, 0.05, 0.02},
    {"no sample in range", {-1.0, 0.0}, 0.0, 0.30, 0.30},
    {"empty queue", {}, 1.0, 1.25, 0.25},
  };
  for (const auto& c : cases) {
    SCOPED_TRACE(c.name);
    const double hold = longest_imu_hold(c.samples.size(), [&](size_t k) { return c.samples[k]; }, c.last, c.frame);
    EXPECT_NEAR(hold, c.expected, 1e-9);
  }
}

TEST_F(ReplayRunnerTest, ANonIncreasingFrameStampGoesLostInsteadOfSelfResetting) {
  // One frame repeats the stamp of the frame before it (the frame clock stalled or stepped back). In the second case an IMU hole is open
  // at that moment, so a self-reset would extrapolate the pose by v * dt with dt = 0 (or < 0 for a step back)
  for (const bool with_hole : {false, true}) {
    SCOPED_TRACE(with_hole);
    const auto dataset = make_variant("frame_clock_step", with_hole ? imu_hole(4000000000, 4200000000) : Variant());
    const double from = with_hole ? 4.15 : 4.5;
    auto previous = std::make_shared<double>(0.0);
    auto done = std::make_shared<bool>(false);
    const auto run = run_probe(dataset, [&](ProbeOdometry& o) {
      o.frame_hook = [from, previous, done](const glim::PreprocessedFrame::Ptr& frame) {
        if (!*done && frame->stamp > from) {
          *done = true;
          frame->stamp = *previous;
          frame->scan_end_time = *previous;
        }
        *previous = frame->stamp;
      };
    });
    expect_fails_closed(run.records, run.summary, *run.odometry);
  }
}

TEST_F(ReplayRunnerTest, AForwardJumpThroughTheAsyncWrapperFailsClosed) {
  // AsyncOdometryEstimation releases a frame as soon as the last inserted stamp passes its end, so a jumped stamp releases every queued frame
  auto odometry = std::make_shared<ProbeOdometry>(perturbed_start_params(), *map_);
  glim::AsyncOdometryEstimation async(odometry, true);
  glim::CloudPreprocessor preprocessor;
  const auto& imu = dataset_->imu();
  size_t fed = 0;
  bool jumped = false;
  for (size_t index = 0; index < dataset_->frames().size(); index++) {
    const auto frame = preprocessor.preprocess(dataset_->load_cloud(index));
    size_t target = 0;
    while (target < imu.size() && imu[target].stamp_ns * 1e-9 <= frame->scan_end_time) {
      target++;
    }
    target = std::min(target + 1, imu.size());
    for (; fed < target; fed++) {
      double stamp = imu[fed].stamp_ns * 1e-9;
      if (!jumped && stamp >= 4.0) {
        jumped = true;
        stamp += 1000.0;
      }
      async.insert_imu(stamp, imu[fed].acc, imu[fed].gyro);
    }
    async.insert_frame(frame);
  }
  async.join();
  std::vector<glim::EstimationFrame::ConstPtr> results, marginalized;
  async.get_results(results, marginalized);

  EXPECT_EQ(odometry->status().state, LocalizationState::LOST);
  EXPECT_EQ(odometry->status().reset_count, 0);
  for (const auto& result : results) {
    if (result) {
      EXPECT_LE(result->stamp, 4.0 + 1e-6) << "a pose was published after the jump";
    }
  }
  EXPECT_TRUE(queue_and_history_agree(*odometry));
}

TEST_F(ReplayRunnerTest, AForwardJumpThroughTheAsyncWrapperIntegratesNoHoldAndGoesLostWithinTheResetLimit) {
  // Item 4 of the plan on #8: the wrapper releases every queued frame when the jumped stamp passes their scan ends. (a) No pose is integrated
  // across a hold above max_imu_gap, covered or not (the probe oracle); (b) the state is LOST within imu_gap_reset_max + 2 frame periods of
  // frame time after the jump; (c) the hold check never trips (the jump is caught by the stamp gate, not by an internal disagreement).
  auto odometry = std::make_shared<ProbeOdometry>(perturbed_start_params(), *map_);
  glim::AsyncOdometryEstimation async(odometry, true);
  glim::CloudPreprocessor preprocessor;
  const auto& imu = dataset_->imu();
  size_t fed = 0;
  std::optional<double> jump_stamp;
  for (size_t index = 0; index < dataset_->frames().size(); index++) {
    const auto frame = preprocessor.preprocess(dataset_->load_cloud(index));
    size_t target = 0;
    while (target < imu.size() && imu[target].stamp_ns * 1e-9 <= frame->scan_end_time) {
      target++;
    }
    target = std::min(target + 1, imu.size());
    for (; fed < target; fed++) {
      double stamp = imu[fed].stamp_ns * 1e-9;
      if (!jump_stamp && stamp >= 4.0) {
        jump_stamp = stamp;
        stamp += 1000.0;
      }
      async.insert_imu(stamp, imu[fed].acc, imu[fed].gyro);
    }
    async.insert_frame(frame);
  }
  async.join();
  std::vector<glim::EstimationFrame::ConstPtr> results, marginalized;
  async.get_results(results, marginalized);
  ASSERT_TRUE(jump_stamp.has_value());

  EXPECT_LE(odometry->max_hold, 0.05 + 1e-6);  // (a)
  EXPECT_LE(odometry->max_uncovered_hold, 0.05 + 1e-6);
  for (const auto& result : results) {
    if (result) {
      EXPECT_LE(result->stamp, *jump_stamp + 1e-6) << "a pose was published after the jump";
    }
  }
  const double frame_period = (dataset_->frames()[1].stamp_ns - dataset_->frames()[0].stamp_ns) * 1e-9;
  EXPECT_EQ(odometry->status().state, LocalizationState::LOST);  // (b)
  ASSERT_TRUE(odometry->first_lost_frame_stamp.has_value());
  EXPECT_LE(*odometry->first_lost_frame_stamp, *jump_stamp + perturbed_start_params().imu_gap_reset_max + 2.0 * frame_period + 1e-6) << "the first frame that found the odometry LOST";
  EXPECT_EQ(odometry->hold_check_trips(), 0u);  // (c)
  EXPECT_TRUE(queue_and_history_agree(*odometry));
}

// Rule "outside-H trace and wrapper stall", part 2 (posted on #8). No IMU sample with a stamp in (4.035, 4.025 + hole) is inserted, all frames are.
// The wrapper holds a frame while its scan end is after the last IMU stamp, so the frames inside the hole wait in its queues and are released in one
// batch when the stream resumes
void ReplayRunnerTest::check_wrapper_stall(double hole, int held) {
  constexpr double kLastIdleStamp = 4.03;  // The last sample before the hole
  const bool resets = hole < 0.5;          // S1: the stream resumes within imu_gap_reset_max, the odometry resets itself. S2: it does not, the odometry goes LOST
  const double period = (dataset_->frames()[1].stamp_ns - dataset_->frames()[0].stamp_ns) * 1e-9;
  auto odometry = std::make_shared<ProbeOdometry>(perturbed_start_params(), *map_);
  glim::AsyncOdometryEstimation async(odometry, true);
  glim::CloudPreprocessor preprocessor;
  const auto& imu = dataset_->imu();
  std::vector<glim::EstimationFrame::ConstPtr> results;
  const auto collect = [&] {
    std::vector<glim::EstimationFrame::ConstPtr> r, marginalized;
    async.get_results(r, marginalized);
    results.insert(results.end(), r.begin(), r.end());
  };
  // Polls with a deadline: a deadline fails the test (no sleep as a check)
  const auto wait_until = [&](const char* what, const std::function<bool()>& done) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(30);
    while (true) {
      collect();
      if (done()) {
        return true;
      }
      if (std::chrono::steady_clock::now() > deadline) {
        ADD_FAILURE() << "30 s deadline: " << what << " (workload " << async.workload() << ", results " << results.size() << ")";
        return false;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
  };
  size_t fed = 0;
  const auto feed_to = [&](size_t target) {
    for (; fed < target; fed++) {
      const double stamp = imu[fed].stamp_ns * 1e-9;
      if (stamp > kLastIdleStamp + 0.005 && stamp < kLastIdleStamp - 0.005 + hole) {
        continue;  // In the hole
      }
      async.insert_imu(stamp, imu[fed].acc, imu[fed].gyro);
    }
  };
  std::vector<double> frame_stamps;
  size_t before_hole = 0;  // Frames up to 4.0 s
  int inserted_in_hole = 0;
  bool idle_done = false, stall_done = false;
  for (size_t index = 0; index < dataset_->frames().size(); index++) {
    const auto frame = preprocessor.preprocess(dataset_->load_cloud(index));
    const bool in_hole = frame->stamp > kLastIdleStamp + 0.005 && frame->stamp < kLastIdleStamp + hole;
    if (!idle_done && frame->stamp > 4.0 + 1e-6) {
      // Frames up to 4.0 s are in and the IMU is fed up to 4.03 s: everything is released and answered
      before_hole = frame_stamps.size();
      size_t upto = 0;
      while (upto < imu.size() && imu[upto].stamp_ns * 1e-9 <= kLastIdleStamp + 1e-9) {
        upto++;
      }
      feed_to(upto);
      ASSERT_TRUE(wait_until("workload 0 before the hole", [&] { return async.workload() == 0 && results.size() == before_hole; }));
      idle_done = true;
    }
    if (idle_done && !in_hole && inserted_in_hole > 0 && !stall_done) {
      // The k frames are inserted and no sample after the hole: the wrapper holds all of them and has answered none of them
      ASSERT_EQ(inserted_in_hole, held);
      ASSERT_TRUE(wait_until("workload k during the stall", [&] { return async.workload() == held; }));
      EXPECT_EQ(results.size(), before_hole) << "the wrapper returned a result for a frame inside the hole";
      EXPECT_EQ(async.workload(), held);
      stall_done = true;
    }
    size_t target = 0;
    while (target < imu.size() && imu[target].stamp_ns * 1e-9 <= frame->scan_end_time) {
      target++;
    }
    feed_to(std::min(target + 1, imu.size()));
    async.insert_frame(frame);
    frame_stamps.push_back(frame->stamp);
    inserted_in_hole += in_hole ? 1 : 0;
  }
  ASSERT_TRUE(stall_done);
  async.join();
  collect();

  ASSERT_EQ(results.size(), frame_stamps.size()) << "one result per inserted frame";
  EXPECT_EQ(async.workload(), 0);
  EXPECT_LE(odometry->max_hold, 0.05 + 1e-6);
  EXPECT_LE(odometry->max_uncovered_hold, 0.05 + 1e-6);
  EXPECT_EQ(odometry->hold_check_trips(), 0u);
  int without_pose_after_4 = 0;
  for (size_t i = 0; i < results.size(); i++) {
    without_pose_after_4 += (frame_stamps[i] > 4.0 + 1e-6 && !results[i]) ? 1 : 0;
  }
  std::cout << "STALL hole " << hole << " s: held " << held << ", frames " << results.size() << ", frames after 4.0 s without a pose " << without_pose_after_4
            << ", incomplete_drops " << odometry->incomplete_drops() << ", reset_count " << odometry->status().reset_count << ", state "
            << static_cast<int>(odometry->status().state) << ", first LOST frame "
            << (odometry->first_lost_frame_stamp ? std::to_string(*odometry->first_lost_frame_stamp) : std::string("none")) << ", last result "
            << (results.back() ? "has a pose" : "has no pose") << std::endl;
  if (resets) {
    EXPECT_EQ(odometry->status().reset_count, 1);
    EXPECT_EQ(odometry->status().last_reset_reason, ResetReason::IMU_GAP);
    EXPECT_NE(odometry->status().state, LocalizationState::LOST);
    EXPECT_FALSE(odometry->first_lost_frame_stamp.has_value()) << "the state was LOST at " << odometry->first_lost_frame_stamp.value_or(0.0);
    EXPECT_NE(results.back(), nullptr) << "the last frame has no pose";
    EXPECT_LE(without_pose_after_4, 6);
  } else {
    EXPECT_EQ(odometry->status().state, LocalizationState::LOST);
    EXPECT_EQ(odometry->status().reset_count, 0);
    for (const auto& result : results) {
      if (result) {
        EXPECT_LE(result->stamp, kLastIdleStamp + 1e-6) << "a pose was published after the hole began";
      }
    }
    ASSERT_TRUE(odometry->first_lost_frame_stamp.has_value());
    EXPECT_LE(*odometry->first_lost_frame_stamp, kLastIdleStamp + perturbed_start_params().imu_gap_reset_max + 2.0 * period + 1e-6) << "the first frame that found the odometry LOST";
  }
}

TEST_F(ReplayRunnerTest, AnImuStallOf0p3sWithThreeFramesHeldInTheAsyncWrapperResetsOnce) {
  check_wrapper_stall(0.3, 3);
}

TEST_F(ReplayRunnerTest, AnImuStallOf0p8sWithEightFramesHeldInTheAsyncWrapperGoesLost) {
  check_wrapper_stall(0.8, 8);
}

namespace {

/// Forwards every sample except those with a stamp in one of the open intervals
std::function<void(double, const Forward&)> swallow(std::vector<std::pair<double, double>> intervals) {
  return [intervals](double stamp, const Forward& forward) {
    for (const auto& [from, to] : intervals) {
      if (stamp > from && stamp < to) {
        return;
      }
    }
    forward(stamp);
  };
}

const ReplayFrameRecord* record_at(const Records& records, double t) {
  for (const auto& record : records) {
    if (std::abs(record.stamp_ns * 1e-9 - t) < 1e-6) {
      return &record;
    }
  }
  return nullptr;
}

}  // namespace

// The module counters outlive a run: the summary of a run holds the counts of that run only, also when the module counted
// before. Run 1 trips a counter at 4.0 or 4.1 s, then run 2 (after an external reset, frames from 6 s on) is clean
TEST_F(ReplayRunnerTest, SummaryCountsOnlyTheRunOnAModuleThatCountedBefore) {
  for (const bool hold : {true, false}) {
    SCOPED_TRACE(hold ? "hold check" : "incomplete drop");
    ProbeOdometry odometry(perturbed_start_params(), *map_);
    if (hold) {
      odometry.imu_hook = imu_without(3.94, 4.0);
      odometry.frame_hook = [](const glim::PreprocessedFrame::Ptr& frame) {
        if (std::abs(frame->stamp - 4.0) < 1e-6) {
          frame->scan_end_time = 3.94;
        }
      };
    } else {
      odometry.imu_hook = swallow({{4.005, 4.075}, {4.095, 4.115}});
    }
    glim::CloudPreprocessor preprocessor;
    ReplayOptions first;
    first.on_imu_gap = ReplayOptions::OnImuGap::RESET;
    first.imu_gap_reset_max = 1000.0;
    first.end = 4.6;
    const auto first_summary = ReplayRunner(*dataset_, odometry, preprocessor, first).run();
    EXPECT_EQ(first_summary.hold_check_trips, hold ? 1 : 0);
    EXPECT_EQ(first_summary.incomplete_drops, hold ? 0 : 1);
    const size_t trips_before = odometry.hold_check_trips();
    const size_t drops_before = odometry.incomplete_drops();
    EXPECT_EQ(trips_before, hold ? 1u : 0u);
    EXPECT_EQ(drops_before, hold ? 0u : 1u);

    ReplayOptions second = first;
    second.start = 6.0;
    second.end = std::nullopt;
    second.initial_reset = ReplayOptions::InitialReset();
    second.initial_reset->T_world_imu = synthetic_T_world_imu(6.0);
    second.initial_reset->min_stamp = 6.0;
    const auto second_summary = ReplayRunner(*dataset_, odometry, preprocessor, second).run();
    EXPECT_GT(second_summary.num_frames, 0);
    EXPECT_EQ(second_summary.hold_check_trips, 0);
    EXPECT_EQ(second_summary.incomplete_drops, 0);
    EXPECT_EQ(odometry.hold_check_trips(), trips_before);
    EXPECT_EQ(odometry.incomplete_drops(), drops_before);
  }
}

// The runner feeds the IMU up to the first sample after the scan end (4.11 s for the frame at 4.1 s): swallowing 4.10 s and
// 4.11 s leaves that frame uncovered (INCOMPLETE) while the next frame's samples, from 4.12 s, arrive as usual.

TEST_F(ReplayRunnerTest, AnUncoveredFrameWithinTheLimitStillGivesAPose) {
  const auto run = run_probe(*dataset_, [](ProbeOdometry& o) { o.imu_hook = swallow({{4.095, 4.115}}); });
  expect_untouched(run.records, *run.odometry);  // Upstream holds 4.09 s for 0.01 s
  EXPECT_EQ(run.odometry->uncovered_integrations, 1);
  EXPECT_LE(run.odometry->max_uncovered_hold, 0.05 + 1e-6);
  EXPECT_EQ(run.odometry->incomplete_drops(), 0u);
  EXPECT_EQ(run.odometry->hold_check_trips(), 0u);
}

TEST_F(ReplayRunnerTest, AnUncoveredFrameAboveTheLimitIsDroppedAndTheNextFrameFollowsTheGapPolicy) {
  // No sample in (4.00, 4.08) and none at 4.10 and 4.11 s: the frame at 4.1 s is uncovered and upstream would hold 4.08 s
  // across 0.08 s. It is dropped without a pose and without LOST. The frame at 4.2 s still sees the hole from the last
  // pose at 4.0 s, because the dropped frame kept the IMU data since that pose (the 0.03 s from 4.09 s to 4.12 s alone is
  // clean): a gap episode, then a self-reset at 4.3 s.
  const auto run = run_probe(*dataset_, [](ProbeOdometry& o) { o.imu_hook = swallow({{4.005, 4.075}, {4.095, 4.115}}); });
  for (const auto& record : run.records) {
    EXPECT_NE(record.state, LocalizationState::LOST) << record.stamp_ns;
  }
  for (const double t : {4.1, 4.2}) {
    const auto* record = record_at(run.records, t);
    ASSERT_NE(record, nullptr) << t;
    EXPECT_NE(record->result, ReplayResult::ESTIMATED) << t;
  }
  EXPECT_EQ(run.odometry->incomplete_drops(), 1u);
  EXPECT_EQ(run.odometry->hold_check_trips(), 0u);
  EXPECT_EQ(run.summary.incomplete_drops, 1);
  EXPECT_EQ(run.summary.hold_check_trips, 0);
  EXPECT_EQ(run.records.back().result, ReplayResult::ESTIMATED);
  EXPECT_EQ(run.records.back().reset_count, 1);
  EXPECT_EQ(run.odometry->status().last_reset_reason, ResetReason::IMU_GAP);
  EXPECT_LE(run.odometry->max_hold, 0.05 + 1e-6);
  EXPECT_EQ(run.odometry->uncovered_integrations, 0);
  EXPECT_TRUE(queue_and_history_agree(*run.odometry));
}

TEST_F(ReplayRunnerTest, UncoveredFramesBeyondTheResetLimitGoLost) {
  // The IMU stops after 4.01 s: the frames at 4.1 to 4.5 s would hold it for up to 0.49 s and are dropped, the frame at
  // 4.6 s (0.59 s, over imu_gap_reset_max 0.5 s) goes LOST
  const auto run = run_probe(*dataset_, [](ProbeOdometry& o) { o.imu_hook = swallow({{4.015, 1e9}}); });
  expect_fails_closed(run.records, run.summary, *run.odometry);
  EXPECT_EQ(run.odometry->incomplete_drops(), 5u);
  EXPECT_EQ(run.summary.incomplete_drops, 5);
  EXPECT_EQ(run.summary.hold_check_trips, 0);
  const auto* lost = record_at(run.records, 4.6);
  ASSERT_NE(lost, nullptr);
  EXPECT_EQ(lost->state, LocalizationState::LOST);
  const auto* before = record_at(run.records, 4.5);
  ASSERT_NE(before, nullptr);
  EXPECT_NE(before->state, LocalizationState::LOST);
  EXPECT_EQ(run.odometry->uncovered_integrations, 0);
  EXPECT_TRUE(queue_and_history_agree(*run.odometry));
}

TEST_F(ReplayRunnerTest, AShutdownFlushThroughTheAsyncWrapperDoesNotGoLost) {
  // The IMU ends just before the second-to-last frame, as when the sensors stop together: join() releases the last two
  // frames uncovered. The first is 0.01 s past the last sample and gets a pose; the last is 0.11 s past it and is dropped.
  auto odometry = std::make_shared<ProbeOdometry>(perturbed_start_params(), *map_);
  glim::AsyncOdometryEstimation async(odometry, true);
  glim::CloudPreprocessor preprocessor;
  const auto& imu = dataset_->imu();
  const size_t num_frames = dataset_->frames().size();
  ASSERT_GE(num_frames, 3u);
  const double imu_end = dataset_->frames()[num_frames - 2].stamp_ns * 1e-9 - 0.005;
  size_t fed = 0;
  for (size_t index = 0; index < num_frames; index++) {
    const auto frame = preprocessor.preprocess(dataset_->load_cloud(index));
    size_t target = 0;
    while (target < imu.size() && imu[target].stamp_ns * 1e-9 <= frame->scan_end_time) {
      target++;
    }
    target = std::min(target + 1, imu.size());
    for (; fed < target && imu[fed].stamp_ns * 1e-9 < imu_end; fed++) {
      async.insert_imu(imu[fed].stamp_ns * 1e-9, imu[fed].acc, imu[fed].gyro);
    }
    async.insert_frame(frame);
  }
  async.join();
  std::vector<glim::EstimationFrame::ConstPtr> results, marginalized;
  async.get_results(results, marginalized);

  ASSERT_EQ(results.size(), num_frames);
  // Needs a scan shorter than about 0.095 s (the synthetic scan ends at its stamp): a longer scan of the frame before
  // would end after imu_end too, so the wrapper would hold it back and the flush would release three frames.
  EXPECT_NE(results[num_frames - 2], nullptr);
  EXPECT_EQ(results[num_frames - 1], nullptr);
  EXPECT_NE(odometry->status().state, LocalizationState::LOST);
  EXPECT_EQ(odometry->incomplete_drops(), 1u);
  EXPECT_EQ(odometry->uncovered_integrations, 1);
  EXPECT_LE(odometry->max_uncovered_hold, 0.05 + 1e-6);
  EXPECT_LE(odometry->max_hold, 0.05 + 1e-6);
  EXPECT_EQ(odometry->hold_check_trips(), 0u);
}

TEST_F(ReplayRunnerTest, AnUncoveredFrameWithFewerThanTwoSamplesIsDropped) {
  // The frame at 4.1 s is moved to 4.03 s, and no sample arrives in (4.00, 4.115): upstream would hold 4.00 s for only
  // 0.03 s (within max_imu_gap), but with no sample since the last pose. The 2-sample rule drops it as INCOMPLETE; the
  // frame at 4.2 s then sees the hole from 4.00 s and the gap policy takes over.
  const auto run = run_probe(*dataset_, [](ProbeOdometry& o) {
    o.imu_hook = swallow({{4.005, 4.115}});
    o.frame_hook = [](const glim::PreprocessedFrame::Ptr& frame) {
      if (std::abs(frame->stamp - 4.1) < 1e-6) {
        frame->stamp = 4.03;
        frame->scan_end_time = 4.03;
      }
    };
  });
  for (const auto& record : run.records) {
    EXPECT_NE(record.state, LocalizationState::LOST) << record.stamp_ns;
  }
  const auto* record = record_at(run.records, 4.1);
  ASSERT_NE(record, nullptr);
  EXPECT_NE(record->result, ReplayResult::ESTIMATED);
  EXPECT_EQ(run.odometry->incomplete_drops(), 1u);
  EXPECT_EQ(run.odometry->uncovered_integrations, 0);
  EXPECT_EQ(run.odometry->hold_check_trips(), 0u);
  EXPECT_EQ(run.records.back().result, ReplayResult::ESTIMATED);
  EXPECT_TRUE(queue_and_history_agree(*run.odometry));
}

TEST_F(ReplayRunnerTest, AFrameWithANonFiniteStampOrScanEndIsDroppedWithoutLost) {
  // A NaN compares false and vanishes in std::max, so neither the gap check nor the hold check can judge such a frame.
  // It is dropped like a missing frame; the next frame is integrated over the whole interval since the last pose.
  for (const bool stamp : {true, false}) {
    SCOPED_TRACE(stamp ? "stamp" : "scan_end_time");
    const auto run = run_probe(*dataset_, [stamp](ProbeOdometry& o) {
      o.frame_hook = [stamp](const glim::PreprocessedFrame::Ptr& frame) {
        if (std::abs(frame->stamp - 4.1) < 1e-6) {
          (stamp ? frame->stamp : frame->scan_end_time) = std::nan("");
        }
      };
    });
    for (const auto& record : run.records) {
      EXPECT_NE(record.state, LocalizationState::LOST) << record.stamp_ns;
    }
    const auto* dropped = record_at(run.records, 4.1);
    ASSERT_NE(dropped, nullptr);
    EXPECT_NE(dropped->result, ReplayResult::ESTIMATED);
    const auto* next = record_at(run.records, 4.2);
    ASSERT_NE(next, nullptr);
    EXPECT_EQ(next->result, ReplayResult::ESTIMATED);
    EXPECT_EQ(run.odometry->nonfinite_frame_drops(), 1u);
    EXPECT_EQ(run.records.back().reset_count, 0);
    EXPECT_EQ(run.odometry->incomplete_drops(), 0u);
    EXPECT_EQ(run.odometry->hold_check_trips(), 0u);
    EXPECT_LE(run.odometry->max_hold, 0.05 + 1e-6);
    EXPECT_TRUE(queue_and_history_agree(*run.odometry));
  }
}

TEST_F(ReplayRunnerTest, AnExternalResetWinsOverASelfReset) {
  // 0.2 s gap. At the moment the odometry decides to reset itself, an external pose arrives
  const auto dataset = make_variant("external_vs_self", imu_hole(4000000000, 4200000000));
  ReplayOptions options;
  options.on_imu_gap = ReplayOptions::OnImuGap::RESET;
  glim::CloudPreprocessor preprocessor;
  OdometryEstimationLocalizationCPU odometry(perturbed_start_params(), *map_);
  auto sink = std::make_shared<TriggerSink>();
  sink->text = "resetting the pose after an IMU gap";
  bool accepted = false;
  sink->action = [&] { accepted = odometry.reset(synthetic_T_world_imu(4.3) * initial_error(), synthetic_v_world_imu(4.3), 4.3); };
  spdlog::default_logger()->sinks().push_back(sink);
  ReplayRunner runner(dataset, odometry, preprocessor, options);
  Records records;
  ReplaySummary summary;
  try {
    summary = runner.run([&](const ReplayFrameRecord& record) { records.push_back(record); });
  } catch (...) {
    spdlog::default_logger()->sinks().pop_back();
    throw;
  }
  spdlog::default_logger()->sinks().pop_back();
  ASSERT_TRUE(accepted) << "the self-reset never happened";
  const auto status = odometry.status();
  EXPECT_EQ(status.reset_count, 1);  // Only the external reset: it was not lost, and the self-reset did not follow it
  EXPECT_EQ(status.last_reset_reason, ResetReason::EXTERNAL);
  EXPECT_EQ(summary.imu_gap_resets, 0);
  EXPECT_EQ(records.back().result, ReplayResult::ESTIMATED);
}

TEST_F(ReplayRunnerTest, ProcessingTimeIsSetPerFrame) {
  glim::CloudPreprocessor preprocessor;
  OdometryEstimationLocalizationCPU odometry(perturbed_start_params(), *map_);
  ReplayOptions options;
  options.max_frames = 12;
  ReplayRunner runner(*dataset_, odometry, preprocessor, options);
  runner.run(nullptr);
  const double time = odometry.status().processing_time;
  EXPECT_GT(time, 0.0);
  EXPECT_LT(time, 10.0);
}

TEST_F(ReplayRunnerTest, ALostOdometryStaysLostUntilAnExternalResetClearsIt) {
  const auto dataset = make_variant("lost_then_reset", imu_hole(4000000000, 4510000000));
  for (const bool reset : {false, true}) {
    SCOPED_TRACE(reset);
    ReplayOptions options;
    options.on_imu_gap = ReplayOptions::OnImuGap::RESET;
    options.imu_gap_reset_max = 10.0;  // The odometry's own limit (0.5 s) decides
    glim::CloudPreprocessor preprocessor;
    OdometryEstimationLocalizationCPU odometry(perturbed_start_params(), *map_);
    ReplayRunner runner(dataset, odometry, preprocessor, options);
    Records records;
    bool lost_seen = false, reset_done = false;
    runner.run([&](const ReplayFrameRecord& record) {
      records.push_back(record);
      if (record.state == LocalizationState::LOST && !lost_seen) {
        lost_seen = true;
        if (reset) {
          const double t = record.stamp_ns * 1e-9 + 0.05;
          reset_done = odometry.reset(synthetic_T_world_imu(t + 0.05) * initial_error(), synthetic_v_world_imu(t + 0.05), t);
        }
      }
    });
    ASSERT_TRUE(lost_seen);
    bool after_lost = false;
    int estimated_after = 0;
    for (const auto& record : records) {
      if (record.state == LocalizationState::LOST) {
        after_lost = true;
      }
      if (after_lost && record.result == ReplayResult::ESTIMATED) {
        estimated_after++;
        EXPECT_NE(record.state, LocalizationState::LOST);
      }
      if (after_lost && !reset) {
        EXPECT_EQ(record.state, LocalizationState::LOST) << record.stamp_ns;  // Sticky: the IMU is clean again, but nothing recovers it
        EXPECT_NE(record.result, ReplayResult::ESTIMATED) << record.stamp_ns;
      }
    }
    if (reset) {
      ASSERT_TRUE(reset_done);
      EXPECT_GT(estimated_after, 10);
      EXPECT_EQ(records.back().result, ReplayResult::ESTIMATED);
      EXPECT_EQ(records.back().reset_count, 1);
      EXPECT_EQ(odometry.status().last_reset_reason, ResetReason::EXTERNAL);
    } else {
      EXPECT_EQ(estimated_after, 0);
      // While lost the IMU history must not grow with the rest of the run (about 750 samples at 100 Hz)
      EXPECT_LT(odometry.imu_stamp_history_size(), 100u);
    }
  }
}

namespace {

OdometryEstimationLocalizationCPU::Params wheel_params() {
  auto params = perturbed_start_params();
  params.wheel_odom.enabled = true;  // The synthetic wheel base is the IMU frame (identity extrinsic)
  return params;
}

/// Number of wheel samples with stamp in [from_ns, to_ns], plus the one after
int expected_wheel_fed(const ReplayDataset& dataset, int64_t from_ns, int64_t to_ns) {
  const auto& wheel = dataset.wheel_odom();
  int count = 0;
  size_t i = 0;
  for (; i < wheel.size() && wheel[i].stamp_ns <= to_ns; i++) {
    count += wheel[i].stamp_ns >= from_ns ? 1 : 0;
  }
  return count + (i < wheel.size() ? 1 : 0);
}

}  // namespace

TEST_F(ReplayRunnerTest, FeedsWheelOdometryUpToFrameStampPlusOneSample) {
  ASSERT_TRUE(dataset_->has_wheel_odom());
  ReplayOptions options;
  options.max_frames = 3;
  const auto output = run(*dataset_, wheel_params(), options);
  ASSERT_EQ(output.records.size(), 3u);
  const auto& frames = dataset_->frames();
  // The first frame gets the samples up to its stamp (none before 0 s) and the next one; later frames continue from there
  EXPECT_EQ(output.records[0].num_wheel_fed, expected_wheel_fed(*dataset_, 0, frames[0].stamp_ns));
  EXPECT_EQ(output.records[0].num_wheel_fed + output.records[1].num_wheel_fed, expected_wheel_fed(*dataset_, 0, frames[1].stamp_ns));
  EXPECT_EQ(output.records[1].num_wheel_fed, 5);  // 50 Hz over 0.1 s
  EXPECT_EQ(output.records[2].num_wheel_fed, 5);
  EXPECT_EQ(output.records[0].wheel, ReplayWheel::NONE);  // No previous frame
  EXPECT_EQ(output.records[1].wheel, ReplayWheel::ADDED);
  EXPECT_EQ(output.records[2].wheel, ReplayWheel::ADDED);
  ASSERT_TRUE(output.summary.wheel_odom);
  EXPECT_EQ(output.summary.wheel_odom->fed, output.records[0].num_wheel_fed + 10);
  EXPECT_EQ(output.summary.wheel_odom->added, 2);
  EXPECT_EQ(output.summary.wheel_odom->gated, 0);
  EXPECT_EQ(output.summary.wheel_odom->missing, 0);
  EXPECT_EQ(output.summary.wheel_odom->rejected, 0);
}

TEST_F(ReplayRunnerTest, SkipsWheelOdometryLongBeforeTheFirstFrame) {
  ReplayOptions options;
  options.start = 5.0;
  options.max_frames = 2;
  const auto output = run(*dataset_, wheel_params(), options);
  ASSERT_EQ(output.records.size(), 2u);
  const int64_t first = output.records[0].stamp_ns;
  EXPECT_EQ(output.records[0].num_wheel_fed, expected_wheel_fed(*dataset_, first - 1000000000, first));
  EXPECT_GT(output.records[0].num_wheel_fed, 40);  // 1 s at 50 Hz
  EXPECT_LT(output.records[0].num_wheel_fed, 60);
}

TEST_F(ReplayRunnerTest, WheelOdometryIsFedOnlyWhenEnabled) {
  ReplayOptions options;
  options.max_frames = 3;
  const auto disabled = run(*dataset_, perturbed_start_params(), options);
  options.feed_wheel_odom = false;
  const auto not_fed = run(*dataset_, wheel_params(), options);
  for (const auto* output : {&disabled, &not_fed}) {
    EXPECT_FALSE(output->summary.wheel_odom);
    for (const auto& record : output->records) {
      EXPECT_EQ(record.num_wheel_fed, 0);
      EXPECT_EQ(record.wheel, ReplayWheel::NONE);
    }
  }
  // A dataset without wheel_odom.csv runs as before
  Variant variant;
  variant.num_frames = 3;
  const auto without = run(make_variant("no_wheel", variant), wheel_params(), options);
  EXPECT_FALSE(without.summary.wheel_odom);
  EXPECT_EQ(without.summary.frames_by_result.at("estimated"), 3);
}

TEST_F(ReplayRunnerTest, WheelOdometryKeepsAccuracy) {
  const auto output = run(*dataset_, wheel_params());
  ASSERT_EQ(output.records.size(), dataset_->frames().size());
  ASSERT_TRUE(output.summary.wheel_odom);
  EXPECT_EQ(output.summary.wheel_odom->added, static_cast<int>(output.records.size()) - 1);
  EXPECT_EQ(output.summary.wheel_odom->gated, 0);
  EXPECT_EQ(output.summary.wheel_odom->missing, 0);
  for (const auto& record : output.records) {
    if (record.stamp_ns * 1e-9 < kSettleTime) {
      continue;
    }
    ASSERT_TRUE(record.T_world_imu);
    const Eigen::Isometry3d truth = synthetic_T_world_imu(record.stamp_ns * 1e-9);
    EXPECT_LT((record.T_world_imu->translation() - truth.translation()).norm(), kMaxTranslationError) << record.stamp_ns;
    const double angle = Eigen::AngleAxisd(record.T_world_imu->linear().transpose() * truth.linear()).angle();
    EXPECT_LT(angle * 180.0 / M_PI, kMaxRotationErrorDeg) << record.stamp_ns;
  }
}

TEST_F(ReplayRunnerTest, WriterReportsWheelOdometry) {
  const fs::path out = *dir_ / "wheel_out";
  ReplayOptions options;
  options.max_frames = 3;
  glim::CloudPreprocessor preprocessor;
  OdometryEstimationLocalizationCPU odometry(wheel_params(), *map_);
  ReplayRunner runner(*dataset_, odometry, preprocessor, options);
  ReplayOutputWriter writer(out.string());
  const auto summary = runner.run([&](const ReplayFrameRecord& record) { writer.write(record); });
  writer.write_summary(summary, 0.0);

  std::ifstream frames(out / "frames.csv");
  std::string line;
  std::getline(frames, line);
  EXPECT_EQ(line.substr(line.size() - std::string(",num_wheel_fed,wheel").size()), ",num_wheel_fed,wheel");
  std::vector<std::string> last_fields;
  while (std::getline(frames, line)) {
    last_fields.push_back(line.substr(line.rfind(',') + 1));
  }
  EXPECT_EQ(last_fields, (std::vector<std::string>{"none", "added", "added"}));

  const auto json = nlohmann::json::parse(std::ifstream(out / "summary.json"));
  EXPECT_EQ(json.at("wheel_odom").at("added"), 2);
  EXPECT_EQ(json.at("wheel_odom").at("fed"), summary.wheel_odom->fed);
  EXPECT_EQ(json.at("wheel_odom").at("gated"), 0);
}
