// The scene gate tool on a tiny input: its verdict logic, and one frame of the asymmetric scene. The gate itself
// (about 58,000 registrations) is run by hand, not here.
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <sys/wait.h>
#include <unistd.h>

#include <glim/preprocess/cloud_preprocessor.hpp>
#include <glim/util/config.hpp>

#include <glim_localization/map/map_manager.hpp>
#include <glim_localization/odometry/localization_backend.hpp>
#include <glim_localization/odometry/odometry_estimation_localization.hpp>
#include <glim_localization/replay/replay_dataset.hpp>

#include "synthetic/scene_gate.hpp"
#include "synthetic/synthetic_map.hpp"
#include "synthetic/synthetic_replay.hpp"
#include "synthetic/synthetic_sensor.hpp"

namespace fs = std::filesystem;
using namespace glim_localization;
using namespace glim_localization::test;

namespace {

std::string quote(const fs::path& path) {
  return "'" + path.string() + "'";
}

std::string read_file(const fs::path& path) {
  std::ifstream ifs(path);
  std::stringstream ss;
  ss << ifs.rdbuf();
  return ss.str();
}

Eigen::Isometry3d pose(double x, double y, double yaw) {
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.linear() = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  T.translation() = Eigen::Vector3d(x, y, 1.0);
  return T;
}

SceneGatePose fake_pose(double score, bool far) {
  SceneGatePose p;
  p.score.score = score;
  p.far = far;
  return p;
}

constexpr double kDeg = M_PI / 180.0;

}  // namespace

TEST(SceneGateTest, FarPoseBoundaries) {
  const SceneGateParams params;
  const Eigen::Isometry3d truth = pose(10.0, 0.5, 0.3);
  EXPECT_FALSE(is_far_pose(truth, truth, params));
  // Distance in 3D: 1 m is still near, just over is far, and z counts
  Eigen::Isometry3d T = truth;
  T.translation() += Eigen::Vector3d(0.6, 0.8, 0.0);
  EXPECT_FALSE(is_far_pose(T, truth, params));
  T.translation() += Eigen::Vector3d(0.0, 0.0, 0.05);
  EXPECT_TRUE(is_far_pose(T, truth, params));
  // Rotation: the full angle, not only yaw
  EXPECT_FALSE(is_far_pose(pose(10.0, 0.5, 0.3 + 29.9 * kDeg), truth, params));
  EXPECT_TRUE(is_far_pose(pose(10.0, 0.5, 0.3 + 30.1 * kDeg), truth, params));
  EXPECT_TRUE(is_far_pose(pose(10.0, 0.5, 0.3 - 30.1 * kDeg), truth, params));
  Eigen::Isometry3d rolled = truth;
  rolled.linear() = truth.linear() * Eigen::AngleAxisd(31.0 * kDeg, Eigen::Vector3d::UnitX()).toRotationMatrix();
  EXPECT_TRUE(is_far_pose(rolled, truth, params));
  EXPECT_NEAR(rotation_angle(truth, pose(10.0, 0.5, 0.3 + M_PI)), M_PI, 1e-9);
}

TEST(SceneGateTest, FrameVerdict) {
  const SceneGateParams params;
  SceneGatePoses poses = {fake_pose(0.95, false), fake_pose(0.69, true), fake_pose(0.4, true)};
  auto frame = judge_scene_gate_frame(6, poses, params);
  EXPECT_EQ(frame.index, 6);
  EXPECT_EQ(frame.num_poses, 3);
  EXPECT_EQ(frame.num_far, 2);
  EXPECT_TRUE(frame.passed);  // A near pose may score anything; every far one is below 0.7
  EXPECT_DOUBLE_EQ(frame.max_far_score, 0.69);
  ASSERT_TRUE(frame.worst);
  EXPECT_DOUBLE_EQ(frame.worst->score.score, 0.69);

  poses.push_back(fake_pose(0.70, true));  // Not below the limit
  frame = judge_scene_gate_frame(6, poses, params);
  EXPECT_FALSE(frame.passed);
  EXPECT_DOUBLE_EQ(frame.max_far_score, 0.70);

  poses = {fake_pose(std::numeric_limits<double>::quiet_NaN(), true), fake_pose(0.1, true)};
  frame = judge_scene_gate_frame(0, poses, params);
  EXPECT_FALSE(frame.passed);  // NaN is not below the limit

  poses = {fake_pose(0.9, false)};
  frame = judge_scene_gate_frame(0, poses, params);
  EXPECT_TRUE(frame.passed);
  EXPECT_EQ(frame.num_far, 0);
  EXPECT_FALSE(frame.worst);
}

TEST(SceneGateTest, OnlyTheRuleRunIsJudged) {
  const SceneGateRun rule = scene_gate_rule_run();
  ASSERT_EQ(rule.frames.size(), 20u);
  EXPECT_EQ(rule.frames.front(), 0);
  EXPECT_EQ(rule.frames.back(), 114);
  ASSERT_EQ(rule.offsets.size(), 11u);
  EXPECT_EQ(rule.offsets.front(), -10.0);
  EXPECT_EQ(rule.offsets.back(), 10.0);
  EXPECT_EQ(rule.threads, 4);
  EXPECT_EQ(rule.num_candidates, 24);
  EXPECT_EQ(rule.max_iterations, 10);
  EXPECT_EQ(rule.min_points, 100);
  EXPECT_EQ(kSceneGateMinPassed, 19);
  EXPECT_TRUE(scene_gate_rule_deviations(rule).empty());

  // Each setting off the rule alone stops the verdict
  const auto deviations = [&](const std::function<void(SceneGateRun&)>& change) {
    SceneGateRun run = rule;
    change(run);
    return scene_gate_rule_deviations(run);
  };
  using Strings = std::vector<std::string>;
  EXPECT_EQ(deviations([](SceneGateRun& r) { r.frames.pop_back(); }), Strings{"frames"});
  EXPECT_EQ(deviations([](SceneGateRun& r) { r.offsets[0] = -9.0; }), Strings{"offsets"});
  EXPECT_EQ(deviations([](SceneGateRun& r) { r.threads = 2; }), Strings{"threads 2 (rule: 4)"});
  EXPECT_EQ(deviations([](SceneGateRun& r) { r.num_candidates = 23; }), Strings{"yaw candidates 23 (rule: 24)"});
  EXPECT_EQ(deviations([](SceneGateRun& r) { r.max_iterations = 20; }), Strings{"iterations 20 (rule: 10)"});
  EXPECT_EQ(deviations([](SceneGateRun& r) { r.min_points = 50; }), Strings{"min points 50 (rule: 100)"});
  EXPECT_EQ(deviations([](SceneGateRun& r) { r.threads = 1; r.min_points = 0; }).size(), 2u);
}

TEST(SceneGateTest, VerdictOnlyOnTheRuleRun) {
  const SceneGateRun rule = scene_gate_rule_run();
  const SceneGateVerdict pass = scene_gate_verdict(rule, 19);
  EXPECT_TRUE(pass.judged);
  EXPECT_TRUE(pass.passed);
  EXPECT_EQ(pass.exit_code, 0);
  EXPECT_EQ(pass.line, "scene gate (at least 19 of the 20 frames): PASS");
  const SceneGateVerdict fail = scene_gate_verdict(rule, 18);
  EXPECT_TRUE(fail.judged);
  EXPECT_FALSE(fail.passed);
  EXPECT_EQ(fail.exit_code, 1);
  EXPECT_EQ(fail.line, "scene gate (at least 19 of the 20 frames): FAIL");

  // The rule's frames and offsets with 2 threads: not judged, even when every frame passed or none did
  SceneGateRun threads = rule;
  threads.threads = 2;
  for (const int passed : {0, 20}) {
    const SceneGateVerdict v = scene_gate_verdict(threads, passed);
    EXPECT_FALSE(v.judged);
    EXPECT_FALSE(v.passed);
    EXPECT_EQ(v.exit_code, 0);
    EXPECT_EQ(v.line, "scene gate: not judged (not the rule's run: threads 2 (rule: 4))");
  }
  // Every other setting off the rule alone
  SceneGateRun candidates = rule;
  candidates.num_candidates = 12;
  SceneGateRun iterations = rule;
  iterations.max_iterations = 5;
  SceneGateRun min_points = rule;
  min_points.min_points = 10;
  SceneGateRun frames = rule;
  frames.frames = {0};
  for (const auto& run : {candidates, iterations, min_points, frames}) {
    const SceneGateVerdict v = scene_gate_verdict(run, 20);
    EXPECT_FALSE(v.judged) << v.line;
    EXPECT_EQ(v.exit_code, 0) << v.line;
    EXPECT_EQ(v.line.rfind("scene gate: not judged", 0), 0u) << v.line;
  }
}

TEST(SceneGateTest, GridOffsetsAndHint) {
  const std::vector<double> values = {-10.0, -8.0, -6.0, -4.0, -2.0, 0.0, 2.0, 4.0, 6.0, 8.0, 10.0};
  const auto offsets = grid_offsets(values);
  ASSERT_EQ(offsets.size(), 121u);
  EXPECT_TRUE(offsets.front().isApprox(Eigen::Vector2d(-10.0, -10.0)));
  EXPECT_TRUE(offsets[1].isApprox(Eigen::Vector2d(-10.0, -8.0)));  // dx major
  EXPECT_TRUE(offsets[11].isApprox(Eigen::Vector2d(-8.0, -10.0)));
  EXPECT_TRUE(offsets.back().isApprox(Eigen::Vector2d(10.0, 10.0)));

  const Eigen::Isometry3d truth = pose(10.0, 0.5, 0.3);
  const Eigen::Isometry3d hint = scene_gate_hint(truth, Eigen::Vector2d(4.0, -2.0));
  EXPECT_TRUE(hint.translation().isApprox(Eigen::Vector3d(14.0, -1.5, 1.0)));
  EXPECT_TRUE(hint.linear().isApprox(truth.linear()));
}

class SceneGateToolTest : public testing::Test {
protected:
  static void SetUpTestSuite() {
    root_ = new fs::path(fs::temp_directory_path() / ("glim_loc_scene_gate_" + std::to_string(::getpid())));
    fs::remove_all(*root_);
    auto map_params = replay_map_params();
    map_params.asymmetric = true;
    write_synthetic_dump((*root_ / "map").string(), map_params);
    write_synthetic_replay((*root_ / "data").string(), 0.1, map_params);
  }
  static void TearDownTestSuite() {
    fs::remove_all(*root_);
    delete root_;
  }

  int run(const std::string& args, const std::string& log) const {
    const std::string command = quote(SCENE_GATE_PATH) + " " + args + " > " + quote(*root_ / log) + " 2>&1";
    const int status = std::system(command.c_str());
    return WIFEXITED(status) ? WEXITSTATUS(status) : -1;
  }

  std::string base_args() const {
    return "--data " + quote(*root_ / "data") + " --map " + quote(*root_ / "map") + " --config " + quote(GLIM_LOCALIZATION_CONFIG_DIR);
  }

  static fs::path* root_;
};

fs::path* SceneGateToolTest::root_ = nullptr;

// One hint at the truth of the first frame: every yaw candidate is registered, and the one at the truth is near and
// scores at least 0.7 (the scene is seen as it is mapped)
TEST_F(SceneGateToolTest, ScoresEveryCandidateOfOneHint) {
  glim::GlobalConfig::instance(GLIM_LOCALIZATION_CONFIG_DIR, true);
  const auto params = make_localization_params(localization_backend_from_config());
  CandidateScorerParams scorer = init_search_params(*params, Eigen::Vector3d::Zero()).scorer;
  scorer.map_factors.num_threads = 2;
  const YawCandidateGenerator generator(params->init_yaw_search.range, params->init_yaw_search.step);
  MapManager map(localization_map_params(*params));
  ASSERT_TRUE(map.load((*root_ / "map").string()));

  const auto dataset = ReplayDataset::open((*root_ / "data").string());
  ASSERT_FALSE(dataset.frames().empty());
  glim::CloudPreprocessor preprocessor;
  const auto frame = make_search_frame(*preprocessor.preprocess(dataset.load_cloud(0)), params->T_lidar_imu, 2);
  ASSERT_GT(frame->size(), 1000u);

  const Eigen::Isometry3d truth = synthetic_T_world_imu(dataset.frames()[0].stamp_ns * 1e-9);
  const SceneGateParams gate;
  const auto poses = score_scene_gate_hint(map, frame, truth, Eigen::Vector2d::Zero(), generator, scorer, gate);
  ASSERT_EQ(poses.size(), 24u);
  EXPECT_DOUBLE_EQ(poses.front().score.candidate.yaw_offset, 0.0);
  EXPECT_FALSE(poses.front().far);
  EXPECT_GE(poses.front().score.score, 0.7);
  EXPECT_LT(poses.front().distance, 0.1);
  for (const auto& p : poses) {
    EXPECT_TRUE(std::isfinite(p.score.score));
    EXPECT_EQ(p.far, is_far_pose(p.score.T_world_imu, truth, gate));
  }
}

TEST_F(SceneGateToolTest, ToolWritesOneRowPerCandidate) {
  const fs::path csv = *root_ / "poses.csv";
  ASSERT_EQ(run(base_args() + " --frames 0 --offsets 0 --threads 2 --csv " + quote(csv), "tool.log"), 0) << read_file(*root_ / "tool.log");
  const std::string log = read_file(*root_ / "tool.log");
  EXPECT_NE(log.find("frame 0:"), std::string::npos) << log;
  EXPECT_NE(log.find("passed "), std::string::npos) << log;
  EXPECT_NE(log.find("not judged"), std::string::npos) << log;
  EXPECT_EQ(log.find("scene gate (at least"), std::string::npos) << log;

  std::ifstream ifs(csv);
  std::string line;
  std::vector<std::string> lines;
  while (std::getline(ifs, line)) {
    lines.push_back(line);
  }
  ASSERT_EQ(lines.size(), 25u);
  EXPECT_EQ(lines[0], "frame,dx,dy,yaw_offset_deg,score,num_tiles,distance_m,angle_deg,far,x,y,z,qx,qy,qz,qw");
  EXPECT_EQ(lines[1].rfind("0,0,0,0,", 0), 0u) << lines[1];
}

// The shipped config with only the thread count off the rule: not judged, and only the threads are named
TEST_F(SceneGateToolTest, NonRuleThreadsAreNotJudged) {
  ASSERT_EQ(run(base_args() + " --frames 0 --offsets 0 --threads 2", "threads2.log"), 0) << read_file(*root_ / "threads2.log");
  const std::string log = read_file(*root_ / "threads2.log");
  EXPECT_NE(log.find("scene gate: not judged"), std::string::npos) << log;
  EXPECT_NE(log.find("threads 2 (rule: 4)"), std::string::npos) << log;
  // The shipped config has the rule's search settings, so they are not named
  EXPECT_EQ(log.find("(rule: 24)"), std::string::npos) << log;
  EXPECT_EQ(log.find("(rule: 10)"), std::string::npos) << log;
  EXPECT_EQ(log.find("(rule: 100)"), std::string::npos) << log;
  // The frame line has its own verdict; the gate's verdict line is absent
  EXPECT_EQ(log.find("scene gate (at least"), std::string::npos) << log;
}

TEST_F(SceneGateToolTest, BadArgumentsExitTwo) {
  EXPECT_EQ(run("", "noargs.log"), 2);
  EXPECT_EQ(run(base_args() + " --frames 5000 --offsets 0", "range.log"), 2);
  EXPECT_EQ(run(base_args() + " --offsets 1,x", "offsets.log"), 2);
  EXPECT_EQ(run(base_args() + " --threads 0", "threads.log"), 2);
  EXPECT_EQ(run(base_args() + " --bogus 1", "bogus.log"), 2);
  EXPECT_EQ(run("--data " + quote(*root_ / "missing") + " --map " + quote(*root_ / "map") + " --config " + quote(GLIM_LOCALIZATION_CONFIG_DIR), "missing.log"), 2);
}
