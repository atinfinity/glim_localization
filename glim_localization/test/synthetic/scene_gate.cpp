#include "scene_gate.hpp"

#include <glim/common/cloud_covariance_estimation.hpp>
#include <gtsam_points/types/point_cloud_cpu.hpp>

namespace glim_localization::test {

double rotation_angle(const Eigen::Isometry3d& a, const Eigen::Isometry3d& b) {
  return Eigen::AngleAxisd(a.linear().transpose() * b.linear()).angle();
}

bool is_far_pose(const Eigen::Isometry3d& pose, const Eigen::Isometry3d& truth, const SceneGateParams& params) {
  const bool near = (pose.translation() - truth.translation()).norm() <= params.far_distance && rotation_angle(truth, pose) <= params.far_angle;
  return !near;
}

SceneGateRun scene_gate_rule_run() {
  SceneGateRun run;
  for (int i = 0; i <= 114; i += 6) {
    run.frames.push_back(i);
  }
  for (int i = -10; i <= 10; i += 2) {
    run.offsets.push_back(i);
  }
  run.threads = 4;
  run.num_candidates = 24;
  run.max_iterations = 10;
  run.min_points = 100;
  return run;
}

std::vector<std::string> scene_gate_rule_deviations(const SceneGateRun& run) {
  const SceneGateRun rule = scene_gate_rule_run();
  std::vector<std::string> deviations;
  if (run.frames != rule.frames) {
    deviations.push_back("frames");
  }
  if (run.offsets != rule.offsets) {
    deviations.push_back("offsets");
  }
  if (run.threads != rule.threads) {
    deviations.push_back("threads " + std::to_string(run.threads) + " (rule: " + std::to_string(rule.threads) + ")");
  }
  if (run.num_candidates != rule.num_candidates) {
    deviations.push_back("yaw candidates " + std::to_string(run.num_candidates) + " (rule: " + std::to_string(rule.num_candidates) + ")");
  }
  if (run.max_iterations != rule.max_iterations) {
    deviations.push_back("iterations " + std::to_string(run.max_iterations) + " (rule: " + std::to_string(rule.max_iterations) + ")");
  }
  if (run.min_points != rule.min_points) {
    deviations.push_back("min points " + std::to_string(run.min_points) + " (rule: " + std::to_string(rule.min_points) + ")");
  }
  return deviations;
}

SceneGateVerdict scene_gate_verdict(const SceneGateRun& run, int passed) {
  SceneGateVerdict verdict;
  const std::vector<std::string> deviations = scene_gate_rule_deviations(run);
  if (!deviations.empty()) {
    verdict.line = "scene gate: not judged (not the rule's run:";
    for (size_t i = 0; i < deviations.size(); i++) {
      verdict.line += (i ? ", " : " ") + deviations[i];
    }
    verdict.line += ")";
    return verdict;
  }
  verdict.judged = true;
  verdict.passed = passed >= kSceneGateMinPassed;
  verdict.exit_code = verdict.passed ? 0 : 1;
  verdict.line = "scene gate (at least " + std::to_string(kSceneGateMinPassed) + " of the " + std::to_string(run.frames.size()) +
                 " frames): " + (verdict.passed ? "PASS" : "FAIL");
  return verdict;
}

SceneGateOffsets grid_offsets(const std::vector<double>& values) {
  SceneGateOffsets offsets;
  for (const double dx : values) {
    for (const double dy : values) {
      offsets.emplace_back(dx, dy);
    }
  }
  return offsets;
}

Eigen::Isometry3d scene_gate_hint(const Eigen::Isometry3d& truth, const Eigen::Vector2d& offset) {
  Eigen::Isometry3d hint = truth;
  hint.translation() += Eigen::Vector3d(offset.x(), offset.y(), 0.0);
  return hint;
}

gtsam_points::PointCloud::ConstPtr make_search_frame(const glim::PreprocessedFrame& preprocessed, const Eigen::Isometry3d& T_lidar_imu, int num_threads) {
  const Eigen::Isometry3d T_imu_lidar = T_lidar_imu.inverse();
  std::vector<Eigen::Vector4d> points(preprocessed.size());
  for (int i = 0; i < preprocessed.size(); i++) {
    points[i] = T_imu_lidar * preprocessed.points[i];
  }
  std::vector<Eigen::Vector4d> normals;
  std::vector<Eigen::Matrix4d> covs;
  glim::CloudCovarianceEstimation(num_threads).estimate(points, preprocessed.neighbors, normals, covs);
  auto cloud = std::make_shared<gtsam_points::PointCloudCPU>(points);
  cloud->add_covs(covs);
  return cloud;
}

SceneGatePoses score_scene_gate_hint(
  const MapManager& map,
  const gtsam_points::PointCloud::ConstPtr& frame,
  const Eigen::Isometry3d& truth,
  const Eigen::Vector2d& offset,
  const PoseCandidateGenerator& generator,
  const CandidateScorerParams& scorer,
  const SceneGateParams& params) {
  CandidateQuery query;
  query.hint = scene_gate_hint(truth, offset);
  query.frame = frame;
  SceneGatePoses poses;
  for (const auto& candidate : generator.generate(query)) {
    SceneGatePose pose;
    pose.hint_offset = offset;
    pose.score = score_candidate(map, frame, candidate, scorer);  // No deadline: every candidate is registered
    pose.distance = (pose.score.T_world_imu.translation() - truth.translation()).norm();
    pose.angle = rotation_angle(truth, pose.score.T_world_imu);
    pose.far = is_far_pose(pose.score.T_world_imu, truth, params);
    poses.push_back(pose);
  }
  return poses;
}

SceneGateFrame judge_scene_gate_frame(int index, const SceneGatePoses& poses, const SceneGateParams& params) {
  SceneGateFrame frame;
  frame.index = index;
  frame.num_poses = static_cast<int>(poses.size());
  frame.passed = true;
  for (const auto& pose : poses) {
    if (!pose.far) {
      continue;
    }
    frame.num_far++;
    const double score = pose.score.score;
    if (!(score < params.max_far_score)) {
      frame.passed = false;
    }
    if (!frame.worst || !(score <= frame.max_far_score)) {
      frame.worst = pose;
      frame.max_far_score = score;
    }
  }
  return frame;
}

}  // namespace glim_localization::test
