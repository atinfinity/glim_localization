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
