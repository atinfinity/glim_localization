#pragma once

#include <cmath>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <gtsam_points/types/point_cloud.hpp>

#include <glim/preprocess/preprocessed_frame.hpp>

#include <glim_localization/map/map_manager.hpp>
#include <glim_localization/relocalization/candidate_search.hpp>
#include <glim_localization/relocalization/pose_candidates.hpp>

namespace glim_localization::test {

/// The scene gate of the relocalizer rule (docs/progress/2026-12-05-relocalizer-rule.md): every registered pose of
/// every yaw candidate of every hint is scored, not only the best one, so the gate calls score_candidate itself
/// (CandidateSearchResult keeps only the best, the runner-up and the best beyond the bound).
struct SceneGateParams {
  double far_distance = 1.0;               ///< A registered pose more than this [m] from the truth is wrong,
  double far_angle = 30.0 * M_PI / 180.0;  ///< and so is one more than this [rad] from it
  double max_far_score = 0.7;              ///< A frame passes when every wrong pose scores below this
};

/// One registered candidate of one hint.
struct SceneGatePose {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  Eigen::Vector2d hint_offset = Eigen::Vector2d::Zero();  ///< The hint minus the truth in xy [m]
  CandidateScore score;   ///< As score_candidate returned it; score.candidate is the yaw candidate
  double distance = 0.0;  ///< 3D distance of the registered pose from the truth [m]
  double angle = 0.0;     ///< Rotation angle of R_truth^T R_registered [rad]
  bool far = false;       ///< More than far_distance or far_angle from the truth
};

using SceneGatePoses = std::vector<SceneGatePose, Eigen::aligned_allocator<SceneGatePose>>;
using SceneGateOffsets = std::vector<Eigen::Vector2d, Eigen::aligned_allocator<Eigen::Vector2d>>;

/// The verdict over every registered pose of one frame.
struct SceneGateFrame {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  int index = -1;
  int num_poses = 0;
  int num_far = 0;
  double max_far_score = 0.0;          ///< The highest score of a far pose; 0 if there is none
  std::optional<SceneGatePose> worst;  ///< The far pose with that score
  bool passed = false;                 ///< Every far pose scores below max_far_score of the params
};

/// The settings of a gate run that the rule fixes (docs/progress/2026-12-05-relocalizer-rule.md).
struct SceneGateRun {
  std::vector<int> frames;
  std::vector<double> offsets;  ///< Values of dx and dy [m]
  int threads = 0;
  int num_candidates = 0;  ///< Yaw candidates per hint
  int max_iterations = 0;  ///< Registration iterations per candidate
  int min_points = 0;      ///< init_yaw_search_min_points
};

/// The rule's run: frames 0, 6, ..., 114, offsets -10, -8, ..., 10 m, 4 threads, 24 yaw candidates (range 180 deg,
/// step 15 deg), 10 iterations, 100 minimum points.
SceneGateRun scene_gate_rule_run();

/// At least this many of the rule's 20 frames must pass.
constexpr int kSceneGateMinPassed = 19;

/// What differs from the rule's run, one item per setting; empty when the run may be judged.
std::vector<std::string> scene_gate_rule_deviations(const SceneGateRun& run);

/// The gate's verdict on a run in which `passed` frames passed
struct SceneGateVerdict {
  bool judged = false;  ///< Only the rule's run is judged
  bool passed = false;
  int exit_code = 0;    ///< 0 passed or not judged, 1 failed
  std::string line;     ///< "scene gate: not judged (...)" or "scene gate (at least 19 of the 20 frames): PASS/FAIL"
};
SceneGateVerdict scene_gate_verdict(const SceneGateRun& run, int passed);

/// Rotation angle of a.linear()^T b.linear() [rad], in [0, pi].
double rotation_angle(const Eigen::Isometry3d& a, const Eigen::Isometry3d& b);

/// True if the pose is more than far_distance (3D) or far_angle (full rotation) from the truth.
bool is_far_pose(const Eigen::Isometry3d& pose, const Eigen::Isometry3d& truth, const SceneGateParams& params);

/// Every (dx, dy) with dx and dy in values, dx major: values.size()^2 offsets.
SceneGateOffsets grid_offsets(const std::vector<double>& values);

/// The hint for an offset: the truth moved by (dx, dy, 0); z and the rotation are the truth's.
Eigen::Isometry3d scene_gate_hint(const Eigen::Isometry3d& truth, const Eigen::Vector2d& offset);

/// The first frame as the initial search gets it (OdometryEstimationLocalization::run_init_search): the preprocessed
/// points in the IMU frame, with covariances from the preprocessed neighbors.
gtsam_points::PointCloud::ConstPtr make_search_frame(const glim::PreprocessedFrame& preprocessed, const Eigen::Isometry3d& T_lidar_imu, int num_threads);

/// Score every candidate that the generator makes from the hint with score_candidate, without a deadline, and
/// measure each registered pose against the truth.
SceneGatePoses score_scene_gate_hint(
  const MapManager& map,
  const gtsam_points::PointCloud::ConstPtr& frame,
  const Eigen::Isometry3d& truth,
  const Eigen::Vector2d& offset,
  const PoseCandidateGenerator& generator,
  const CandidateScorerParams& scorer,
  const SceneGateParams& params);

/// The verdict of one frame. A score that is not a number counts as not below the limit.
SceneGateFrame judge_scene_gate_frame(int index, const SceneGatePoses& poses, const SceneGateParams& params);

}  // namespace glim_localization::test
