// The scene gate of the relocalizer rule (docs/progress/2026-12-05-relocalizer-rule.md). Not installed, not a ctest:
// with the defaults it registers 20 frames x 121 hints x 24 yaw candidates (about 58,000 registrations).
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <vector>

#include <glim/preprocess/cloud_preprocessor.hpp>
#include <glim/util/config.hpp>

#include <glim_localization/map/map_manager.hpp>
#include <glim_localization/odometry/localization_backend.hpp>
#include <glim_localization/odometry/odometry_estimation_localization.hpp>
#include <glim_localization/relocalization/pose_candidates.hpp>
#include <glim_localization/replay/replay_dataset.hpp>

#include "synthetic/scene_gate.hpp"

using namespace glim_localization;
using namespace glim_localization::test;

namespace {

// The rule's frames (indices 0, 6, ..., 114), offsets ({-10, -8, ..., 10} m in x and y) and pass count
const std::vector<int> kRuleFrames = {0, 6, 12, 18, 24, 30, 36, 42, 48, 54, 60, 66, 72, 78, 84, 90, 96, 102, 108, 114};
const std::vector<double> kRuleOffsets = {-10.0, -8.0, -6.0, -4.0, -2.0, 0.0, 2.0, 4.0, 6.0, 8.0, 10.0};
constexpr int kRuleMinPassed = 19;
constexpr int kRuleThreads = 4;

struct UsageError : std::runtime_error {
  using std::runtime_error::runtime_error;
};

void usage() {
  std::cerr << "usage: scene_gate --data <dataset> --map <map> --config <config dir> [--frames i,j,...] [--offsets a,b,...]\n"
            << "                  [--threads N] [--csv <path>]\n"
            << "  Registers every yaw candidate (the config's init_yaw_search range and step) of every hint (the truth of\n"
            << "  traj_gt.txt moved by (dx, dy), dx and dy in --offsets) with score_candidate and no deadline, and prints per\n"
            << "  frame the highest score among the poses more than 1 m or 30 deg from the truth. A frame passes when they all\n"
            << "  score below 0.7. Defaults: the frames 0, 6, ..., 114, the offsets -10, -8, ..., 10 m, 4 threads; the gate\n"
            << "  (at least 19 of the 20 frames pass) is judged only with the default frames and offsets.\n"
            << "  --csv: one row per registered pose. Exit codes: 0 passed or not judged, 1 failed, 2 bad arguments or input.\n";
}

template <typename T>
std::vector<T> parse_list(const std::string& text, const std::string& option) {
  std::vector<T> values;
  std::stringstream ss(text);
  std::string item;
  while (std::getline(ss, item, ',')) {
    std::istringstream is(item);
    T value;
    if (!(is >> value) || !is.eof() || (std::is_floating_point_v<T> && !std::isfinite(static_cast<double>(value)))) {
      throw UsageError(option + ": invalid value \"" + item + "\"");
    }
    values.push_back(value);
  }
  if (values.empty()) {
    throw UsageError(option + " is empty");
  }
  return values;
}

// traj_gt.txt rows (stamp x y z qx qy qz qw), checked against the dataset's frame stamps
std::vector<Eigen::Isometry3d> read_truth(const ReplayDataset& dataset) {
  if (!dataset.has_ground_truth()) {
    throw UsageError("the dataset has no traj_gt.txt");
  }
  std::ifstream ifs(dataset.ground_truth_path());
  std::vector<Eigen::Isometry3d> truth;
  std::string line;
  while (std::getline(ifs, line)) {
    if (line.empty() || line[0] == '#') {
      continue;
    }
    std::istringstream is(line);
    double stamp, x, y, z, qx, qy, qz, qw;
    if (!(is >> stamp >> x >> y >> z >> qx >> qy >> qz >> qw)) {
      throw UsageError("traj_gt.txt: malformed row: " + line);
    }
    const size_t i = truth.size();
    if (i >= dataset.frames().size() || std::abs(stamp - dataset.frames()[i].stamp_ns * 1e-9) > 1e-6) {
      throw UsageError("traj_gt.txt row " + std::to_string(i) + " does not match the frame stamps of the dataset");
    }
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
    T.linear() = Eigen::Quaterniond(qw, qx, qy, qz).normalized().toRotationMatrix();
    T.translation() = Eigen::Vector3d(x, y, z);
    truth.push_back(T);
  }
  if (truth.size() != dataset.frames().size()) {
    throw UsageError("traj_gt.txt has " + std::to_string(truth.size()) + " rows for " + std::to_string(dataset.frames().size()) + " frames");
  }
  return truth;
}

double deg(double rad) {
  return rad * 180.0 / M_PI;
}

}  // namespace

int main(int argc, char** argv) {
  std::string data, map_path, config, csv_path;
  std::vector<int> frames = kRuleFrames;
  std::vector<double> offset_values = kRuleOffsets;
  int threads = kRuleThreads;
  try {
    for (int i = 1; i < argc; i++) {
      const std::string arg = argv[i];
      if (i + 1 >= argc) {
        throw UsageError(arg == "--help" ? "" : "missing value for " + arg);
      }
      const std::string value = argv[++i];
      if (arg == "--data") {
        data = value;
      } else if (arg == "--map") {
        map_path = value;
      } else if (arg == "--config") {
        config = value;
      } else if (arg == "--frames") {
        frames = parse_list<int>(value, arg);
      } else if (arg == "--offsets") {
        offset_values = parse_list<double>(value, arg);
      } else if (arg == "--threads") {
        threads = parse_list<int>(value, arg).front();
        if (threads < 1 || value.find(',') != std::string::npos) {
          throw UsageError("--threads must be one positive number");
        }
      } else if (arg == "--csv") {
        csv_path = value;
      } else {
        throw UsageError("unknown option " + arg);
      }
    }
    if (data.empty() || map_path.empty() || config.empty()) {
      throw UsageError("--data, --map and --config are required");
    }
  } catch (const UsageError& e) {
    if (e.what()[0]) {
      std::cerr << "error: " << e.what() << "\n";
    }
    usage();
    return 2;
  }

  try {
    glim::GlobalConfig::instance(config, true);
    const auto params = make_localization_params(localization_backend_from_config());
    // The scorer of the shipped search (init_search_params), with the gate's thread count
    CandidateScorerParams scorer = init_search_params(*params, Eigen::Vector3d::Zero()).scorer;
    scorer.map_factors.num_threads = threads;
    const YawCandidateGenerator generator(params->init_yaw_search.range, params->init_yaw_search.step);
    const SceneGateParams gate;

    const auto dataset = ReplayDataset::open(data);
    const auto truth = read_truth(dataset);
    for (const int index : frames) {
      if (index < 0 || index >= static_cast<int>(dataset.frames().size())) {
        throw UsageError("frame " + std::to_string(index) + " is not in the dataset (" + std::to_string(dataset.frames().size()) + " frames)");
      }
    }
    auto map = std::make_shared<MapManager>(localization_map_params(*params));
    if (!map->load(map_path)) {
      throw UsageError("cannot load the map " + map_path);
    }

    std::ofstream csv;
    if (!csv_path.empty()) {
      csv.open(csv_path, std::ios::trunc);
      if (!csv) {
        throw UsageError("cannot write " + csv_path);
      }
      csv << "frame,dx,dy,yaw_offset_deg,score,num_tiles,distance_m,angle_deg,far,x,y,z,qx,qy,qz,qw\n";
    }

    const SceneGateOffsets offsets = grid_offsets(offset_values);
    std::printf(
      "scene gate: %zu frames x %zu hints, %d threads, %d iterations; a wrong pose (more than %g m or %g deg from the truth) must score below %.2f\n", frames.size(),
      offsets.size(), threads, scorer.max_iterations, gate.far_distance, deg(gate.far_angle), gate.max_far_score);
    std::fflush(stdout);

    glim::CloudPreprocessor preprocessor;
    int passed = 0;
    for (const int index : frames) {
      const auto begin = std::chrono::steady_clock::now();
      const auto cloud = make_search_frame(*preprocessor.preprocess(dataset.load_cloud(index)), params->T_lidar_imu, threads);
      if (static_cast<int>(cloud->size()) < params->init_yaw_search.min_points) {
        // The search would wait for a larger frame (init_yaw_search_min_points); the gate has no later frame to use
        throw std::runtime_error("frame " + std::to_string(index) + " has " + std::to_string(cloud->size()) + " points, fewer than init_yaw_search_min_points");
      }

      SceneGatePoses poses;
      for (const auto& offset : offsets) {
        const auto hint_poses = score_scene_gate_hint(*map, cloud, truth[index], offset, generator, scorer, gate);
        poses.insert(poses.end(), hint_poses.begin(), hint_poses.end());
      }
      const SceneGateFrame result = judge_scene_gate_frame(index, poses, gate);
      passed += result.passed ? 1 : 0;

      for (const auto& p : poses) {
        if (!csv.is_open()) {
          break;
        }
        const Eigen::Vector3d t = p.score.T_world_imu.translation();
        const Eigen::Quaterniond q(p.score.T_world_imu.linear());
        char row[512];
        std::snprintf(
          row, sizeof(row), "%d,%g,%g,%.6g,%.6f,%d,%.6f,%.4f,%d,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g\n", index, p.hint_offset.x(), p.hint_offset.y(),
          deg(p.score.candidate.yaw_offset), p.score.score, p.score.num_tiles, p.distance, deg(p.angle), p.far ? 1 : 0, t.x(), t.y(), t.z(), q.x(), q.y(),
          q.z(), q.w());
        csv << row;
      }

      const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count();
      std::printf("frame %d: %zu points, %d poses, %d wrong; highest wrong score %.4f", index, cloud->size(), result.num_poses, result.num_far, result.max_far_score);
      if (result.worst) {
        const auto& w = *result.worst;
        std::printf(
          " (hint %+g %+g m, yaw candidate %+g deg, registered %.2f m and %.1f deg from the truth)", w.hint_offset.x(), w.hint_offset.y(),
          deg(w.score.candidate.yaw_offset), w.distance, deg(w.angle));
      }
      std::printf(": %s, %.1f s\n", result.passed ? "PASS" : "FAIL", seconds);
      std::fflush(stdout);
    }
    if (csv.is_open() && !csv) {
      throw std::runtime_error("failed to write " + csv_path);
    }

    std::printf("passed %d of %zu frames\n", passed, frames.size());
    if (frames != kRuleFrames || offset_values != kRuleOffsets) {
      std::printf("scene gate: not judged (not the rule's frames and offsets)\n");
      return 0;
    }
    const bool gate_passed = passed >= kRuleMinPassed;
    std::printf("scene gate (at least %d of the %zu frames): %s\n", kRuleMinPassed, kRuleFrames.size(), gate_passed ? "PASS" : "FAIL");
    return gate_passed ? 0 : 1;
  } catch (const UsageError& e) {
    std::cerr << "error: " << e.what() << std::endl;
    return 2;
  } catch (const std::exception& e) {
    std::cerr << "error: " << e.what() << std::endl;
    return 2;
  }
}
