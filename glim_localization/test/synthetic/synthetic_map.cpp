#include "synthetic_map.hpp"
#include "synthetic_scene.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <random>
#include <stdexcept>

#include <boost/format.hpp>

#include <gtsam/base/serialization.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/navigation/ImuBias.h>
#include <gtsam/nonlinear/Values.h>

#include <gtsam_points/features/covariance_estimation.hpp>
#include <gtsam_points/types/point_cloud_cpu.hpp>

#include <glim/mapping/sub_map.hpp>

namespace glim_localization::test {
namespace {

using PointVector = std::vector<Eigen::Vector4d, Eigen::aligned_allocator<Eigen::Vector4d>>;

constexpr double kHalfWidth = 5.0;
constexpr double kHeight = 3.0;
constexpr double kMargin = 20.0;
constexpr double kPillarInterval = 7.0;
constexpr double kPillarHalfSize = 0.3;
constexpr double kPillarInset = 1.0;
constexpr double kCrossWallOffset = 3.0;
constexpr double kCrossWallInterval = 5.3;
constexpr double kCrossWallLength = 2.5;  // Leaves the sensor path (|y| <= 1 m) clear
// Thinner than the voxels on purpose. At 0.4 m, voxels holding both faces average them into
// a plane at the wall center, which biases VGICP along x by up to 0.3 m.
constexpr double kCrossWallThickness = 0.05;

// Asymmetric scene (SyntheticMapParams::asymmetric). Side walls at different distances from the path, so that a pose
// turned by 180 deg sees them swapped; boxes whose sizes and spacing come from Weyl sequences of irrational steps,
// so that no two are alike and no spacing repeats; one side branch through the far wall.
constexpr double kAsymWallPositiveY = 5.0;
constexpr double kAsymWallNegativeY = -8.0;
constexpr double kAsymBranchXMin = 19.0;  // Seen from the trajectory (x from 5 to 25)
constexpr double kAsymBranchXMax = 22.5;
constexpr double kAsymBranchEndY = -13.0;  // Within submap_radius of the submap origin at x = 20
constexpr double kAsymPathClearance = 1.8;  // No box within this |y|: the sensor weaves within |y| <= 1 m
constexpr double kAsymWallGap = 0.3;        // Between a box and the wall behind it

void add_box_surface(PointVector& points, const Eigen::Vector3d& min, const Eigen::Vector3d& max, double step) {
  const auto samples = [step](double lo, double hi) {
    return std::max(2, static_cast<int>(std::ceil((hi - lo) / step)) + 1);
  };
  const Eigen::Vector3i n(samples(min.x(), max.x()), samples(min.y(), max.y()), samples(min.z(), max.z()));
  const Eigen::Vector3d delta = (max - min).cwiseQuotient((n - Eigen::Vector3i::Ones()).cast<double>());

  for (int axis = 0; axis < 3; axis++) {
    const int u = (axis + 1) % 3;
    const int v = (axis + 2) % 3;
    for (const double fixed : {min[axis], max[axis]}) {
      for (int i = 0; i < n[u]; i++) {
        for (int j = 0; j < n[v]; j++) {
          Eigen::Vector4d p(0.0, 0.0, 0.0, 1.0);
          p[axis] = fixed;
          p[u] = min[u] + i * delta[u];
          p[v] = min[v] + j * delta[v];
          points.push_back(p);
        }
      }
    }
  }
}

// Pillars and boxes break the translational symmetry along the corridor.
std::vector<SceneBox> scene_obstacles(const SyntheticMapParams& params) {
  if (params.plain) {
    return {};
  }
  const double x_min = -kMargin;
  const double x_max = (params.num_submaps - 1) * params.submap_spacing + kMargin;
  std::vector<SceneBox> boxes;

  const double pillar_y = kHalfWidth - kPillarInset;
  int index = 0;
  for (double x = x_min + kPillarInterval; x < x_max; x += kPillarInterval, index++) {
    const double y = index % 2 == 0 ? pillar_y : -pillar_y;
    const Eigen::Vector3d half(kPillarHalfSize, kPillarHalfSize, 0.0);
    boxes.push_back({Eigen::Vector3d(x, y, 0.0) - half, Eigen::Vector3d(x, y, kHeight) + half});
  }
  for (double x = x_min + 11.0; x < x_max; x += 17.0) {
    const double y = std::fmod(x * 0.37, 2.0) - 1.0;
    boxes.push_back({Eigen::Vector3d(x, y, 0.0), Eigen::Vector3d(x + 1.2, y + 0.8, 0.9)});
  }
  if (params.cross_walls) {
    bool positive_side = true;
    for (double x = x_min + kCrossWallOffset; x < x_max; x += kCrossWallInterval, positive_side = !positive_side) {
      const double y_min = positive_side ? kHalfWidth - kCrossWallLength : -kHalfWidth;
      boxes.push_back({Eigen::Vector3d(x, y_min, 0.0), Eigen::Vector3d(x + kCrossWallThickness, y_min + kCrossWallLength, kHeight)});
    }
  }
  return boxes;
}

double fractional(double v) {
  return v - std::floor(v);
}

// Points on an axis-aligned rectangle (a SceneBox with one zero extent) at the given interval, each once.
void add_rectangle(PointVector& points, const SceneBox& rect, double step) {
  const Eigen::Vector3d extent = rect.max - rect.min;
  int flat = 0;
  extent.minCoeff(&flat);
  const int u = (flat + 1) % 3;
  const int v = (flat + 2) % 3;
  const int nu = static_cast<int>(std::floor(extent[u] / step + 1e-9)) + 1;
  const int nv = static_cast<int>(std::floor(extent[v] / step + 1e-9)) + 1;
  for (int i = 0; i < nu; i++) {
    for (int j = 0; j < nv; j++) {
      Eigen::Vector4d p(0.0, 0.0, 0.0, 1.0);
      p[flat] = rect.min[flat];
      p[u] = rect.min[u] + i * step;
      p[v] = rect.min[v] + j * step;
      points.push_back(p);
    }
  }
}

// Floor, side walls and the side branch of the asymmetric scene, as rectangles.
std::vector<SceneBox> asymmetric_structure(const SyntheticMapParams& params) {
  const double x_min = -kMargin;
  const double x_max = (params.num_submaps - 1) * params.submap_spacing + kMargin;
  const double y_pos = kAsymWallPositiveY;
  const double y_neg = kAsymWallNegativeY;
  std::vector<SceneBox> rects;
  rects.push_back({Eigen::Vector3d(x_min, y_neg, 0.0), Eigen::Vector3d(x_max, y_pos, 0.0)});
  rects.push_back({Eigen::Vector3d(x_min, y_pos, 0.0), Eigen::Vector3d(x_max, y_pos, kHeight)});
  if (x_max <= kAsymBranchXMax) {
    // Too short for the branch: a plain wall
    rects.push_back({Eigen::Vector3d(x_min, y_neg, 0.0), Eigen::Vector3d(x_max, y_neg, kHeight)});
    return rects;
  }
  const double bx0 = kAsymBranchXMin;
  const double bx1 = kAsymBranchXMax;
  const double by = kAsymBranchEndY;
  rects.push_back({Eigen::Vector3d(x_min, y_neg, 0.0), Eigen::Vector3d(bx0, y_neg, kHeight)});
  rects.push_back({Eigen::Vector3d(bx1, y_neg, 0.0), Eigen::Vector3d(x_max, y_neg, kHeight)});
  rects.push_back({Eigen::Vector3d(bx0, by, 0.0), Eigen::Vector3d(bx1, y_neg, 0.0)});      // Branch floor
  rects.push_back({Eigen::Vector3d(bx0, by, 0.0), Eigen::Vector3d(bx0, y_neg, kHeight)});  // Branch side walls
  rects.push_back({Eigen::Vector3d(bx1, by, 0.0), Eigen::Vector3d(bx1, y_neg, kHeight)});
  rects.push_back({Eigen::Vector3d(bx0, by, 0.0), Eigen::Vector3d(bx1, by, kHeight)});  // Branch end wall
  return rects;
}

// Boxes of the asymmetric scene on both sides of the path, none in front of the branch.
std::vector<SceneBox> asymmetric_obstacles(const SyntheticMapParams& params) {
  const double x_min = -kMargin;
  const double x_max = (params.num_submaps - 1) * params.submap_spacing + kMargin;
  std::vector<SceneBox> boxes;
  for (const int side : {1, -1}) {
    const double phase = side > 0 ? 0.0 : 0.5;
    const double wall = side > 0 ? kAsymWallPositiveY : -kAsymWallNegativeY;  // Distance of the wall from y = 0
    const double max_depth = side > 0 ? 1.4 : 3.2;                             // The far side has more room
    double x = x_min + (side > 0 ? 1.0 : 2.1);
    for (int k = 1;; k++) {
      const auto weyl = [k, phase](double alpha) { return fractional(alpha * k + phase); };
      const double length = 0.5 + 2.0 * weyl(0.6180339887);
      if (x + length > x_max - 1.0) {
        break;
      }
      const double near = kAsymPathClearance + 0.9 * weyl(0.3166247904);
      const double depth = std::min(0.5 + max_depth * weyl(0.4142135624), wall - kAsymWallGap - near);
      const double height = 0.8 + 2.2 * weyl(0.7320508076);
      const double gap = 0.8 + 2.2 * weyl(0.2360679775);
      if (side < 0 && x < kAsymBranchXMax + 1.0 && x + length > kAsymBranchXMin - 1.0) {
        x = kAsymBranchXMax + 1.0;  // Keep the branch opening in view
        continue;
      }
      const double y0 = side > 0 ? near : -near - depth;
      boxes.push_back({Eigen::Vector3d(x, y0, 0.0), Eigen::Vector3d(x + length, y0 + depth, height)});
      x += length + gap;
    }
  }
  return boxes;
}

PointVector make_asymmetric_scene(const SyntheticMapParams& params) {
  const double step = params.point_spacing;
  PointVector points;
  for (const auto& rect : asymmetric_structure(params)) {
    add_rectangle(points, rect, step);
  }
  for (const auto& box : asymmetric_obstacles(params)) {
    add_box_surface(points, box.min, box.max, step);
  }

  std::mt19937 rng(params.seed);
  std::normal_distribution<double> noise(0.0, params.noise_sigma);
  for (auto& p : points) {
    // Named draws: the order of function arguments is unspecified, and GCC differs between amd64 and arm64
    const double nx = noise(rng);
    const double ny = noise(rng);
    const double nz = noise(rng);
    p.head<3>() += Eigen::Vector3d(nx, ny, nz);
  }
  return points;
}

PointVector make_scene(const SyntheticMapParams& params) {
  if (params.asymmetric) {
    return make_asymmetric_scene(params);
  }
  const double x_min = -kMargin;
  const double x_max = (params.num_submaps - 1) * params.submap_spacing + kMargin;
  const double step = params.point_spacing;
  PointVector points;

  for (double x = x_min; x <= x_max; x += step) {
    for (double y = -kHalfWidth; y <= kHalfWidth; y += step) {
      points.emplace_back(x, y, 0.0, 1.0);
    }
    for (double z = step; z <= kHeight; z += step) {
      points.emplace_back(x, -kHalfWidth, z, 1.0);
      points.emplace_back(x, kHalfWidth, z, 1.0);
    }
  }

  for (const auto& box : scene_obstacles(params)) {
    add_box_surface(points, box.min, box.max, step);
  }

  std::mt19937 rng(params.seed);
  std::normal_distribution<double> noise(0.0, params.noise_sigma);
  for (auto& p : points) {
    // Named draws: the order of function arguments is unspecified, and GCC differs between amd64 and arm64
    const double nx = noise(rng);
    const double ny = noise(rng);
    const double nz = noise(rng);
    p.head<3>() += Eigen::Vector3d(nx, ny, nz);
  }
  return points;
}

Eigen::Isometry3d origin_pose(const SyntheticMapParams& params, int id) {
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.linear() = Eigen::AngleAxisd(0.1 * id - 0.3, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  T.translation() = Eigen::Vector3d(id * params.submap_spacing, 0.0, 1.0);
  return T;
}

glim::EstimationFrame::Ptr make_origin_frame(int id, const Eigen::Isometry3d& T_world_origin) {
  glim::EstimationFrame::Ptr frame(new glim::EstimationFrame);
  frame->id = id;
  frame->stamp = static_cast<double>(id);
  frame->T_lidar_imu.setIdentity();
  frame->T_world_lidar = T_world_origin;
  frame->T_world_imu = T_world_origin;
  frame->v_world_imu.setZero();
  frame->imu_bias.setZero();
  frame->frame_id = glim::FrameID::IMU;
  return frame;
}

}  // namespace

std::vector<SceneBox> make_scene_boxes(const SyntheticMapParams& params) {
  if (params.asymmetric) {
    std::vector<SceneBox> boxes = asymmetric_structure(params);
    const auto obstacles = asymmetric_obstacles(params);
    boxes.insert(boxes.end(), obstacles.begin(), obstacles.end());
    return boxes;
  }
  const double x_min = -kMargin;
  const double x_max = (params.num_submaps - 1) * params.submap_spacing + kMargin;

  std::vector<SceneBox> boxes;
  boxes.push_back({Eigen::Vector3d(x_min, -kHalfWidth, 0.0), Eigen::Vector3d(x_max, kHalfWidth, 0.0)});
  boxes.push_back({Eigen::Vector3d(x_min, -kHalfWidth, 0.0), Eigen::Vector3d(x_max, -kHalfWidth, kHeight)});
  boxes.push_back({Eigen::Vector3d(x_min, kHalfWidth, 0.0), Eigen::Vector3d(x_max, kHalfWidth, kHeight)});
  const auto obstacles = scene_obstacles(params);
  boxes.insert(boxes.end(), obstacles.begin(), obstacles.end());
  return boxes;
}

SyntheticPoints make_synthetic_world_points(const SyntheticMapParams& params) {
  if (params.num_submaps <= 0 || params.point_spacing <= 0.0) {
    throw std::invalid_argument("invalid synthetic map parameters");
  }
  // Submap origins are scene poses shifted by world_offset, so the world frame is the scene frame shifted.
  SyntheticPoints points = make_scene(params);
  for (auto& p : points) {
    p.head<3>() += params.world_offset;
  }
  return points;
}

std::string lzf_encode_literals(const std::string& data) {
  std::string encoded;
  for (size_t i = 0; i < data.size(); i += 32) {
    const size_t len = std::min<size_t>(32, data.size() - i);
    encoded.push_back(static_cast<char>(len - 1));
    encoded.append(data, i, len);
  }
  return encoded;
}

void write_synthetic_pcd(const std::string& path, const SyntheticPoints& points, PcdEncoding encoding, bool double_xyz) {
  std::ofstream ofs(path, std::ios::binary | std::ios::trunc);
  const int size = double_xyz ? 8 : 4;
  const char* data = encoding == PcdEncoding::Ascii ? "ascii" : encoding == PcdEncoding::Binary ? "binary" : "binary_compressed";
  ofs << "# .PCD v0.7 - synthetic test data\n"
      << "VERSION 0.7\n"
      << "FIELDS x y z intensity\n"
      << "SIZE " << size << " " << size << " " << size << " 4\n"
      << "TYPE F F F F\n"
      << "COUNT 1 1 1 1\n"
      << "WIDTH " << points.size() << "\n"
      << "HEIGHT 1\n"
      << "VIEWPOINT 0 0 0 1 0 0 0\n"
      << "POINTS " << points.size() << "\n"
      << "DATA " << data << "\n";

  if (encoding == PcdEncoding::BinaryCompressed) {
    // Field-major: all x, then all y, all z and all intensities.
    std::string raw;
    for (int axis = 0; axis < 4; axis++) {
      for (size_t i = 0; i < points.size(); i++) {
        if (axis == 3) {
          const float intensity = static_cast<float>(i % 256);
          raw.append(reinterpret_cast<const char*>(&intensity), sizeof(intensity));
        } else if (double_xyz) {
          const double value = points[i][axis];
          raw.append(reinterpret_cast<const char*>(&value), sizeof(value));
        } else {
          const float value = static_cast<float>(points[i][axis]);
          raw.append(reinterpret_cast<const char*>(&value), sizeof(value));
        }
      }
    }
    const std::string compressed = lzf_encode_literals(raw);
    const uint32_t sizes[2] = {static_cast<uint32_t>(compressed.size()), static_cast<uint32_t>(raw.size())};
    ofs.write(reinterpret_cast<const char*>(sizes), sizeof(sizes));
    ofs << compressed;
    if (!ofs) {
      throw std::runtime_error("failed to write " + path);
    }
    return;
  }

  for (size_t i = 0; i < points.size(); i++) {
    const float intensity = static_cast<float>(i % 256);
    if (encoding == PcdEncoding::Ascii) {
      ofs << (boost::format("%.17g %.17g %.17g %g\n") % points[i].x() % points[i].y() % points[i].z() % intensity).str();
      continue;
    }
    for (int axis = 0; axis < 3; axis++) {
      if (double_xyz) {
        const double value = points[i][axis];
        ofs.write(reinterpret_cast<const char*>(&value), sizeof(value));
      } else {
        const float value = static_cast<float>(points[i][axis]);
        ofs.write(reinterpret_cast<const char*>(&value), sizeof(value));
      }
    }
    ofs.write(reinterpret_cast<const char*>(&intensity), sizeof(intensity));
  }
  if (!ofs) {
    throw std::runtime_error("failed to write " + path);
  }
}

void write_synthetic_ply(const std::string& path, const SyntheticPoints& points, PlyEncoding encoding, const PlyOptions& options) {
  std::ofstream ofs(path, std::ios::binary | std::ios::trunc);
  const char* xyz_type = options.double_xyz ? "double" : "float";
  const bool ascii = encoding == PlyEncoding::Ascii;
  ofs << "ply\n"
      << "format " << (ascii ? "ascii" : "binary_little_endian") << " 1.0\n"
      << "comment synthetic test data\n"
      << "obj_info generated by glim_localization tests\n";
  if (options.lists) {
    ofs << "element material 2\n"
        << "property uchar id\n"
        << "property list uchar int refs\n";
  }
  ofs << "element vertex " << points.size() << "\n"
      << "property float intensity\n"
      << "property " << xyz_type << " x\n"
      << "property " << xyz_type << " y\n"
      << "property " << xyz_type << " z\n"
      << "property float32 nx\nproperty float32 ny\nproperty float32 nz\n"
      << "property uchar red\nproperty uint8 green\nproperty uchar blue\n";
  if (options.lists) {
    ofs << "property list uchar int labels\n"
        << "element face 1\n"
        << "property list uchar int vertex_indices\n";
  }
  ofs << "end_header\n";

  const auto write = [&](const auto value) { ofs.write(reinterpret_cast<const char*>(&value), sizeof(value)); };
  if (options.lists) {
    // material: id 7 with refs [1, 2], id 8 with no refs
    if (ascii) {
      ofs << "7 2 1 2\n8 0\n";
    } else {
      write(uint8_t(7));
      write(uint8_t(2));
      write(int32_t(1));
      write(int32_t(2));
      write(uint8_t(8));
      write(uint8_t(0));
    }
  }
  for (size_t i = 0; i < points.size(); i++) {
    const float intensity = static_cast<float>(i % 256);
    const uint8_t color = static_cast<uint8_t>(i % 200);
    const int labels = static_cast<int>(i % 3);  // 0 to 2 list items
    if (ascii) {
      ofs << (boost::format("%g %.17g %.17g %.17g 0 0 1 %d %d %d") % intensity % points[i].x() % points[i].y() % points[i].z() % int(color) %
              int(color) % int(color))
               .str();
      if (options.lists) {
        ofs << " " << labels;
        for (int j = 0; j < labels; j++) {
          ofs << " " << j;
        }
      }
      ofs << "\n";
      continue;
    }
    write(intensity);
    for (int axis = 0; axis < 3; axis++) {
      if (options.double_xyz) {
        write(points[i][axis]);
      } else {
        write(static_cast<float>(points[i][axis]));
      }
    }
    write(0.0f);
    write(0.0f);
    write(1.0f);
    write(color);
    write(color);
    write(color);
    if (options.lists) {
      write(static_cast<uint8_t>(labels));
      for (int j = 0; j < labels; j++) {
        write(int32_t(j));
      }
    }
  }
  if (options.lists) {
    if (ascii) {
      ofs << "3 0 1 2\n";
    } else {
      write(uint8_t(3));
      write(int32_t(0));
      write(int32_t(1));
      write(int32_t(2));
    }
  }
  if (!ofs) {
    throw std::runtime_error("failed to write " + path);
  }
}

SyntheticMap write_synthetic_dump(const std::string& path, const SyntheticMapParams& params) {
  if (params.num_submaps <= 0 || params.point_spacing <= 0.0) {
    throw std::invalid_argument("invalid synthetic map parameters");
  }
  std::filesystem::create_directories(path);

  const PointVector scene = make_scene(params);
  const double sq_radius = params.submap_radius * params.submap_radius;

  SyntheticMap map;
  gtsam::Values values;
  for (int i = 0; i < params.num_submaps; i++) {
    const Eigen::Isometry3d T_scene_origin = origin_pose(params, i);
    Eigen::Isometry3d T_world_origin = T_scene_origin;
    T_world_origin.translation() += params.world_offset;

    const Eigen::Isometry3d T_origin_scene = T_scene_origin.inverse();
    PointVector local;
    for (const auto& p : scene) {
      if ((p.head<3>() - T_scene_origin.translation()).squaredNorm() < sq_radius) {
        local.emplace_back(T_origin_scene * p);
      }
    }

    auto cloud = std::make_shared<gtsam_points::PointCloudCPU>(local);
    cloud->add_covs(gtsam_points::estimate_covariances(cloud->points, cloud->size()));

    glim::SubMap submap;
    submap.id = i;
    submap.T_world_origin = T_world_origin;
    submap.T_origin_endpoint_L.setIdentity();
    submap.T_origin_endpoint_R.setIdentity();
    submap.frame = cloud;
    // SubMap::load always parses per-frame fields, so one origin frame is required.
    const auto frame = make_origin_frame(i, T_world_origin);
    submap.frames = {frame};
    submap.odom_frames = {frame};
    submap.save((boost::format("%s/%06d") % path % i).str());

    using gtsam::symbol_shorthand::B;
    using gtsam::symbol_shorthand::E;
    using gtsam::symbol_shorthand::V;
    using gtsam::symbol_shorthand::X;
    const gtsam::Pose3 pose(T_world_origin.matrix());
    values.insert(X(i), pose);
    for (int side = 0; side < 2; side++) {
      values.insert(E(2 * i + side), pose);
      values.insert(V(2 * i + side), gtsam::Vector3(gtsam::Vector3::Zero()));
      values.insert(B(2 * i + side), gtsam::imuBias::ConstantBias());
    }

    SyntheticSubmapTruth truth;
    truth.id = i;
    truth.T_world_origin = T_world_origin;
    truth.num_points = cloud->size();
    map.submaps.push_back(truth);
  }

  gtsam::serializeToBinaryFile(values, path + "/values.bin");

  std::ofstream graph(path + "/graph.txt");
  graph << "num_submaps: " << params.num_submaps << "\n"
        << "num_all_frames: " << params.num_submaps << "\n"
        << "num_matching_cost_factors: 0\n";
  if (!graph) {
    throw std::runtime_error("failed to write graph.txt");
  }
  return map;
}

}  // namespace glim_localization::test
