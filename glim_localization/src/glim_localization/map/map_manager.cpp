#include <glim_localization/map/map_manager.hpp>

#include <algorithm>
#include <functional>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <limits>
#include <unordered_map>
#include <utility>

#include <spdlog/spdlog.h>

#include <gtsam_points/types/gaussian_voxelmap_cpu.hpp>

#include <glim_localization/map/map_io.hpp>

namespace glim_localization {

struct MapManager::State {
  std::string source;
  std::vector<MapTile::ConstPtr> tiles;
  std::unordered_map<int, MapTile::ConstPtr> tiles_by_id;
};

namespace {

void fill_voxel_bounds(MapTile& tile) {
  tile.voxel_bounds.clear();
  if (!tile.points) {
    return;
  }
  std::vector<VoxelBounds> bounds;
  for (const auto& level : tile.voxelmaps) {
    const auto voxelmap = std::dynamic_pointer_cast<const gtsam_points::GaussianVoxelMapCPU>(level);
    if (!voxelmap) {
      return;
    }
    // Points that insert() put in no voxel would only widen the box, which stays exact. An empty level keeps
    // min > max, so every point is outside it.
    VoxelBounds box;
    box.min = Eigen::Vector3i::Constant(std::numeric_limits<int>::max());
    box.max = Eigen::Vector3i::Constant(std::numeric_limits<int>::min());
    for (size_t i = 0; i < tile.points->size(); i++) {
      const Eigen::Vector3i coord = voxelmap->voxel_coord(tile.points->points[i]);
      box.min = box.min.cwiseMin(coord);
      box.max = box.max.cwiseMax(coord);
    }
    bounds.push_back(box);
  }
  tile.voxel_bounds = std::move(bounds);
}

MapTile::ConstPtr make_tile(const LoadedSubmap& submap, const std::vector<double>& resolutions) {
  auto tile = std::make_shared<MapTile>();
  tile->id = submap.id;
  tile->T_world_origin = submap.T_world_origin;
  tile->points = submap.points;

  for (const double resolution : resolutions) {
    auto voxelmap = std::make_shared<gtsam_points::GaussianVoxelMapCPU>(resolution);
    voxelmap->insert(*submap.points);
    tile->voxelmaps.push_back(voxelmap);
  }

  Eigen::Vector3d min = Eigen::Vector3d::Constant(std::numeric_limits<double>::infinity());
  Eigen::Vector3d max = -min;
  for (size_t i = 0; i < submap.points->size(); i++) {
    const Eigen::Vector3d p = submap.T_world_origin * submap.points->points[i].head<3>();
    min = min.cwiseMin(p);
    max = max.cwiseMax(p);
  }
  tile->bbox_min = min;
  tile->bbox_max = max;
  fill_voxel_bounds(*tile);
  return tile;
}

}  // namespace

void compute_voxel_bounds(MapTile& tile) {
  fill_voxel_bounds(tile);
}

MapManager::MapManager(const MapManagerParams& params) : params_(params) {}

MapManager::~MapManager() = default;

std::shared_ptr<const MapManager::State> MapManager::snapshot() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return state_;
}

bool MapManager::load(const std::string& path) {
  const auto& resolutions = params_.voxel_resolutions;
  if (resolutions.empty() || std::any_of(resolutions.begin(), resolutions.end(), [](double r) { return !(r > 0.0) || !std::isfinite(r); })) {
    spdlog::error("voxel_resolutions must be positive");
    return false;
  }
  // Map factors take the first level as the finest and the last as the coarsest, and the inlier ratio picks its level
  // by scanning them in this order.
  if (std::adjacent_find(resolutions.begin(), resolutions.end(), std::greater_equal<double>()) != resolutions.end()) {
    spdlog::error("voxel_resolutions must be strictly ascending");
    return false;
  }

  LoadedSubmaps submaps;
  std::string source;
  if (!load_map(path, submaps, &source)) {
    return false;
  }

  const auto start = std::chrono::steady_clock::now();
  auto state = std::make_shared<State>();
  state->source = std::move(source);
  state->tiles.reserve(submaps.size());
  for (const auto& submap : submaps) {
    auto tile = make_tile(submap, resolutions);
    state->tiles_by_id.emplace(tile->id, tile);
    state->tiles.push_back(std::move(tile));
  }

  const std::chrono::duration<double> elapsed = std::chrono::steady_clock::now() - start;
  spdlog::info("loaded {} map tiles from {} (voxelization {:.3f} s)", state->tiles.size(), path, elapsed.count());

  std::lock_guard<std::mutex> lock(mutex_);
  state_ = std::move(state);
  return true;
}

size_t MapManager::size() const {
  const auto state = snapshot();
  return state ? state->tiles.size() : 0;
}

std::string MapManager::source() const {
  const auto state = snapshot();
  return state ? state->source : std::string();
}

MapTile::ConstPtr MapManager::tile(int id) const {
  const auto state = snapshot();
  if (!state) {
    return nullptr;
  }
  const auto found = state->tiles_by_id.find(id);
  return found == state->tiles_by_id.end() ? nullptr : found->second;
}

std::vector<MapTile::ConstPtr> MapManager::tiles() const {
  const auto state = snapshot();
  if (!state) {
    return {};
  }
  std::vector<MapTile::ConstPtr> result = state->tiles;
  std::sort(result.begin(), result.end(), [](const auto& a, const auto& b) { return a->id < b->id; });
  return result;
}

std::vector<MapTile::ConstPtr> MapManager::query(const Eigen::Isometry3d& T_world_imu, double radius, int k) const {
  const auto state = snapshot();
  const Eigen::Vector3d center = T_world_imu.translation();
  if (!state || !(radius > 0.0) || !std::isfinite(radius) || k <= 0 || !center.allFinite()) {
    return {};
  }

  // Every tile is a candidate whose bounding box is within the radius (a tile that contains the pose has distance 0).
  // Rank by box distance, then origin distance, then id, and cut to k only after sorting, so ties resolve by id.
  struct Candidate {
    double box_sq_dist;
    double origin_sq_dist;
    const MapTile::ConstPtr* tile;
  };
  const double sq_radius = radius * radius;
  std::vector<Candidate> candidates;
  for (const auto& tile : state->tiles) {
    const Eigen::Vector3d outside = (tile->bbox_min - center).cwiseMax(center - tile->bbox_max).cwiseMax(0.0);
    const double box_sq_dist = outside.squaredNorm();
    if (box_sq_dist <= sq_radius) {
      candidates.push_back({box_sq_dist, (tile->T_world_origin.translation() - center).squaredNorm(), &tile});
    }
  }
  std::sort(candidates.begin(), candidates.end(), [](const Candidate& a, const Candidate& b) {
    if (a.box_sq_dist != b.box_sq_dist) {
      return a.box_sq_dist < b.box_sq_dist;
    }
    if (a.origin_sq_dist != b.origin_sq_dist) {
      return a.origin_sq_dist < b.origin_sq_dist;
    }
    return (*a.tile)->id < (*b.tile)->id;
  });

  std::vector<MapTile::ConstPtr> result;
  const size_t count = std::min(candidates.size(), static_cast<size_t>(k));
  result.reserve(count);
  for (size_t i = 0; i < count; i++) {
    result.push_back(*candidates[i].tile);
  }
  return result;
}

int max_tiles_within(const std::vector<MapTile::ConstPtr>& tiles, double radius) {
  if (!(radius > 0.0) || !std::isfinite(radius)) {
    return 0;
  }
  constexpr size_t kMaxCenters = 2000;
  const size_t num_centers = std::min(tiles.size(), kMaxCenters);
  std::ptrdiff_t max_count = 0;
  for (size_t i = 0; i < num_centers; i++) {
    const auto& from = *tiles[i * tiles.size() / num_centers];
    const Eigen::Vector3d center = 0.5 * (from.bbox_min + from.bbox_max);
    const auto count = std::count_if(tiles.begin(), tiles.end(), [&](const auto& tile) {
      return (tile->bbox_min - center).cwiseMax(center - tile->bbox_max).cwiseMax(0.0).squaredNorm() <= radius * radius;
    });
    max_count = std::max(max_count, count);
  }
  return static_cast<int>(max_count);
}

}  // namespace glim_localization
