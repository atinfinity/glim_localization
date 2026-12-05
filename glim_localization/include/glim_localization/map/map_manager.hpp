#pragma once

#include <cstddef>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <glim_localization/map/map_tile.hpp>

namespace glim_localization {

struct MapManagerParams {
  std::vector<double> voxel_resolutions = {0.5, 1.0, 2.0};  ///< Fine to coarse [m]
};

/// Fill tile.voxel_bounds from tile.points and the CPU voxelmaps of tile.voxelmaps. Leaves it empty (no prefilter) if
/// the tile has no points or a voxelmap that is not a GaussianVoxelMapCPU. MapManager::load calls it for every tile.
void compute_voxel_bounds(MapTile& tile);

/// Holds a prebuilt map as an immutable snapshot.
/// All methods are thread-safe, and returned tiles stay valid after a reload.
class MapManager {
public:
  explicit MapManager(const MapManagerParams& params = MapManagerParams());
  ~MapManager();

  MapManager(const MapManager&) = delete;
  MapManager& operator=(const MapManager&) = delete;

  /// Load a map directory. On failure, returns false and keeps the current map.
  bool load(const std::string& path);

  size_t size() const;

  /// @return Where the points of the current map came from, as load_map reports it ("glim_dump", "pcd", "ply" or
  /// "unknown"; empty before the first load)
  std::string source() const;

  /// @return The tile with the given dump id, or nullptr
  MapTile::ConstPtr tile(int id) const;

  /// @return Every tile of the current map, sorted by id (empty before the first load)
  std::vector<MapTile::ConstPtr> tiles() const;

  /// Find up to k tiles whose world bounding boxes are within radius of the pose position (3D distance to the box,
  /// 0 inside it).
  /// @return Tiles sorted by box distance, then origin distance, then id
  std::vector<MapTile::ConstPtr> query(const Eigen::Isometry3d& T_world_imu, double radius, int k) const;

private:
  struct State;

  std::shared_ptr<const State> snapshot() const;

  MapManagerParams params_;
  mutable std::mutex mutex_;
  std::shared_ptr<const State> state_;
};

/// The largest number of tiles whose world bounding boxes are within radius of the centre of one tile's bounding box
/// (the box distance of MapManager::query, the radius included). 0 without tiles, or for a radius that is not positive
/// and finite. Above 2000 tiles, 2000 of the centres are tested, spread evenly over the order of `tiles`,
/// so a dense region smaller than that step can be missed.
int max_tiles_within(const std::vector<MapTile::ConstPtr>& tiles, double radius);

}  // namespace glim_localization
