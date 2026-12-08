#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <random>

#include <glim/preprocess/preprocessed_frame.hpp>

namespace glim_localization::test {

/// One scan of a spinning LiDAR in a room: rings x columns points (32 x 1024 = 32768 by default), from the origin to
/// the floor (z = -1.8 m) and the walls (x = +-20 m, y = +-15 m), with 2 cm of range noise from the given seed,
/// times over 0.1 s in the order of the columns and intensities from the ring. No points are invalid.
inline glim::RawPoints::Ptr make_spinning_scan(unsigned seed = 1, int rings = 32, int columns = 1024) {
  auto raw = std::make_shared<glim::RawPoints>();
  raw->stamp = 100.0;
  std::mt19937 mt(seed);
  std::normal_distribution<double> noise(0.0, 0.02);
  for (int c = 0; c < columns; ++c) {
    const double azimuth = 2.0 * M_PI * c / columns;
    for (int r = 0; r < rings; ++r) {
      const double elevation = (-15.0 + 30.0 * r / (rings - 1)) * M_PI / 180.0;
      const double dx = std::cos(elevation) * std::cos(azimuth);
      const double dy = std::cos(elevation) * std::sin(azimuth);
      const double dz = std::sin(elevation);
      double range = std::numeric_limits<double>::infinity();
      if (std::abs(dx) > 1e-9) range = std::min(range, 20.0 / std::abs(dx));
      if (std::abs(dy) > 1e-9) range = std::min(range, 15.0 / std::abs(dy));
      if (dz < -1e-9) range = std::min(range, 1.8 / -dz);
      range += noise(mt);
      raw->points.emplace_back(range * dx, range * dy, range * dz, 1.0);
      raw->times.push_back(0.1 * c / columns);
      raw->intensities.push_back(r);
    }
  }
  return raw;
}

}  // namespace glim_localization::test
