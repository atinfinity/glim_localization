// Writes a synthetic map dump and a matching replay dataset. Not installed.
#include <cerrno>
#include <climits>
#include <cstdlib>
#include <iostream>
#include <string>

#include "synthetic/synthetic_map.hpp"
#include "synthetic/synthetic_replay.hpp"

int main(int argc, char** argv) {
  // --scene and --submaps first, in any order, then the positional arguments as before
  std::string scene = "symmetric";
  int num_submaps = 5;
  bool bad_option = false;
  while (argc >= 3 && (std::string(argv[1]) == "--scene" || std::string(argv[1]) == "--submaps")) {
    const std::string name = argv[1];
    const std::string value = argv[2];
    if (name == "--scene") {
      scene = value;
    } else {
      char* end = nullptr;
      errno = 0;
      const long parsed = std::strtol(value.c_str(), &end, 10);
      // Digits only, 2 to 64: the corridor needs at least two submaps, and 64 keeps the dump small
      if (value.empty() || value.find_first_not_of("0123456789") != std::string::npos || errno == ERANGE || *end != '\0' ||
          parsed < 2 || parsed > 64) {
        bad_option = true;
      } else {
        num_submaps = static_cast<int>(parsed);
      }
    }
    argv[2] = argv[0];
    argv += 2;
    argc -= 2;
  }
  if (bad_option || argc < 2 || argc > 4 || (scene != "symmetric" && scene != "asymmetric" && scene != "plain")) {
    std::cerr << "usage: synthetic_replay_dataset [--scene symmetric|asymmetric|plain] [--submaps N] <out_dir> [duration_s=12] [seed]\n"
              << "  --scene: symmetric (default, the corridor of the localization tests) or asymmetric (side walls at y = +5\n"
              << "  and -8, boxes of non-repeating size, a side branch; the scene of the relocalizer rule)\n"
              << "  or plain (the floor and the two side walls only, degenerate along x). The trajectory is the same.\n"
              << "  --submaps: the number of submaps of the map, an integer from 2 to 64 (default 5). Origins are 10 m apart,\n"
              << "  so the walls span -14 to (N - 1) * 10 + 14 m; 16 covers a 60 s run (the trajectory reaches x = 121 m)\n"
              << "  writes <out_dir>/map (a GLIM dump), <out_dir>/map.pcd (the same points as one cloud),\n"
              << "  and <out_dir>/data (a replay dataset with traj_gt.txt)\n"
              << "  seed: 0 to " << UINT_MAX - 1 << ", the noise of the map points (seed) and of the LiDAR ranges (seed + 1);\n"
              << "  the geometry does not change (default: the fixed seeds of the tests)" << std::endl;
    return 2;
  }
  const std::string out = argv[1];
  const double duration = argc >= 3 ? std::atof(argv[2]) : 12.0;
  if (!(duration > 0.0)) {
    std::cerr << "invalid duration" << std::endl;
    return 2;
  }
  unsigned long seed = 0;
  if (argc == 4) {
    // Digits only and below UINT_MAX, so seed + 1 for the LiDAR noise does not wrap.
    const std::string text = argv[3];
    char* end = nullptr;
    errno = 0;
    seed = std::strtoul(text.c_str(), &end, 10);
    if (text.empty() || text.find_first_not_of("0123456789") != std::string::npos || errno == ERANGE || *end != '\0' ||
        seed >= UINT_MAX) {
      std::cerr << "invalid seed: " << text << std::endl;
      return 2;
    }
  }

  try {
    auto map_params = glim_localization::test::replay_map_params();
    map_params.num_submaps = num_submaps;
    map_params.asymmetric = scene == "asymmetric";
    map_params.plain = scene == "plain";  // Leaves out the pillars, the boxes and the cross walls of replay_map_params
    glim_localization::test::SyntheticReplayOptions options;
    if (argc == 4) {
      map_params.seed = static_cast<unsigned int>(seed);
      options.lidar.seed = static_cast<unsigned int>(seed + 1);
    }
    glim_localization::test::write_synthetic_dump(out + "/map", map_params);
    glim_localization::test::write_synthetic_pcd(
      out + "/map.pcd",
      glim_localization::test::make_synthetic_world_points(map_params),
      glim_localization::test::PcdEncoding::Binary);
    const int frames = glim_localization::test::write_synthetic_replay(out + "/data", duration, map_params, options);
    std::cout << "wrote " << frames << " frames to " << out << "/data and the map to " << out << "/map" << std::endl;
  } catch (const std::exception& e) {
    std::cerr << "error: " << e.what() << std::endl;
    return 1;
  }
  return 0;
}
