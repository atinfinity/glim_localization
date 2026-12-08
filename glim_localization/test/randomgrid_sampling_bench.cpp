// Time per call of gtsam_points::randomgrid_sampling and of the deterministic sampler of third_party/patches/glim/0001
// (#349) on one synthetic spinning-LiDAR scan of 32768 points, with the R2 settings (1 m voxels, a target of 10000
// points). Not installed, not a ctest: run it by hand on an idle host.
//   randomgrid_sampling_bench [--calls N] [--warmup N] [--threads 1,2,4,8]
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#include <gtsam_points/types/point_cloud_cpu.hpp>

#include <glim/preprocess/deterministic_randomgrid_sampling.hpp>

#include "synthetic/spinning_scan.hpp"

namespace {

constexpr double kResolution = 1.0;
constexpr double kTarget = 10000.0;

/// The q-quantile of the values (nearest rank)
double quantile(std::vector<double> values, double q) {
  std::sort(values.begin(), values.end());
  const size_t rank = static_cast<size_t>(q * values.size() + 0.999999);
  return values[std::min(values.size(), std::max<size_t>(rank, 1)) - 1];
}

}  // namespace

int main(int argc, char** argv) {
  int calls = 200;
  int warmup = 20;
  std::vector<int> threads = {1, 2, 4, 8};
  for (int i = 1; i < argc; ++i) {
    const bool has_value = i + 1 < argc;
    if (!std::strcmp(argv[i], "--calls") && has_value) {
      calls = std::atoi(argv[++i]);
    } else if (!std::strcmp(argv[i], "--warmup") && has_value) {
      warmup = std::atoi(argv[++i]);
    } else if (!std::strcmp(argv[i], "--threads") && has_value) {
      threads.clear();
      std::stringstream list(argv[++i]);
      for (std::string item; std::getline(list, item, ',');) {
        threads.push_back(std::atoi(item.c_str()));
      }
    } else {
      std::fprintf(stderr, "usage: %s [--calls N] [--warmup N] [--threads 1,2,4,8]\n", argv[0]);
      return 2;
    }
  }
  if (calls < 1 || warmup < 0 || threads.empty() || *std::min_element(threads.begin(), threads.end()) < 1) {
    std::fprintf(stderr, "calls >= 1, warmup >= 0 and threads >= 1\n");
    return 2;
  }

  const auto raw = glim_localization::test::make_spinning_scan();
  auto cloud = std::make_shared<gtsam_points::PointCloudCPU>(raw->points);
  cloud->add_times(raw->times);
  cloud->add_intensities(raw->intensities);
  const double rate = kTarget / cloud->size();

  struct Sampler {
    const char* name;
    gtsam_points::PointCloudCPU::Ptr (*run)(const gtsam_points::PointCloud::ConstPtr&, double, double, std::mt19937&, int);
  };
  const Sampler samplers[] = {
    {"upstream", [](const gtsam_points::PointCloud::ConstPtr& f, double res, double r, std::mt19937& mt, int n) {
       return gtsam_points::randomgrid_sampling(f, res, r, mt, n);
     }},
    {"deterministic", [](const gtsam_points::PointCloud::ConstPtr& f, double res, double r, std::mt19937& mt, int n) {
       return glim::deterministic_randomgrid_sampling(f, res, r, mt, n);
     }},
  };

  std::printf("points %zu, resolution %.1f m, rate %.4f, warm-up %d, calls %d\n", cloud->size(), kResolution, rate, warmup, calls);
  std::printf("%-14s %7s %8s %11s %8s\n", "sampler", "threads", "output", "median [ms]", "p90 [ms]");
  for (const int n : threads) {
    for (const auto& sampler : samplers) {
      std::mt19937 mt(42);
      size_t output = 0;
      for (int k = 0; k < warmup; ++k) {
        output = sampler.run(cloud, kResolution, rate, mt, n)->size();
      }
      std::vector<double> ms(calls);
      for (int k = 0; k < calls; ++k) {
        const auto t0 = std::chrono::steady_clock::now();
        const auto sampled = sampler.run(cloud, kResolution, rate, mt, n);
        const auto t1 = std::chrono::steady_clock::now();
        ms[k] = std::chrono::duration<double, std::milli>(t1 - t0).count();
        output = sampled->size();
      }
      std::printf("%-14s %7d %8zu %11.3f %8.3f\n", sampler.name, n, output, quantile(ms, 0.5), quantile(ms, 0.9));
    }
  }
  return 0;
}
