# Synthetic noise drawn in a fixed order ([#259](https://github.com/atinfinity/glim_localization/issues/259))

- **Change**: the synthetic generators drew three noise values inside one `Eigen::Vector3d(...)` argument list. C++ leaves the order of function arguments unspecified, and GCC evaluates them in opposite orders on amd64 and arm64, so the x and z noise were swapped between the two. They now draw into named locals in the order x, y, z.
  - `make_scene` and `make_asymmetric_scene` in `glim_localization/test/synthetic/synthetic_map.cpp`.
  - The noise lambdas of `make_synthetic_imu` and `make_synthetic_wheel` in `synthetic_sensor.cpp`, and the copy of the IMU lambda in `make_trajectory_imu` of `test_wheel_odometry.cpp`, which had the same pattern.
  - `SymmetricSceneIsUnchanged` in `test_synthetic_map.cpp` now also checks the exact noisy x and z sums (relative tolerance 1e-9) instead of only their sum.
- **Decisions**:
  - The fixed order is the one arm64 uses today (x is the first draw), so the inputs of the frozen-rule runs of [#3](https://github.com/atinfinity/glim_localization/issues/3), which run on arm64, do not change. The amd64 data changes.
  - No test bound is changed.
- **Verification** (Docker, arm64, Release, GCC 13):
  - A throwaway program with `p.head<3>() += Eigen::Vector3d(noise(rng), noise(rng), noise(rng))` at -O0, -O2 and -O3 gave x = first draw.
  - A digest (FNV-1a over the raw bytes of every point or sample) of the symmetric scene (48832 points), the asymmetric scene (91634 points), the IMU samples (1201) and the noisy wheel samples (601) is identical at origin/main and with the fix, so the fix reproduces the arm64 data byte for byte.
  - Gtests: see the pull request.

> [!NOTE]
> The data is now the same on amd64 and arm64 for the same compiler behaviour of `std::normal_distribution`; the summation order of the golden sums still differs by rounding only, hence the relative tolerance.
