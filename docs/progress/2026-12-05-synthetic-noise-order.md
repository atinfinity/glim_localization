# Synthetic noise drawn in a fixed order ([#259](https://github.com/atinfinity/glim_localization/issues/259))

- **Change**: the synthetic generators drew three noise values inside one `Eigen::Vector3d(...)` argument list. C++ leaves the order of function arguments unspecified, and GCC evaluates them in opposite orders on amd64 and arm64, so the x and z noise were swapped between the two. They now draw into named locals in the order x, y, z.
  - `make_scene` and `make_asymmetric_scene` in `glim_localization/test/synthetic/synthetic_map.cpp`.
  - The noise lambdas of `make_synthetic_imu` and `make_synthetic_wheel` in `synthetic_sensor.cpp`, and the copy of the IMU lambda in `make_trajectory_imu` of `test_wheel_odometry.cpp`, which had the same pattern.
  - Golden checks recorded on arm64, with the tolerance of `expect_components` (1e-5 + 1e-12 * |v|). The sums add in one sequential order, so the tolerance only covers the recorded decimals:
    - `SymmetricSceneIsUnchanged` in `test_synthetic_map.cpp` checks the exact noisy x and z sums instead of only their sum;
    - `AsymmetricNoisySums` checks the count and the x, y, z sums of the noisy asymmetric scene;
    - `NoisyStreamsKeepTheirDraws` in `test_synthetic_sensor.cpp` checks the IMU sums and the wheel sums, with a zero-sigma linear channel before a noisy angular one (a zero sigma must draw nothing);
    - `WheelTrajectoryImuTest.NoiseKeepsItsDrawOrder` in `test_wheel_odometry.cpp` checks the sums of `make_trajectory_imu`.
- **Decisions**:
  - The fixed order is the one arm64 uses today (x is the first draw), so the inputs of the frozen-rule runs of [#3](https://github.com/atinfinity/glim_localization/issues/3), which run on arm64, do not change. The amd64 data changes.
  - No test bound is changed.
- **Verification** (Docker, arm64, Release, GCC 13):
  - A throwaway program with `p.head<3>() += Eigen::Vector3d(noise(rng), noise(rng), noise(rng))` at -O0, -O2 and -O3 gave x = first draw.
  - A digest (FNV-1a over the raw bytes of every point or sample) of the symmetric scene (48832 points), the asymmetric scene (91634 points), the IMU samples (1201) and the noisy wheel samples (601) is identical at origin/main and with the fix, so the fix reproduces the arm64 data byte for byte.
  - The digest did not cover `make_trajectory_imu` (a local lambda of a test file, the same pattern as the IMU lambda). The golden checks above now cover each fixed site.
  - Gtests: see the pull request.

> [!NOTE]
> The data is now the same on amd64 and arm64 for the same compiler behaviour of `std::normal_distribution`.
