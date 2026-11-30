#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <optional>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace glim_localization {

/// One gyro measurement [rad/s], in the IMU frame, bias not removed
struct GyroSample {
  double stamp = 0.0;
  Eigen::Vector3d angular_vel = Eigen::Vector3d::Zero();
};

struct GyroBridgeState {
  Eigen::Isometry3d T_world_imu = Eigen::Isometry3d::Identity();
  Eigen::Vector3d v_world_imu = Eigen::Vector3d::Zero();
};

/// Extrapolate a pose and velocity from t0 to t1 with the gyro, and with the velocity constant in the body frame.
///
/// The bias-corrected rate is taken as linear between consecutive samples (trapezoid), also across a hole in the
/// samples: the result is exact for a constant rate and only an approximation for a rate that changes inside a hole.
/// The caller limits the length of a hole. Samples that start after t0 by at most max_leading_hole hold the rate of the
/// first one back to t0.
///
/// @param n          number of samples; sample_at(k) returns a GyroSample, with ascending stamps
/// @param bias       gyro bias [rad/s]
/// @param max_leading_hole  longest hole between t0 and the first sample that is bridged [s]
/// @param tolerance  samples that start this much after t0 (without a hold), or end this much before t1, still cover [t0, t1]
/// @return empty if t1 < t0, the samples do not cover [t0, t1], or an input that is used is not finite
template <typename SampleAt>
std::optional<GyroBridgeState> bridge_with_gyro(
  const size_t n,
  SampleAt sample_at,
  const Eigen::Vector3d& bias,
  const double t0,
  const double t1,
  const Eigen::Isometry3d& T0_world_imu,
  const Eigen::Vector3d& v0_world_imu,
  const double max_leading_hole,
  const double tolerance = 1e-6) {
  if (!std::isfinite(t0) || !std::isfinite(t1) || t1 < t0 || !bias.allFinite() || !T0_world_imu.matrix().allFinite() || !v0_world_imu.allFinite()) {
    return std::nullopt;
  }
  if (n == 0 || !(sample_at(n - 1).stamp >= t1 - tolerance)) {
    return std::nullopt;
  }
  const bool leading_hole = !(sample_at(0).stamp <= t0 + tolerance);
  if (leading_hole && !(sample_at(0).stamp - t0 <= max_leading_hole)) {
    return std::nullopt;
  }

  const auto exp = [](const Eigen::Vector3d& rotation) {
    const double angle = rotation.norm();
    return angle > 1e-12 ? Eigen::Quaterniond(Eigen::AngleAxisd(angle, rotation / angle)) : Eigen::Quaterniond::Identity();
  };
  const Eigen::Vector3d v_body = T0_world_imu.linear().transpose() * v0_world_imu;
  Eigen::Quaterniond q(T0_world_imu.linear());
  Eigen::Vector3d p = T0_world_imu.translation();
  const auto advance = [&](const double dt, const Eigen::Vector3d& rate) {
    const Eigen::Quaterniond half = exp(0.5 * dt * rate);
    q = (q * half).normalized();
    p += q * v_body * dt;  // Along the direction in the middle of the step
    q = (q * half).normalized();
  };
  if (leading_hole) {
    const GyroSample first = sample_at(0);
    const Eigen::Vector3d rate = first.angular_vel - bias;
    if (!rate.allFinite()) {
      return std::nullopt;
    }
    advance(std::min(first.stamp, t1) - t0, rate);
  }
  for (size_t k = 0; k + 1 < n; k++) {
    const GyroSample a = sample_at(k);
    const GyroSample b = sample_at(k + 1);
    const double begin = std::max(a.stamp, t0);
    const double end = std::min(b.stamp, t1);
    if (!(end > begin)) {
      continue;
    }
    // Linear between the two samples, so the mean over [begin, end] is the rate in the middle of it
    const double ratio = (0.5 * (begin + end) - a.stamp) / (b.stamp - a.stamp);
    const Eigen::Vector3d rate = (1.0 - ratio) * a.angular_vel + ratio * b.angular_vel - bias;
    if (!rate.allFinite()) {
      return std::nullopt;
    }
    advance(end - begin, rate);
  }

  GyroBridgeState state;
  state.T_world_imu.linear() = q.toRotationMatrix();
  state.T_world_imu.translation() = p;
  state.v_world_imu = q * v_body;
  return state;
}

}  // namespace glim_localization
