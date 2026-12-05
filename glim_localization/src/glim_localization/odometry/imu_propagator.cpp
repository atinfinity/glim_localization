#include <glim_localization/odometry/imu_propagator.hpp>

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include <gtsam/geometry/Rot3.h>

namespace glim_localization {

ImuPropagator::ImuPropagator(const ImuPropagatorParams& params) : params_(params) {
  for (const double value : {params.gravity, params.max_buffer_duration, params.max_sample_gap, params.max_propagation_duration}) {
    if (!std::isfinite(value) || value <= 0.0) {
      throw std::invalid_argument("ImuPropagator: gravity, max_buffer_duration, max_sample_gap and max_propagation_duration must be finite and > 0");
    }
  }
}

bool ImuPropagator::step(const Sample* prev, const Sample& sample) {
  // The first sample after the anchor has no sample before it in the buffer: hold it from the anchor.
  if (sample.stamp - anchor_stamp_ > params_.max_propagation_duration) {
    expired_ = true;
    return false;
  }
  const double sample_gap = sample.stamp - (prev ? prev->stamp : current_.stamp);
  if (sample_gap > params_.max_sample_gap) {
    gap_ = true;
    return false;
  }

  const double t0 = prev ? std::max(current_.stamp, prev->stamp) : current_.stamp;
  const double dt = sample.stamp - t0;
  const Eigen::Vector3d acc = (prev ? 0.5 * (prev->acc + sample.acc) : sample.acc) - bias_.accelerometer();
  const Eigen::Vector3d gyro = (prev ? 0.5 * (prev->gyro + sample.gyro) : sample.gyro) - bias_.gyroscope();

  const Eigen::Matrix3d R0 = current_.T_world_imu.linear();
  const Eigen::Matrix3d R_mid = R0 * gtsam::Rot3::Expmap(0.5 * dt * gyro).matrix();
  const Eigen::Matrix3d R1 = R0 * gtsam::Rot3::Expmap(dt * gyro).matrix();
  const Eigen::Vector3d a = R_mid * acc + Eigen::Vector3d(0.0, 0.0, -params_.gravity);

  current_.T_world_imu.translation() += current_.v_world_imu * dt + 0.5 * a * dt * dt;
  current_.T_world_imu.linear() = R1;
  current_.v_world_imu += a * dt;
  current_.stamp = sample.stamp;
  return true;
}

bool ImuPropagator::set_state(double stamp, const Eigen::Isometry3d& T_world_imu, const Eigen::Vector3d& v_world_imu, const gtsam::imuBias::ConstantBias& bias) {
  if (!std::isfinite(stamp) || !T_world_imu.matrix().allFinite() || !v_world_imu.allFinite() || !bias.vector().allFinite()) {
    return false;
  }

  has_state_ = true;
  gap_ = false;
  expired_ = false;
  anchor_stamp_ = stamp;
  bias_ = bias;
  current_.stamp = stamp;
  current_.T_world_imu = T_world_imu;
  current_.v_world_imu = v_world_imu;

  for (size_t i = 0; i < buffer_.size() && !gap_ && !expired_; i++) {
    if (buffer_[i].stamp > stamp) {
      step(i > 0 ? &buffer_[i - 1] : nullptr, buffer_[i]);
    }
  }
  return true;
}

bool ImuPropagator::add_imu(double stamp, const Eigen::Vector3d& acc, const Eigen::Vector3d& gyro) {
  if (!std::isfinite(stamp) || !acc.allFinite() || !gyro.allFinite()) {
    return false;
  }
  if (!buffer_.empty() && stamp <= buffer_.back().stamp) {
    return false;
  }

  buffer_.push_back({stamp, acc, gyro});
  while (buffer_.size() > 1 && buffer_.front().stamp < stamp - params_.max_buffer_duration) {
    buffer_.pop_front();
  }

  if (has_state_ && !gap_ && !expired_ && stamp > current_.stamp) {
    step(buffer_.size() > 1 ? &buffer_[buffer_.size() - 2] : nullptr, buffer_.back());
  }
  return true;
}

std::optional<ImuPropagatorState> ImuPropagator::latest() const {
  if (!has_state_ || gap_ || expired_) {
    return std::nullopt;
  }
  return current_;
}

void ImuPropagator::clear() {
  buffer_.clear();
  has_state_ = false;
  gap_ = false;
  expired_ = false;
  anchor_stamp_ = 0.0;
  bias_ = gtsam::imuBias::ConstantBias();
  current_ = ImuPropagatorState();
}

}  // namespace glim_localization
