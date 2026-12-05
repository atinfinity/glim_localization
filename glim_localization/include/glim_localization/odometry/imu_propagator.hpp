#pragma once

#include <cstddef>
#include <deque>
#include <optional>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <gtsam/navigation/ImuBias.h>

namespace glim_localization {

/// Pose and velocity of the IMU in the world frame at one stamp
struct ImuPropagatorState {
  double stamp = 0.0;
  Eigen::Isometry3d T_world_imu = Eigen::Isometry3d::Identity();
  Eigen::Vector3d v_world_imu = Eigen::Vector3d::Zero();
};

struct ImuPropagatorParams {
  /// Magnitude of gravity [m/s^2]. The world frame is z-up, so gravity is (0, 0, -gravity): the convention of
  /// gtsam::PreintegrationParams::MakeSharedU, which GLIM's IMU integration calls without an
  /// argument (so the gtsam default 9.81, as in the synthetic sensor of the tests). The accelerometer measures the
  /// specific force, so a body at rest reads +gravity along the world z axis.
  double gravity = 9.81;
  /// Samples older than (newest stamp - max_buffer_duration) are dropped [s]. This bounds the memory and how far back
  /// a late set_state() can be re-propagated.
  double max_buffer_duration = 2.0;
  /// Two consecutive samples (or the state stamp and the first sample after it) further apart than this are a gap [s].
  /// latest() has no value across it, until set_state() gives a state after the gap.
  double max_sample_gap = 0.05;
  /// latest() is empty when it would be more than this after the state stamp [s], until the next set_state(). It
  /// stops a dead reckoning that drifts quadratically when no new state arrives (a stalled or lost estimator).
  /// Must be > 0.
  double max_propagation_duration = 0.5;
};

/// Propagates a pose and velocity with the raw IMU samples between two LiDAR estimates (an IMU-rate prediction).
///
/// - State: set_state() gives the anchor (stamp, pose, velocity, bias), for example the newest estimate of the
///   smoother. latest() is the anchor propagated with the buffered samples to the newest sample.
/// - Bias: gtsam::imuBias::ConstantBias(acc, gyro) as in GLIM, the measurement minus the bias is used.
/// - Integration: between two consecutive samples the bias-corrected acceleration and rate are held at the mean of
///   the two samples (the first interval after the state stamp uses the sample before it when there is one, else the
///   first sample alone). The orientation turns by Exp(w dt); the acceleration is rotated by the orientation at the
///   middle of the interval, a = R_mid * acc + (0, 0, -gravity); p += v dt + a dt^2 / 2; v += a dt. The orientation is exact for
///   a constant rate, the translation for a constant acceleration without rotation, and both are second order
///   otherwise. GLIM's own integrate_imu holds the newest sample (backward zero-order hold), so this differs slightly
///   from the estimator's preintegration.
/// - Samples: a sample whose stamp is not newer than the newest buffered one (duplicate or out of order) is dropped
///   and add_imu() returns false. A sample at or before the state stamp is buffered (a later set_state() may need it)
///   but does not move latest().
/// - Late correction: set_state() with a stamp older than buffered samples re-propagates those after its stamp, so
///   the result equals feeding the same samples after it, except when trimming has dropped the sample just before the
///   state stamp (the first interval then holds the first sample alone). The buffer is not trimmed by set_state().
/// - Gap: the first interval is measured from the sample before the state stamp when there is one (a state inside an IMU
///   gap stays blocked), else from the state stamp. After a gap latest() is empty until the next set_state() whose stamp leaves the gap behind (the gap is
///   judged again over the buffer at each set_state()). Non-finite input is rejected.
/// - Duration: see max_propagation_duration.
///
/// Thread-safety: none. The caller locks if add_imu() and set_state() run on different threads.
class ImuPropagator {
public:
  /// @throws std::invalid_argument unless gravity and the three durations are finite and > 0
  explicit ImuPropagator(const ImuPropagatorParams& params = ImuPropagatorParams());

  /// Set the anchor and re-propagate the buffered samples after stamp. Returns false (state unchanged) for a
  /// non-finite stamp, pose, velocity or bias.
  bool set_state(double stamp, const Eigen::Isometry3d& T_world_imu, const Eigen::Vector3d& v_world_imu, const gtsam::imuBias::ConstantBias& bias);

  /// Buffer a sample (acc: specific force [m/s^2], gyro [rad/s], IMU frame) and advance latest(). Returns false if
  /// the sample is dropped (not newer than the newest one, or not finite).
  bool add_imu(double stamp, const Eigen::Vector3d& acc, const Eigen::Vector3d& gyro);

  /// The state propagated to the newest sample after the state stamp (the anchor itself without such a sample);
  /// empty before the first set_state(), after clear(), across a gap and beyond max_propagation_duration
  std::optional<ImuPropagatorState> latest() const;

  /// Forget the state and the samples
  void clear();

  size_t buffer_size() const { return buffer_.size(); }

private:
  struct Sample {
    double stamp;
    Eigen::Vector3d acc;
    Eigen::Vector3d gyro;
  };

  /// Advance current_ over [max(current_.stamp, prev stamp), sample.stamp]; false (and gap_) on a gap
  bool step(const Sample* prev, const Sample& sample);

private:
  ImuPropagatorParams params_;
  std::deque<Sample> buffer_;
  bool has_state_ = false;
  bool gap_ = false;
  bool expired_ = false;
  double anchor_stamp_ = 0.0;
  gtsam::imuBias::ConstantBias bias_;
  ImuPropagatorState current_;
};

}  // namespace glim_localization
