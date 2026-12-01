#pragma once

#include <array>
#include <cstddef>
#include <memory>
#include <mutex>

#include <gtsam/geometry/Pose3.h>
#include <gtsam/linear/GaussianFactor.h>
#include <gtsam/nonlinear/NonlinearFactor.h>

namespace glim_localization {

/// Keeps the last linearization of a unary Pose3 factor and returns it again at the bit-identical pose, so the batch
/// step of the smoother, which linearizes every factor of the window again, does not repeat the work (issue 141).
/// The key is the stored doubles of the pose: no tolerance, and a non-finite pose never hits.
///
/// Requirements on the wrapped factor, which belongs to this object alone (nobody else may linearize it):
/// - linearize() depends on the pose only. Nothing may change its weight or target afterwards.
/// - What error() reads is left by the last linearize(). After a hit that is still the state of the same pose.
/// A hit returns the earlier bits. With more than one thread per factor a new linearization can differ from it in the
/// last bits (the order of the sum), so only one thread gives the same trajectory with and without this class.
///
/// Threads: the cache is guarded, so calls for different poses cannot mix up pose and Hessian here. The wrapped factor is
/// not guarded (the lock is not held while it runs, as it may run TBB tasks): as without this class, one object must not be
/// linearized from two threads at a time. The smoother linearizes each factor of a graph once per pass, also with TBB. No
/// overlap was seen in the replay with GTSAM built without TBB; a TBB build was not measured.
class CachedFactor : public gtsam::NonlinearFactor {
public:
  /// @throw std::invalid_argument if the factor is null or not unary
  explicit CachedFactor(const gtsam::NonlinearFactor::shared_ptr& factor);

  size_t dim() const override { return factor_->dim(); }
  double error(const gtsam::Values& values) const override { return factor_->error(values); }
  /// The caller gets its own copy of a HessianFactor. Any other Gaussian factor is passed through and not kept.
  gtsam::GaussianFactor::shared_ptr linearize(const gtsam::Values& values) const override;
  /// A copy of the factor with an empty cache.
  gtsam::NonlinearFactor::shared_ptr clone() const override;

  const gtsam::NonlinearFactor::shared_ptr& factor() const { return factor_; }
  size_t hits() const;
  size_t misses() const;

private:
  using Key = std::array<double, 12>;  // Rotation matrix and translation

  gtsam::NonlinearFactor::shared_ptr factor_;
  mutable std::mutex mutex_;
  mutable Key key_{};
  mutable gtsam::GaussianFactor::shared_ptr linearized_;  // Null: nothing kept
  mutable size_t hits_ = 0;
  mutable size_t misses_ = 0;
};

}  // namespace glim_localization
