#include <glim_localization/odometry/cached_factor.hpp>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <stdexcept>

#include <gtsam/linear/HessianFactor.h>

namespace glim_localization {

CachedFactor::CachedFactor(const gtsam::NonlinearFactor::shared_ptr& factor)
: gtsam::NonlinearFactor(factor ? factor->keys() : gtsam::KeyVector()), factor_(factor) {
  if (!factor_ || factor_->size() != 1) {
    throw std::invalid_argument("CachedFactor requires a unary factor");
  }
}

gtsam::GaussianFactor::shared_ptr CachedFactor::linearize(const gtsam::Values& values) const {
  const gtsam::Pose3 pose = values.at<gtsam::Pose3>(keys()[0]);
  const gtsam::Matrix3 rotation = pose.rotation().matrix();
  const gtsam::Vector3 translation = pose.translation();
  Key key;
  std::copy(rotation.data(), rotation.data() + 9, key.begin());
  std::copy(translation.data(), translation.data() + 3, key.begin() + 9);
  const bool finite = std::all_of(key.begin(), key.end(), [](double v) { return std::isfinite(v); });

  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (finite && linearized_ && std::memcmp(key.data(), key_.data(), sizeof(Key)) == 0) {
      hits_++;
      return linearized_->clone();
    }
    misses_++;
    linearized_.reset();  // The wrapped factor leaves this pose now, also if it throws
  }

  auto linearized = factor_->linearize(values);
  if (finite && std::dynamic_pointer_cast<gtsam::HessianFactor>(linearized)) {
    std::lock_guard<std::mutex> lock(mutex_);
    key_ = key;
    linearized_ = linearized->clone();
  }
  return linearized;
}

gtsam::NonlinearFactor::shared_ptr CachedFactor::clone() const {
  return std::make_shared<CachedFactor>(factor_->clone());
}

size_t CachedFactor::hits() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return hits_;
}

size_t CachedFactor::misses() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return misses_;
}

}  // namespace glim_localization
