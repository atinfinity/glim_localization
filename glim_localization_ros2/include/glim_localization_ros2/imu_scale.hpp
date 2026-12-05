// Copyright (c) 2026 atinfinity
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#pragma once

namespace glim_localization_ros2
{

/// The acceleration unit of an IMU, from the norm of its first sample, as GlimROS does it
/// (glim_ros2 glim_ros.cpp, when glim_ros.acc_scale is 0): a norm in (7, 12) is [m/s^2] (1.0), one
/// in (0.8, 1.2) is [g] (9.80665), anything else is taken as [m/s^2] and sets `unexpected`. R1
/// gets the raw message and R2 reads it itself, so both must detect the same way as GLIM, whose
/// odometry gets the scaled values. Header only and free of ROS.
inline double detect_acc_scale(double norm, bool & unexpected)
{
  unexpected = false;
  if (norm > 7.0 && norm < 12.0) {
    return 1.0;
  }
  if (norm > 0.8 && norm < 1.2) {
    return 9.80665;
  }
  unexpected = true;
  return 1.0;
}

}  // namespace glim_localization_ros2
