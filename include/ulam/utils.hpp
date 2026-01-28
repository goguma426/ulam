#pragma once

#include <chrono>

#include "types.hpp"

namespace ulam {
static nanoSec toNanoSec(const double double_time) {
  return static_cast<nanoSec>(double_time * 1e9);
}

static double toDoubleTime(const nanoSec nanosec_time) {
  return static_cast<double>(nanosec_time) / 1e9;
}
inline double timePointDiff(const std::chrono::nanoseconds& from,
                            const std::chrono::nanoseconds& to) {
  return std::chrono::duration_cast<std::chrono::duration<double>>(to - from)
      .count();
}

inline double timePointDiff(const nanoSec& from, const nanoSec& to) {
  return static_cast<double>(to - from) / 1e9;
}

inline Eigen::Quaterniond rpyToQuaternion(const Eigen::Vector3d& rpy) {
  return Eigen::AngleAxisd(rpy.z(), Eigen::Vector3d::UnitZ()) *
         Eigen::AngleAxisd(rpy.y(), Eigen::Vector3d::UnitY()) *
         Eigen::AngleAxisd(rpy.x(), Eigen::Vector3d::UnitX());
}

}  // namespace ulam