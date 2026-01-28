// clang-format off
#pragma once

#include <Eigen/Core>

#include <spdlog/spdlog.h>

#include "ulam/types.hpp"
#include "ulam/utils.hpp"
// clang-format on

namespace ulam {

class GravityInitializer {
 public:
  GravityInitializer()
      : period_(1 * 1e9), cov_threshold_(1.0), gravity_(9.81) {}

  void reset() {
    imu_data_.clear();
  }

  const bool tryInitialize(const std::vector<ImuData>& imu_data_window, Eigen::Vector3d& rpy) {
    imu_data_.insert(imu_data_.end(), imu_data_window.begin(), imu_data_window.end());
    if ((imu_data_.back().timestamp - imu_data_.front().timestamp) < period_) {
        spdlog::warn("Not enough IMU data to initialize...");
        return false;
    }

    // stationary check
    Eigen::Vector3d mean = Eigen::Vector3d::Zero();
    for (const auto& imu_data : imu_data_) {
        mean += imu_data.linear_acc;
    }
    mean /= imu_data_.size();
    double var = 0.0;
    for (const auto& imu_data : imu_data_) {
        var += (imu_data.linear_acc - mean).squaredNorm();
    }
    var /= imu_data_.size();
    if (var > cov_threshold_) {
        imu_data_.clear();
        return false;
        spdlog::warn("Keep stationary: var={}", var);
    }

    imu_data_.clear();

    // retrieve roll and pitch (yaw is unobservable)
    Eigen::Vector3d g_imu = mean.normalized();
    const double roll = atan2(g_imu.y(), g_imu.z());
    const double pitch = atan2(-g_imu.x(), std::sqrt(g_imu.y() * g_imu.y() + g_imu.z() * g_imu.z()));
    const double yaw = 0.0;

    rpy = Eigen::Vector3d(roll, pitch, yaw);

    spdlog::info("Initialized: roll={}, pitch={}, yaw={}", roll, pitch, yaw);

    return true;
  }

 private:
  nanoSec period_;
  double cov_threshold_;
  double gravity_;
  std::vector<ImuData> imu_data_;
};

}  // namespace ulam