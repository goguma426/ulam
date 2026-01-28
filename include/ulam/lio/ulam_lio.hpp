// clang-format off
#pragma once

#include <array>
#include <vector>
#include <deque>
#include <atomic>
#include <mutex>
#include <shared_mutex>
#include <thread>

#include <pcl/point_cloud.h>

#include "ulam/types.hpp"
#include "ulam/utils.hpp"

#include "voxlvoxl/point_cloud_chunk_map.hpp"

#include <yaml-cpp/yaml.h>

#include "iterated_error_state_kalman_filter.hpp"
#include "gravity_initializer.hpp"
// clang-format on

namespace ulam {

struct DebugCloudData {
  nanoSec timestamp;
  pcl::PointCloud<pcl::PointXYZI>::Ptr cloud;
  nanoSec feature_timestamp;
  pcl::PointCloud<pcl::PointXYZI>::Ptr feature_cloud;
};

class Localizer {
 public:
  struct Config {
    bool positioning_load_all_chunks_at_startup = false;
    bool positioning_load_active_chunks_as_clouds = true;

    float downsample_resolution = 0.05;
    float min_range_sq = 1.0;
    float max_range_sq = 400.0;
    double nn_search_radius = 0.1;
    size_t min_correspondences = 100;
    double convergence_epsilon = 1e-3;
    size_t max_num_iterations = 4;
    double map_update_rot_threshold = 0.5;
    double map_update_trans_threshold = 0.5;
  };

  enum class Mode { POSITIONING, MAPPING };

  Localizer() = delete;
  Localizer(const Localizer&) = delete;
  Localizer& operator=(const Localizer&) = delete;

  explicit Localizer(const std::string& config_yaml);
  ~Localizer();

  const bool isInitialized() const { return initialized_; }
  const bool isLost() const { return lost_; }
  const bool isProcessing() const { return process_; }

  const SE3& getI2L() const { return i2l_; }
  const Mode getMode() const { return mode_; }
  const PoseStamped getPose() const {
    return poses_.empty() ? PoseStamped() : poses_.back();
  }

  void setMode(const Mode& mode) { mode_ = mode; }
  void initialize(const SE3& pose);

  void stopProcessing() {
    process_ = false;

    clearQueues();

    // engine_.reset();
  }

  void queueImu(const ImuData& data) {
    std::unique_lock<std::shared_mutex> imu_lock(imu_mtx_);
    if (process_) {
      imu_data_.push_back(data);
    }
  }

  void queuePointCloud(const PointCloudData& data) {
    std::unique_lock<std::shared_mutex> point_cloud_lock(point_cloud_mtx_);
    if (process_) {
      point_cloud_data_.push_back(data);
    }
  }

  const DebugCloudData getDebugCloud() const {
    std::unique_lock<std::mutex> debug_lock(debug_mtx_);
    return debug_cloud_;
  }

  const std::vector<pcl::PointCloud<pcl::PointXYZ>::Ptr> getChunkClouds() {
    std::vector<pcl::PointCloud<pcl::PointXYZ>::Ptr> ret;
    for (const auto& [coord, cloud] : cloud_map_) {
      ret.push_back(cloud);
    }
    return ret;
  }

 private:
  void workerLoop();

  void clearQueues() {
    std::unique_lock<std::shared_mutex> imu_lock(imu_mtx_);
    imu_data_.clear();
    imu_lock.unlock();
    std::unique_lock<std::shared_mutex> point_cloud_lock(point_cloud_mtx_);
    point_cloud_data_.clear();
    point_cloud_lock.unlock();
  }

  // state variables
  size_t frame_;
  Mode mode_;
  std::atomic<bool> process_, quit_, initialized_, lost_;
  std::vector<PoseStamped> poses_;
  SE3 last_update_pose_;

  // data queue
  std::deque<ImuData> imu_data_;
  std::deque<PointCloudData> point_cloud_data_;

  // (local) map
  std::unique_ptr<voxlvoxl::PointCloudChunkMap> chunk_map_;

  // Iterated Error-State Kalman Filter estimator engine
  std::unique_ptr<IESKF> engine_;

  // Module to initialize roll/pitch at startup
  GravityInitializer gravity_initializer_;

  // constants
  SE3 i2l_;

  // configs
  Config cfg_;

  // multithread stuff
  std::thread worker_;
  std::shared_mutex imu_mtx_, point_cloud_mtx_;

  // debug stuff
  DebugCloudData debug_cloud_;
  mutable std::mutex debug_mtx_;

  std::unordered_map<Bonxai::CoordT, pcl::PointCloud<pcl::PointXYZ>::Ptr,
                     voxlvoxl::CoordTHash>
      cloud_map_;
};

}  // namespace ulam