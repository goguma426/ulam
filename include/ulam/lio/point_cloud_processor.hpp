// clang-format off
#pragma once

#include <omp.h>

#include <unordered_map>

#include <pcl/point_cloud.h>

#include "ulam/types.hpp"
#include "ulam/utils.hpp"

#include "voxlvoxl/voxlvoxl.hpp"
// clang-format on

namespace ulam {
class PointCloudProcessor {
 public:
  explicit PointCloudProcessor(const float voxel_size, const float min_range,
                               const float max_range, const SE3& i2l)
      : inv_resolution_(1.0 / voxel_size),
        min_range_sq_(min_range * min_range),
        max_range_sq_(max_range * max_range),
        i2l_(i2l) {}

  void reset() { voxel_map_.clear(); }

  void deskew(const pcl::PointCloud<pcl::PointXYZIT>::Ptr& cloud,
              const std::vector<PoseStamped>& poses) {
    reset();

    const SE3 end_pose_inv = poses.back().pose.inverse();
    const double end_pose_time =
        toDoubleTime(poses.back().timestamp);
    auto pose_it = std::begin(poses);
    SE3 deskew_transform = end_pose_inv * pose_it->pose * i2l_;
    for (const auto& pt : cloud->points) {
      // range cut
      const float norm = pt.x * pt.x + pt.y * pt.y + pt.z * pt.z;
      if (norm < min_range_sq_ or norm > max_range_sq_) {
        continue;
      }
      // search for timestamp(eww) and set new deskew transform
      const nanoSec pt_time = toNanoSec(pt.timestamp);
      if (pt_time < pose_it->timestamp or
          pt_time >= std::next(pose_it)->timestamp) {
        // timestamp inversion, search again
        pose_it = std::find_if(std::begin(poses),
                               std::end(poses),
                               [pt_time](const PoseStamped& pose) {
                                 return pose.timestamp > pt_time;
                               });
        if (pose_it == std::begin(poses)) {
          // whoops
          continue;
        }
        pose_it = std::prev(pose_it);
        deskew_transform = end_pose_inv * pose_it->pose * i2l_;
      }
      // deskew and insert into voxel hashmap
      const Eigen::Vector3d p_xyz = {pt.x, pt.y, pt.z};
      const Eigen::Vector3d p_xyz_deskewed = deskew_transform * p_xyz;
      const Eigen::Vector3i coord = Vector3dToVoxelCoord(p_xyz_deskewed);
      auto& v = voxel_map_[coord];  // creates if doesn't exist
      if (v.capacity() == 0) {
        v.reserve(50);
      }
      v.push_back(p_xyz_deskewed);
    }
  }

  const std::vector<Eigen::Vector3d> downsample() {
    std::vector<Eigen::Vector3d> points;
    points.resize(voxel_map_.size());

    std::vector<decltype(voxel_map_)::iterator> map_iters;
    map_iters.reserve(voxel_map_.size());

    for (auto it = voxel_map_.begin(); it != voxel_map_.end(); ++it) {
      map_iters.push_back(it);
    }

#pragma omp parallel for
    for (size_t i = 0; i < map_iters.size(); ++i) {
      const auto& voxel_points = map_iters[i]->second;
      Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
      for (const auto& pt : voxel_points) {
        centroid += pt;
      }
      centroid /= static_cast<double>(voxel_points.size());
      points[i] = centroid;
    }

    return points;
  }

 private:
  Eigen::Vector3i Vector3dToVoxelCoord(const Eigen::Vector3d& p) const {
    // this allows SIMD operations such as _mm_floor_ps
    // MUCH faster than std::floor()

    return (p * inv_resolution_).array().floor().template cast<int32_t>();
  }

  std::unordered_map<Eigen::Vector3i, std::vector<Eigen::Vector3d>,
                     voxlvoxl::Vector3iHash>
      voxel_map_;
  const float inv_resolution_;
  const float min_range_sq_;
  const float max_range_sq_;
  const SE3 i2l_;
};
}  // namespace ulam