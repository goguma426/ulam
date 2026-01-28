#pragma once

#include <pcl/point_cloud.h>

#include <Eigen/Dense>

#include "ulam/types.hpp"
#include "ulam/utils.hpp"
#include "voxlvoxl/point_cloud_chunk_map.hpp"

namespace ulam {

constexpr uint8_t plane_search_num_pts = 7;

struct PointPlane {
  Eigen::Vector4d plane_coeffs;
  Eigen::Vector3d point_local;
  double distance;
};

static const std::vector<PointPlane> searchPointPlaneCorrespondences(
    const pcl::PointCloud<pcl::PointXYZI>::Ptr cloud, const SE3& pose,
    const std::unique_ptr<voxlvoxl::PointCloudChunkMap>& map,
    const double nn_search_radius) {
  std::vector<Eigen::Vector3d> imu_points, world_points;
  imu_points.reserve(cloud->points.size());
  world_points.reserve(cloud->points.size());
  for (const auto& pt : cloud->points) {
    const Eigen::Vector3d imu_pt = {pt.x, pt.y, pt.z};
    if (!imu_pt.allFinite()) {
      continue;
    }
    const Eigen::Vector3d world_pt = pose * imu_pt;
    imu_points.push_back(imu_pt);
    world_points.push_back(world_pt);
  }

  // parallelized correspondence search
  const auto correspondences = map->radiusSearch(world_points, nn_search_radius);

  std::vector<PointPlane> ret;
  for (size_t i = 0; i < correspondences.size(); ++i) {
    const auto& rst = correspondences[i];
    const auto& imu_point = imu_points[i];
    const auto& world_point = world_points[i];
    if (rst.size() < plane_search_num_pts) {
      continue;
    }

    Eigen::Matrix<double, Eigen::Dynamic, 3> A;
    A.resize(rst.size(), 3);
    A.setZero();
    Eigen::Matrix<double, Eigen::Dynamic, 1> b;
    b.resize(rst.size(), 1);
    b.setOnes();
    b *= -1.0;
    for (size_t j = 0; j < rst.size(); ++j) {
      A.block<1, 3>(j, 0) = rst[j].transpose();
    }
    const Eigen::Vector3d sol = A.colPivHouseholderQr().solve(b);
    const double norm = sol.norm();
    const Eigen::Vector4d coeffs = {sol.x() / norm, sol.y() / norm,
                                    sol.z() / norm, 1.0 / norm};

    for (size_t j = 0; j < rst.size(); ++j) {
      const Eigen::Vector3d& p = rst[j];
      const double dist =
          coeffs[0] * p.x() + coeffs[1] * p.y() + coeffs[2] * p.z() + coeffs[3];
      if (std::abs(dist) > 0.1) {
        break;
      }
    }

    const double p2pdist = coeffs[0] * world_point.x() +
                           coeffs[1] * world_point.y() +
                           coeffs[2] * world_point.z() + coeffs[3];
    const double score = std::abs(p2pdist) / std::sqrt(imu_point.norm());
    if (score < 0.1) {
      ret.push_back({coeffs, imu_point, p2pdist});
    }
  }

  /*
  for (const auto& pt : cloud->points) {
    if (!std::isfinite(pt.x) or !std::isfinite(pt.y) or !std::isfinite(pt.z)) {
      continue;
    }

    const Eigen::Vector3d imu_pt = {pt.x, pt.y, pt.z};
    const Eigen::Vector3d world_pt = pose * imu_pt;

    const auto rst = map->radiusSearch(world_pt, nn_search_radius);
    if (rst.size() < plane_search_num_pts) {
      continue;
    }

    Eigen::Matrix<double, plane_search_num_pts, 3> A;
    A.setZero();
    Eigen::Matrix<double, plane_search_num_pts, 1> b;
    b.setOnes();
    b *= -1.0;
    for (size_t i = 0; i < plane_search_num_pts; ++i) {
      A.block<1, 3>(i, 0) = rst[i].transpose();
    }
    const Eigen::Vector3d sol = A.colPivHouseholderQr().solve(b);
    const double norm = sol.norm();
    const Eigen::Vector4d coeffs = {sol.x() / norm, sol.y() / norm,
                                    sol.z() / norm, 1.0 / norm};

    for (size_t i = 0; i < plane_search_num_pts; ++i) {
      const Eigen::Vector3d& p = rst[i];
      const double dist =
          coeffs[0] * p.x() + coeffs[1] * p.y() + coeffs[2] * p.z() + coeffs[3];
      if (std::abs(dist) > 0.03) {
        break;
      }
    }

    const double p2pdist = coeffs[0] * world_pt.x() + coeffs[1] * world_pt.y() +
                           coeffs[2] * world_pt.z() + coeffs[3];
    const double score =
        1.0 - 0.9 * std::abs(p2pdist) / std::sqrt(imu_pt.norm());
    if (score > 0.9) {
      ret.push_back({coeffs, imu_pt, p2pdist});
    }
  }
  */

  return ret;
}

}  // namespace ulam