#pragma once

#define PCL_NO_PRECOMPILE

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/register_point_struct.h>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace pcl {
struct PointXYZIT {
  PCL_ADD_POINT4D;  // x, y, z, padding
  float intensity;
  double timestamp;
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
} EIGEN_ALIGN16;
}  // namespace pcl

// clang-format off
POINT_CLOUD_REGISTER_POINT_STRUCT(
  pcl::PointXYZIT,
  (float, x, x)
  (float, y, y)
  (float, z, z)
  (float, intensity, intensity)
  (double, timestamp, timestamp)
)
// clang-format on

namespace ulam {
using nanoSec = int64_t;

struct ImuData {
  nanoSec timestamp;
  Eigen::Vector3d linear_acc;
  Eigen::Vector3d angular_vel;
};

struct ImuParams {
  double accel_noise_density;
  double accel_random_walk;
  double gyro_noise_density;
  double gyro_random_walk;
  double imu_data_rate;
};

struct LaserParams {
  double point_covariance;
};

struct PointCloudData {
  nanoSec timestamp_start;
  nanoSec timestamp_end;
  pcl::PointCloud<pcl::PointXYZIT>::Ptr cloud;
};

struct SE3 {
  Eigen::Vector3d t_;
  Eigen::Quaterniond q_;

  SE3() : t_(Eigen::Vector3d::Zero()), q_(Eigen::Quaterniond::Identity()) {}
  SE3(const Eigen::Vector3d& t, const Eigen::Quaterniond& q) : t_(t), q_(q) {
    q_.normalize();
  }
  SE3(const Eigen::Vector3d& t, const Eigen::Matrix3d& R)
      : t_(t), q_(Eigen::Quaterniond(R)) {
    q_.normalize();
  }
  SE3(const Eigen::Matrix4d& T)
      : t_(T.block<3, 1>(0, 3)), q_(Eigen::Quaterniond(T.block<3, 3>(0, 0))) {
    q_.normalize();
  }

  Eigen::Matrix4d matrix() const {
    Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
    T.block<3, 3>(0, 0) = q_.toRotationMatrix();
    T.block<3, 1>(0, 3) = t_;
    return T;
  }
  Eigen::Matrix3d rotationMatrix() const { return q_.toRotationMatrix(); }
  Eigen::Quaterniond quaternion() const { return q_; }
  Eigen::Vector3d translation() const { return t_; }

  Eigen::Vector3d operator*(const Eigen::Vector3d& v) const {
    return q_ * v + t_;
  }
  SE3 operator*(const SE3& other) const {
    return SE3(q_ * other.t_ + t_, q_ * other.q_);
  }

  SE3 inverse() const { return SE3(q_.inverse() * -t_, q_.inverse()); }
};

struct PoseStamped {
  nanoSec timestamp;
  SE3 pose;
};

struct SO3 {
  Eigen::Quaterniond q;

  SO3() : q(Eigen::Quaterniond::Identity()) {}

  explicit SO3(const Eigen::Quaterniond& quat) : q(quat.normalized()) {}

  explicit SO3(const Eigen::Matrix3d& R) : q(Eigen::Quaterniond(R)) {
    q.normalize();
  }

  static SO3 exp(const Eigen::Vector3d& phi) {
    const double theta = phi.norm();

    if (theta < 1e-8) {
      // First-order approximation
      return SO3(Eigen::Quaterniond(1.0, 0.5 * phi.x(), 0.5 * phi.y(),
                                    0.5 * phi.z()));
    }

    const Eigen::Vector3d axis = phi / theta;
    const double half_theta = 0.5 * theta;
    const double sin_half = std::sin(half_theta);

    return SO3(Eigen::Quaterniond(std::cos(half_theta), axis.x() * sin_half,
                                  axis.y() * sin_half, axis.z() * sin_half));
  }

  Eigen::Vector3d log() const {
    const Eigen::Quaterniond qn = q.normalized();
    const double sin_half = qn.vec().norm();
    const double cos_half = qn.w();

    if (sin_half < 1e-8) {
      return Eigen::Vector3d::Zero();
    }

    const double theta = 2.0 * std::atan2(sin_half, cos_half);
    return theta * (qn.vec() / sin_half);
  }

  SO3 operator*(const SO3& rhs) const { return SO3(q * rhs.q); }

  Eigen::Matrix3d matrix() const { return q.toRotationMatrix(); }

  Eigen::Quaterniond quaternion() const { return q; }
};

}  // namespace ulam