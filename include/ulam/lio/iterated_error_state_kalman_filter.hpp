// clang-format off
#pragma once

#include <Eigen/Core>

#include "point_plane_search.hpp"
#include "ulam/types.hpp"
// clang-format on

namespace ulam {

class IESKF {
 public:
  // state = position + orientation + velocity + gyro bias + accel bias +
  // gravity
  static constexpr uint8_t p_idx = 0;
  static constexpr uint8_t r_idx = 3;
  static constexpr uint8_t v_idx = 6;
  static constexpr uint8_t bg_idx = 9;
  static constexpr uint8_t ba_idx = 12;
  static constexpr uint8_t g_idx = 15;
  static constexpr uint8_t dim = 3;
  static constexpr uint8_t state_size = 18;
  static constexpr uint8_t process_noise_size = 12;
  using LIOInternalState = Eigen::Matrix<double, state_size, 1>;
  using LIOStateCovariance = Eigen::Matrix<double, state_size, state_size>;
  using LIOProcessFunc = Eigen::Matrix<double, state_size, 1>;
  using LIOProcessNoise = Eigen::Matrix<double, process_noise_size, process_noise_size>;

  struct LIOState {
    Eigen::Vector3d p;
    SO3 r;
    Eigen::Vector3d v;
    Eigen::Vector3d bg;
    Eigen::Vector3d ba;
    Eigen::Vector3d g;
    LIOState()
        : p(Eigen::Vector3d::Zero()),
          r(SO3()),
          v(Eigen::Vector3d::Zero()),
          bg(Eigen::Vector3d::Zero()),
          ba(Eigen::Vector3d::Zero()),
          g({0.0, 0.0, -9.81}) {}
  };

  struct UpdateStepResult {
    LIOState state;
    bool converged;
  };

  struct Point2PlaneJacobianResidual {
    Eigen::Matrix<double, Eigen::Dynamic, 1> residual;
    Eigen::Matrix<double, Eigen::Dynamic, state_size> H_jacobian;
  };

 public:
  IESKF() = delete;
  IESKF(const IESKF&) = delete;
  IESKF& operator=(const IESKF&) = delete;

  explicit IESKF(const ImuParams& imu_params, const LaserParams& laser_params,
                 const double convergence_epsilon);

  void reset(
      const LIOState& state = LIOState(),
      const LIOStateCovariance& covariance = LIOStateCovariance::Identity()) {
    state_ = state;
    error_state_covariance_ = covariance;
  };

  const LIOState getState() const { return state_; }

  const LIOStateCovariance getCovariance() const {
    return error_state_covariance_;
  }

  const std::vector<PoseStamped> predict(const nanoSec start, const nanoSec end,
                                         std::vector<ImuData>& imu_data);

  const UpdateStepResult updateStep(
      const LIOState& predicted_initial_state,
      const LIOStateCovariance& predicted_initial_covariance,
      const std::vector<PointPlane>& correspondences);

 private:
  const LIOState boxPlus(const LIOState& s, const LIOInternalState& f);

  const LIOInternalState boxMinus(const LIOState& s1, const LIOState& s2);

  const LIOProcessFunc constructProcessFunction(const LIOState& state,
                                                const ImuData& imu_data);

  const Eigen::Matrix<double, state_size, state_size> constructErrorStateFx(
      const LIOState& state, const ImuData& imu_data, const double dt);

  const Eigen::Matrix<double, state_size, process_noise_size>
  constructErrorStateFw(const LIOState& state, const ImuData& imu_data,
                        const double dt);

  const Point2PlaneJacobianResidual constructJacobianResidual(
      const LIOState& state, const std::vector<PointPlane>& correspondences);

  // state variables
  LIOState state_;
  LIOStateCovariance error_state_covariance_;

  // constants
  LIOProcessNoise process_noise_;

  // parameters
  const ImuParams imu_params_;
  const LaserParams laser_params_;
  const double convergence_epsilon_;
};

}  // namespace ulam