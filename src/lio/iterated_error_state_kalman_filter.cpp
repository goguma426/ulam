#include "ulam/lio/iterated_error_state_kalman_filter.hpp"

#include <spdlog/spdlog.h>

#include "ulam/utils.hpp"

namespace ulam {

const Eigen::Matrix3d skewSymmetric(const Eigen::Vector3d& v) {
  Eigen::Matrix3d m;
  m << 0.0f, -v.z(), v.y(), v.z(), 0.0f, -v.x(), -v.y(), v.x(), 0.0f;
  return m;
}

const Eigen::Matrix3d jacobianLeft(const Eigen::Vector3d& v) {
  const double norm = v.norm();
  if (norm < 1e-5) {
    return Eigen::Matrix3d::Identity();
  }
  const double sq_norm = norm * norm;
  const Eigen::Matrix3d x = skewSymmetric(v);

  Eigen::Matrix3d Jl = Eigen::Matrix3d::Identity() +
                       ((1 - std::cos(norm)) / sq_norm) * x +
                       ((norm - std::sin(norm)) / (norm * sq_norm)) * x * x;

  return Jl;
}

const Eigen::Matrix3d jacobianLeftInv(const Eigen::Vector3d& v) {
  const double norm = v.norm();
  if (norm < 1e-5) {
    return Eigen::Matrix3d::Identity();
  }
  const double sq_norm = norm * norm;
  const Eigen::Matrix3d x = skewSymmetric(v);

  Eigen::Matrix3d JlInv =
      Eigen::Matrix3d::Identity() - (0.5 * x) +
      ((1 / sq_norm) - ((1 + std::cos(norm)) / (2 * norm * std::sin(norm)))) *
          x * x;

  return JlInv;
}

IESKF::IESKF(const ImuParams& imu_params, const LaserParams& laser_params,
             const double convergence_epsilon)
    : imu_params_(imu_params),
      laser_params_(laser_params),
      convergence_epsilon_(convergence_epsilon) {
  process_noise_ = LIOProcessNoise::Zero();
  process_noise_.block<dim, dim>(0, 0) =
      Eigen::Matrix<double, dim, dim>::Identity() *
      imu_params_.gyro_noise_density;
  process_noise_.block<dim, dim>(3, 3) =
      Eigen::Matrix<double, dim, dim>::Identity() *
      imu_params_.accel_noise_density;
  process_noise_.block<dim, dim>(6, 6) =
      Eigen::Matrix<double, dim, dim>::Identity() *
      imu_params_.gyro_random_walk;
  process_noise_.block<dim, dim>(9, 9) =
      Eigen::Matrix<double, dim, dim>::Identity() *
      imu_params_.accel_random_walk;

  reset();
}

const std::vector<PoseStamped> IESKF::predict(const nanoSec start,
                                              const nanoSec end,
                                              std::vector<ImuData>& imu_data) {
  // clang-format off

  std::vector<PoseStamped> poses;
  poses.push_back({imu_data.front().timestamp, {state_.p, state_.r.quaternion()}});

  // imu - start - imu - ... - imu - end
  auto propagated_state = state_;
  for (auto it = imu_data.begin(); it != imu_data.end(); ++it) {
    if (it->timestamp >= end) {
      // reached end of scan period
      break;
    }
    // next imu data
    const auto next_imu = std::next(it);
    const double dt = toDoubleTime(next_imu->timestamp - it->timestamp);
    // propagate error state covariance
    const auto Fx = constructErrorStateFx(propagated_state, *it, dt);
    const auto Fw = constructErrorStateFw(propagated_state, *it, dt);
    error_state_covariance_ = Fx * error_state_covariance_ * Fx.transpose() + Fw * process_noise_ * Fw.transpose();
    // propagate nominal state
    propagated_state = boxPlus(propagated_state, dt * constructProcessFunction(propagated_state, *it));
    poses.push_back({next_imu->timestamp, {propagated_state.p, propagated_state.r.quaternion()}});
  }
  state_ = propagated_state;

  return poses;

  // clang-format on
}

const IESKF::UpdateStepResult IESKF::updateStep(
    const LIOState& predicted_initial_state,
    const LIOStateCovariance& predicted_initial_covariance,
    const std::vector<PointPlane>& correspondences) {
  // clang-format off

  Eigen::Matrix<double, state_size, state_size> J = Eigen::Matrix<double, state_size, state_size>::Identity();
  const auto delta_R = SO3(predicted_initial_state.r.quaternion().conjugate() * state_.r.quaternion()).log();
  const auto jacobianLeftInverseTranspose = jacobianLeftInv(delta_R).transpose();
  J.block<dim, dim>(r_idx, r_idx) = jacobianLeftInverseTranspose;
  Eigen::Matrix<double, state_size, state_size> J_inv = J.inverse();

  Eigen::Matrix<double, state_size, state_size> P = J_inv * predicted_initial_covariance * J_inv.transpose();

  const auto jacobian_residual = constructJacobianResidual(state_, correspondences);
  const auto& H = jacobian_residual.H_jacobian; // (number of features) * (state size)
  const auto& z = jacobian_residual.residual; // (number of features) * 1

  const Eigen::Matrix<double, state_size, Eigen::Dynamic> K = (H.transpose() * H / laser_params_.point_covariance + P.inverse()).inverse() * H.transpose() / laser_params_.point_covariance; // (state size) * (number of features)
  
  const auto dx = boxMinus(state_, predicted_initial_state);

  const Eigen::Matrix<double, state_size, state_size> I = Eigen::Matrix<double, state_size, state_size>::Identity();
  
  LIOInternalState update = -K * z - (I - K * H) * J_inv * dx;  // (state size) x 1

  state_ = boxPlus(state_, update);

  error_state_covariance_ = (I - K * H) * P;

  UpdateStepResult rst;
  for (size_t i = 0; i < v_idx; ++i) {
    if (std::abs(update(i, 0)) > convergence_epsilon_) {
      rst.state = state_;
      rst.converged = false;
      return rst;
    }
  }
  rst.state = state_;
  rst.converged = true;

  return rst;

  // clang-format on
}

const IESKF::Point2PlaneJacobianResidual IESKF::constructJacobianResidual(
    const LIOState& state, const std::vector<PointPlane>& correspondences) {
  // clang-format off

  Point2PlaneJacobianResidual ret;
  auto& H = ret.H_jacobian;
  auto& z = ret.residual;
  H = Eigen::MatrixXd::Zero(correspondences.size(), state_size);
  z = Eigen::MatrixXd::Zero(correspondences.size(), 1);

  const Eigen::Matrix3d R = state.r.matrix();
  for (size_t i = 0; i < correspondences.size(); ++i) {
    const auto& data = correspondences[i];
    const Eigen::Vector3d u = data.plane_coeffs.head<3>();
    const Eigen::Matrix3d Pax = skewSymmetric(data.point_local);

    H.block<1, dim>(i, p_idx) = u.transpose();
    H.block<1, dim>(i, r_idx) = u.transpose() * (-R) * Pax;

    z[i] = data.distance;
  }

  return ret;

  // clang-format on
}

const IESKF::LIOState IESKF::boxPlus(const IESKF::LIOState& s,
                                     const IESKF::LIOInternalState& f) {
  // clang-format off

  LIOState ret;

  ret.p = s.p + f.block<dim, 1>(p_idx, 0);
  ret.r = s.r * SO3::exp(f.block<dim, 1>(r_idx, 0));
  ret.v = s.v + f.block<dim, 1>(v_idx, 0);
  ret.bg = s.bg + f.block<dim, 1>(bg_idx, 0);
  ret.ba = s.ba + f.block<dim, 1>(ba_idx, 0);
  ret.g = s.g + f.block<dim, 1>(g_idx, 0);

  return ret;

  // clang-format on
}

const IESKF::LIOInternalState IESKF::boxMinus(const LIOState& s1,
                                              const LIOState& s2) {
  // clang-format off

  LIOInternalState dx;

  dx.block<dim, 1>(p_idx, 0) = s1.p - s2.p;
  dx.block<dim, 1>(r_idx, 0) = SO3(s2.r.quaternion().conjugate() * s1.r.quaternion()).log();
  dx.block<dim, 1>(v_idx, 0) = s1.v - s2.v;
  dx.block<dim, 1>(bg_idx, 0) = s1.bg - s2.bg;
  dx.block<dim, 1>(ba_idx, 0) = s1.ba - s2.ba;
  dx.block<dim, 1>(g_idx, 0) = s1.g - s2.g;

  return dx;

  // clang-format on
}

const IESKF::LIOProcessFunc IESKF::constructProcessFunction(
    const LIOState& state, const ImuData& imu_data) {
  // clang-format off

  LIOProcessFunc f = LIOProcessFunc::Zero();

  f.block<dim, 1>(p_idx, 0) = state.v;
  f.block<dim, 1>(r_idx, 0) = imu_data.angular_vel - state.bg;
  Eigen::Matrix<double, dim, 1> prod = state.r.matrix() * (imu_data.linear_acc - state.ba);
  f.block<dim, 1>(v_idx, 0) = prod + state.g;

  return f;

  // clang-format on
}

const Eigen::Matrix<double, IESKF::state_size, IESKF::state_size>
IESKF::constructErrorStateFx(const LIOState& state, const ImuData& imu_data,
                             const double dt) {
  // clang-format off

  Eigen::Matrix<double, state_size, state_size> fx = Eigen::Matrix<double, state_size, state_size>::Identity();

  // error state p
  // fx.block<dim, dim>(p_idx, p_idx) = Eigen::Matrix3d::Identity();
  fx.block<dim, dim>(p_idx, v_idx) = Eigen::Matrix3d::Identity() * dt;
  
  // error state r
  fx.block<dim, dim>(r_idx, r_idx) = SO3::exp(-imu_data.angular_vel * dt).matrix();
  fx.block<dim, dim>(r_idx, bg_idx) = -jacobianLeft(imu_data.angular_vel * dt).transpose() * dt;
  
  // error state v
  fx.block<dim, dim>(v_idx, r_idx) = -state.r.matrix() * skewSymmetric(imu_data.linear_acc) * dt;
  // fx.block<dim, dim>(v_idx, v_idx) = Eigen::Matrix3d::Identity();
  fx.block<dim, dim>(v_idx, ba_idx) = -state.r.matrix() * dt;
  fx.block<dim, dim>(v_idx, g_idx) = Eigen::Matrix3d::Identity() * dt;
  
  return fx;

  // clang-format on
}

const Eigen::Matrix<double, IESKF::state_size, IESKF::process_noise_size>
IESKF::constructErrorStateFw(const LIOState& state, const ImuData& imu_data,
                             const double dt) {
  // clang-format off

  Eigen::Matrix<double, state_size, process_noise_size> fw = Eigen::Matrix<double, state_size, process_noise_size>::Zero();

  // gyroscope noise density effect on orientation
  fw.block<dim, dim>(r_idx, 0) = -jacobianLeft(imu_data.angular_vel * dt).transpose() * dt;

  // accelerometer noise density effect on velocity
  fw.block<dim, dim>(v_idx, 3) = -state.r.matrix() * dt;

  // gyroscope random walk effect on gyroscope bias
  fw.block<dim, dim>(bg_idx, 6) = Eigen::Matrix3d::Identity() * dt;

  // accelerometer random walk effect on accelerometer bias
  fw.block<dim, dim>(ba_idx, 9) = Eigen::Matrix3d::Identity() * dt;

  return fw;

  // clang-format on
}
}  // namespace ulam