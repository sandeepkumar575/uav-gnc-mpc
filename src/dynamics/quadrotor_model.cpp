#include "uav_gnc/dynamics/quadrotor_model.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "uav_gnc/common/quaternion.hpp"
#include "uav_gnc/common/rk4.hpp"
#include "uav_gnc/dynamics/motor_model.hpp"

namespace uav_gnc {

QuadrotorModel::QuadrotorModel(const VehicleParams& params) : params_(params) {
  if (params_.mass_kg <= 0.0) {
    throw std::invalid_argument("Quadrotor mass must be strictly positive");
  }
  if (params_.arm_length_m <= 0.0) {
    throw std::invalid_argument("Quadrotor arm length must be strictly positive");
  }
  if (params_.thrust_coeff <= 0.0 || params_.drag_coeff <= 0.0) {
    throw std::invalid_argument("Rotor thrust and drag coefficients must be strictly positive");
  }
  if (std::abs(params_.inertia_kgm2.determinant()) < 1e-12) {
    throw std::invalid_argument("Inertia matrix must be invertible");
  }

  inertia_inv_ = params_.inertia_kgm2.inverse();

  // PX4 Quadrotor-X layout in body FRD frame:
  //   Rotor 1: Front-Right (+d, +d), CCW from above => +k_Q yaw torque
  //   Rotor 2: Rear-Left   (-d, -d), CCW from above => +k_Q yaw torque
  //   Rotor 3: Front-Left  (+d, -d), CW  from above => -k_Q yaw torque
  //   Rotor 4: Rear-Right  (-d, +d), CW  from above => -k_Q yaw torque
  const double d = params_.arm_length_m / std::sqrt(2.0);
  const double kt = params_.thrust_coeff;
  const double kq = params_.drag_coeff;
  const double d_kt = d * kt;

  allocation_matrix_ << kt, kt, kt, kt,
                       -d_kt, d_kt, d_kt, -d_kt,
                        d_kt, -d_kt, d_kt, -d_kt,
                        kq, kq, -kq, -kq;

  allocation_matrix_inv_ = allocation_matrix_.inverse();
}

double QuadrotorModel::hover_motor_speed() const {
  return std::sqrt((params_.mass_kg * params_.gravity_mps2) / (4.0 * params_.thrust_coeff));
}

Wrench QuadrotorModel::motors_to_wrench(const Vec4& motor_speeds_radps) const {
  const Vec4 omega_sq = motor_speeds_radps.array().square();
  const Vec4 thrust_and_torques = allocation_matrix_ * omega_sq;

  Wrench wrench;
  wrench.force_frd = Vec3(0.0, 0.0, -thrust_and_torques(0));
  wrench.torque_frd = thrust_and_torques.tail<3>();
  return wrench;
}

Vec4 QuadrotorModel::wrench_to_motor_speeds(double total_thrust_n, const Vec3& torque_frd) const {
  Vec4 desired_wrench;
  desired_wrench << total_thrust_n, torque_frd.x(), torque_frd.y(), torque_frd.z();

  const Vec4 omega_sq = allocation_matrix_inv_ * desired_wrench;
  Vec4 speeds;
  for (int i = 0; i < 4; ++i) {
    speeds(i) = std::sqrt(std::max(0.0, omega_sq(i)));
  }
  return saturate_motor_speeds(speeds, params_);
}

QuadrotorModel::StateVec QuadrotorModel::pack_state(const QuadrotorState& state) {
  StateVec x;
  x.segment<3>(0) = state.position_ned;
  x.segment<3>(3) = state.velocity_ned;
  x.segment<4>(6) = quat_to_vec4(state.attitude_nb);
  x.segment<3>(10) = state.angular_velocity_frd;
  x.segment<4>(13) = state.motor_speeds_radps;
  return x;
}

QuadrotorState QuadrotorModel::unpack_state(const StateVec& x) {
  QuadrotorState state;
  state.position_ned = x.segment<3>(0);
  state.velocity_ned = x.segment<3>(3);
  state.attitude_nb = normalize_quat(vec4_to_quat(x.segment<4>(6)));
  state.angular_velocity_frd = x.segment<3>(10);
  state.motor_speeds_radps = x.segment<4>(13);
  return state;
}

QuadrotorModel::StateVec QuadrotorModel::state_derivative(const QuadrotorState& state,
                                                          const MotorCommand& cmd,
                                                          const Disturbance& disturbance) const {
  const Mat3 R_nb = quat_to_rotmat(state.attitude_nb);
  const Wrench wrench = motors_to_wrench(state.motor_speeds_radps);

  const Vec3 gravity_ned(0.0, 0.0, params_.gravity_mps2);
  const Vec3 p_dot = state.velocity_ned;
  const Vec3 v_dot = gravity_ned
                     + (R_nb * wrench.force_frd + disturbance.force_ned) / params_.mass_kg;

  const Vec4 q_dot = quat_derivative(state.attitude_nb, state.angular_velocity_frd);

  const Vec3 omega = state.angular_velocity_frd;
  const Vec3 gyroscopic = omega.cross(params_.inertia_kgm2 * omega);
  const Vec3 omega_dot = inertia_inv_ * (wrench.torque_frd + disturbance.torque_frd - gyroscopic);

  const Vec4 motor_dot = motor_speed_derivative(state.motor_speeds_radps, cmd.speeds_radps, params_);

  StateVec dx;
  dx.segment<3>(0) = p_dot;
  dx.segment<3>(3) = v_dot;
  dx.segment<4>(6) = q_dot;
  dx.segment<3>(10) = omega_dot;
  dx.segment<4>(13) = motor_dot;
  return dx;
}

QuadrotorState QuadrotorModel::step(const QuadrotorState& state,
                                    const MotorCommand& cmd,
                                    double dt,
                                    const Disturbance& disturbance) const {
  if (dt <= 0.0) {
    throw std::invalid_argument("Integration time step dt must be strictly positive");
  }

  QuadrotorState working = state;
  if (params_.motor_time_constant_s <= 0.0) {
    working.motor_speeds_radps = saturate_motor_speeds(cmd.speeds_radps, params_);
  }

  const StateVec x0 = pack_state(working);
  const StateVec x_next = rk4_step(
      [this, &cmd, &disturbance](double /*t*/, const StateVec& x) {
        return state_derivative(unpack_state(x), cmd, disturbance);
      },
      0.0, x0, dt);

  QuadrotorState next = unpack_state(x_next);
  next.motor_speeds_radps = saturate_motor_speeds(next.motor_speeds_radps, params_);
  return next;
}

}  // namespace uav_gnc
