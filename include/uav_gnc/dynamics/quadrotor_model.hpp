#pragma once

#include <Eigen/Dense>

#include "uav_gnc/common/types.hpp"

namespace uav_gnc {

/**
 * @brief External force and torque disturbances acting on the quadrotor.
 */
struct Disturbance {
  Vec3 force_ned = Vec3::Zero();    ///< External force in inertial NED frame [N]
  Vec3 torque_frd = Vec3::Zero();   ///< External torque in body FRD frame [N*m]
};

/**
 * @brief 6-DOF rigid-body quadrotor dynamics model in NED/FRD frames with X-configuration rotors.
 */
class QuadrotorModel {
 public:
  using StateVec = Eigen::Matrix<double, 17, 1>;

  explicit QuadrotorModel(const VehicleParams& params = default_quadrotor_params());

  const VehicleParams& params() const { return params_; }

  /**
   * @brief Returns the per-rotor hover angular speed sqrt(m * g / (4 * k_T)) [rad/s].
   */
  double hover_motor_speed() const;

  /**
   * @brief Returns the 4x4 allocation matrix B mapping [w1^2, w2^2, w3^2, w4^2]^T to [T, tau_x, tau_y, tau_z]^T.
   */
  const Eigen::Matrix4d& allocation_matrix() const { return allocation_matrix_; }

  /**
   * @brief Computes net body-FRD thrust force [0, 0, -T] and torque [tau_x, tau_y, tau_z] from rotor speeds.
   */
  Wrench motors_to_wrench(const Vec4& motor_speeds_radps) const;

  /**
   * @brief Maps desired total upward thrust T [N] and body-FRD torques [N*m] to saturated rotor speeds [rad/s].
   */
  Vec4 wrench_to_motor_speeds(double total_thrust_n, const Vec3& torque_frd) const;

  /**
   * @brief Packs a QuadrotorState into a 17-element continuous state vector.
   */
  static StateVec pack_state(const QuadrotorState& state);

  /**
   * @brief Unpacks a 17-element state vector into a QuadrotorState (normalizing the quaternion).
   */
  static QuadrotorState unpack_state(const StateVec& x);

  /**
   * @brief Evaluates continuous-time state derivative dx/dt for the 17-state model.
   */
  StateVec state_derivative(const QuadrotorState& state,
                            const MotorCommand& cmd,
                            const Disturbance& disturbance = Disturbance{}) const;

  /**
   * @brief Advances the quadrotor state by dt [s] using classic 4th-order Runge-Kutta (RK4).
   */
  QuadrotorState step(const QuadrotorState& state,
                      const MotorCommand& cmd,
                      double dt,
                      const Disturbance& disturbance = Disturbance{}) const;

 private:
  VehicleParams params_;
  Mat3 inertia_inv_;
  Eigen::Matrix4d allocation_matrix_;
  Eigen::Matrix4d allocation_matrix_inv_;
};

}  // namespace uav_gnc
