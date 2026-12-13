#pragma once

#include <Eigen/Dense>
#include <Eigen/Geometry>

namespace uav_gnc {

using Vec3 = Eigen::Vector3d;
using Vec4 = Eigen::Vector4d;
using Mat3 = Eigen::Matrix3d;
using Quat = Eigen::Quaterniond;

/**
 * @brief Physical parameters of a symmetric X-configuration quadrotor.
 *
 * Frame conventions:
 * - Inertial frame: NED (North-East-Down), gravity acts along +z.
 * - Body frame: FRD (Forward-Right-Down).
 */
struct VehicleParams {
  double mass_kg = 1.5;                     ///< Total vehicle mass [kg]
  double gravity_mps2 = 9.80665;            ///< Gravitational acceleration [m/s^2]
  double arm_length_m = 0.225;              ///< Center-to-rotor arm length [m]
  Mat3 inertia_kgm2 = Vec3(0.029, 0.029, 0.055).asDiagonal();  ///< Body inertia tensor [kg*m^2]

  double thrust_coeff = 1.1e-5;             ///< Rotor thrust coefficient k_T [N / (rad/s)^2]
  double drag_coeff = 1.8e-7;               ///< Rotor drag torque coefficient k_Q [N*m / (rad/s)^2]

  double motor_time_constant_s = 0.02;      ///< First-order motor lag tau_m [s]
  double min_motor_speed_radps = 0.0;       ///< Minimum rotor angular speed [rad/s]
  double max_motor_speed_radps = 1200.0;    ///< Maximum rotor angular speed [rad/s]
};

/**
 * @brief Full 6-DOF rigid-body quadrotor state (13 states + 4 motor speeds).
 *
 * Quaternion convention:
 * - Hamilton unit quaternion q_nb mapping body FRD to inertial NED.
 * - Note: Eigen::Quaterniond constructs as (w, x, y, z) while coeffs() stores (x, y, z, w).
 */
struct QuadrotorState {
  Vec3 position_ned = Vec3::Zero();         ///< Position in NED frame [m]
  Vec3 velocity_ned = Vec3::Zero();         ///< Linear velocity in NED frame [m/s]
  Quat attitude_nb = Quat::Identity();      ///< Body-to-NED unit quaternion
  Vec3 angular_velocity_frd = Vec3::Zero(); ///< Body angular velocity [rad/s]
  Vec4 motor_speeds_radps = Vec4::Zero();   ///< Individual rotor speeds [rad/s]
};

/**
 * @brief Motor speed command for the four rotors [rad/s].
 */
struct MotorCommand {
  Vec4 speeds_radps = Vec4::Zero();
};

/**
 * @brief Net body-frame force and torque wrench.
 */
struct Wrench {
  Vec3 force_frd = Vec3::Zero();            ///< Force in body FRD frame [N]
  Vec3 torque_frd = Vec3::Zero();           ///< Torque in body FRD frame [N*m]
};

/**
 * @brief Returns the default 1.5 kg X-configuration quadrotor parameters.
 */
VehicleParams default_quadrotor_params();

}  // namespace uav_gnc
