#pragma once

#include "uav_gnc/common/types.hpp"

namespace uav_gnc {

/**
 * @brief Clamps each rotor speed command to [min_motor_speed_radps, max_motor_speed_radps].
 */
Vec4 saturate_motor_speeds(const Vec4& speeds_radps, const VehicleParams& params);

/**
 * @brief Computes first-order motor speed derivative d(omega_m)/dt = (cmd_sat - omega_m) / tau_m.
 *
 * Returns zero if motor_time_constant_s <= 0 (instantaneous actuator mode).
 */
Vec4 motor_speed_derivative(const Vec4& current_speeds_radps,
                            const Vec4& commanded_speeds_radps,
                            const VehicleParams& params);

}  // namespace uav_gnc
