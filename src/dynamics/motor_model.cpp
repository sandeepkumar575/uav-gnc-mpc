#include "uav_gnc/dynamics/motor_model.hpp"

#include <algorithm>

namespace uav_gnc {

Vec4 saturate_motor_speeds(const Vec4& speeds_radps, const VehicleParams& params) {
  Vec4 saturated;
  for (int i = 0; i < 4; ++i) {
    saturated(i) = std::clamp(speeds_radps(i),
                              params.min_motor_speed_radps,
                              params.max_motor_speed_radps);
  }
  return saturated;
}

Vec4 motor_speed_derivative(const Vec4& current_speeds_radps,
                            const Vec4& commanded_speeds_radps,
                            const VehicleParams& params) {
  if (params.motor_time_constant_s <= 0.0) {
    return Vec4::Zero();
  }
  const Vec4 saturated_cmd = saturate_motor_speeds(commanded_speeds_radps, params);
  return (saturated_cmd - current_speeds_radps) / params.motor_time_constant_s;
}

}  // namespace uav_gnc
