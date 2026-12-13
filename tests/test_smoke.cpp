#include <gtest/gtest.h>

#include "uav_gnc/common/types.hpp"

namespace {

TEST(ScaffoldSmokeTest, DefaultVehicleParamsArePhysicallyValid) {
  const auto params = uav_gnc::default_quadrotor_params();

  EXPECT_GT(params.mass_kg, 0.0);
  EXPECT_GT(params.gravity_mps2, 0.0);
  EXPECT_GT(params.arm_length_m, 0.0);
  EXPECT_GT(params.thrust_coeff, 0.0);
  EXPECT_GT(params.drag_coeff, 0.0);
  EXPECT_GT(params.max_motor_speed_radps, params.min_motor_speed_radps);

  // Diagonal inertia entries must be strictly positive.
  EXPECT_GT(params.inertia_kgm2(0, 0), 0.0);
  EXPECT_GT(params.inertia_kgm2(1, 1), 0.0);
  EXPECT_GT(params.inertia_kgm2(2, 2), 0.0);
}

TEST(ScaffoldSmokeTest, DefaultStateInitializesAtOriginWithUnitQuaternion) {
  const uav_gnc::QuadrotorState state{};

  EXPECT_TRUE(state.position_ned.isZero());
  EXPECT_TRUE(state.velocity_ned.isZero());
  EXPECT_TRUE(state.angular_velocity_frd.isZero());
  EXPECT_TRUE(state.motor_speeds_radps.isZero());
  EXPECT_NEAR(state.attitude_nb.norm(), 1.0, 1e-12);
  EXPECT_NEAR(state.attitude_nb.w(), 1.0, 1e-12);
}

}  // namespace
