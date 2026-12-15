#include <gtest/gtest.h>

#include <cmath>

#include "uav_gnc/common/quaternion.hpp"
#include "uav_gnc/dynamics/motor_model.hpp"
#include "uav_gnc/dynamics/quadrotor_model.hpp"

namespace {

TEST(QuadrotorDynamicsTest, HoverEquilibriumRemainsStationary) {
  const uav_gnc::QuadrotorModel model;
  const double w_hover = model.hover_motor_speed();

  uav_gnc::QuadrotorState state{};
  state.motor_speeds_radps = uav_gnc::Vec4::Constant(w_hover);
  const uav_gnc::MotorCommand cmd{uav_gnc::Vec4::Constant(w_hover)};

  const double dt = 0.002;
  for (int i = 0; i < 1000; ++i) {
    state = model.step(state, cmd, dt);
  }

  EXPECT_LT(state.position_ned.norm(), 1e-11);
  EXPECT_LT(state.velocity_ned.norm(), 1e-11);
  EXPECT_LT(state.angular_velocity_frd.norm(), 1e-11);
  EXPECT_LT(uav_gnc::quat_angle_error(state.attitude_nb, uav_gnc::Quat::Identity()), 1e-11);
}

TEST(QuadrotorDynamicsTest, FreeFallMatchesAnalyticalKinematics) {
  const uav_gnc::QuadrotorModel model;
  const double g = model.params().gravity_mps2;

  uav_gnc::QuadrotorState state{};
  const uav_gnc::MotorCommand cmd{uav_gnc::Vec4::Zero()};

  const double dt = 0.002;
  const int steps = 750;
  const double T = dt * steps;
  for (int i = 0; i < steps; ++i) {
    state = model.step(state, cmd, dt);
  }

  EXPECT_NEAR(state.position_ned.x(), 0.0, 1e-12);
  EXPECT_NEAR(state.position_ned.y(), 0.0, 1e-12);
  EXPECT_NEAR(state.position_ned.z(), 0.5 * g * T * T, 1e-10);
  EXPECT_NEAR(state.velocity_ned.z(), g * T, 1e-10);
  EXPECT_LT(uav_gnc::quat_angle_error(state.attitude_nb, uav_gnc::Quat::Identity()), 1e-12);
}

TEST(QuadrotorDynamicsTest, VerticalClimbMatchesAnalyticalAcceleration) {
  uav_gnc::VehicleParams params = uav_gnc::default_quadrotor_params();
  params.motor_time_constant_s = 0.0;  // Ideal instantaneous motors for exact kinematics check.
  const uav_gnc::QuadrotorModel model(params);

  const double g = params.gravity_mps2;
  const double thrust_climb = 1.5 * params.mass_kg * g;
  const uav_gnc::MotorCommand cmd{
      model.wrench_to_motor_speeds(thrust_climb, uav_gnc::Vec3::Zero())};

  uav_gnc::QuadrotorState state{};
  const double dt = 0.002;
  const int steps = 500;
  const double T = dt * steps;
  for (int i = 0; i < steps; ++i) {
    state = model.step(state, cmd, dt);
  }

  // Upward acceleration in NED is negative z: a_z = -0.5 * g.
  const double expected_az = -0.5 * g;
  EXPECT_NEAR(state.position_ned.x(), 0.0, 1e-12);
  EXPECT_NEAR(state.position_ned.y(), 0.0, 1e-12);
  EXPECT_NEAR(state.position_ned.z(), 0.5 * expected_az * T * T, 1e-10);
  EXPECT_NEAR(state.velocity_ned.z(), expected_az * T, 1e-10);
}

TEST(QuadrotorDynamicsTest, PureRollPitchYawTorquesHaveCorrectFrdSigns) {
  uav_gnc::VehicleParams params = uav_gnc::default_quadrotor_params();
  params.motor_time_constant_s = 0.0;
  const uav_gnc::QuadrotorModel model(params);
  const double hover_thrust = params.mass_kg * params.gravity_mps2;

  auto check_axis = [&](int axis_index, double torque_nm) {
    uav_gnc::Vec3 desired_torque = uav_gnc::Vec3::Zero();
    desired_torque(axis_index) = torque_nm;

    uav_gnc::QuadrotorState state{};
    state.motor_speeds_radps = model.wrench_to_motor_speeds(hover_thrust, desired_torque);
    const uav_gnc::MotorCommand cmd{state.motor_speeds_radps};

    const auto dx = model.state_derivative(state, cmd);
    const uav_gnc::Vec3 omega_dot = dx.segment<3>(10);
    const uav_gnc::Vec3 expected_omega_dot = params.inertia_kgm2.inverse() * desired_torque;
    EXPECT_TRUE(omega_dot.isApprox(expected_omega_dot, 1e-10));

    // Integrate 0.1 s and confirm Euler angle along the excited axis is strictly positive.
    for (int i = 0; i < 50; ++i) {
      state = model.step(state, cmd, 0.002);
    }
    const uav_gnc::Vec3 rpy = uav_gnc::quat_to_euler_zyx(state.attitude_nb);
    EXPECT_GT(rpy(axis_index), 0.0);
  };

  check_axis(0, 0.05);   // +Roll (right wing down)
  check_axis(1, 0.05);   // +Pitch (nose up)
  check_axis(2, 0.01);   // +Yaw (nose right / CW from above)
}

TEST(QuadrotorDynamicsTest, MotorLagMatchesAnalyticalFirstOrderResponseAndSaturates) {
  const uav_gnc::QuadrotorModel model;
  const auto& params = model.params();

  // Saturation check.
  const uav_gnc::Vec4 raw_cmd(-100.0, 500.0, 1200.0, 5000.0);
  const uav_gnc::Vec4 sat = uav_gnc::saturate_motor_speeds(raw_cmd, params);
  EXPECT_DOUBLE_EQ(sat(0), params.min_motor_speed_radps);
  EXPECT_DOUBLE_EQ(sat(1), 500.0);
  EXPECT_DOUBLE_EQ(sat(2), 1200.0);
  EXPECT_DOUBLE_EQ(sat(3), params.max_motor_speed_radps);

  // First-order step response from 0 to 800 rad/s.
  uav_gnc::QuadrotorState state{};
  const uav_gnc::MotorCommand cmd{uav_gnc::Vec4::Constant(800.0)};
  const double dt = 0.0005;
  const int steps = 100;
  const double T = dt * steps;

  for (int i = 0; i < steps; ++i) {
    state = model.step(state, cmd, dt);
  }

  const double expected_speed = 800.0 * (1.0 - std::exp(-T / params.motor_time_constant_s));
  for (int i = 0; i < 4; ++i) {
    EXPECT_NEAR(state.motor_speeds_radps(i), expected_speed, 1e-6);
  }
}

TEST(QuadrotorDynamicsTest, AllocationMatrixRoundTripRecoversWrench) {
  const uav_gnc::QuadrotorModel model;
  const double thrust = model.params().mass_kg * model.params().gravity_mps2;
  const uav_gnc::Vec3 torque(0.08, -0.06, 0.015);

  const uav_gnc::Vec4 speeds = model.wrench_to_motor_speeds(thrust, torque);
  const uav_gnc::Wrench recovered = model.motors_to_wrench(speeds);

  EXPECT_NEAR(recovered.force_frd.x(), 0.0, 1e-12);
  EXPECT_NEAR(recovered.force_frd.y(), 0.0, 1e-12);
  EXPECT_NEAR(recovered.force_frd.z(), -thrust, 1e-11);
  EXPECT_TRUE(recovered.torque_frd.isApprox(torque, 1e-11));
}

TEST(QuadrotorDynamicsTest, ExternalDisturbanceForceAcceleratesVehicle) {
  const uav_gnc::QuadrotorModel model;
  const double w_hover = model.hover_motor_speed();

  uav_gnc::QuadrotorState state{};
  state.motor_speeds_radps = uav_gnc::Vec4::Constant(w_hover);
  const uav_gnc::MotorCommand cmd{uav_gnc::Vec4::Constant(w_hover)};
  const uav_gnc::Disturbance wind{uav_gnc::Vec3(0.0, 3.0, 0.0), uav_gnc::Vec3::Zero()};

  const auto dx = model.state_derivative(state, cmd, wind);
  const uav_gnc::Vec3 acc_ned = dx.segment<3>(3);

  EXPECT_NEAR(acc_ned.x(), 0.0, 1e-12);
  EXPECT_NEAR(acc_ned.y(), 3.0 / model.params().mass_kg, 1e-12);
  EXPECT_NEAR(acc_ned.z(), 0.0, 1e-12);
}

}  // namespace
