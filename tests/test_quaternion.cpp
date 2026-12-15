#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>

#include "uav_gnc/common/quaternion.hpp"
#include "uav_gnc/common/rk4.hpp"

namespace {

constexpr double kPi = 3.14159265358979323846;

TEST(QuaternionTest, RotationMatrixIsOrthogonalWithUnitDeterminant) {
  const uav_gnc::Quat q = uav_gnc::euler_zyx_to_quat(uav_gnc::Vec3(0.35, -0.42, 1.15));
  const uav_gnc::Mat3 R = uav_gnc::quat_to_rotmat(q);

  EXPECT_TRUE((R.transpose() * R).isApprox(uav_gnc::Mat3::Identity(), 1e-12));
  EXPECT_NEAR(R.determinant(), 1.0, 1e-12);
  EXPECT_TRUE(R.isApprox(q.toRotationMatrix(), 1e-12));
}

TEST(QuaternionTest, PureYawPitchRollMatchNedFrdBasisVectors) {
  // +90 deg yaw about +z (Down): body Forward (+x) maps to inertial East (+y).
  const uav_gnc::Mat3 R_yaw = uav_gnc::quat_to_rotmat(
      uav_gnc::euler_zyx_to_quat(uav_gnc::Vec3(0.0, 0.0, 0.5 * kPi)));
  EXPECT_TRUE((R_yaw * uav_gnc::Vec3::UnitX()).isApprox(uav_gnc::Vec3::UnitY(), 1e-12));

  // +90 deg pitch up about +y (Right): body Forward (+x) maps to inertial Up (-z).
  const uav_gnc::Mat3 R_pitch = uav_gnc::quat_to_rotmat(
      uav_gnc::euler_zyx_to_quat(uav_gnc::Vec3(0.0, 0.5 * kPi, 0.0)));
  EXPECT_TRUE((R_pitch * uav_gnc::Vec3::UnitX()).isApprox(-uav_gnc::Vec3::UnitZ(), 1e-12));

  // +90 deg roll right-wing-down about +x (Forward): body Right (+y) maps to inertial Down (+z).
  const uav_gnc::Mat3 R_roll = uav_gnc::quat_to_rotmat(
      uav_gnc::euler_zyx_to_quat(uav_gnc::Vec3(0.5 * kPi, 0.0, 0.0)));
  EXPECT_TRUE((R_roll * uav_gnc::Vec3::UnitY()).isApprox(uav_gnc::Vec3::UnitZ(), 1e-12));
}

TEST(QuaternionTest, EulerQuaternionRoundTrip) {
  const uav_gnc::Vec3 rpy_in(0.4, -0.3, 1.2);
  const uav_gnc::Quat q = uav_gnc::euler_zyx_to_quat(rpy_in);
  const uav_gnc::Vec3 rpy_out = uav_gnc::quat_to_euler_zyx(q);

  EXPECT_TRUE(rpy_out.isApprox(rpy_in, 1e-12));
}

TEST(QuaternionTest, DoubleCoverInvariance) {
  const uav_gnc::Quat q = uav_gnc::euler_zyx_to_quat(uav_gnc::Vec3(0.2, 0.5, -0.7));
  const uav_gnc::Quat q_neg(-q.w(), -q.x(), -q.y(), -q.z());

  EXPECT_TRUE(uav_gnc::quat_to_rotmat(q).isApprox(uav_gnc::quat_to_rotmat(q_neg), 1e-12));
  EXPECT_NEAR(uav_gnc::quat_angle_error(q, q_neg), 0.0, 1e-12);
}

TEST(QuaternionTest, NormalizeRejectsZeroQuaternion) {
  const uav_gnc::Quat zero(0.0, 0.0, 0.0, 0.0);
  EXPECT_THROW(uav_gnc::normalize_quat(zero), std::invalid_argument);
}

TEST(QuaternionTest, ConstantAngularVelocityIntegrationMatchesAnalyticalSolution) {
  const uav_gnc::Quat q0 = uav_gnc::euler_zyx_to_quat(uav_gnc::Vec3(0.25, -0.15, 0.6));
  const uav_gnc::Vec3 omega_frd(0.7, -0.4, 1.1);
  const double dt = 0.002;
  const int steps = 1000;
  const double total_time = dt * steps;

  uav_gnc::Quat q = q0;
  for (int i = 0; i < steps; ++i) {
    const uav_gnc::Vec4 q_vec = uav_gnc::quat_to_vec4(q);
    const uav_gnc::Vec4 q_next = uav_gnc::rk4_step(
        [&omega_frd](double /*t*/, const uav_gnc::Vec4& state) {
          return uav_gnc::quat_derivative(uav_gnc::vec4_to_quat(state), omega_frd);
        },
        i * dt, q_vec, dt);
    q = uav_gnc::normalize_quat(uav_gnc::vec4_to_quat(q_next));
  }

  // Analytical solution for constant body angular rate: q(T) = q0 (x) exp(0.5 * omega * T).
  const double angle = omega_frd.norm() * total_time;
  const uav_gnc::Vec3 axis = omega_frd.normalized();
  const uav_gnc::Quat dq(std::cos(0.5 * angle),
                         axis.x() * std::sin(0.5 * angle),
                         axis.y() * std::sin(0.5 * angle),
                         axis.z() * std::sin(0.5 * angle));
  const uav_gnc::Quat q_exact = uav_gnc::normalize_quat(q0 * dq);

  EXPECT_LT(uav_gnc::quat_angle_error(q, q_exact), 1e-10);
}

}  // namespace
