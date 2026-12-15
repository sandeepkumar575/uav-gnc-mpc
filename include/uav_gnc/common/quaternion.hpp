#pragma once

#include "uav_gnc/common/types.hpp"

namespace uav_gnc {

/**
 * @brief Converts a Hamilton quaternion to a scalar-first 4-vector [w, x, y, z].
 *
 * Isolates callers from Eigen::Quaterniond::coeffs(), which uses [x, y, z, w].
 */
Vec4 quat_to_vec4(const Quat& q);

/**
 * @brief Constructs a Hamilton quaternion from a scalar-first 4-vector [w, x, y, z].
 */
Quat vec4_to_quat(const Vec4& v);

/**
 * @brief Normalizes a quaternion to unit length.
 * @throws std::invalid_argument if the quaternion norm is near zero (< 1e-12).
 */
Quat normalize_quat(const Quat& q);

/**
 * @brief Computes the body-FRD to inertial-NED rotation matrix R(q_nb).
 */
Mat3 quat_to_rotmat(const Quat& q_nb);

/**
 * @brief Computes quaternion time derivative dq_nb/dt = 0.5 * q_nb (x) [0, omega_frd].
 * @return Derivative in scalar-first [dw, dx, dy, dz] order.
 */
Vec4 quat_derivative(const Quat& q_nb, const Vec3& omega_frd);

/**
 * @brief Computes the geodesic angle error [rad] in [0, pi] between two attitudes.
 *
 * Invariant to quaternion double cover (q and -q yield zero error).
 */
double quat_angle_error(const Quat& q1, const Quat& q2);

/**
 * @brief Converts a unit quaternion q_nb to intrinsic ZYX Euler angles [roll, pitch, yaw] [rad].
 *
 * Intended for logging and diagnostics only; dynamics integration uses quaternions directly.
 */
Vec3 quat_to_euler_zyx(const Quat& q_nb);

/**
 * @brief Converts intrinsic ZYX Euler angles [roll, pitch, yaw] [rad] to a unit quaternion q_nb.
 */
Quat euler_zyx_to_quat(const Vec3& rpy_rad);

}  // namespace uav_gnc
