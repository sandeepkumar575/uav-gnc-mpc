#include "uav_gnc/common/quaternion.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace uav_gnc {

Vec4 quat_to_vec4(const Quat& q) {
  return Vec4(q.w(), q.x(), q.y(), q.z());
}

Quat vec4_to_quat(const Vec4& v) {
  return Quat(v(0), v(1), v(2), v(3));
}

Quat normalize_quat(const Quat& q) {
  const double n = q.norm();
  if (n < 1e-12) {
    throw std::invalid_argument("Cannot normalize near-zero quaternion");
  }
  return Quat(q.w() / n, q.x() / n, q.y() / n, q.z() / n);
}

Mat3 quat_to_rotmat(const Quat& q_nb) {
  const Quat q = normalize_quat(q_nb);
  const double w = q.w();
  const Vec3 v(q.x(), q.y(), q.z());

  Mat3 v_skew;
  v_skew << 0.0, -v.z(), v.y(),
            v.z(), 0.0, -v.x(),
           -v.y(), v.x(), 0.0;

  return (w * w - v.squaredNorm()) * Mat3::Identity()
         + 2.0 * (v * v.transpose())
         + 2.0 * w * v_skew;
}

Vec4 quat_derivative(const Quat& q_nb, const Vec3& omega_frd) {
  const double w = q_nb.w();
  const Vec3 v(q_nb.x(), q_nb.y(), q_nb.z());

  const double dw = -0.5 * v.dot(omega_frd);
  const Vec3 dv = 0.5 * (w * omega_frd + v.cross(omega_frd));

  return Vec4(dw, dv.x(), dv.y(), dv.z());
}

double quat_angle_error(const Quat& q1, const Quat& q2) {
  const Quat a = normalize_quat(q1);
  const Quat b = normalize_quat(q2);
  const double dot = std::abs(a.w() * b.w() + a.x() * b.x() + a.y() * b.y() + a.z() * b.z());
  return 2.0 * std::acos(std::clamp(dot, 0.0, 1.0));
}

Vec3 quat_to_euler_zyx(const Quat& q_nb) {
  const Quat q = normalize_quat(q_nb);
  const double w = q.w();
  const double x = q.x();
  const double y = q.y();
  const double z = q.z();

  const double sin_pitch = std::clamp(2.0 * (w * y - x * z), -1.0, 1.0);
  const double pitch = std::asin(sin_pitch);

  const double roll = std::atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y));
  const double yaw = std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));

  return Vec3(roll, pitch, yaw);
}

Quat euler_zyx_to_quat(const Vec3& rpy_rad) {
  const double cr = std::cos(0.5 * rpy_rad.x());
  const double sr = std::sin(0.5 * rpy_rad.x());
  const double cp = std::cos(0.5 * rpy_rad.y());
  const double sp = std::sin(0.5 * rpy_rad.y());
  const double cy = std::cos(0.5 * rpy_rad.z());
  const double sy = std::sin(0.5 * rpy_rad.z());

  const double w = cr * cp * cy + sr * sp * sy;
  const double x = sr * cp * cy - cr * sp * sy;
  const double y = cr * sp * cy + sr * cp * sy;
  const double z = cr * cp * sy - sr * sp * cy;

  return normalize_quat(Quat(w, x, y, z));
}

}  // namespace uav_gnc
