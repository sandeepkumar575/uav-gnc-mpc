#include <gtest/gtest.h>

#include <Eigen/Dense>
#include <cmath>

#include "uav_gnc/common/rk4.hpp"

namespace {

TEST(Rk4Test, ScalarExponentialDecay) {
  const double dt = 0.01;
  const int steps = 200;
  double x = 1.0;

  for (int i = 0; i < steps; ++i) {
    x = uav_gnc::rk4_step(
        [](double /*t*/, double val) { return -val; },
        i * dt, x, dt);
  }

  const double exact = std::exp(-dt * steps);
  EXPECT_NEAR(x, exact, 1e-10);
}

TEST(Rk4Test, TimeDependentOdeUsesIntermediateTimes) {
  // dx/dt = t^2, x(0) = 0 => exact x(T) = T^3 / 3 (RK4 is exact for polynomials up to degree 3).
  const double dt = 0.25;
  const int steps = 8;
  double x = 0.0;

  for (int i = 0; i < steps; ++i) {
    x = uav_gnc::rk4_step(
        [](double t, double /*val*/) { return t * t; },
        i * dt, x, dt);
  }

  const double T = dt * steps;
  EXPECT_NEAR(x, (T * T * T) / 3.0, 1e-12);
}

TEST(Rk4Test, HarmonicOscillatorExhibitsFourthOrderConvergence) {
  // x'' + w^2 x = 0, x(0) = 1, x'(0) = 0 => x(t) = cos(w*t), x'(t) = -w*sin(w*t).
  const double w = 2.0;
  const double T = 2.0;

  auto run_with_dt = [w, T](double dt) {
    const int steps = static_cast<int>(std::llround(T / dt));
    Eigen::Vector2d state(1.0, 0.0);
    for (int i = 0; i < steps; ++i) {
      state = uav_gnc::rk4_step(
          [w](double /*t*/, const Eigen::Vector2d& s) {
            return Eigen::Vector2d(s(1), -w * w * s(0));
          },
          i * dt, state, dt);
    }
    const Eigen::Vector2d exact(std::cos(w * T), -w * std::sin(w * T));
    return (state - exact).norm();
  };

  const double err_coarse = run_with_dt(0.05);
  const double err_fine = run_with_dt(0.025);
  const double convergence_ratio = err_coarse / err_fine;

  // Halving dt should reduce global error by ~2^4 = 16x.
  EXPECT_GT(convergence_ratio, 15.5);
  EXPECT_LT(convergence_ratio, 16.5);
}

}  // namespace
