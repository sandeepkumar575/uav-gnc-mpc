#pragma once

namespace uav_gnc {

/**
 * @brief Advances an ODE dx/dt = rhs(t, x) by one fixed step dt using classic 4th-order Runge-Kutta.
 *
 * @tparam State        State type supporting binary operator+ and left scalar multiplication (double * State).
 * @tparam DerivativeFn Callable with signature State(double t, const State& x).
 */
template <typename State, typename DerivativeFn>
State rk4_step(DerivativeFn&& rhs, double t, const State& state, double dt) {
  const State k1 = rhs(t, state);
  const State k2 = rhs(t + 0.5 * dt, state + (0.5 * dt) * k1);
  const State k3 = rhs(t + 0.5 * dt, state + (0.5 * dt) * k2);
  const State k4 = rhs(t + dt, state + dt * k3);
  return state + (dt / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4);
}

}  // namespace uav_gnc
