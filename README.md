# Autonomous UAV Guidance, Navigation and Control (MPC)

A modular C++17 quadrotor simulation and flight-control framework with independent Python reference models for numerical cross-verification.

## Conventions

- **Inertial frame**: NED (North-East-Down), $+z$ points downward.
- **Body frame**: FRD (Forward-Right-Down), $+x$ forward, $+y$ right, $+z$ down.
- **Attitude**: Hamilton unit quaternion $q_{nb} = [w, x, y, z]^T$ mapping body-frame vectors to inertial NED ($v^n = R(q_{nb}) v^b$).
- **Airframe**: PX4 Quadrotor X-configuration (4 rotors, alternating CCW/CW spin directions).

## Build and Run Unit Tests

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Debug
cmake --build build -j1
ctest --test-dir build --output-on-failure
```

## Phase 1 Cross-Validation (C++ vs. Independent Python Reference)

```bash
./build/run_open_loop_sim --out-dir logs/cpp
python3 python/reference/quadrotor_6dof.py --out-dir logs/python --verify-dop853
python3 python/analysis/compare_cpp_python.py --cpp-dir logs/cpp --py-dir logs/python
python3 python/analysis/plot_states.py --cpp-dir logs/cpp --py-dir logs/python --out-dir logs/plots
```

## Development Roadmap

- [x] Phase 1: 6-DOF rigid-body dynamics, RK4 integrator, open-loop simulator, and Python reference cross-validation
- [ ] Phase 2: PID, LQR, linear MPC, and nonlinear MPC controllers
- [ ] Phase 3: Smooth 3D trajectory generation
- [ ] Phase 4: Standalone SIL (sensor noise, wind, delays, saturation, EKF)
- [ ] Phase 5: PX4 SITL, Gazebo, and ROS 2 integration
- [ ] Phase 6: Performance, timing, and robustness evaluation
- [ ] Phase 7: HIL hardware preparation
