# Autonomous UAV Guidance, Navigation and Control (MPC)

A modular C++17 quadrotor simulation and flight-control framework with independent Python reference models for numerical cross-verification.

## Conventions

- **Inertial frame**: NED (North-East-Down), $+z$ points downward.
- **Body frame**: FRD (Forward-Right-Down), $+x$ forward, $+y$ right, $+z$ down.
- **Attitude**: Hamilton unit quaternion $q_{nb} = [w, x, y, z]^T$ mapping body-frame vectors to inertial NED ($v^n = R(q_{nb}) v^b$).
- **Airframe**: Quadrotor X-configuration (4 rotors, alternating CW/CCW spin directions).

## Prerequisites (Phase 1)

- C++17 compiler (GCC $\ge$ 12, Clang $\ge$ 15, or MSVC 2022)
- CMake $\ge$ 3.20
- Eigen 3.3+ and GoogleTest 1.14+ (detected automatically via `find_package`, or downloaded automatically via CMake `FetchContent` if not installed locally)
- Python 3.10+ (`numpy`, `scipy`, `matplotlib`, `pytest`)

On Ubuntu/Debian:

```bash
sudo apt update
sudo apt install -y build-essential cmake git libeigen3-dev libgtest-dev
pip install -r python/requirements.txt
```

## Build and Run Tests

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Debug
cmake --build build -j
ctest --test-dir build --output-on-failure
```

## Development Roadmap

- [x] Repository scaffold & CMake/GoogleTest build pipeline
- [ ] Phase 1: 6-DOF rigid-body dynamics, RK4 integrator, and Python reference cross-validation
- [ ] Phase 2: PID, LQR, linear MPC, and nonlinear MPC controllers
- [ ] Phase 3: Smooth 3D trajectory generation
- [ ] Phase 4: Standalone SIL (sensor noise, wind, delays, saturation, EKF)
- [ ] Phase 5: PX4 SITL, Gazebo, and ROS 2 integration
- [ ] Phase 6: Performance, timing, and robustness evaluation
- [ ] Phase 7: HIL hardware preparation
