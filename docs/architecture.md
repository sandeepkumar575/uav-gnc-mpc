# Architecture Overview

## Module Dependency Rules

1. `uav_common`: Shared types, NED/FRD frame helpers, Hamilton quaternion math, and RK4 integration. Depends only on Eigen3.
2. `uav_dynamics`: 6-DOF rigid-body equations of motion, rotor allocation, and first-order motor dynamics. Depends on `uav_common`.
3. `uav_guidance`: Smooth 3D trajectory generation. Depends on `uav_common`.
4. `uav_estimation`: Ground-truth passthrough initially, followed by sensor models and EKF. Depends on `uav_common`.
5. `uav_control`: PID, LQR, and MPC controllers behind a common `IController` interface. Depends on `uav_common` (and CasADi/IPOPT from Phase 2).
6. `uav_simulation`: Closed-loop runner, disturbance injection, and deterministic CSV logging. Depends on modules 1-5.
7. `uav_interfaces`: Deferred PX4/ROS 2 middleware boundary (Phase 5).

## Coordinate & Sign Conventions

- **Inertial frame (NED)**: $+x$ North, $+y$ East, $+z$ Down. Gravity vector is $g^n = [0, 0, +g]^T$.
- **Body frame (FRD)**: $+x$ Forward, $+y$ Right, $+z$ Down. Total rotor thrust acts along $-z_b$, i.e., $f^b = [0, 0, -T]^T$.
- **Quaternion ($q_{nb}$)**: Unit Hamilton quaternion $[w, x, y, z]^T$ rotating body-frame vectors into NED: $v^n = R(q_{nb}) v^b$.
