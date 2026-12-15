#!/usr/bin/env python3
"""Independent Python 6-DOF rigid-body quadrotor reference simulator (NED/FRD).

Implements the exact mathematical model from docs/01_dynamics_formulation.md
using NumPy (and optional SciPy DOP853 verification) with zero C++ bindings.
"""

from __future__ import annotations

import argparse
import csv
from dataclasses import dataclass
import json
import math
from pathlib import Path
from typing import Callable

import numpy as np
from scipy.integrate import solve_ivp

TIME_EPS = 1e-9


@dataclass(frozen=True)
class VehicleParams:
    mass_kg: float
    gravity_mps2: float
    arm_length_m: float
    inertia_kgm2: np.ndarray
    thrust_coeff: float
    drag_coeff: float
    motor_time_constant_s: float
    min_motor_speed_radps: float
    max_motor_speed_radps: float

    @classmethod
    def from_json(cls, path: Path) -> "VehicleParams":
        data = json.loads(path.read_text(encoding="utf-8"))
        return cls(
            mass_kg=float(data["mass_kg"]),
            gravity_mps2=float(data["gravity_mps2"]),
            arm_length_m=float(data["arm_length_m"]),
            inertia_kgm2=np.diag(np.asarray(data["inertia_diag_kgm2"], dtype=float)),
            thrust_coeff=float(data["thrust_coeff"]),
            drag_coeff=float(data["drag_coeff"]),
            motor_time_constant_s=float(data["motor_time_constant_s"]),
            min_motor_speed_radps=float(data["min_motor_speed_radps"]),
            max_motor_speed_radps=float(data["max_motor_speed_radps"]),
        )


def normalize_quat(q: np.ndarray) -> np.ndarray:
    n = float(np.linalg.norm(q))
    if n < 1e-12:
        raise ValueError("Cannot normalize near-zero quaternion")
    return q / n


def quat_to_rotmat(q_nb: np.ndarray) -> np.ndarray:
    q = normalize_quat(q_nb)
    w, x, y, z = q
    v = np.array([x, y, z], dtype=float)
    v_skew = np.array(
        [[0.0, -z, y],
         [z, 0.0, -x],
         [-y, x, 0.0]],
        dtype=float,
    )
    return (w * w - float(np.dot(v, v))) * np.eye(3) + 2.0 * np.outer(v, v) + 2.0 * w * v_skew


def quat_derivative(q_nb: np.ndarray, omega_frd: np.ndarray) -> np.ndarray:
    w = q_nb[0]
    v = q_nb[1:4]
    dw = -0.5 * float(np.dot(v, omega_frd))
    dv = 0.5 * (w * omega_frd + np.cross(v, omega_frd))
    return np.array([dw, dv[0], dv[1], dv[2]], dtype=float)


def quat_to_euler_zyx(q_nb: np.ndarray) -> np.ndarray:
    w, x, y, z = normalize_quat(q_nb)
    sin_pitch = max(-1.0, min(1.0, 2.0 * (w * y - x * z)))
    pitch = math.asin(sin_pitch)
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return np.array([roll, pitch, yaw], dtype=float)


def quat_angle_error(q1: np.ndarray, q2: np.ndarray) -> float:
    a = normalize_quat(q1)
    b = normalize_quat(q2)
    dot = min(1.0, abs(float(np.dot(a, b))))
    return 2.0 * math.acos(dot)


class Quadrotor6DOF:
    def __init__(self, params: VehicleParams) -> None:
        self.params = params
        self.inertia_inv = np.linalg.inv(params.inertia_kgm2)

        d = params.arm_length_m / math.sqrt(2.0)
        kt = params.thrust_coeff
        kq = params.drag_coeff
        d_kt = d * kt

        self.B = np.array(
            [
                [kt, kt, kt, kt],
                [-d_kt, d_kt, d_kt, -d_kt],
                [d_kt, -d_kt, d_kt, -d_kt],
                [kq, kq, -kq, -kq],
            ],
            dtype=float,
        )
        self.B_inv = np.linalg.inv(self.B)

    def hover_motor_speed(self) -> float:
        return math.sqrt((self.params.mass_kg * self.params.gravity_mps2) / (4.0 * self.params.thrust_coeff))

    def saturate_motors(self, speeds: np.ndarray) -> np.ndarray:
        return np.clip(speeds, self.params.min_motor_speed_radps, self.params.max_motor_speed_radps)

    def wrench_to_motor_speeds(self, total_thrust_n: float, torque_frd: np.ndarray) -> np.ndarray:
        u = np.array([total_thrust_n, torque_frd[0], torque_frd[1], torque_frd[2]], dtype=float)
        omega_sq = np.maximum(0.0, self.B_inv @ u)
        return self.saturate_motors(np.sqrt(omega_sq))

    def state_derivative(self, x: np.ndarray, cmd_speeds: np.ndarray) -> np.ndarray:
        v_ned = x[3:6]
        q_nb = normalize_quat(x[6:10])
        omega_frd = x[10:13]
        motor_speeds = x[13:17]

        wrench = self.B @ (motor_speeds ** 2)
        force_frd = np.array([0.0, 0.0, -wrench[0]], dtype=float)
        torque_frd = wrench[1:4]

        R_nb = quat_to_rotmat(q_nb)
        g_ned = np.array([0.0, 0.0, self.params.gravity_mps2], dtype=float)

        p_dot = v_ned
        v_dot = g_ned + (R_nb @ force_frd) / self.params.mass_kg
        q_dot = quat_derivative(q_nb, omega_frd)
        gyroscopic = np.cross(omega_frd, self.params.inertia_kgm2 @ omega_frd)
        omega_dot = self.inertia_inv @ (torque_frd - gyroscopic)

        if self.params.motor_time_constant_s <= 0.0:
            motor_dot = np.zeros(4, dtype=float)
        else:
            cmd_sat = self.saturate_motors(cmd_speeds)
            motor_dot = (cmd_sat - motor_speeds) / self.params.motor_time_constant_s

        return np.concatenate([p_dot, v_dot, q_dot, omega_dot, motor_dot])

    def step_rk4(self, x: np.ndarray, cmd_speeds: np.ndarray, dt: float) -> np.ndarray:
        x_work = x.copy()
        if self.params.motor_time_constant_s <= 0.0:
            x_work[13:17] = self.saturate_motors(cmd_speeds)

        k1 = self.state_derivative(x_work, cmd_speeds)
        k2 = self.state_derivative(x_work + 0.5 * dt * k1, cmd_speeds)
        k3 = self.state_derivative(x_work + 0.5 * dt * k2, cmd_speeds)
        k4 = self.state_derivative(x_work + dt * k3, cmd_speeds)

        x_next = x_work + (dt / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4)
        x_next[6:10] = normalize_quat(x_next[6:10])
        x_next[13:17] = self.saturate_motors(x_next[13:17])
        return x_next


def in_window(t: float, t_start: float, t_end: float) -> bool:
    return (t >= t_start - TIME_EPS) and (t < t_end - TIME_EPS)


def build_scenarios(model: Quadrotor6DOF) -> list[tuple[str, float, bool, Callable[[float], np.ndarray]]]:
    mg = model.params.mass_kg * model.params.gravity_mps2
    w_hover = model.hover_motor_speed()

    def hover_cmd(_t: float) -> np.ndarray:
        return np.full(4, w_hover, dtype=float)

    def free_fall_cmd(_t: float) -> np.ndarray:
        return np.zeros(4, dtype=float)

    def vertical_climb_cmd(_t: float) -> np.ndarray:
        return model.wrench_to_motor_speeds(1.25 * mg, np.zeros(3))

    def roll_doublet_cmd(t: float) -> np.ndarray:
        tau = np.zeros(3)
        if in_window(t, 0.5, 0.8):
            tau[0] = 0.04
        elif in_window(t, 0.8, 1.1):
            tau[0] = -0.04
        return model.wrench_to_motor_speeds(mg, tau)

    def pitch_doublet_cmd(t: float) -> np.ndarray:
        tau = np.zeros(3)
        if in_window(t, 0.5, 0.8):
            tau[1] = 0.04
        elif in_window(t, 0.8, 1.1):
            tau[1] = -0.04
        return model.wrench_to_motor_speeds(mg, tau)

    def yaw_doublet_cmd(t: float) -> np.ndarray:
        tau = np.zeros(3)
        if in_window(t, 0.5, 0.8):
            tau[2] = 0.015
        elif in_window(t, 0.8, 1.1):
            tau[2] = -0.015
        return model.wrench_to_motor_speeds(mg, tau)

    def coupled_manoeuvre_cmd(t: float) -> np.ndarray:
        thrust = mg
        tau = np.zeros(3)
        if in_window(t, 0.4, 0.8):
            thrust = 1.15 * mg
            tau = np.array([0.03, 0.025, 0.01])
        elif in_window(t, 0.8, 1.2):
            thrust = 1.0 * mg
            tau = np.array([-0.03, -0.025, -0.01])
        return model.wrench_to_motor_speeds(thrust, tau)

    return [
        ("hover", 3.0, True, hover_cmd),
        ("free_fall", 2.0, False, free_fall_cmd),
        ("vertical_climb", 3.0, True, vertical_climb_cmd),
        ("roll_doublet", 3.0, True, roll_doublet_cmd),
        ("pitch_doublet", 3.0, True, pitch_doublet_cmd),
        ("yaw_doublet", 3.0, True, yaw_doublet_cmd),
        ("coupled_manoeuvre", 4.0, True, coupled_manoeuvre_cmd),
    ]


def simulate_rk4(
    model: Quadrotor6DOF,
    x0: np.ndarray,
    duration_s: float,
    dt: float,
    cmd_fn: Callable[[float], np.ndarray],
) -> tuple[np.ndarray, np.ndarray]:
    num_steps = int(round(duration_s / dt))
    times = np.empty(num_steps + 1, dtype=float)
    states = np.empty((num_steps + 1, 17), dtype=float)

    x = x0.copy()
    for k in range(num_steps):
        t = k * dt
        times[k] = t
        states[k] = x
        x = model.step_rk4(x, cmd_fn(t), dt)

    times[num_steps] = num_steps * dt
    states[num_steps] = x
    return times, states


def verify_against_dop853(
    model: Quadrotor6DOF,
    x0: np.ndarray,
    duration_s: float,
    dt: float,
    cmd_fn: Callable[[float], np.ndarray],
    rk4_states: np.ndarray,
) -> tuple[float, float]:
    """Cross-checks fixed-step RK4 against SciPy's 8th-order adaptive DOP853 integrator."""
    num_steps = int(round(duration_s / dt))
    x = x0.copy()
    max_pos_err = 0.0
    max_att_err = 0.0

    # Integrate segment-by-segment across exact ZOH steps for the first 0.5 s or across piece boundaries
    # Use exact piecewise breakpoints where cmd_fn changes so DOP853 stays smooth.
    breakpoints = sorted({0.0, 0.4, 0.5, 0.8, 1.1, 1.2, duration_s})
    breakpoints = [b for b in breakpoints if b <= duration_s + TIME_EPS]

    for b0, b1 in zip(breakpoints[:-1], breakpoints[1:]):
        if b1 <= b0 + TIME_EPS:
            continue
        cmd = cmd_fn(b0)
        sol = solve_ivp(
            lambda _t, y: model.state_derivative(y, cmd),
            (b0, b1),
            x,
            method="DOP853",
            rtol=1e-12,
            atol=1e-12,
        )
        if not sol.success:
            raise RuntimeError(f"DOP853 failed: {sol.message}")
        x = sol.y[:, -1].copy()
        x[6:10] = normalize_quat(x[6:10])

        idx = int(round(b1 / dt))
        if idx <= num_steps:
            pos_err = float(np.linalg.norm(rk4_states[idx, 0:3] - x[0:3]))
            att_err = quat_angle_error(rk4_states[idx, 6:10], x[6:10])
            max_pos_err = max(max_pos_err, pos_err)
            max_att_err = max(max_att_err, att_err)

    return max_pos_err, max_att_err


def write_csv(path: Path, times: np.ndarray, states: np.ndarray) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    header = [
        "t", "px", "py", "pz", "vx", "vy", "vz",
        "qw", "qx", "qy", "qz", "wx", "wy", "wz",
        "m1", "m2", "m3", "m4", "roll", "pitch", "yaw",
    ]
    with path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(header)
        for t, s in zip(times, states):
            rpy = quat_to_euler_zyx(s[6:10])
            row = [f"{t:.15g}"] + [f"{val:.15g}" for val in s] + [f"{val:.15g}" for val in rpy]
            writer.writerow(row)


def main() -> None:
    parser = argparse.ArgumentParser(description="Run independent Python 6-DOF quadrotor reference scenarios.")
    parser.add_argument("--config", type=Path, default=Path("configs/default_quadrotor.json"))
    parser.add_argument("--out-dir", type=Path, default=Path("logs/python"))
    parser.add_argument("--dt", type=float, default=0.002)
    parser.add_argument("--verify-dop853", action="store_true", help="Cross-check RK4 against SciPy DOP853")
    args = parser.parse_args()

    params = VehicleParams.from_json(args.config)
    model = Quadrotor6DOF(params)
    w_hover = model.hover_motor_speed()

    for name, duration_s, start_at_hover, cmd_fn in build_scenarios(model):
        x0 = np.zeros(17, dtype=float)
        x0[6] = 1.0  # Identity quaternion [1, 0, 0, 0]
        if start_at_hover:
            x0[13:17] = w_hover

        times, states = simulate_rk4(model, x0, duration_s, args.dt, cmd_fn)
        out_path = args.out_dir / f"{name}.csv"
        write_csv(out_path, times, states)

        msg = f"Wrote {len(times)} samples to {out_path}"
        if args.verify_dop853:
            pos_err, att_err = verify_against_dop853(model, x0, duration_s, args.dt, cmd_fn, states)
            msg += f" | DOP853 max_pos_err={pos_err:.2e} m, max_att_err={att_err:.2e} rad"
        print(msg)


if __name__ == "__main__":
    main()
