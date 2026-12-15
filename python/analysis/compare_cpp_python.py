#!/usr/bin/env python3
"""Cross-verify C++ and Python 6-DOF simulation CSV outputs."""

from __future__ import annotations

import argparse
import csv
from pathlib import Path
import sys

import numpy as np


def load_csv(path: Path) -> dict[str, np.ndarray]:
    with path.open("r", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        rows = list(reader)
    if not rows:
        raise ValueError(f"Empty CSV: {path}")
    return {k: np.array([float(r[k]) for r in rows], dtype=float) for k in rows[0]}


def geodesic_angle_errors(q1: np.ndarray, q2: np.ndarray) -> np.ndarray:
    a = q1 / np.linalg.norm(q1, axis=1, keepdims=True)
    b = q2 / np.linalg.norm(q2, axis=1, keepdims=True)
    w = np.sum(a * b, axis=1)
    vx = a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0] - a[:, 2] * b[:, 3] + a[:, 3] * b[:, 2]
    vy = a[:, 0] * b[:, 2] + a[:, 1] * b[:, 3] - a[:, 2] * b[:, 0] - a[:, 3] * b[:, 1]
    vz = a[:, 0] * b[:, 3] - a[:, 1] * b[:, 2] + a[:, 2] * b[:, 1] - a[:, 3] * b[:, 0]
    v_norm = np.sqrt(vx * vx + vy * vy + vz * vz)
    return 2.0 * np.arctan2(v_norm, np.abs(w))


def stack_cols(data: dict[str, np.ndarray], cols: list[str]) -> np.ndarray:
    return np.column_stack([data[c] for c in cols])


def main() -> int:
    parser = argparse.ArgumentParser(description="Compare C++ and Python 6-DOF quadrotor CSV logs.")
    parser.add_argument("--cpp-dir", type=Path, default=Path("logs/cpp"))
    parser.add_argument("--py-dir", type=Path, default=Path("logs/python"))
    parser.add_argument("--tol", type=float, default=1e-9, help="Maximum allowed error threshold")
    args = parser.parse_args()

    cpp_files = sorted(args.cpp_dir.glob("*.csv"))
    if not cpp_files:
        print(f"No CSV files found in {args.cpp_dir}", file=sys.stderr)
        return 1

    all_passed = True
    header = (
        f"{'Scenario':<20} {'MaxPos[m]':>11} {'MaxVel[m/s]':>12} "
        f"{'MaxAtt[rad]':>12} {'MaxRate[r/s]':>13} {'MaxMot[r/s]':>12} {'Status':>8}"
    )
    print(header)
    print("-" * len(header))

    for cpp_path in cpp_files:
        py_path = args.py_dir / cpp_path.name
        if not py_path.exists():
            print(f"Missing Python reference file: {py_path}", file=sys.stderr)
            all_passed = False
            continue

        c = load_csv(cpp_path)
        p = load_csv(py_path)

        pos_err = np.linalg.norm(stack_cols(c, ["px", "py", "pz"]) - stack_cols(p, ["px", "py", "pz"]), axis=1)
        vel_err = np.linalg.norm(stack_cols(c, ["vx", "vy", "vz"]) - stack_cols(p, ["vx", "vy", "vz"]), axis=1)
        att_err = geodesic_angle_errors(
            stack_cols(c, ["qw", "qx", "qy", "qz"]),
            stack_cols(p, ["qw", "qx", "qy", "qz"]),
        )
        rate_err = np.linalg.norm(stack_cols(c, ["wx", "wy", "wz"]) - stack_cols(p, ["wx", "wy", "wz"]), axis=1)
        mot_err = np.linalg.norm(stack_cols(c, ["m1", "m2", "m3", "m4"]) - stack_cols(p, ["m1", "m2", "m3", "m4"]), axis=1)

        max_pos = float(np.max(pos_err))
        max_vel = float(np.max(vel_err))
        max_att = float(np.max(att_err))
        max_rate = float(np.max(rate_err))
        max_mot = float(np.max(mot_err))

        passed = max(max_pos, max_vel, max_att, max_rate, max_mot) <= args.tol
        all_passed = all_passed and passed
        status = "PASS" if passed else "FAIL"

        print(
            f"{cpp_path.stem:<20} {max_pos:>11.3e} {max_vel:>12.3e} "
            f"{max_att:>12.3e} {max_rate:>13.3e} {max_mot:>12.3e} {status:>8}"
        )

    return 0 if all_passed else 1


if __name__ == "__main__":
    sys.exit(main())
