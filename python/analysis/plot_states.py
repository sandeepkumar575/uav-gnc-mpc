#!/usr/bin/env python3
"""Plot 6-DOF quadrotor trajectories and C++ vs. Python validation diagnostics."""

from __future__ import annotations

import argparse
import csv
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def load_csv(path: Path) -> dict[str, np.ndarray]:
    with path.open("r", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    return {k: np.array([float(r[k]) for r in rows], dtype=float) for k in rows[0]}


def plot_scenario(name: str, cpp: dict[str, np.ndarray], py: dict[str, np.ndarray] | None, out_path: Path) -> None:
    t = cpp["t"]
    fig, axes = plt.subplots(2, 2, figsize=(11, 7), sharex=True)
    fig.suptitle(f"Quadrotor 6-DOF Validation: {name}", fontsize=13, fontweight="bold")

    # 1. Position NED
    ax = axes[0, 0]
    ax.plot(t, cpp["px"], label="North (x)")
    ax.plot(t, cpp["py"], label="East (y)")
    ax.plot(t, cpp["pz"], label="Down (z)")
    if py is not None:
        ax.plot(t, py["px"], "--", alpha=0.6)
        ax.plot(t, py["py"], "--", alpha=0.6)
        ax.plot(t, py["pz"], "--", alpha=0.6)
    ax.set_ylabel("Position NED [m]")
    ax.grid(True, alpha=0.3)
    ax.legend(fontsize=8)

    # 2. Euler Angles [deg]
    ax = axes[0, 1]
    ax.plot(t, np.degrees(cpp["roll"]), label="Roll")
    ax.plot(t, np.degrees(cpp["pitch"]), label="Pitch")
    ax.plot(t, np.degrees(cpp["yaw"]), label="Yaw")
    ax.set_ylabel("Attitude [deg]")
    ax.grid(True, alpha=0.3)
    ax.legend(fontsize=8)

    # 3. Body Angular Rates [rad/s]
    ax = axes[1, 0]
    ax.plot(t, cpp["wx"], label="p (roll rate)")
    ax.plot(t, cpp["wy"], label="q (pitch rate)")
    ax.plot(t, cpp["wz"], label="r (yaw rate)")
    ax.set_xlabel("Time [s]")
    ax.set_ylabel("Body Rate [rad/s]")
    ax.grid(True, alpha=0.3)
    ax.legend(fontsize=8)

    # 4. Rotor Speeds [rad/s]
    ax = axes[1, 1]
    for i in range(1, 5):
        ax.plot(t, cpp[f"m{i}"], label=f"Motor {i}")
    ax.set_xlabel("Time [s]")
    ax.set_ylabel("Rotor Speed [rad/s]")
    ax.grid(True, alpha=0.3)
    ax.legend(fontsize=8)

    fig.tight_layout()
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, dpi=150)
    plt.close(fig)


def main() -> None:
    parser = argparse.ArgumentParser(description="Generate validation plots from simulation CSVs.")
    parser.add_argument("--cpp-dir", type=Path, default=Path("logs/cpp"))
    parser.add_argument("--py-dir", type=Path, default=Path("logs/python"))
    parser.add_argument("--out-dir", type=Path, default=Path("logs/plots"))
    args = parser.parse_args()

    for cpp_path in sorted(args.cpp_dir.glob("*.csv")):
        py_path = args.py_dir / cpp_path.name
        cpp_data = load_csv(cpp_path)
        py_data = load_csv(py_path) if py_path.exists() else None
        out_png = args.out_dir / f"{cpp_path.stem}.png"
        plot_scenario(cpp_path.stem, cpp_data, py_data, out_png)
        print(f"Saved plot: {out_png}")


if __name__ == "__main__":
    main()
