#!/usr/bin/env python3
"""Generate publication-quality Plots 1 and 2 directly from E01/E02 outputs."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import pandas as pd


def plot_e02_open_loop(raw_dir: Path, plots_dir: Path) -> Path:
    df = pd.read_csv(raw_dir / "e02_open_loop.csv")
    with (raw_dir / "e02_summary.json").open("r", encoding="utf-8") as f:
        summary = json.load(f)

    fig, (ax1, ax2) = plt.subplots(
        2, 1, figsize=(9.5, 6.8), sharex=True, gridspec_kw={"height_ratios": [3.0, 1.2]}
    )

    ax1.plot(df["time_s"], df["temp_u0_c"], label="Open-loop u = 0.0 (uncooled)", linewidth=2.2, color="#c0392b")
    ax1.plot(df["time_s"], df["temp_u04_c"], label="Constant u = 0.4 (equilibrium at 35°C)", linewidth=2.0, color="#2980b9")
    ax1.plot(df["time_s"], df["temp_u1_c"], label="Full cooling u = 1.0 (ideal active sink)", linewidth=2.0, color="#27ae60")
    ax1.plot(
        df["time_s"],
        df["temp_stepped_des_c"],
        label="DES-stepped scenario (u=0 -> 0.5 @200s; P_heat=90W, T_amb=30°C @400s)",
        linewidth=2.0,
        linestyle="--",
        color="#8e44ad",
    )

    ax1.axhline(45.0, color="#e67e22", linestyle=":", linewidth=1.5, label="Warning Threshold (45.0 °C)")
    ax1.axhline(55.0, color="#7f0000", linestyle="-.", linewidth=1.5, label="Critical Threshold (55.0 °C)")

    warn_t = summary["u0_analytical_warning_crossing_s"]
    ax1.scatter([warn_t], [45.0], color="#e67e22", zorder=5, s=45)
    ax1.annotate(
        f"Warning crossed\nt = {warn_t:.2f} s",
        xy=(warn_t, 45.0),
        xytext=(warn_t + 35.0, 41.0),
        arrowprops={"arrowstyle": "->", "color": "#e67e22"},
        fontsize=8.5,
    )

    ax1.set_ylabel("Enclosure Temperature T (°C)")
    ax1.set_title(
        "Experiment E02: Open-Loop Thermal Response & DES Stepped Disturbances\n"
        "Parameters: R_th=0.5 K/W, C_th=200 J/K (tau=100 s), P_heat=60 W, P_cool=100 W, T_amb=25 °C",
        fontsize=10.5,
        pad=10,
    )
    ax1.grid(True, alpha=0.3)
    ax1.legend(loc="center right", bbox_to_anchor=(0.99, 0.36), fontsize=8.0, framealpha=0.94)

    l1 = ax2.step(df["time_s"], df["stepped_u"], where="post", color="#8e44ad", linewidth=1.8, label="Cooling u (DES)")
    ax2_twin = ax2.twinx()
    l2 = ax2_twin.step(df["time_s"], df["stepped_p_heat_w"], where="post", color="#d35400", linestyle="--", linewidth=1.5, label="Heat Load P_heat (W)")
    ax2.set_xlabel("Virtual Simulation Time t (s)")
    ax2.set_ylabel("Cooling Command u (-)")
    ax2.set_ylim(-0.05, 1.1)
    ax2_twin.set_ylabel("Heat Power (W)")
    ax2_twin.set_ylim(50, 100)
    ax2.grid(True, alpha=0.3)
    lines = l1 + l2
    labels = [line.get_label() for line in lines]
    ax2.legend(lines, labels, loc="upper left", fontsize=8.0, framealpha=0.92)

    fig.text(
        0.01,
        0.005,
        "Source: results/raw/e02_open_loop.csv | Provenance: Simulated result & exact analytical warning crossing",
        fontsize=7.5,
        color="#555555",
    )
    fig.tight_layout(rect=[0, 0.025, 1, 1])

    out_path = plots_dir / "plot01_open_loop_thermal_response.png"
    fig.savefig(out_path, dpi=300)
    plt.close(fig)
    return out_path


def plot_e01_analytical_vs_simulated(raw_dir: Path, plots_dir: Path) -> Path:
    traj = pd.read_csv(raw_dir / "e01_trajectories.csv")
    conv = pd.read_csv(raw_dir / "e01_convergence.csv")

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11.5, 4.8))

    ax1.plot(traj["time_s"], traj["analytical_closed_form_c"], label="Analytical Closed-Form", linewidth=2.4, color="#1f77b4")
    ax1.plot(traj["time_s"], traj["rk4_1s_c"], "--", label="RK4 (dt = 1.0 s)", linewidth=1.8, color="#2ca02c")
    ax1.plot(traj["time_s"], traj["euler_1s_c"], ":", label="Forward Euler (dt = 1.0 s)", linewidth=1.8, color="#ff7f0e")
    ax1.step(traj["time_s"], traj["euler_10s_c"], where="post", label="Forward Euler (dt = 10.0 s)", linewidth=1.3, color="#d62728", alpha=0.85)
    ax1.set_xlabel("Simulation Time t (s)")
    ax1.set_ylabel("Temperature T (°C)")
    ax1.set_title("Trajectories (u = 0, T(0) = 25 °C -> 55 °C)", fontsize=10)
    ax1.grid(True, alpha=0.3)
    ax1.legend(fontsize=8.3, loc="lower right")

    for method, color, marker in [
        ("ForwardEuler", "#d62728", "o"),
        ("RK4", "#2ca02c", "s"),
        ("ExactAnalytical", "#1f77b4", "^"),
    ]:
        sub = conv[conv["method"] == method]
        # Floor tiny machine-zero analytical differences at 1e-16 for log plotting
        errs = sub["max_abs_error_c"].clip(lower=1e-16)
        ax2.loglog(sub["dt_s"], errs, marker=marker, linewidth=1.8, color=color, label=method)

    ax2.set_xlabel("Integration Step Size dt (s)")
    ax2.set_ylabel("Max Absolute Error vs. Closed-Form (°C)")
    ax2.set_title("Step-Size Convergence (O(dt) vs O(dt^4) vs Exact)", fontsize=10)
    ax2.grid(True, which="both", alpha=0.3)
    ax2.legend(fontsize=8.5, loc="lower right")

    fig.suptitle(
        "Experiment E01: Analytical vs. Simulated First-Order Thermal Plant Validation",
        fontsize=11.5,
        y=0.98,
    )
    fig.text(
        0.01,
        0.01,
        "Source: results/raw/e01_trajectories.csv & e01_convergence.csv | Provenance: Mathematical prediction vs. numerical integrators",
        fontsize=7.5,
        color="#555555",
    )
    fig.tight_layout(rect=[0, 0.03, 1, 0.94])

    out_path = plots_dir / "plot02_analytical_vs_simulated_thermal.png"
    fig.savefig(out_path, dpi=300)
    plt.close(fig)
    return out_path


def main() -> None:
    parser = argparse.ArgumentParser(description="Generate Phase 1 thermal plots.")
    parser.add_argument("--raw-dir", type=Path, default=Path("results/raw"))
    parser.add_argument("--plots-dir", type=Path, default=Path("results/plots"))
    args = parser.parse_args()

    args.plots_dir.mkdir(parents=True, exist_ok=True)
    p1 = plot_e02_open_loop(args.raw_dir, args.plots_dir)
    p2 = plot_e01_analytical_vs_simulated(args.raw_dir, args.plots_dir)
    print(f"Generated: {p1}")
    print(f"Generated: {p2}")


if __name__ == "__main__":
    main()
