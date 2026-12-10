#!/usr/bin/env python3
"""Generate Plots 19, 20, and 25 from actual C++/Verilator co-simulation experiment data."""

from __future__ import annotations

import json
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

ROOT = Path(__file__).resolve().parent.parent.parent


def plot_19_abstract_vs_rtl(raw_dir: Path, plots_dir: Path) -> None:
    df_trace = pd.read_csv(raw_dir / "e20_abstract_vs_rtl_trace.csv")
    df_cl = pd.read_csv(raw_dir / "e20_closed_loop_devs_comparison.csv")
    plant_csv = raw_dir / "e20_closed_loop_plant.csv"
    df_plant = pd.read_csv(plant_csv) if plant_csv.exists() else df_cl
    summary = json.loads((raw_dir / "e20_e21_cosim_summary.json").read_text(encoding="utf-8"))

    fig, axes = plt.subplots(2, 2, figsize=(13, 8.2))

    # Top-left: E20 Fault-trace FSM state & effective duty parity
    ax = axes[0, 0]
    t = df_trace["time_s"]
    ax.step(t, df_trace["ref_state"], where="post", color="#1f77b4", lw=2.2, label="Abstract Ref FSM (0:INIT,1:NORM,2:WARN,3:FAIL)")
    ax.step(t, df_trace["rtl_cyc_state"], where="post", color="#d62728", ls="--", lw=1.6, label="Verilator Cycle-Accurate 25 MHz FSM")
    ax.step(t, df_trace["rtl_hyb_state"], where="post", color="#2ca02c", ls=":", lw=1.6, label="Verilator Hybrid 100 kHz FSM")
    ax.set_yticks([0, 1, 2, 3])
    ax.set_yticklabels(["INIT", "NORM", "WARN", "FAIL_SAFE"])
    ax.set_title(f"E20 Trace Safety FSM Parity (Eq Ratio = {summary['e20_cycle_accurate_eq_ratio']:.1%})")
    ax.set_xlabel("Virtual Simulation Time [s]")
    ax.set_ylabel("FSM State")
    ax.legend(loc="lower right", fontsize=8)
    ax.grid(True, alpha=0.25)

    # Top-right: Effective cooling duty command parity (per-mille)
    ax = axes[0, 1]
    ax.step(t, df_trace["req_duty_pm"] / 10.0, where="post", color="#7f7f7f", lw=1.2, alpha=0.8, label="Controller Requested Duty [%]")
    ax.step(t, df_trace["ref_duty_pm"] / 10.0, where="post", color="#1f77b4", lw=2.2, label="Abstract Ref Effective Duty [%]")
    ax.step(t, df_trace["rtl_cyc_duty_pm"] / 10.0, where="post", color="#d62728", ls="--", lw=1.6, label="Verilator RTL Effective Duty [%]")
    ax.set_title("E20 Safety Override & Duty Parity Across Injected Faults")
    ax.set_xlabel("Virtual Simulation Time [s]")
    ax.set_ylabel("Cooling Duty [%]")
    ax.set_ylim(-5, 112)
    ax.legend(loc="lower right", fontsize=8)
    ax.grid(True, alpha=0.25)

    # Bottom-left: Closed-loop 10s DEVS temperature comparison (true plant state)
    ax = axes[1, 0]
    t_col = df_plant["time_s"]
    abs_t_col = df_plant["abs_plant_c"] if "abs_plant_c" in df_plant else df_plant["abs_temp_c"]
    rtl_t_col = df_plant["rtl_plant_c"] if "rtl_plant_c" in df_plant else df_plant["rtl_temp_c"]
    ax.plot(t_col, abs_t_col, color="#1f77b4", lw=2.0, label="Abstract DEVS Plant Temp [degC]")
    ax.plot(t_col, rtl_t_col, color="#d62728", ls="--", lw=1.6, label="Cadmium + Verilator RTL Temp [degC]")
    ax.axvspan(2.5, 4.5, color="#ffcccc", alpha=0.35, label="Sensor Disconnect Fault Window (2.5-4.5s)")
    ax.set_title(
        f"E20 Closed-Loop DEVS Trajectory (Max Diff = {summary['e20_closed_loop_max_temp_diff_c']:.2e} C)"
    )
    ax.set_xlabel("Simulation Time [s]")
    ax.set_ylabel("Enclosure Temperature [degC]")
    ax.legend(loc="upper right", fontsize=8)
    ax.grid(True, alpha=0.25)

    # Bottom-right: Closed-loop actuator duty comparison
    ax = axes[1, 1]
    ax.step(df_cl["time_s"], df_cl["abs_duty_norm"] * 100.0, where="post", color="#1f77b4", lw=2.0, label="Abstract DEVS Effective Duty [%]")
    ax.step(df_cl["time_s"], df_cl["rtl_duty_norm"] * 100.0, where="post", color="#2ca02c", ls="--", lw=1.6, label="Verilator RTL DEVS Effective Duty [%]")
    ax.axvspan(2.5, 4.5, color="#ffcccc", alpha=0.35, label="Fail-Safe 100% Cooling Override")
    ax.set_title(f"Closed-Loop Actuator Output Mismatches = {summary['e20_closed_loop_mismatches']}")
    ax.set_xlabel("Simulation Time [s]")
    ax.set_ylabel("Effective Cooling Duty [%]")
    ax.set_ylim(-5, 112)
    ax.legend(loc="lower right", fontsize=8)
    ax.grid(True, alpha=0.25)

    fig.suptitle("E20: Abstract Reference Model vs. Verilator RTL Co-Simulation Equivalence", fontsize=13, fontweight="bold")
    plt.tight_layout()
    fig.savefig(plots_dir / "plot19_abstract_vs_rtl_comparison.png", dpi=180)
    plt.close(fig)


def plot_20_timing_alignment(raw_dir: Path, plots_dir: Path) -> None:
    df = pd.read_csv(raw_dir / "e21_timing_alignment.csv")

    fig, axes = plt.subplots(2, 1, figsize=(10.5, 6.8), sharex=True)

    axes[0].plot(df["target_ms"], df["alignment_err_ns"], "o-", color="#1f77b4", lw=1.8, ms=4, label="RTL vs. Virtual Clock Residual [ns]")
    axes[0].axhline(240, color="#d62728", ls="--", lw=1.1, label="6-Cycle Bus + FSM Pipeline Delay = 240 ns (at 25 MHz)")
    axes[0].set_ylabel("Residual [ns]")
    axes[0].set_ylim(0, max(360.0, df["alignment_err_ns"].max() * 1.35))
    axes[0].set_title("E21: Cycle-Accurate 25 MHz Time Synchronization Error (Zero Cumulative Drift)")
    axes[0].legend(loc="upper right", fontsize=8.5)
    axes[0].grid(True, alpha=0.25)

    axes[1].bar(df["target_ms"], df["rtl_cycles"] / 1e6, width=10.0, color="#2ca02c", alpha=0.75, label="Cumulative Verilator 25 MHz RTL Cycles [x10^6]")
    ax2 = axes[1].twinx()
    ax2.plot(df["target_ms"], df["prop_cycles"], "s-", color="#9467bd", lw=1.5, ms=4, label="Propagation Cycles / Event")
    axes[1].set_xlabel("Virtual Simulation Timestamp [ms]")
    axes[1].set_ylabel("Cumulative RTL Cycles [Millions]")
    ax2.set_ylabel("Cycles / Transaction")
    ax2.set_ylim(0, max(12.0, df["prop_cycles"].max() * 1.6))
    axes[1].legend(loc="upper left", fontsize=8.5)
    ax2.legend(loc="lower right", fontsize=8.5)
    axes[1].grid(True, alpha=0.25)

    fig.suptitle("E21: Co-Simulation Event-to-Clock Synchronization & Integer Schedule Alignment", fontsize=12.5, fontweight="bold")
    plt.tight_layout()
    fig.savefig(plots_dir / "plot20_cosimulation_timing_alignment.png", dpi=180)
    plt.close(fig)


def plot_25_fidelity_vs_cost(raw_dir: Path, plots_dir: Path) -> None:
    df = pd.read_csv(raw_dir / "e21_cosim_modes_benchmark.csv")

    fig, axes = plt.subplots(1, 2, figsize=(12.5, 5.4))

    colors = {
        "Abstract DEVS": "#1f77b4",
        "Hybrid RTL DEVS (100 kHz)": "#2ca02c",
        "Cycle-Accurate MMIO (25 MHz)": "#ff7f0e",
        "Cycle-Accurate SPI Mode-0 (25 MHz)": "#d62728",
    }
    markers = {
        "Abstract DEVS": "o",
        "Hybrid RTL DEVS (100 kHz)": "s",
        "Cycle-Accurate MMIO (25 MHz)": "^",
        "Cycle-Accurate SPI Mode-0 (25 MHz)": "D",
    }

    # Left: Wall runtime vs simulated horizon (log y-scale)
    ax = axes[0]
    for mode, grp in df.groupby("mode"):
        ax.plot(
            grp["sim_duration_s"],
            grp["wall_ms"],
            marker=markers.get(mode, "o"),
            color=colors.get(mode, None),
            lw=2.0,
            ms=6,
            label=mode,
        )
    ax.set_yscale("log")
    ax.set_ylim(1.5e-2, 3.0e4)
    ax.set_title("Execution Cost vs. Simulated Horizon (Measured M2 Wall Time)")
    ax.set_xlabel("Simulated Horizon [s]")
    ax.set_ylabel("Host Wall Runtime [ms] (log scale)")
    ax.legend(loc="lower right", bbox_to_anchor=(0.98, 0.14), fontsize=8, framealpha=0.92)
    ax.grid(True, which="both", alpha=0.25)

    # Right: Fidelity (temporal resolution in ns) vs Real-Time Factor at 0.50 s horizon
    sub = df[np.isclose(df["sim_duration_s"], 0.50)].copy()
    ax = axes[1]
    for _, row in sub.iterrows():
        mode = row["mode"]
        # Offset SPI Mode-0 slightly right on log-x axis only visually or distinguish size/edge so markers don't obscure each other
        x_val = row["clk_resolution_ns"] * (1.28 if "SPI" in mode else 1.0)
        ax.scatter(
            x_val,
            row["real_time_factor"],
            s=115,
            marker=markers.get(mode, "o"),
            color=colors.get(mode, None),
            edgecolors="black",
            linewidths=0.6,
            label=f"{mode} ({row['real_time_factor']:.2f}x RT)",
        )
    ax.set_xscale("log")
    ax.set_yscale("log")
    ax.set_ylim(0.25, 2.5e4)
    ax.axhline(1.0, color="#444444", ls="--", lw=1.0, label="Real-Time Pace (1.0x)")
    ax.set_title("Fidelity-Speed Pareto Front (0.50 s Closed-Loop Horizon)")
    ax.set_xlabel("Temporal Model Resolution [ns] (smaller step = higher digital fidelity)")
    ax.set_ylabel("Real-Time Factor (sim_s / wall_s, log scale)")
    ax.legend(loc="center", fontsize=8.0, framealpha=0.92)
    ax.grid(True, which="both", alpha=0.25)

    fig.suptitle("E21: Simulation Fidelity vs. Computational Execution Cost Across Abstraction Levels", fontsize=12.5, fontweight="bold")
    plt.tight_layout()
    fig.savefig(plots_dir / "plot25_fidelity_vs_execution_cost.png", dpi=180)
    plt.close(fig)


def main() -> None:
    raw_dir = ROOT / "results" / "raw"
    plots_dir = ROOT / "results" / "plots"
    plots_dir.mkdir(parents=True, exist_ok=True)
    plot_19_abstract_vs_rtl(raw_dir, plots_dir)
    plot_20_timing_alignment(raw_dir, plots_dir)
    plot_25_fidelity_vs_cost(raw_dir, plots_dir)
    print("Generated Plots 19, 20, and 25 in", plots_dir)


if __name__ == "__main__":
    main()
