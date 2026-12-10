#!/usr/bin/env python3
"""Generate Plot 15 (Fault Detection, Safety Override & Recovery Timeline) from E07/E08/E15/E19/E25 outputs."""

from __future__ import annotations

import json
from pathlib import Path

import matplotlib.pyplot as plt
import pandas as pd

ROOT = Path(__file__).resolve().parent.parent.parent


def plot_15_fault_timeline(raw_dir: Path, plots_dir: Path) -> None:
    df_e07 = pd.read_csv(raw_dir / "e07_sensor_disconnect.csv")
    df_e08f = pd.read_csv(raw_dir / "e08_frozen_sensor.csv")
    df_e08s = pd.read_csv(raw_dir / "e08_stale_sensor.csv")
    df_e15 = pd.read_csv(raw_dir / "e15_heartbeat_failure.csv")
    df_e19 = pd.read_csv(raw_dir / "e19_simultaneous_faults.csv")
    tl_e19 = pd.read_csv(raw_dir / "e19_timeline.csv")
    df_e25 = pd.read_csv(raw_dir / "e25_end_to_end_regression.csv")
    summary = json.loads((raw_dir / "e07_e25_fault_summary.json").read_text(encoding="utf-8"))

    fig, axes = plt.subplots(2, 2, figsize=(14.5, 9.2))

    # Top-left: E07 Sensor Disconnect & E08 Frozen vs Stale comparison
    ax = axes[0, 0]
    ax.plot(df_e07["time_s"], df_e07["plant_temp_c"], color="#1f77b4", lw=1.8, label="E07: Sensor Disconnect (Fail-Safe Cooled)")
    ax.plot(df_e08f["time_s"], df_e08f["plant_temp_c"], color="#d62728", lw=1.8, ls="--", label="E08a: Frozen Sensor + 95 W Surge (Unmitigated)")
    ax.plot(df_e08s["time_s"], df_e08s["plant_temp_c"], color="#2ca02c", lw=1.8, label="E08b: Stale Packet Drop + WDT Fail-Safe")
    ax.axhline(35.0, color="#555555", ls=":", lw=1.0, label="Setpoint = 35 C")
    ax.axhline(45.0, color="#ff7f0e", ls="--", lw=0.9, label="Warn = 45 C")
    ax.set_title("E07 & E08: Sensor Disconnection vs. Frozen & Stale Behaviour")
    ax.set_xlabel("Simulation Time [s]")
    ax.set_ylabel("True Plant Temperature [degC]")
    ax.legend(loc="upper right", fontsize=7.8)
    ax.grid(True, alpha=0.25)

    # Top-right: E15 Controller Heartbeat Failure & WDT Override
    ax = axes[0, 1]
    ax.plot(df_e15["time_s"], df_e15["plant_temp_c"], color="#d62728", lw=1.8, label="Plant Temp [degC]")
    ax2 = ax.twinx()
    ax2.step(df_e15["time_s"], df_e15["eff_duty"] * 100.0, where="post", color="#1f77b4", lw=1.5, alpha=0.85, label="Effective Cooling Duty [%]")
    ax2.step(df_e15["time_s"], df_e15["req_duty"] * 100.0, where="post", color="#7f7f7f", ls="--", lw=1.1, label="Frozen MCU Command [%]")
    ax.axvspan(30.0, 42.2, color="#ffcccc", alpha=0.35, label="Missing Heartbeat + 85 W Heat")
    ax.set_title(
        f"E15: Controller Heartbeat Loss (WDT Latency = {summary['e15_wdt_detection_latency_s']*1e3:.1f} ms)"
    )
    ax.set_xlabel("Simulation Time [s]")
    ax.set_ylabel("True Plant Temperature [degC]")
    ax2.set_ylabel("Cooling Duty [%]")
    ax2.set_ylim(-5, 112)
    h1, l1 = ax.get_legend_handles_labels()
    h2, l2 = ax2.get_legend_handles_labels()
    ax.legend(h1 + h2, l1 + l2, loc="upper left", fontsize=7.6)
    ax.grid(True, alpha=0.25)

    # Bottom-left: E19 Fault Initiation -> Detection -> Override -> Recovery Gantt + Response
    ax = axes[1, 0]
    y_pos = list(range(len(tl_e19)))
    labeled_window = False
    labeled_det = False
    labeled_ovr = False
    labeled_rec = False
    for idx, row in tl_e19.iterrows():
        act = float(row["activation_s"])
        dur = max(0.3, float(row["duration_s"]))
        ax.barh(
            idx,
            dur,
            left=act,
            height=0.45,
            color="#ff9896",
            edgecolor="#d62728",
            alpha=0.85,
            label="Fault Active Window" if not labeled_window else "",
        )
        labeled_window = True
        if float(row["detected_s"]) >= 0:
            ax.scatter(
                float(row["detected_s"]),
                idx,
                marker="o",
                color="#1f77b4",
                s=55,
                zorder=5,
                label="Detected" if not labeled_det else "",
            )
            labeled_det = True
        if float(row["override_s"]) >= 0:
            ax.scatter(
                float(row["override_s"]),
                idx,
                marker="^",
                color="#9467bd",
                s=55,
                zorder=6,
                label="Fail-Safe Override" if not labeled_ovr else "",
            )
            labeled_ovr = True
        if float(row["recovered_s"]) >= 0:
            ax.scatter(
                float(row["recovered_s"]),
                idx,
                marker="D",
                color="#2ca02c",
                s=45,
                zorder=6,
                label="Recovered" if not labeled_rec else "",
            )
            labeled_rec = True
    ax.set_yticks(y_pos)
    ax.set_yticklabels([f"F{int(r['fault_id'])}: {r['type']}" for _, r in tl_e19.iterrows()], fontsize=8.2)
    ax.invert_yaxis()
    ax.set_xlim(14, 52)
    ax.set_title("E19: Multi-Fault Lifecycle Timeline")
    ax.set_xlabel("Simulation Time [s]")
    ax.legend(loc="upper right", fontsize=7.8)
    ax.grid(True, axis="x", alpha=0.25)

    # Bottom-right: E25 Full Integrated RTL + DEVS End-to-End Regression
    ax = axes[1, 1]
    ax.plot(df_e25["time_s"], df_e25["plant_temp_c"], color="#1f77b4", lw=1.9, label="E25 True Plant Temp [degC]")
    ax.axhline(35.0, color="#555555", ls=":", lw=1.0, label="Setpoint = 35 C")
    ax3 = ax.twinx()
    ax3.step(df_e25["time_s"], df_e25["eff_duty"] * 100.0, where="post", color="#2ca02c", lw=1.3, alpha=0.75, label="RTL Effective Duty [%]")
    ax.set_title(
        f"E25: End-to-End RTL DEVS Regression (Mismatches = {summary['e25_rtl_vs_abstract_mismatches']})"
    )
    ax.set_xlabel("Simulation Time [s]")
    ax.set_ylabel("True Plant Temperature [degC]")
    ax.set_ylim(24.5, 37.8)
    ax3.set_ylabel("Effective Cooling Duty [%]")
    ax3.set_ylim(-5, 112)
    h1, l1 = ax.get_legend_handles_labels()
    h3, l3 = ax3.get_legend_handles_labels()
    ax.legend(h1 + h3, l1 + l3, loc="upper left", fontsize=7.8)
    ax.grid(True, alpha=0.25)

    fig.suptitle(
        "E07 / E08 / E15 / E19 / E25: Fault Injection Detection, Safety Override & Recovery Timeline",
        fontsize=13,
        fontweight="bold",
    )
    fig.tight_layout(rect=(0.0, 0.0, 1.0, 0.96))
    fig.savefig(plots_dir / "plot15_fault_detection_override_timeline.png", dpi=180)
    plt.close(fig)


def main() -> None:
    raw_dir = ROOT / "results" / "raw"
    plots_dir = ROOT / "results" / "plots"
    plots_dir.mkdir(parents=True, exist_ok=True)
    plot_15_fault_timeline(raw_dir, plots_dir)
    print("Generated Plot 15 in", plots_dir)


if __name__ == "__main__":
    main()
