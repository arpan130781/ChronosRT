#!/usr/bin/env python3
"""Generate publication-quality Plots 9 through 14 from E09-E14 experiment outputs."""

from __future__ import annotations

import argparse
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd


def plot_09_rms_timeline(raw_dir: Path, plots_dir: Path) -> Path:
    df = pd.read_csv(raw_dir / "e12_rms_baseline_gantt.csv", keep_default_na=False)
    df_pip = pd.read_csv(raw_dir / "e12_pip_gantt.csv", keep_default_na=False)

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(11.5, 6.8), gridspec_kw={"height_ratios": [1.8, 1.2]})

    # Top: Baseline 6-task RMS Gantt (first 50 ms)
    sub = df[df["end_ms"] <= 50.0]
    task_names = [
        (1, "SafetyMonitoring (5ms)"),
        (2, "CommProcessing (10ms)"),
        (3, "TempSampling (20ms)"),
        (4, "ControlCompute (50ms)"),
        (5, "Telemetry (100ms)"),
        (6, "Logging (500ms)"),
    ]
    colors = {1: "#c0392b", 2: "#e67e22", 3: "#2980b9", 4: "#27ae60", 5: "#8e44ad", 6: "#7f8c8d"}
    for idx, (tid, label) in enumerate(task_names):
        rows = sub[sub["task_id"] == tid]
        bars = [(r["start_ms"], r["end_ms"] - r["start_ms"]) for _, r in rows.iterrows()]
        ax1.broken_barh(bars, (idx - 0.35, 0.7), facecolors=colors[tid], edgecolor="#222222", linewidth=0.4)

    ax1.set_yticks(range(len(task_names)))
    ax1.set_yticklabels([t[1] for t in task_names], fontsize=8.5)
    ax1.invert_yaxis()
    ax1.set_xlim(0, 50)
    ax1.set_xlabel("Simulated Processor Time (ms)")
    ax1.set_title("Baseline 6-Task Rate Monotonic Schedule (U = 38.0%, 0-50 ms)", fontsize=10)
    ax1.grid(True, axis="x", alpha=0.3)

    # Bottom: Priority Inversion (NoPIP) vs PIP Gantt
    y_map = [
        ("NoPIP", 1, "NoPIP: High (D=7ms)"),
        ("NoPIP", 2, "NoPIP: Med"),
        ("NoPIP", 3, "NoPIP: Low"),
        ("PIP", 1, "PIP: High (D=7ms)"),
        ("PIP", 2, "PIP: Med"),
        ("PIP", 3, "PIP: Low"),
    ]
    pcolors = {1: "#c0392b", 2: "#f39c12", 3: "#34495e"}
    for idx, (proto, tid, label) in enumerate(y_map):
        rows = df_pip[(df_pip["protocol"] == proto) & (df_pip["task_id"] == tid)]
        bars = [(r["start_ms"], r["end_ms"] - r["start_ms"]) for _, r in rows.iterrows()]
        ax2.broken_barh(bars, (idx - 0.35, 0.7), facecolors=pcolors[tid], edgecolor="#222222", linewidth=0.4)
    ax2.axvline(7.0, color="#c0392b", linestyle="--", linewidth=1.3, label="High Task Deadline (t = 7 ms)")
    ax2.set_yticks(range(len(y_map)))
    ax2.set_yticklabels([y[2] for y in y_map], fontsize=8.2)
    ax2.invert_yaxis()
    ax2.set_xlim(0, 16)
    ax2.set_xlabel("Simulated Processor Time (ms)")
    ax2.set_title("Priority Inversion (NoPIP -> High Misses @10ms) vs. PIP (High Meets @4ms)", fontsize=10)
    ax2.grid(True, axis="x", alpha=0.3)
    ax2.legend(loc="lower right", fontsize=8.2)

    fig.suptitle("Experiment E12: RMS Scheduling Timeline & Priority Inheritance Protocol", fontsize=11.5, y=0.98)
    fig.text(0.01, 0.01, "Source: results/raw/e12_rms_baseline_gantt.csv & e12_pip_gantt.csv | Provenance: Simulated result (assumed WCETs)", fontsize=7.5, color="#555555")
    fig.tight_layout(rect=[0, 0.03, 1, 0.94])

    out = plots_dir / "plot09_rms_scheduling_timeline.png"
    fig.savefig(out, dpi=300)
    plt.close(fig)
    return out


def plot_10_edf_timeline(raw_dir: Path, plots_dir: Path) -> Path:
    df = pd.read_csv(raw_dir / "e13_edf_vs_rms_gantt.csv")

    fig, ax = plt.subplots(figsize=(10.5, 4.8))
    lanes = [
        ("RMS", 1, "RMS: T1 (T=4ms, C=2ms)"),
        ("RMS", 2, "RMS: T2 (T=6ms, C=2.5ms)"),
        ("EDF", 1, "EDF: T1 (T=4ms, C=2ms)"),
        ("EDF", 2, "EDF: T2 (T=6ms, C=2.5ms)"),
    ]
    colors = {1: "#2980b9", 2: "#27ae60"}
    for idx, (pol, tid, lbl) in enumerate(lanes):
        rows = df[(df["policy"] == pol) & (df["task_id"] == tid)]
        bars = [(r["start_ms"], r["end_ms"] - r["start_ms"]) for _, r in rows.iterrows()]
        ax.broken_barh(bars, (idx - 0.35, 0.7), facecolors=colors[tid], edgecolor="#222222", linewidth=0.5)

    for dl in [6.0, 12.0, 18.0, 24.0]:
        ax.axvline(dl, color="#c0392b", linestyle=":", linewidth=1.2, alpha=0.8)
    ax.axvline(6.0, color="#c0392b", linestyle=":", linewidth=1.2, label="T2 Deadlines (6, 12, 18, 24 ms)")
    ax.annotate("RMS misses T2 @ 6 ms", xy=(6.0, 1.0), xytext=(7.2, 0.8),
                arrowprops={"arrowstyle": "->", "color": "#c0392b"}, fontsize=8.5, color="#c0392b")

    ax.set_yticks(range(len(lanes)))
    ax.set_yticklabels([l[2] for l in lanes], fontsize=8.8)
    ax.invert_yaxis()
    ax.set_xlim(0, 24)
    ax.set_xlabel("Simulated Processor Time (ms)")
    ax.set_title("Experiment E13: EDF vs. RMS Timeline at U = 91.67% (EDF = 0 Misses)", fontsize=10.5)
    ax.grid(True, axis="x", alpha=0.3)
    ax.legend(loc="lower right", fontsize=8.5)

    fig.text(0.01, 0.01, "Source: results/raw/e13_edf_vs_rms_gantt.csv | Provenance: Simulated result (assumed WCETs)", fontsize=7.5, color="#555555")
    fig.tight_layout(rect=[0, 0.03, 1, 1])

    out = plots_dir / "plot10_edf_scheduling_timeline.png"
    fig.savefig(out, dpi=300)
    plt.close(fig)
    return out


def plot_11_utilization_vs_miss_ratio(raw_dir: Path, plots_dir: Path) -> Path:
    df = pd.read_csv(raw_dir / "e14_overload_sweep.csv")
    rms = df[df["policy"] == "RMS"]
    edf = df[df["policy"] == "EDF"]

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11.8, 4.9))

    ax1.plot(rms["nominal_utilization"] * 100.0, rms["overall_miss_ratio"] * 100.0, marker="o", linewidth=2.1, color="#c0392b", label="RMS Overall Miss Ratio")
    ax1.plot(edf["nominal_utilization"] * 100.0, edf["overall_miss_ratio"] * 100.0, marker="s", linewidth=2.1, color="#2980b9", label="EDF Overall Miss Ratio")
    ax1.axvline(73.48, color="#7f8c8d", linestyle=":", linewidth=1.4, label="Liu-Layland Bound (73.48%)")
    ax1.axvline(100.0, color="#222222", linestyle="--", linewidth=1.4, label="100% Saturation")
    ax1.set_xlabel("Nominal CPU Utilization (%)")
    ax1.set_ylabel("Overall Deadline Miss Ratio (%)")
    ax1.set_title("Overall Deadline Miss Ratio vs. Workload", fontsize=10)
    ax1.grid(True, alpha=0.3)
    ax1.legend(fontsize=8.2, loc="upper left")

    ax2.plot(rms["nominal_utilization"] * 100.0, rms["safety_task_miss_ratio"] * 100.0, marker="o", linewidth=2.1, color="#27ae60", label="RMS: SafetyMonitoring (T=5ms)")
    ax2.plot(rms["nominal_utilization"] * 100.0, rms["logging_task_miss_ratio"] * 100.0, marker="^", linewidth=1.9, linestyle="--", color="#e67e22", label="RMS: Logging (T=500ms)")
    ax2.plot(edf["nominal_utilization"] * 100.0, edf["safety_task_miss_ratio"] * 100.0, marker="s", linewidth=2.1, color="#8e44ad", label="EDF: SafetyMonitoring (T=5ms)")
    ax2.axvline(100.0, color="#222222", linestyle="--", linewidth=1.3)
    ax2.set_xlabel("Nominal CPU Utilization (%)")
    ax2.set_ylabel("Task Deadline Miss Ratio (%)")
    ax2.set_title("Critical Task Isolation Under Overload", fontsize=10)
    ax2.grid(True, alpha=0.3)
    ax2.legend(fontsize=8.2, loc="upper left")

    fig.suptitle("Experiment E14: CPU Utilization vs. Deadline Miss Ratio (RMS vs. EDF)", fontsize=11.5, y=0.98)
    fig.text(0.01, 0.01, "Source: results/raw/e14_overload_sweep.csv | Provenance: Simulated result (assumed WCETs)", fontsize=7.5, color="#555555")
    fig.tight_layout(rect=[0, 0.03, 1, 0.94])

    out = plots_dir / "plot11_cpu_utilization_vs_miss_ratio.png"
    fig.savefig(out, dpi=300)
    plt.close(fig)
    return out


def plot_12_network_delay(raw_dir: Path, plots_dir: Path) -> Path:
    df = pd.read_csv(raw_dir / "e09_delay_sweep.csv")

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11.5, 4.7))
    ax1.plot(df["delay_ms"] / 1000.0, df["iae_c_s"], marker="o", linewidth=2.1, color="#2980b9")
    ax1.set_xlabel("Network Transport Delay (s)")
    ax1.set_ylabel("Integral Absolute Error IAE (°C·s)")
    ax1.set_title("Control Error (IAE) vs. Delay", fontsize=10)
    ax1.grid(True, alpha=0.3)

    ax2.plot(df["delay_ms"] / 1000.0, df["overshoot_c"], marker="s", linewidth=2.1, color="#c0392b")
    ax2.set_xlabel("Network Transport Delay (s)")
    ax2.set_ylabel("Peak Temperature Overshoot (°C)")
    ax2.set_title("Thermal Overshoot vs. Delay", fontsize=10)
    ax2.grid(True, alpha=0.3)

    fig.suptitle("Experiment E09: Network Latency Sensitivity on Closed-Loop PI Control (Cadmium DEVS)", fontsize=11.3, y=0.98)
    fig.text(0.01, 0.01, "Source: results/raw/e09_delay_sweep.csv | Provenance: Simulated result (Ts = 250 ms)", fontsize=7.5, color="#555555")
    fig.tight_layout(rect=[0, 0.03, 1, 0.94])

    out = plots_dir / "plot12_network_delay_vs_control.png"
    fig.savefig(out, dpi=300)
    plt.close(fig)
    return out


def plot_13_packet_loss(raw_dir: Path, plots_dir: Path) -> Path:
    df = pd.read_csv(raw_dir / "e10_packet_loss_sweep.csv")

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11.5, 4.7))
    ax1.plot(df["drop_prob"] * 100.0, df["iae_c_s"], marker="o", linewidth=2.1, color="#8e44ad")
    ax1.set_xlabel("Packet Loss Rate (%)")
    ax1.set_ylabel("Integral Absolute Error IAE (°C·s)")
    ax1.set_title("Control IAE vs. Packet Loss", fontsize=10)
    ax1.grid(True, alpha=0.3)

    ax2.plot(df["drop_prob"] * 100.0, df["final_temp_c"], marker="s", linewidth=2.1, color="#27ae60", label="Final Plant Temp")
    ax2.axhline(35.0, color="#333333", linestyle=":", linewidth=1.3, label="Setpoint (35.0 °C)")
    ax2.set_xlabel("Packet Loss Rate (%)")
    ax2.set_ylabel("Final Temperature at t=250 s (°C)")
    ax2.set_title("Temperature Drift Under High Event-Driven Packet Loss", fontsize=10)
    ax2.grid(True, alpha=0.3)
    ax2.legend(fontsize=8.3)

    fig.suptitle("Experiment E10: Network Packet Loss Sensitivity (Cadmium DEVS)", fontsize=11.3, y=0.98)
    fig.text(0.01, 0.01, "Source: results/raw/e10_packet_loss_sweep.csv | Provenance: Simulated result (seed=9001)", fontsize=7.5, color="#555555")
    fig.tight_layout(rect=[0, 0.03, 1, 0.94])

    out = plots_dir / "plot13_packet_loss_vs_control.png"
    fig.savefig(out, dpi=300)
    plt.close(fig)
    return out


def plot_14_can_latency_distribution(raw_dir: Path, plots_dir: Path) -> Path:
    df = pd.read_csv(raw_dir / "e11_can_latencies.csv")
    df_sw = pd.read_csv(raw_dir / "e11_can_contention_sweep.csv")

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12.0, 4.9))

    for cid, label, color in [
        ("0x100", "0x100 Safety/HB (Highest)", "#c0392b"),
        ("0x200", "0x200 Sensor", "#2980b9"),
        ("0x300", "0x300 Control", "#27ae60"),
        ("0x500", "0x500 Telemetry", "#e67e22"),
        ("0x600", "0x600 Logging (Lowest)", "#7f8c8d"),
    ]:
        vals = np.sort(df[df["cob_id_hex"] == cid]["latency_us"].to_numpy())
        if len(vals) > 0:
            y = np.arange(1, len(vals) + 1) / len(vals)
            ax1.step(vals, y, where="post", linewidth=1.9, color=color, label=label)

    ax1.set_xlabel("Frame End-to-End Bus Latency (us)")
    ax1.set_ylabel("Empirical CDF")
    ax1.set_title("Priority-Stratified CAN Latency CDF (500 kbps)", fontsize=10)
    ax1.grid(True, alpha=0.3)
    ax1.legend(fontsize=8.0, loc="lower right")

    ax2.plot(df_sw["bus_utilization"] * 100.0, df_sw["mean_latency_us"], marker="o", linewidth=2.0, color="#2980b9", label="Mean Latency")
    ax2.plot(df_sw["bus_utilization"] * 100.0, df_sw["p95_latency_us"], marker="s", linewidth=2.0, color="#e67e22", label="p95 Latency")
    ax2.plot(df_sw["bus_utilization"] * 100.0, df_sw["p99_latency_us"], marker="^", linewidth=2.0, color="#c0392b", label="p99 Latency")
    ax2.set_xlabel("CAN Bus Utilization (%)")
    ax2.set_ylabel("Latency (us)")
    ax2.set_title("Tail Latency Growth Under Bus Contention", fontsize=10)
    ax2.grid(True, alpha=0.3)
    ax2.legend(fontsize=8.3, loc="upper left")

    fig.suptitle("Experiment E11: Virtual CAN Bus Priority Arbitration & Latency Distribution", fontsize=11.5, y=0.98)
    fig.text(0.01, 0.01, "Source: results/raw/e11_can_latencies.csv & e11_can_contention_sweep.csv | Provenance: Simulated result (500 kbps)", fontsize=7.5, color="#555555")
    fig.tight_layout(rect=[0, 0.03, 1, 0.94])

    out = plots_dir / "plot14_network_latency_distribution.png"
    fig.savefig(out, dpi=300)
    plt.close(fig)
    return out


def main() -> None:
    parser = argparse.ArgumentParser(description="Generate Phase 4 RT & network plots (Plots 9-14).")
    parser.add_argument("--raw-dir", type=Path, default=Path("results/raw"))
    parser.add_argument("--plots-dir", type=Path, default=Path("results/plots"))
    args = parser.parse_args()
    args.plots_dir.mkdir(parents=True, exist_ok=True)

    for fn in [
        plot_09_rms_timeline,
        plot_10_edf_timeline,
        plot_11_utilization_vs_miss_ratio,
        plot_12_network_delay,
        plot_13_packet_loss,
        plot_14_can_latency_distribution,
    ]:
        p = fn(args.raw_dir, args.plots_dir)
        print(f"Generated: {p}")


if __name__ == "__main__":
    main()
