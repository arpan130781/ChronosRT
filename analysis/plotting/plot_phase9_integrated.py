"""Publication-quality matplotlib plots for Phase 9 integrated experiments (E26-E33)."""

from __future__ import annotations

import argparse
import csv
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt


def read_csv(path: Path) -> list[dict[str, str]]:
    with path.open("r", encoding="utf-8", newline="") as f:
        return list(csv.DictReader(f))


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--raw-dir", type=Path, default=Path("results/raw"))
    parser.add_argument("--plots-dir", type=Path, default=Path("results/plots"))
    args = parser.parse_args()
    args.plots_dir.mkdir(parents=True, exist_ok=True)

    # 1. E26 RMS vs EDF thermal regulation
    e26 = read_csv(args.raw_dir / "e26_rms_vs_edf_thermal.csv")
    if e26:
        fig, ax = plt.subplots(figsize=(8.0, 4.4))
        for pol, color, ls in [("RMS", "#d62728", "--"), ("EDF", "#1f77b4", "-")]:
            rows = [r for r in e26 if r["policy"] == pol]
            t = [float(r["time_s"]) for r in rows]
            temp = [float(r["plant_temp_c"]) for r in rows]
            ax.plot(t, temp, label=f"{pol} (miss={rows[-1]['deadline_misses']})", color=color, linestyle=ls, linewidth=1.8)
        ax.axhline(35.0, color="#2ca02c", linestyle=":", linewidth=1.2, label="Setpoint (35.0 C)")
        ax.set_xlabel("Simulation Time [s]")
        ax.set_ylabel("Enclosure Temperature [degC]")
        ax.set_title("E26: Closed-Loop Thermal Regulation under RMS vs EDF Scheduling")
        ax.grid(True, alpha=0.3)
        ax.legend()
        fig.tight_layout()
        fig.savefig(args.plots_dir / "fig26_rms_vs_edf_thermal.png", dpi=150)
        plt.close(fig)

    # 2. E27 CAN contention: separated control sensor (0x120) vs aggregate bus p95 + survivor bias
    e27 = read_csv(args.raw_dir / "e27_can_contention_thermal.csv")
    if e27:
        fig, ax1 = plt.subplots(figsize=(8.6, 4.6))
        labels = [r["scenario"].replace("_", "\n") for r in e27]
        ctrl_p95 = [float(r.get("ctrl_p95_can_lat_ms", r["p95_can_lat_ms"])) for r in e27]
        agg_p95 = [float(r["p95_can_lat_ms"]) for r in e27]
        iae = [float(r["iae_c_s"]) for r in e27]
        x = list(range(len(labels)))
        ax1.bar([v - 0.24 for v in x], ctrl_p95, width=0.24, color="#d62728", label="Control 0x120 p95 [ms]")
        ax1.bar(x, agg_p95, width=0.24, color="#1f77b4", label="Aggregate CAN p95 [ms]")
        ax1.set_ylabel("p95 CAN Frame Latency [ms]", color="#1f77b4")
        ax2 = ax1.twinx()
        ax2.bar([v + 0.24 for v in x], iae, width=0.24, color="#ff7f0e", label="Thermal IAE [degC*s]")
        ax2.set_ylabel("Control IAE [degC*s]", color="#ff7f0e")
        ax1.set_xticks(x)
        ax1.set_xticklabels(labels)
        ax1.set_title("E27: Separated Control (0x120) vs Background CAN Contention & Thermal IAE")
        ax1.grid(True, axis="y", alpha=0.3)
        h1, l1 = ax1.get_legend_handles_labels()
        h2, l2 = ax2.get_legend_handles_labels()
        ax1.legend(h1 + h2, l1 + l2, loc="upper left", fontsize=8)
        fig.tight_layout()
        fig.savefig(args.plots_dir / "fig27_can_contention_thermal.png", dpi=150)
        plt.close(fig)

    # 3. E28 CPU overload triggering Verilator RTL deadline violations
    e28 = read_csv(args.raw_dir / "e28_cpu_overload_rtl_deadline.csv")
    if e28:
        fig, ax = plt.subplots(figsize=(7.8, 4.2))
        wcet = [float(r["extra_wcet_ms"]) for r in e28]
        resp = [float(r["max_control_response_ms" if "max_control_response_ms" in r else "max_response_ms"]) for r in e28]
        ax.plot(wcet, resp, marker="o", linewidth=2.0, color="#9467bd", label="Max Control Response [ms]")
        ax.axhline(50.0, color="#d62728", linestyle="--", label="FPGA Deadline Limit (50 ms)")
        for w, rp, r in zip(wcet, resp, e28):
            ax.annotate(f"{r['rtl_state']}", (w, rp), textcoords="offset points", xytext=(0, 8), ha="center", fontsize=8)
        ax.set_xlabel("Injected Extra CPU Workload [ms]")
        ax.set_ylabel("Control Task Response Time [ms]")
        ax.set_title("E28: Scheduler Overload Driving Genuine Verilator FPGA Deadline Trips")
        ax.grid(True, alpha=0.3)
        ax.legend()
        fig.tight_layout()
        fig.savefig(args.plots_dir / "fig28_cpu_overload_rtl_deadline.png", dpi=150)
        plt.close(fig)

    # 4. E32 Dense 500 ns SPI burst co-simulation latency
    e32 = read_csv(args.raw_dir / "e32_dense_burst_cosim.csv")
    if e32:
        fig, ax = plt.subplots(figsize=(7.8, 4.2))
        arr_us = [float(r["arrival_ns"]) * 1e-3 for r in e32]
        comp_us = [float(r["completion_ns"]) * 1e-3 for r in e32]
        ax.plot(arr_us, comp_us, marker="s", markersize=4, linewidth=1.6, label="RTL Completion Time [us]")
        ax.plot(arr_us, arr_us, linestyle="--", color="#7f7f7f", label="Causal Lower Bound (t_comp = t_arr)")
        ax.set_xlabel("Event Arrival Time [us] (500 ns bursts)")
        ax.set_ylabel("Virtual Time [us]")
        ax.set_title("E32: Dense Event Burst & 27 MHz SPI Mode-0 Causal Completion")
        ax.grid(True, alpha=0.3)
        ax.legend()
        fig.tight_layout()
        fig.savefig(args.plots_dir / "fig29_dense_burst_cosim.png", dpi=150)
        plt.close(fig)

    # 5. E33 End-to-end temporal equivalence (Abstract vs RTL)
    e33 = read_csv(args.raw_dir / "e33_e2e_temporal_equivalence.csv")
    if e33:
        fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(8.2, 6.0), sharex=True)
        b = [float(r["bucket_s"]) for r in e33]
        abs_t = [float(r["abs_temp_c"]) for r in e33]
        rtl_t = [float(r["rtl_temp_c"]) for r in e33]
        skew_us = [float(r["causal_skew_ns"]) * 1e-3 for r in e33]
        ax1.plot(b, abs_t, label="Abstract DEVS Plant Temp [degC]", linewidth=1.8)
        ax1.plot(b, rtl_t, "--", label="Verilator RTL DEVS Plant Temp [degC]", linewidth=1.6)
        ax1.set_ylabel("Temperature [degC]")
        ax1.set_title("E33: End-to-End Closed-Loop Functional & Causal Temporal Equivalence")
        ax1.legend()
        ax1.grid(True, alpha=0.3)
        ax2.step(b, skew_us, where="post", color="#2ca02c", label="Causal Output Latency (t_rtl - t_abs) [us]")
        ax2.set_xlabel("Control Frame Time [s]")
        ax2.set_ylabel("Causal Latency [us]")
        ax2.legend()
        ax2.grid(True, alpha=0.3)
        fig.tight_layout()
        fig.savefig(args.plots_dir / "fig30_e2e_temporal_equivalence.png", dpi=150)
        plt.close(fig)

    # 6. E34 Closed-loop FrozenSensorMonitorDevs verification
    e34_path = args.raw_dir / "e34_frozen_sensor_monitor.csv"
    if e34_path.exists():
        e34 = read_csv(e34_path)
        if e34:
            fig, ax = plt.subplots(figsize=(8.6, 4.5))
            names = [r["scenario"].replace("_", "\n") for r in e34]
            max_t = [float(r["max_plant_temp_c"]) for r in e34]
            det = [int(r["fault_detected"]) for r in e34]
            colors = ["#d62728" if d == 1 else "#2ca02c" for d in det]
            bars = ax.bar(range(len(names)), max_t, color=colors, width=0.55)
            ax.axhline(35.0, color="#1f77b4", linestyle="--", linewidth=1.2, label="Setpoint (35.0 C)")
            ax.axhline(45.0, color="#ff7f0e", linestyle=":", linewidth=1.2, label="Warning (45.0 C)")
            for b_rect, d, r in zip(bars, det, e34):
                lbl = f"DET ({float(r['detection_latency_s']):.2f}s)" if d == 1 else "CLEAN"
                ax.annotate(lbl, (b_rect.get_x() + b_rect.get_width() / 2.0, b_rect.get_height()),
                            textcoords="offset points", xytext=(0, 4), ha="center", fontsize=8)
            ax.set_xticks(range(len(names)))
            ax.set_xticklabels(names, fontsize=8)
            ax.set_ylabel("Peak Plant Temperature [degC]")
            ax.set_title("E34: Integrated FrozenSensorMonitorDevs Peak Temp & Detection Status")
            ax.legend(loc="upper left")
            ax.grid(True, axis="y", alpha=0.3)
            fig.tight_layout()
            fig.savefig(args.plots_dir / "fig31_frozen_sensor_monitor.png", dpi=150)
            plt.close(fig)


if __name__ == "__main__":
    main()
