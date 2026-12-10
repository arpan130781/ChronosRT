#!/usr/bin/env python3
"""Generate Plots 21-24 (Module N Scalability & Parallel HPC) + E22 Pacing Plot from measured JSON/CSV."""

from __future__ import annotations

import json
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

ROOT = Path(__file__).resolve().parent.parent.parent


def plot_21_runtime_vs_model_count(raw_dir: Path, plots_dir: Path) -> None:
    df = pd.read_csv(raw_dir / "e23_scalability.csv")
    df_sum = df[df["mode"] == "summary_only"]
    df_log = df[df["mode"] == "full_csv_logging"]
    df_jit = df[df["mode"] == "async_jitter_devs"]

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(14.0, 5.4))

    ax1.loglog(df_sum["model_count"], df_sum["sim_ms_mean"], "o-", color="#1f77b4", lw=2.0,
               label="Aligned DEVS (Summary Counting, N=1..10,000)")
    ax1.loglog(df_log["model_count"], df_log["total_ms_mean"], "s--", color="#2ca02c", lw=1.8,
               label="Aligned DEVS + Full CSV Write (N=1..1,000)")
    ax1.loglog(df_jit["model_count"], df_jit["sim_ms_mean"], "^-.", color="#d62728", lw=2.0,
               label="Async Jitter DEVS (Flat Coordinator O(N^2), N=1..500)")

    # Reference O(N) slope anchored at N=100 summary
    n_ref = np.array([10.0, 100.0, 1000.0, 10000.0])
    anchor_100 = float(df_sum[df_sum["model_count"] == 100]["sim_ms_mean"].iloc[0])
    ax1.loglog(n_ref, anchor_100 * (n_ref / 100.0), ":", color="#7f7f7f", lw=1.2,
               label="Ideal Linear O(N) Reference")

    ax1.set_title("E23: DEVS Simulation Runtime vs. System Count (1.0 s Horizon)")
    ax1.set_xlabel("Virtual Control Systems N [count]")
    ax1.set_ylabel("Mean Execution Runtime [ms]")
    ax1.legend(loc="upper left", fontsize=8.0)
    ax1.grid(True, which="both", alpha=0.25)

    # Throughput comparison (events / s)
    ax2.semilogx(df_sum["model_count"], df_sum["events_per_sec_mean"] / 1e3, "o-", color="#1f77b4",
                 lw=2.0, label="Aligned Summary Throughput [kEvents/s]")
    ax2.semilogx(df_log["model_count"], df_log["events_per_sec_mean"] / 1e3, "s--", color="#2ca02c",
                 lw=1.8, label="Full CSV Logging Throughput [kEvents/s]")
    ax2.semilogx(df_jit["model_count"], df_jit["events_per_sec_mean"] / 1e3, "^-.", color="#d62728",
                 lw=2.0, label="Async Jitter Throughput [kEvents/s]")
    ax2.set_title("E23: Event Processing Rate vs. Model Count")
    ax2.set_xlabel("Virtual Control Systems N [count]")
    ax2.set_ylabel("Throughput [kilo-Events / s]")
    ax2.legend(loc="upper right", fontsize=8.0)
    ax2.grid(True, which="both", alpha=0.25)

    fig.suptitle("Experiment E23: Model Count Scalability (Apple M2 Host, Sequential Cadmium DEVS)",
                 fontsize=13, fontweight="bold")
    fig.tight_layout(rect=(0.0, 0.0, 1.0, 0.94))
    fig.savefig(plots_dir / "plot21_runtime_vs_model_count.png", dpi=180)
    plt.close(fig)


def plot_22_memory_vs_model_count(raw_dir: Path, plots_dir: Path) -> None:
    df = pd.read_csv(raw_dir / "e23_scalability.csv")
    df_sum = df[df["mode"] == "summary_only"].copy()

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13.5, 5.2))

    ax1.loglog(df_sum["model_count"], df_sum["peak_rss_mb_max"], "o-", color="#9467bd", lw=2.0,
               label="Process Peak RSS (getrusage ru_maxrss) [MB]")
    # Avoid log(0) by clamping near 0.01 MB if small
    delta_rss = df_sum["delta_rss_mb_mean"].clip(lower=0.05)
    ax1.loglog(df_sum["model_count"], delta_rss, "s--", color="#1f77b4", lw=1.8,
               label="Measured Live Delta RSS (mach_task_basic_info) [MB]")
    ax1.set_title("E23: Resident & Peak Memory Footprint vs. N (1..10,000)")
    ax1.set_xlabel("Virtual Control Systems N [count]")
    ax1.set_ylabel("Memory Footprint [MiB]")
    ax1.legend(loc="upper left", fontsize=8.2)
    ax1.grid(True, which="both", alpha=0.25)

    # Bar comparison: Breakdown at N=1,000 Summary vs Full CSV Logging
    row_sum_1k = df[(df["mode"] == "summary_only") & (df["model_count"] == 1000)].iloc[0]
    row_log_1k = df[(df["mode"] == "full_csv_logging") & (df["model_count"] == 1000)].iloc[0]
    cats = ["Summary Only\n(N=1,000)", "Full CSV Write\n(N=1,000)"]
    b_vals = [float(row_sum_1k["build_ms_mean"]), float(row_log_1k["build_ms_mean"])]
    s_vals = [float(row_sum_1k["sim_ms_mean"]), float(row_log_1k["sim_ms_mean"])]
    l_vals = [float(row_sum_1k["log_write_ms_mean"]), float(row_log_1k["log_write_ms_mean"])]

    x = np.arange(len(cats))
    ax2.bar(x, b_vals, width=0.45, label="Construct & Start [ms]", color="#7f7f7f")
    ax2.bar(x, s_vals, width=0.45, bottom=b_vals, label="DEVS Simulation [ms]", color="#1f77b4")
    bot2 = [b + s for b, s in zip(b_vals, s_vals)]
    ax2.bar(x, l_vals, width=0.45, bottom=bot2, label="CSV Serialization & Flush [ms]", color="#ff7f0e")
    for xi, b, s, l in zip(x, b_vals, s_vals, l_vals):
        tot = b + s + l
        ax2.text(xi, tot + 3.0, f"{tot:.1f} ms", ha="center", va="bottom", fontsize=9.5, fontweight="bold")
    ax2.set_xticks(x)
    ax2.set_xticklabels(cats)
    ax2.set_ylim(0, max(bot2) + max(l_vals) + 25.0)
    ax2.set_title("E23: Startup, Simulation & CSV Logging Overhead (N=1,000)")
    ax2.set_ylabel("Total Wall Time [ms]")
    ax2.legend(loc="upper left", fontsize=8.2)
    ax2.grid(True, axis="y", alpha=0.25)

    fig.suptitle("Experiment E23: Memory Scaling & Serialization Cost Breakdown",
                 fontsize=13, fontweight="bold")
    fig.tight_layout(rect=(0.0, 0.0, 1.0, 0.94))
    fig.savefig(plots_dir / "plot22_memory_vs_model_count.png", dpi=180)
    plt.close(fig)


def plot_23_and_24_parallel_hpc(raw_dir: Path, plots_dir: Path) -> None:
    summary = json.loads((raw_dir / "e23_e24_scalability_summary.json").read_text(encoding="utf-8"))
    reps = pd.DataFrame(summary["e24_parallel_replications"])
    omp = pd.DataFrame(summary["e24_parallel_devs_intra_step"])
    hw = summary["hardware"]

    # Plot 23: Parallel Speedup vs Worker Count
    fig, ax = plt.subplots(figsize=(9.0, 5.4))
    w_vals = reps["workers"].to_numpy()
    ax.plot(w_vals, w_vals, "--", color="#7f7f7f", lw=1.4, label="Ideal Linear Speedup (S = W)")
    ax.plot(reps["workers"], reps["speedup"], "o-", color="#1f77b4", lw=2.2, ms=7,
            label="Independent Replications Pool (256 x 30 s DEVS Runs)")
    ax.plot(omp["omp_threads"], omp["speedup_vs_1t"], "s-.", color="#d62728", lw=2.0, ms=6.5,
            label="Cadmium ParallelRootCoordinator (OpenMP Intra-Step, N=1,000)")

    for _, row in reps.iterrows():
        ax.annotate(f"{row['speedup']:.2f}x", (row["workers"], row["speedup"]),
                    textcoords="offset points", xytext=(0, 8), ha="center", fontsize=8.5, color="#1f77b4")
    for _, row in omp.iterrows():
        ax.annotate(f"{row['speedup_vs_1t']:.2f}x", (row["omp_threads"], row["speedup_vs_1t"]),
                    textcoords="offset points", xytext=(0, -14), ha="center", fontsize=8.5, color="#d62728")

    ax.axvline(4.0, color="#2ca02c", ls=":", lw=1.2, label="Apple M2 Performance-Core Boundary (4P + 4E)")
    ax.set_xticks(w_vals)
    ax.set_ylim(0, 8.6)
    ax.set_title(
        f"E24: Parallel Speedup vs. Worker Count ({hw['cpu']}, {hw['logical_cores']} Cores: 4P + 4E)"
    )
    ax.set_xlabel("Workers / OpenMP Threads W")
    ax.set_ylabel("Speedup Factor (T_seq / T_parallel)")
    ax.legend(loc="upper left", fontsize=8.5)
    ax.grid(True, alpha=0.25)
    fig.tight_layout()
    fig.savefig(plots_dir / "plot23_parallel_speedup_vs_workers.png", dpi=180)
    plt.close(fig)

    # Plot 24: Parallel Efficiency vs Worker Count
    fig, ax = plt.subplots(figsize=(9.0, 5.4))
    ax.plot(reps["workers"], reps["efficiency"] * 100.0, "o-", color="#1f77b4", lw=2.2, ms=7,
            label="Independent Replications Efficiency [%]")
    ax.plot(omp["omp_threads"], omp["efficiency"] * 100.0, "s-.", color="#d62728", lw=2.0, ms=6.5,
            label="OpenMP ParallelRootCoordinator Efficiency [%]")
    ax.axhline(100.0, color="#7f7f7f", ls="--", lw=1.2, label="100% Ideal Efficiency")
    ax.axvline(4.0, color="#2ca02c", ls=":", lw=1.2, label="4P -> 4P+4E Heterogeneous Boundary")

    for _, row in reps.iterrows():
        off = (14, 7) if int(row["workers"]) == 2 else (0, 8)
        ax.annotate(f"{row['efficiency']*100:.1f}%", (row["workers"], row["efficiency"] * 100.0),
                    textcoords="offset points", xytext=off, ha="center", fontsize=8.5, color="#1f77b4")
    for _, row in omp.iterrows():
        off = (-18, -14) if int(row["omp_threads"]) == 2 else (0, -14)
        ax.annotate(f"{row['efficiency']*100:.1f}%", (row["omp_threads"], row["efficiency"] * 100.0),
                    textcoords="offset points", xytext=off, ha="center", fontsize=8.5, color="#d62728")

    ax.set_xticks(w_vals)
    ax.set_ylim(0, 114)
    ax.set_title("E24: Parallel Efficiency vs. Worker Count (Replications vs. Intra-Step OpenMP Barrier)")
    ax.set_xlabel("Workers / OpenMP Threads W")
    ax.set_ylabel("Parallel Efficiency (Speedup / W) [%]")
    ax.legend(loc="lower left", fontsize=8.5)
    ax.grid(True, alpha=0.25)
    fig.tight_layout()
    fig.savefig(plots_dir / "plot24_parallel_efficiency_vs_workers.png", dpi=180)
    plt.close(fig)


def plot_26_wall_clock_pacing(raw_dir: Path, plots_dir: Path) -> None:
    e22 = json.loads((raw_dir / "e22_wall_clock_summary.json").read_text(encoding="utf-8"))
    runs = pd.DataFrame(e22["runs"])
    probe = e22.get("rt_cadmium_dev_rt_probe", {})

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13.5, 5.2))

    # Left: Target speed vs Achieved Real-Time Factor
    nom_runs = runs[runs["scenario"] != "paced_1x_overload"]
    ax1.plot(nom_runs["target_speed_factor"], nom_runs["target_speed_factor"], "--", color="#7f7f7f",
             lw=1.3, label="Ideal Target RTF = Speed")
    ax1.plot(nom_runs["target_speed_factor"], nom_runs["real_time_factor"], "o-", color="#1f77b4",
             lw=2.0, ms=7, label="ChronosWallClockPacer Achieved RTF")
    ovr = runs[runs["scenario"] == "paced_1x_overload"].iloc[0]
    ax1.scatter([1.0], [ovr["real_time_factor"]], color="#d62728", s=80, zorder=6,
                label=f"Forced Overload 65 ms/step (RTF={ovr['real_time_factor']:.2f})")
    ax1.set_title("E22: Target Simulation Speed vs. Achieved Real-Time Factor")
    ax1.set_xlabel("Configured Speed Factor [x]")
    ax1.set_ylabel("Measured Real-Time Factor (T_sim / T_wall)")
    ax1.legend(loc="upper left", fontsize=8.2)
    ax1.grid(True, alpha=0.25)

    # Right: Wake Jitter & Host CPU Utilization Trade-off (ChronosSleep vs RT-Cadmium Yield)
    labels = ["ChronosPacer\n(1x sleep_until)", "ChronosPacer\n(10x sleep_until)"]
    cpu_vals = [float(runs[runs["scenario"] == "paced_1x"].iloc[0]["host_cpu_util_pct"]),
                float(runs[runs["scenario"] == "paced_10x"].iloc[0]["host_cpu_util_pct"])]
    jit_ms = [float(runs[runs["scenario"] == "paced_1x"].iloc[0]["median_abs_jitter_us"]) / 1e3,
              float(runs[runs["scenario"] == "paced_10x"].iloc[0]["median_abs_jitter_us"]) / 1e3]
    if probe:
        labels.append("RT-Cadmium dev-rt\n(1x ChronoClock yield)")
        cpu_vals.append(float(probe["host_cpu_util_pct"]))
        jit_ms.append(float(probe["median_abs_jitter_us"]) / 1e3)

    x = np.arange(len(labels))
    ax2_t = ax2.twinx()
    b1 = ax2.bar(x - 0.18, cpu_vals, width=0.34, color="#1f77b4", label="Host CPU Util [%]")
    b2 = ax2_t.bar(x + 0.18, jit_ms, width=0.34, color="#ff7f0e", label="Median Wake Jitter [ms]")
    for rect, v in zip(b1, cpu_vals):
        ax2.text(rect.get_x() + rect.get_width() / 2.0, v + 1.5, f"{v:.2f}%", ha="center", fontsize=8.2)
    for rect, v in zip(b2, jit_ms):
        ax2_t.text(rect.get_x() + rect.get_width() / 2.0, v + 0.12, f"{v:.2f} ms", ha="center", fontsize=8.2)

    ax2.set_xticks(x)
    ax2.set_xticklabels(labels)
    ax2.set_ylim(0, 112)
    ax2_t.set_ylim(0, max(jit_ms) * 1.32 + 0.5)
    ax2.set_title("E22: Kernel Sleep vs. RT-Cadmium Busy-Yield CPU/Jitter Trade-Off")
    ax2.set_ylabel("Measured Host CPU Util [%]")
    ax2_t.set_ylabel("Median Wakeup Error [ms]")
    h1, l1 = ax2.get_legend_handles_labels()
    h2, l2 = ax2_t.get_legend_handles_labels()
    ax2.legend(h1 + h2, l1 + l2, loc="upper left", fontsize=8.0)
    ax2.grid(True, axis="y", alpha=0.25)

    fig.suptitle("Experiment E22: Wall-Clock Pacing & RT-Cadmium Host Timing Characterization (macOS arm64)",
                 fontsize=12.5, fontweight="bold")
    fig.tight_layout(rect=(0.0, 0.0, 1.0, 0.94))
    fig.savefig(plots_dir / "plot26_wall_clock_pacing_jitter.png", dpi=180)
    plt.close(fig)


def main() -> None:
    raw_dir = ROOT / "results" / "raw"
    plots_dir = ROOT / "results" / "plots"
    plots_dir.mkdir(parents=True, exist_ok=True)
    plot_21_runtime_vs_model_count(raw_dir, plots_dir)
    plot_22_memory_vs_model_count(raw_dir, plots_dir)
    plot_23_and_24_parallel_hpc(raw_dir, plots_dir)
    if (raw_dir / "e22_wall_clock_summary.json").exists():
        plot_26_wall_clock_pacing(raw_dir, plots_dir)
    print("Generated Plots 21-24 (and 26) in", plots_dir)


if __name__ == "__main__":
    main()
