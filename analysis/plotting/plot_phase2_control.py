#!/usr/bin/env python3
"""Generate publication-quality Plots 3 through 8 directly from E03-E06 outputs."""

from __future__ import annotations

import argparse
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import pandas as pd


def plot_03_pi_response(raw_dir: Path, plots_dir: Path) -> Path:
    df_tune = pd.read_csv(raw_dir / "e04_pi_tuning.csv")
    df_aw = pd.read_csv(raw_dir / "e04_antiwindup.csv")

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12.0, 4.9))

    ax1.plot(df_tune["time_s"], df_tune["temp_pi_cons_c"], label="Conservative (zeta=1.0, wn=0.04)", linewidth=1.9, color="#3498db")
    ax1.plot(df_tune["time_s"], df_tune["temp_pi_nom_c"], label="Nominal (zeta=0.85, wn=0.08)", linewidth=2.2, color="#27ae60")
    ax1.plot(df_tune["time_s"], df_tune["temp_pi_fast_c"], label="Aggressive (zeta=0.65, wn=0.15)", linewidth=1.9, linestyle="--", color="#8e44ad")
    ax1.axhline(35.0, color="#333333", linestyle=":", linewidth=1.3, label="Setpoint (35.0 °C)")
    ax1.set_xlabel("Virtual Simulation Time t (s)")
    ax1.set_ylabel("Enclosure Temperature T (°C)")
    ax1.set_title("Pole-Placement PI Tuning Sweep", fontsize=10)
    ax1.grid(True, alpha=0.3)
    ax1.legend(fontsize=8.2, loc="lower right")

    ax2.plot(df_aw["time_s"], df_aw["temp_aw_on_c"], label="Anti-Windup Enabled", linewidth=2.2, color="#27ae60")
    ax2.plot(df_aw["time_s"], df_aw["temp_aw_off_c"], label="Anti-Windup Disabled", linewidth=2.0, linestyle="--", color="#c0392b")
    ax2.axhline(35.0, color="#333333", linestyle=":", linewidth=1.3, label="Setpoint (35.0 °C)")
    ax2.axvspan(150.0, 200.0, color="#f39c12", alpha=0.15, label="140 W Saturation Overload")
    ax2.set_xlabel("Virtual Simulation Time t (s)")
    ax2.set_ylabel("Enclosure Temperature T (°C)")
    ax2.set_title("Integral Anti-Windup Protection (Warm-Up & Overload)", fontsize=10)
    ax2.grid(True, alpha=0.3)
    ax2.legend(fontsize=8.2, loc="upper right")

    fig.suptitle("Experiment E04: Closed-Loop PI Temperature Response & Anti-Windup", fontsize=11.5, y=0.98)
    fig.text(0.01, 0.01, "Source: results/raw/e04_pi_tuning.csv & e04_antiwindup.csv | Provenance: Simulated result (Ts=0.05 s)", fontsize=7.5, color="#555555")
    fig.tight_layout(rect=[0, 0.03, 1, 0.94])

    out_path = plots_dir / "plot03_closed_loop_pi_response.png"
    fig.savefig(out_path, dpi=300)
    plt.close(fig)
    return out_path


def plot_04_hysteresis_vs_pi(raw_dir: Path, plots_dir: Path) -> Path:
    df_h = pd.read_csv(raw_dir / "e03_hysteresis.csv")
    df_t = pd.read_csv(raw_dir / "e04_pi_tuning.csv")

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(9.8, 6.6), sharex=True, gridspec_kw={"height_ratios": [2.2, 1.3]})

    ax1.plot(df_t["time_s"], df_t["temp_pi_nom_c"], label="PI Nominal (zeta=0.85, wn=0.08)", linewidth=2.2, color="#27ae60")
    ax1.plot(df_t["time_s"], df_t["temp_hyst_c"], label="Hysteresis (+/-1.0 °C band)", linewidth=1.8, color="#e67e22")
    ax1.plot(df_h["time_s"], df_h["temp_band_05_c"], label="Hysteresis (+/-0.5 °C band)", linewidth=1.4, linestyle="--", color="#c0392b", alpha=0.85)
    ax1.axhline(35.0, color="#222222", linestyle=":", linewidth=1.3, label="Setpoint (35.0 °C)")
    ax1.set_ylabel("Temperature T (°C)")
    ax1.set_title("Experiments E03 & E04: Hysteresis On/Off vs. PI Control", fontsize=10.5)
    ax1.grid(True, alpha=0.3)
    ax1.legend(fontsize=8.3, loc="lower right")

    ax2.plot(df_t["time_s"], df_t["duty_hyst"], label="Hysteresis (+/-1.0 °C) Duty", linewidth=1.3, color="#e67e22", alpha=0.8)
    ax2.plot(df_t["time_s"], df_t["duty_pi_nom"], label="PI Nominal Duty", linewidth=2.2, color="#27ae60")
    ax2.set_xlabel("Virtual Simulation Time t (s)")
    ax2.set_ylabel("Cooling Duty u (-)")
    ax2.set_ylim(-0.05, 1.1)
    ax2.grid(True, alpha=0.3)
    ax2.legend(fontsize=8.3, loc="upper right")

    fig.text(0.01, 0.008, "Source: results/raw/e03_hysteresis.csv & e04_pi_tuning.csv | Provenance: Simulated result", fontsize=7.5, color="#555555")
    fig.tight_layout(rect=[0, 0.025, 1, 1])

    out_path = plots_dir / "plot04_hysteresis_vs_pi_comparison.png"
    fig.savefig(out_path, dpi=300)
    plt.close(fig)
    return out_path


def plot_05_setpoint_tracking(raw_dir: Path, plots_dir: Path) -> Path:
    df = pd.read_csv(raw_dir / "e04_setpoint_tracking.csv")

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(9.8, 6.4), sharex=True, gridspec_kw={"height_ratios": [2.2, 1.2]})
    ax1.step(df["time_s"], df["setpoint_c"], where="post", label="Setpoint Trajectory (35 -> 40 -> 30 °C)", linestyle=":", linewidth=1.8, color="#222222")
    ax1.plot(df["time_s"], df["temp_pi_c"], label="PI Nominal", linewidth=2.2, color="#2980b9")
    ax1.plot(df["time_s"], df["temp_hyst_c"], label="Hysteresis (+/-1.0 °C)", linewidth=1.6, linestyle="--", color="#e67e22", alpha=0.85)
    ax1.set_ylabel("Temperature T (°C)")
    ax1.set_title("Experiment E04: Step Setpoint Tracking (35 °C -> 40 °C -> 30 °C)", fontsize=10.5)
    ax1.grid(True, alpha=0.3)
    ax1.legend(fontsize=8.3, loc="upper right")

    ax2.plot(df["time_s"], df["duty_pi"], label="PI Duty", linewidth=2.1, color="#2980b9")
    ax2.plot(df["time_s"], df["duty_hyst"], label="Hysteresis Duty", linewidth=1.2, color="#e67e22", alpha=0.7)
    ax2.set_xlabel("Virtual Simulation Time t (s)")
    ax2.set_ylabel("Cooling Duty u (-)")
    ax2.set_ylim(-0.05, 1.1)
    ax2.grid(True, alpha=0.3)
    ax2.legend(fontsize=8.3, loc="upper right")

    fig.text(0.01, 0.008, "Source: results/raw/e04_setpoint_tracking.csv | Provenance: Simulated result", fontsize=7.5, color="#555555")
    fig.tight_layout(rect=[0, 0.025, 1, 1])

    out_path = plots_dir / "plot05_setpoint_tracking.png"
    fig.savefig(out_path, dpi=300)
    plt.close(fig)
    return out_path


def plot_06_disturbance_rejection(raw_dir: Path, plots_dir: Path) -> Path:
    df = pd.read_csv(raw_dir / "e05_disturbance.csv")

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(9.8, 6.6), sharex=True, gridspec_kw={"height_ratios": [2.2, 1.3]})
    ax1.plot(df["time_s"], df["temp_pi_nom_c"], label="PI Nominal", linewidth=2.1, color="#27ae60")
    ax1.plot(df["time_s"], df["temp_pi_fast_c"], label="PI Aggressive", linewidth=2.0, linestyle="--", color="#8e44ad")
    ax1.plot(df["time_s"], df["temp_hyst_c"], label="Hysteresis (+/-1.0 °C)", linewidth=1.5, color="#e67e22", alpha=0.85)
    ax1.axhline(35.0, color="#222222", linestyle=":", linewidth=1.3, label="Setpoint (35.0 °C)")
    ax1.axvspan(450.0, 500.0, color="#c0392b", alpha=0.12, label="130 W Overload Pulse")
    ax1.set_ylabel("Temperature T (°C)")
    ax1.set_title("Experiment E05: Thermal Disturbance Rejection (Heat & Ambient Steps + Overload)", fontsize=10.5)
    ax1.grid(True, alpha=0.3)
    ax1.legend(fontsize=8.1, loc="upper left")

    l1 = ax2.step(df["time_s"], df["heat_w"], where="post", color="#c0392b", linewidth=1.8, label="Heat Load P_heat (W)")
    ax2_r = ax2.twinx()
    l2 = ax2_r.step(df["time_s"], df["ambient_c"], where="post", color="#2980b9", linestyle="--", linewidth=1.8, label="Ambient T_amb (°C)")
    ax2.set_xlabel("Virtual Simulation Time t (s)")
    ax2.set_ylabel("Heat Power (W)")
    ax2_r.set_ylabel("Ambient (°C)")
    ax2.grid(True, alpha=0.3)
    lines = l1 + l2
    ax2.legend(lines, [l.get_label() for l in lines], loc="upper left", fontsize=8.1)

    fig.text(0.01, 0.008, "Source: results/raw/e05_disturbance.csv | Provenance: Simulated result", fontsize=7.5, color="#555555")
    fig.tight_layout(rect=[0, 0.025, 1, 1])

    out_path = plots_dir / "plot06_disturbance_rejection.png"
    fig.savefig(out_path, dpi=300)
    plt.close(fig)
    return out_path


def plot_07_cooling_duty_vs_time(raw_dir: Path, plots_dir: Path) -> Path:
    df = pd.read_csv(raw_dir / "e04_pi_tuning.csv")

    fig, ax = plt.subplots(figsize=(9.5, 4.6))
    ax.plot(df["time_s"], df["duty_ol04"], label="Open-Loop Fixed (u = 0.40)", linestyle=":", linewidth=1.8, color="#555555")
    ax.plot(df["time_s"], df["duty_hyst"], label="Hysteresis (+/-1.0 °C)", linewidth=1.3, color="#e67e22", alpha=0.75)
    ax.plot(df["time_s"], df["duty_pi_cons"], label="PI Conservative", linewidth=1.9, color="#3498db")
    ax.plot(df["time_s"], df["duty_pi_nom"], label="PI Nominal", linewidth=2.1, color="#27ae60")
    ax.plot(df["time_s"], df["duty_pi_fast"], label="PI Aggressive", linewidth=1.8, linestyle="--", color="#8e44ad")
    ax.set_xlabel("Virtual Simulation Time t (s)")
    ax.set_ylabel("Normalized Cooling Duty u (-)")
    ax.set_ylim(-0.05, 1.08)
    ax.set_title("Experiment E04: Cooling Duty Cycle vs. Time Across Control Strategies", fontsize=10.5)
    ax.grid(True, alpha=0.3)
    ax.legend(fontsize=8.3, loc="center right")

    fig.text(0.01, 0.01, "Source: results/raw/e04_pi_tuning.csv | Provenance: Simulated result", fontsize=7.5, color="#555555")
    fig.tight_layout(rect=[0, 0.03, 1, 1])

    out_path = plots_dir / "plot07_cooling_duty_vs_time.png"
    fig.savefig(out_path, dpi=300)
    plt.close(fig)
    return out_path


def plot_08_sensor_noise_and_filtering(raw_dir: Path, plots_dir: Path) -> Path:
    df_tr = pd.read_csv(raw_dir / "e06_noise_traces.csv")
    df_sw = pd.read_csv(raw_dir / "e06_noise_sweep.csv")

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12.2, 4.9))

    sub = df_tr[df_tr["time_s"] >= 150.0]
    ax1.plot(sub["time_s"], sub["measured_temp_c"], label="Raw Noisy Sensor (sigma=0.35 °C)", linewidth=1.0, color="#95a5a6", alpha=0.8)
    ax1.plot(sub["time_s"], sub["filtered_temp_c"], label="EMA Filtered (alpha=0.12)", linewidth=1.9, color="#2980b9")
    ax1.plot(sub["time_s"], sub["true_temp_filt_c"], label="True Plant Temperature", linewidth=2.0, color="#27ae60")
    ax1.set_xlabel("Virtual Simulation Time t (s)")
    ax1.set_ylabel("Temperature (°C)")
    ax1.set_title("Steady-State Noise & EMA Filtering (sigma=0.35 °C)", fontsize=10)
    ax1.grid(True, alpha=0.3)
    ax1.legend(fontsize=8.1, loc="upper right")

    raw_sw = df_sw[df_sw["ema_alpha"] == 1.0]
    ema_sw = df_sw[df_sw["ema_alpha"] == 0.12]
    ax2.plot(raw_sw["sigma_c"], raw_sw["total_variation_u"], marker="o", linewidth=2.0, color="#c0392b", label="Unfiltered (alpha=1.0): Duty TV")
    ax2.plot(ema_sw["sigma_c"], ema_sw["total_variation_u"], marker="s", linewidth=2.0, color="#2980b9", label="EMA Filtered (alpha=0.12): Duty TV")
    ax2.set_xlabel("Sensor Gaussian Noise Stddev sigma (°C)")
    ax2.set_ylabel("Actuator Total Variation sum(|Delta u|)")
    ax2.set_title("Noise-Induced Actuator Chatter vs. Filtering", fontsize=10)
    ax2.grid(True, alpha=0.3)
    ax2.legend(fontsize=8.3, loc="upper left")

    fig.suptitle("Experiment E06: Sensor Noise Sensitivity & EMA Filtering Behaviour (Ts = 20 ms)", fontsize=11.5, y=0.98)
    fig.text(0.01, 0.01, "Source: results/raw/e06_noise_traces.csv & e06_noise_sweep.csv | Provenance: Simulated result (seed=4242)", fontsize=7.5, color="#555555")
    fig.tight_layout(rect=[0, 0.03, 1, 0.94])

    out_path = plots_dir / "plot08_sensor_noise_and_filtering.png"
    fig.savefig(out_path, dpi=300)
    plt.close(fig)
    return out_path


def main() -> None:
    parser = argparse.ArgumentParser(description="Generate Phase 2 control plots (Plots 3-8).")
    parser.add_argument("--raw-dir", type=Path, default=Path("results/raw"))
    parser.add_argument("--plots-dir", type=Path, default=Path("results/plots"))
    args = parser.parse_args()
    args.plots_dir.mkdir(parents=True, exist_ok=True)

    for fn in [
        plot_03_pi_response,
        plot_04_hysteresis_vs_pi,
        plot_05_setpoint_tracking,
        plot_06_disturbance_rejection,
        plot_07_cooling_duty_vs_time,
        plot_08_sensor_noise_and_filtering,
    ]:
        p = fn(args.raw_dir, args.plots_dir)
        print(f"Generated: {p}")


if __name__ == "__main__":
    main()
