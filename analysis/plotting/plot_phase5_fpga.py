#!/usr/bin/env python3
"""Generate Plots 16, 17, 18 directly from actual Verilator VCD waveform traces."""

from __future__ import annotations

import json
from dataclasses import dataclass, field
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parent.parent.parent
WF_DIR = ROOT / "results" / "waveforms"
RAW_DIR = ROOT / "results" / "raw"
PLOT_DIR = ROOT / "results" / "plots"


@dataclass
class VcdTrace:
    times: list[int] = field(default_factory=list)
    signals: dict[str, list[tuple[int, int]]] = field(default_factory=dict)


def parse_vcd(path: Path, target_suffixes: list[str]) -> VcdTrace:
    """Parse scalar and binary vector signals matching suffixes from an IEEE VCD file."""
    scope_stack: list[str] = []
    id_to_names: dict[str, list[str]] = {}

    trace = VcdTrace()
    in_defs = True
    cur_time = 0

    with path.open("r", encoding="utf-8") as f:
        for raw_line in f:
            line = raw_line.strip()
            if not line:
                continue
            if in_defs:
                if line.startswith("$scope"):
                    parts = line.split()
                    if len(parts) >= 3:
                        scope_stack.append(parts[2])
                elif line.startswith("$upscope"):
                    if scope_stack:
                        scope_stack.pop()
                elif line.startswith("$var"):
                    parts = line.split()
                    # $var wire width id ref [$end]
                    if len(parts) >= 5:
                        vid = parts[3]
                        ref = parts[4].split("[")[0]
                        full_name = ".".join([*scope_stack, ref])
                        if any(full_name.endswith(suf) or ref == suf for suf in target_suffixes):
                            id_to_names.setdefault(vid, []).append(full_name)
                            trace.signals.setdefault(full_name, [])
                elif line.startswith("$enddefinitions"):
                    in_defs = False
                continue

            if line.startswith("#"):
                cur_time = int(line[1:])
                trace.times.append(cur_time)
            elif line.startswith("$"):
                continue
            elif line[0] in ("0", "1", "x", "z", "X", "Z"):
                val_ch, vid = line[0], line[1:].strip()
                if vid in id_to_names:
                    v = 1 if val_ch == "1" else 0
                    for name in id_to_names[vid]:
                        trace.signals[name].append((cur_time, v))
            elif line[0] in ("b", "B"):
                parts = line[1:].split()
                if len(parts) == 2:
                    bits, vid = parts
                    if vid in id_to_names:
                        clean = bits.replace("x", "0").replace("z", "0").replace("X", "0").replace("Z", "0")
                        v = int(clean, 2) if clean else 0
                        for name in id_to_names[vid]:
                            trace.signals[name].append((cur_time, v))
    return trace


def sample_signal(events: list[tuple[int, int]], grid_ns: np.ndarray, time_scale_ps_per_ns: float = 1000.0) -> np.ndarray:
    """Evaluate step signal at sorted grid_ns timestamps from (time_ps, value) events."""
    if not events:
        return np.zeros_like(grid_ns, dtype=float)
    ev_t = np.array([e[0] / time_scale_ps_per_ns for e in events], dtype=float)
    ev_v = np.array([e[1] for e in events], dtype=float)
    idx = np.searchsorted(ev_t, grid_ns, side="right") - 1
    idx = np.clip(idx, 0, len(ev_v) - 1)
    return ev_v[idx]


def find_signal(trace: VcdTrace, substring: str) -> list[tuple[int, int]]:
    # Prefer top-level dut signals first if multiple match
    matches = [k for k in trace.signals if k.endswith("." + substring) or k == substring]
    if not matches:
        matches = [k for k in trace.signals if substring in k]
    if not matches:
        raise KeyError(f"Signal matching '{substring}' not found in VCD keys: {list(trace.signals.keys())[:20]}")
    matches.sort(key=len)
    return trace.signals[matches[0]]


def plot_e16_watchdog(metrics: dict) -> None:
    vcd = parse_vcd(
        WF_DIR / "e16_watchdog.vcd",
        ["tick_ce", "wdt_kick", "heartbeat_age", "wdt_expired_live", "safety_state_o", "override_active_o", "pwm_o", "eff_duty_o"],
    )
    t_end_ns = (vcd.times[-1] / 1000.0) if vcd.times else 2000.0
    t_ns = np.arange(0.0, t_end_ns, 5.0)

    tick_ce = sample_signal(find_signal(vcd, "tick_ce"), t_ns)
    kick = sample_signal(find_signal(vcd, "wdt_kick"), t_ns)
    age = sample_signal(find_signal(vcd, "heartbeat_age"), t_ns)
    expired = sample_signal(find_signal(vcd, "wdt_expired_live"), t_ns)
    state = sample_signal(find_signal(vcd, "safety_state_o"), t_ns)
    ovr = sample_signal(find_signal(vcd, "override_active_o"), t_ns)
    eff_duty = sample_signal(find_signal(vcd, "eff_duty_o"), t_ns)

    fig, axes = plt.subplots(5, 1, figsize=(11, 7.5), sharex=True)
    axes[0].step(t_ns, kick, where="post", color="#1f77b4", lw=1.4, label="wdt_kick strobe")
    axes[0].step(t_ns, tick_ce * 0.45, where="post", color="#7f7f7f", lw=0.9, alpha=0.7, label="tick_ce (x0.45)")
    axes[0].set_ylabel("Kick / CE")
    axes[0].set_ylim(-0.1, 1.25)
    axes[0].legend(loc="upper right", fontsize=8)
    axes[0].grid(True, alpha=0.25)

    axes[1].step(t_ns, age, where="post", color="#ff7f0e", lw=1.8, label="heartbeat_age [ticks]")
    axes[1].axhline(4.0, color="#d62728", ls="--", lw=1.1, label="WDT_TIMEOUT = 4")
    axes[1].set_ylabel("Age [ticks]")
    axes[1].set_ylim(-0.3, 4.8)
    axes[1].legend(loc="upper left", fontsize=8)
    axes[1].grid(True, alpha=0.25)

    axes[2].step(t_ns, expired, where="post", color="#d62728", lw=1.6, label="wdt_expired_live")
    axes[2].set_ylabel("Expired")
    axes[2].set_ylim(-0.1, 1.25)
    axes[2].legend(loc="upper right", fontsize=8)
    axes[2].grid(True, alpha=0.25)

    axes[3].step(t_ns, state, where="post", color="#9467bd", lw=1.8, label="safety_state_o (0:INIT,1:NORM,2:WARN,3:FAIL_SAFE)")
    axes[3].step(t_ns, ovr * 3.0, where="post", color="#e377c2", ls=":", lw=1.3, label="override_active (x3)")
    axes[3].set_ylabel("FSM State")
    axes[3].set_yticks([0, 1, 2, 3])
    axes[3].set_yticklabels(["INIT", "NORM", "WARN", "FAIL"])
    axes[3].legend(loc="upper right", fontsize=8)
    axes[3].grid(True, alpha=0.25)

    axes[4].step(t_ns, eff_duty / 10.0, where="post", color="#2ca02c", lw=1.8, label="eff_duty_o [%]")
    axes[4].set_ylabel("Duty [%]")
    axes[4].set_xlabel("Verilator RTL Simulation Time [ns] (100 MHz clk_sys = 10 ns/cycle)")
    axes[4].set_ylim(-5, 110)
    axes[4].legend(loc="upper right", fontsize=8)
    axes[4].grid(True, alpha=0.25)

    fig.suptitle(
        f"E16: FPGA Watchdog Verification Waveform (Verilator RTL, WDT->FAIL_SAFE latency = "
        f"{metrics.get('wdt_trip_to_failsafe_cycles', '?')} clk cycles)",
        fontsize=12,
        fontweight="bold",
    )
    plt.tight_layout()
    fig.savefig(PLOT_DIR / "plot16_fpga_watchdog_waveform.png", dpi=180)
    plt.close(fig)


def plot_e17_pwm(metrics: dict) -> None:
    vcd = parse_vcd(WF_DIR / "e17_pwm.vcd", ["eff_duty_o", "override_active_o", "pwm_o"])
    t_end_ns = (vcd.times[-1] / 1000.0) if vcd.times else 40000.0
    t_ns = np.arange(0.0, t_end_ns, 10.0)

    eff_duty = sample_signal(find_signal(vcd, "eff_duty_o"), t_ns)
    ovr = sample_signal(find_signal(vcd, "override_active_o"), t_ns)
    pwm = sample_signal(find_signal(vcd, "pwm_o"), t_ns)

    fig, axes = plt.subplots(3, 1, figsize=(11, 6.8), sharex=False)
    axes[0].step(t_ns / 1000.0, eff_duty / 10.0, where="post", color="#1f77b4", lw=1.8, label="eff_duty_o [%]")
    axes[0].step(t_ns / 1000.0, ovr * 100.0, where="post", color="#d62728", ls="--", lw=1.4, label="override_active (x100)")
    axes[0].set_ylabel("Duty [%]")
    axes[0].set_xlabel("Simulation Time [us] (Four 1000-step PWM Frames: 0%, 25%, 65%, 100% Override)")
    axes[0].set_ylim(-5, 118)
    axes[0].legend(loc="center left", fontsize=8)
    axes[0].grid(True, alpha=0.25)

    # Full-range PWM envelope / pulses
    axes[1].step(t_ns / 1000.0, pwm, where="post", color="#2ca02c", lw=0.8, label="pwm_o full sweep")
    axes[1].set_ylabel("pwm_o")
    axes[1].set_xlabel("Simulation Time [us]")
    axes[1].set_ylim(-0.15, 1.2)
    axes[1].legend(loc="upper left", fontsize=8)
    axes[1].grid(True, alpha=0.25)

    # Zoomed transition around frame 2 (25%) -> frame 3 (65%) around t=19..24 us
    mask = (t_ns >= 9800.0) & (t_ns <= 23000.0)
    axes[2].step(t_ns[mask] / 1000.0, pwm[mask], where="post", color="#9467bd", lw=1.5, label="Zoom: 25% -> 65% PWM pulse transition")
    axes[2].set_ylabel("pwm_o (Zoom)")
    axes[2].set_xlabel("Zoomed Simulation Time [us]")
    axes[2].set_ylim(-0.15, 1.2)
    axes[2].legend(loc="upper right", fontsize=8)
    axes[2].grid(True, alpha=0.25)

    fig.suptitle(
        f"E17: FPGA 1000-Step PWM Waveform Verification (Verilator RTL: "
        f"0->{metrics.get('pwm_high_cycles_0pct', '?')}, "
        f"25%->{metrics.get('pwm_high_cycles_25pct', '?')}, "
        f"65%->{metrics.get('pwm_high_cycles_65pct', '?')}, "
        f"Safe->{metrics.get('pwm_high_cycles_override', '?')} high cycles)",
        fontsize=11.5,
        fontweight="bold",
    )
    plt.tight_layout()
    fig.savefig(PLOT_DIR / "plot17_fpga_pwm_waveform.png", dpi=180)
    plt.close(fig)


def plot_e18_safety_fsm(metrics: dict) -> None:
    vcd = parse_vcd(
        WF_DIR / "e18_safety_fsm.vcd",
        ["temp_q8_8", "temp_warn_live", "temp_crit_live", "safety_state_o", "fault_flags_o", "override_active_o", "eff_duty_o"],
    )
    t_end_ns = (vcd.times[-1] / 1000.0) if vcd.times else 1200.0
    t_ns = np.arange(0.0, t_end_ns, 5.0)

    raw_temp = sample_signal(find_signal(vcd, "temp_q8_8"), t_ns).astype(int)
    signed_temp = np.where(raw_temp >= 0x8000, raw_temp - 0x10000, raw_temp) / 256.0
    warn = sample_signal(find_signal(vcd, "temp_warn_live"), t_ns)
    crit = sample_signal(find_signal(vcd, "temp_crit_live"), t_ns)
    state = sample_signal(find_signal(vcd, "safety_state_o"), t_ns)
    flags = sample_signal(find_signal(vcd, "fault_flags_o"), t_ns)
    ovr = sample_signal(find_signal(vcd, "override_active_o"), t_ns)
    eff = sample_signal(find_signal(vcd, "eff_duty_o"), t_ns)

    fig, axes = plt.subplots(4, 1, figsize=(11, 7.2), sharex=True)
    axes[0].step(t_ns, signed_temp, where="post", color="#d62728", lw=1.8, label="TEMP_IN [degC] (Q8.8)")
    axes[0].axhline(45.0, color="#ff7f0e", ls="--", lw=1.0, label="Warn = 45 C")
    axes[0].axhline(55.0, color="#8b0000", ls="--", lw=1.0, label="Crit = 55 C")
    axes[0].set_ylabel("Temp [degC]")
    axes[0].set_ylim(-2, 64)
    axes[0].legend(loc="lower left", fontsize=8, ncol=3)
    axes[0].grid(True, alpha=0.25)

    axes[1].step(t_ns, warn, where="post", color="#ff7f0e", lw=1.4, label="temp_warn_live")
    axes[1].step(t_ns, crit * 0.85, where="post", color="#d62728", lw=1.5, label="temp_crit_live (x0.85)")
    axes[1].step(t_ns, (flags.astype(int) & 0x01) * 0.6, where="post", color="#9467bd", ls=":", lw=1.6, label="CRIT_OVERTEMP latch (bit0)")
    axes[1].set_ylabel("Flags")
    axes[1].set_ylim(-0.1, 1.32)
    axes[1].legend(loc="center left", fontsize=8)
    axes[1].grid(True, alpha=0.25)

    axes[2].step(t_ns, state, where="post", color="#1f77b4", lw=2.0, label="safety_state_o")
    axes[2].step(t_ns, ovr * 3.0, where="post", color="#e377c2", ls="--", lw=1.3, label="override_active_o (x3)")
    axes[2].set_ylabel("FSM State")
    axes[2].set_yticks([0, 1, 2, 3])
    axes[2].set_yticklabels(["INIT", "NORM", "WARN", "FAIL"])
    axes[2].legend(loc="upper right", fontsize=8)
    axes[2].grid(True, alpha=0.25)

    axes[3].step(t_ns, eff / 10.0, where="post", color="#2ca02c", lw=1.8, label="eff_duty_o [%]")
    axes[3].set_ylabel("Eff Duty [%]")
    axes[3].set_xlabel("Verilator RTL Simulation Time [ns] (100 MHz clk_sys = 10 ns/cycle)")
    axes[3].set_ylim(-5, 110)
    axes[3].legend(loc="upper right", fontsize=8)
    axes[3].grid(True, alpha=0.25)

    fig.suptitle(
        f"E18: FPGA Safety FSM Override & Recovery (Verilator RTL, crit->FAIL_SAFE = "
        f"{metrics.get('temp_crit_to_failsafe_cycles', '?')} cyc, "
        f"FAIL_SAFE->PWM = {metrics.get('failsafe_to_pwm_override_cycles', '?')} cyc)",
        fontsize=11.5,
        fontweight="bold",
    )
    plt.tight_layout()
    fig.savefig(PLOT_DIR / "plot18_fpga_safety_fsm_waveform.png", dpi=180)
    plt.close(fig)


def main() -> None:
    PLOT_DIR.mkdir(parents=True, exist_ok=True)
    metrics_path = RAW_DIR / "e16_e18_rtl_metrics.json"
    metrics = json.loads(metrics_path.read_text(encoding="utf-8")) if metrics_path.exists() else {}
    plot_e16_watchdog(metrics)
    plot_e17_pwm(metrics)
    plot_e18_safety_fsm(metrics)
    print("Generated Plots 16, 17, 18 in", PLOT_DIR)


if __name__ == "__main__":
    main()
