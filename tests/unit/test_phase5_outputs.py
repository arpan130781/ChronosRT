"""Verification tests for Phase 5 RTL metrics, VCD waveforms, synthesis/STA reports, and Plots 16-18."""

from __future__ import annotations

import json
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent.parent


def test_e16_e18_rtl_metrics_and_waveforms() -> None:
    metrics_path = ROOT / "results" / "raw" / "e16_e18_rtl_metrics.json"
    assert metrics_path.exists(), f"Missing {metrics_path}"
    data = json.loads(metrics_path.read_text(encoding="utf-8"))

    assert data["e16_passed"] is True
    assert data["e17_passed"] is True
    assert data["e18_passed"] is True

    assert data["pwm_high_cycles_0pct"] == 0
    assert data["pwm_high_cycles_25pct"] == 250
    assert data["pwm_high_cycles_65pct"] == 650
    assert data["pwm_high_cycles_override"] == 1000

    assert data["wdt_trip_to_failsafe_cycles"] >= 0
    assert data["temp_crit_to_failsafe_cycles"] >= 1
    assert data["failsafe_to_pwm_override_cycles"] >= 0

    for wf_name in ("e16_watchdog.vcd", "e17_pwm.vcd", "e18_safety_fsm.vcd"):
        wf_path = ROOT / "results" / "waveforms" / wf_name
        assert wf_path.exists() and wf_path.stat().st_size > 1024, f"Missing or empty waveform {wf_path}"


def test_phase5_plots_exist() -> None:
    for plot_name in (
        "plot16_fpga_watchdog_waveform.png",
        "plot17_fpga_pwm_waveform.png",
        "plot18_fpga_safety_fsm_waveform.png",
    ):
        plot_path = ROOT / "results" / "plots" / plot_name
        assert plot_path.exists() and plot_path.stat().st_size > 20_000, f"Missing or small plot {plot_path}"


def test_tangnano9k_synthesis_and_timing_report() -> None:
    rep_dir = ROOT / "results" / "synthesis_reports"
    timing_path = rep_dir / "top_tangnano9k_timing.json"
    bitstream_path = rep_dir / "top_tangnano9k.fs"
    pnr_log_path = rep_dir / "nextpnr_pnr.log"

    assert timing_path.exists(), f"Missing {timing_path}"
    assert bitstream_path.exists() and bitstream_path.stat().st_size > 1024, f"Missing bitstream {bitstream_path}"
    assert pnr_log_path.exists(), f"Missing {pnr_log_path}"

    report = json.loads(timing_path.read_text(encoding="utf-8"))
    fmax_dict = report.get("fmax", {})
    assert fmax_dict, f"Expected non-empty fmax entry in {timing_path}"
    # Confirm every constrained clock exceeds 27.0 MHz Tang Nano 9K onboard oscillator frequency
    for clk_name, clk_info in fmax_dict.items():
        achieved_mhz = float(clk_info.get("achieved", 0.0))
        assert achieved_mhz >= 27.0, f"Clock {clk_name} failed 27 MHz closure: {achieved_mhz} MHz"
