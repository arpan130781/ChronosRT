"""Verification tests for Phase 6 E20/E21 co-simulation outputs and Plots 19, 20, and 25."""

from __future__ import annotations

import json
from pathlib import Path

import pandas as pd

ROOT = Path(__file__).resolve().parent.parent.parent


def test_e20_e21_cosim_outputs() -> None:
    raw_dir = ROOT / "results" / "raw"
    summary_path = raw_dir / "e20_e21_cosim_summary.json"
    assert summary_path.exists(), f"Missing {summary_path}"
    summary = json.loads(summary_path.read_text(encoding="utf-8"))

    assert summary["e20_trace_steps"] == 60
    assert summary["e20_cycle_accurate_eq_ratio"] == 1.0
    assert summary["e20_cycle_accurate_mismatches"] == 0
    assert summary["e20_hybrid_eq_ratio"] == 1.0
    assert summary["e20_closed_loop_mismatches"] == 0
    # Causal Hybrid RTL bus completion (~12-20 us) produces O(4e-5 C) vs zero-delay Abstract DEVS.
    assert summary["e20_closed_loop_max_temp_diff_c"] < 1e-4
    assert summary["e20_cycle_accurate_max_alignment_err_ns"] <= 1000
    assert summary["e21_max_mmio_alignment_err_ns"] <= 1000

    df_align = pd.read_csv(raw_dir / "e21_timing_alignment.csv")
    assert len(df_align) == 25
    assert df_align["alignment_err_ns"].max() <= 1000

    df_bench = pd.read_csv(raw_dir / "e21_cosim_modes_benchmark.csv")
    assert len(df_bench) >= 14
    assert set(df_bench["mode"].unique()) == {
        "Abstract DEVS",
        "Hybrid RTL DEVS (100 kHz)",
        "Cycle-Accurate MMIO (25 MHz)",
        "Cycle-Accurate SPI Mode-0 (25 MHz)",
    }


def test_phase6_plots_exist() -> None:
    plots_dir = ROOT / "results" / "plots"
    for name in (
        "plot19_abstract_vs_rtl_comparison.png",
        "plot20_cosimulation_timing_alignment.png",
        "plot25_fidelity_vs_execution_cost.png",
    ):
        p = plots_dir / name
        assert p.exists() and p.stat().st_size > 20_000, f"Missing or small plot {p}"
