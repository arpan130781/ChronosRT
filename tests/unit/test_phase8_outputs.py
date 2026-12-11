"""Phase 8 validation tests for E22 wall-clock pacing, E23-E24 scalability, and Plots 21-24 + 26."""

from __future__ import annotations

import json
import os
from pathlib import Path

import pandas as pd

ROOT = Path(__file__).resolve().parents[2]
RAW = ROOT / "results" / "raw"
PLOTS = ROOT / "results" / "plots"


def test_e22_wall_clock_metrics() -> None:
    data = json.loads((RAW / "e22_wall_clock_summary.json").read_text(encoding="utf-8"))
    runs = {r["scenario"]: r for r in data["runs"]}
    assert 0.85 <= runs["paced_1x"]["real_time_factor"] <= 1.15
    assert 1.60 <= runs["paced_2x"]["real_time_factor"] <= 2.30
    assert 5.00 <= runs["paced_10x"]["real_time_factor"] <= 11.50
    assert runs["paced_1x_overload"]["real_time_factor"] < 0.90
    assert runs["paced_1x_overload"]["overrun_count"] > 0
    assert "rt_cadmium_dev_rt_probe" in data
    assert data["rt_cadmium_dev_rt_probe"]["compiled_and_executed"] is True


def test_e23_and_e24_scalability_and_hpc() -> None:
    df23 = pd.read_csv(RAW / "e23_scalability.csv")
    summary_rows = df23[df23["mode"] == "summary_only"]
    assert set(summary_rows["model_count"].tolist()) == {1, 10, 100, 1000, 10000}
    assert (summary_rows["events_total"] > 0).all()

    data = json.loads((RAW / "e23_e24_scalability_summary.json").read_text(encoding="utf-8"))
    reps = {r["workers"]: r for r in data["e24_parallel_replications"]}
    assert set(reps.keys()) == {1, 2, 4, 8}
    assert all(r["speedup"] > 0.0 and r["efficiency"] <= 1.25 for r in reps.values())
    hw_cpus = os.cpu_count() or 1
    if hw_cpus >= 4:
        min_s4 = 2.0 if hw_cpus >= 8 else 1.4
        assert reps[4]["speedup"] > min_s4
    if hw_cpus >= 8:
        assert reps[8]["speedup"] > reps[2]["speedup"]


def test_phase8_plots_exist() -> None:
    expected = [
        "plot21_runtime_vs_model_count.png",
        "plot22_memory_vs_model_count.png",
        "plot23_parallel_speedup_vs_workers.png",
        "plot24_parallel_efficiency_vs_workers.png",
        "plot26_wall_clock_pacing_jitter.png",
    ]
    for name in expected:
        p = PLOTS / name
        assert p.exists(), f"Missing plot: {p}"
        assert p.stat().st_size > 20_000, f"Plot unexpectedly small: {p}"
