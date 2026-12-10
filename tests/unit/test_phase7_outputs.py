"""Verification tests for Phase 7 Module K fault experiments (E07, E08, E15, E19, E25) and Plot 15."""

from __future__ import annotations

import json
from pathlib import Path

import pandas as pd

ROOT = Path(__file__).resolve().parent.parent.parent


def test_e07_e25_fault_summary_and_timelines() -> None:
    raw_dir = ROOT / "results" / "raw"
    summary_path = raw_dir / "e07_e25_fault_summary.json"
    assert summary_path.exists(), f"Missing {summary_path}"
    data = json.loads(summary_path.read_text(encoding="utf-8"))

    assert data["e07_passed"] is True
    assert data["e15_passed"] is True
    assert data["e15_wdt_detection_latency_s"] <= 0.30
    assert data["e19_passed"] is True
    assert data["e19_fault_count"] == 5
    assert data["e25_passed"] is True
    assert data["e25_deterministic_replay"] is True
    assert data["e25_rtl_vs_abstract_mismatches"] == 0
    assert data["e08_stale_override_detected"] is True
    # E08a frozen register must expose higher thermal excursion than stale-protected E08b
    assert data["e08_frozen_max_true_temp_c"] > data["e08_stale_max_true_temp_c"]

    tl19 = pd.read_csv(raw_dir / "e19_timeline.csv")
    assert len(tl19) == 5
    assert bool((tl19["expectation_met"] == 1).all())

    tl25 = pd.read_csv(raw_dir / "e25_timeline.csv")
    assert len(tl25) == 5
    assert bool((tl25["expectation_met"] == 1).all())


def test_plot15_exists() -> None:
    p = ROOT / "results" / "plots" / "plot15_fault_detection_override_timeline.png"
    assert p.exists() and p.stat().st_size > 20_000
