"""Verification checks on machine-readable E09-E14 experiment outputs."""

import json
from pathlib import Path
import pandas as pd


RAW_DIR = Path("results/raw")
PLOTS_DIR = Path("results/plots")


def test_e09_e10_e11_network_outputs() -> None:
    e09 = json.loads((RAW_DIR / "e09_summary.json").read_text(encoding="utf-8"))
    assert e09["experiment_id"] == "E09"
    df9 = pd.read_csv(RAW_DIR / "e09_delay_sweep.csv")
    assert df9["iae_c_s"].iloc[-1] > df9["iae_c_s"].iloc[0]

    e10 = json.loads((RAW_DIR / "e10_summary.json").read_text(encoding="utf-8"))
    assert e10["experiment_id"] == "E10"
    df10 = pd.read_csv(RAW_DIR / "e10_packet_loss_sweep.csv")
    assert df10["iae_c_s"].iloc[-1] > df10["iae_c_s"].iloc[0]

    e11 = json.loads((RAW_DIR / "e11_summary.json").read_text(encoding="utf-8"))
    assert e11["experiment_id"] == "E11"
    assert e11["p99_latency_us"] >= e11["median_latency_us"]
    for bound in e11["davis_wcrt_bounds"]:
        assert bound["schedulable"] is True


def test_e12_e13_e14_scheduling_outputs_and_plots() -> None:
    e12 = json.loads((RAW_DIR / "e12_summary.json").read_text(encoding="utf-8"))
    assert e12["baseline_rms_misses"] == 0
    assert e12["harmonic_passes_ll_sufficient"] is False
    assert e12["harmonic_passes_exact_rta"] is True
    assert e12["harmonic_sim_misses"] == 0
    assert e12["pip_high_task_misses_none"] > 0
    assert e12["pip_high_task_misses_pip"] == 0

    e13 = json.loads((RAW_DIR / "e13_summary.json").read_text(encoding="utf-8"))
    assert e13["rms_misses_1200ms"] > 0
    assert e13["edf_misses_1200ms"] == 0

    df14 = pd.read_csv(RAW_DIR / "e14_overload_sweep.csv")
    # At scale=2.75 (~104.5% utilization), RMS protects SafetyMonitoring (0 misses) while EDF misses
    sub_hi = df14[df14["nominal_utilization"] > 1.02]
    rms_safety_hi = sub_hi[sub_hi["policy"] == "RMS"]["safety_task_miss_ratio"].max()
    edf_safety_hi = sub_hi[sub_hi["policy"] == "EDF"]["safety_task_miss_ratio"].max()
    assert rms_safety_hi == 0.0
    assert edf_safety_hi > 0.0

    for idx in range(9, 15):
        matches = list(PLOTS_DIR.glob(f"plot{idx:02d}_*.png"))
        assert len(matches) == 1
        assert matches[0].stat().st_size > 10_000
