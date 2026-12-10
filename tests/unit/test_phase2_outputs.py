"""Verification checks on machine-readable E03-E06 control experiment outputs."""

import json
from pathlib import Path
import pandas as pd


RAW_DIR = Path("results/raw")
PLOTS_DIR = Path("results/plots")


def test_e03_hysteresis_outputs() -> None:
    summary = json.loads((RAW_DIR / "e03_summary.json").read_text(encoding="utf-8"))
    assert summary["experiment_id"] == "E03"
    # Tighter hysteresis band must switch more often and achieve lower IAE
    assert summary["band_05_c"]["major_switches"] > summary["band_20_c"]["major_switches"]
    assert summary["band_05_c"]["iae_c_s"] < summary["band_20_c"]["iae_c_s"]


def test_e04_pi_tuning_and_antiwindup() -> None:
    summary = json.loads((RAW_DIR / "e04_summary.json").read_text(encoding="utf-8"))
    assert summary["experiment_id"] == "E04"
    assert summary["pi_nominal"]["steady_state_error_c"] < 0.02
    assert summary["pi_nominal"]["iae_c_s"] < summary["hysteresis_1c"]["iae_c_s"]
    # Anti-windup must reduce total IAE and undershoot/overshoot after overload
    assert summary["anti_windup_on"]["iae_c_s"] < summary["anti_windup_off"]["iae_c_s"]
    assert summary["anti_windup_on"]["min_temp_c"] >= summary["anti_windup_off"]["min_temp_c"]


def test_e05_disturbance_rejection() -> None:
    summary = json.loads((RAW_DIR / "e05_summary.json").read_text(encoding="utf-8"))
    assert summary["experiment_id"] == "E05"
    assert summary["pi_nominal"]["steady_state_error_c"] < 0.35
    assert summary["pi_aggressive"]["iae_c_s"] < summary["pi_nominal"]["iae_c_s"]


def test_e06_noise_and_all_plots() -> None:
    df = pd.read_csv(RAW_DIR / "e06_noise_sweep.csv")
    raw_07 = df[(df["sigma_c"] == 0.7) & (df["ema_alpha"] == 1.0)]["total_variation_u"].iloc[0]
    ema_07 = df[(df["sigma_c"] == 0.7) & (df["ema_alpha"] == 0.12)]["total_variation_u"].iloc[0]
    assert ema_07 < raw_07 * 0.25

    for idx in range(3, 9):
        matches = list(PLOTS_DIR.glob(f"plot0{idx}_*.png"))
        assert len(matches) == 1
        assert matches[0].stat().st_size > 10_000
