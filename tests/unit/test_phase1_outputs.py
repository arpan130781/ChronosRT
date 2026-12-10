"""Verification checks on machine-readable E01/E02 experiment outputs."""

import json
from pathlib import Path
import pandas as pd


RAW_DIR = Path("results/raw")
PLOTS_DIR = Path("results/plots")


def test_e01_analytical_validation_outputs() -> None:
    summary = json.loads((RAW_DIR / "e01_summary.json").read_text(encoding="utf-8"))
    assert summary["experiment_id"] == "E01"
    assert abs(summary["tau_th_s"] - 100.0) < 1e-9
    assert abs(summary["equilibrium_u0_c"] - 55.0) < 1e-9
    assert abs(summary["equilibrium_u1_c"] - 5.0) < 1e-9
    assert abs(summary["steady_state_u_for_setpoint"] - 0.4) < 1e-9

    errs = summary["dt_1s_errors_c"]
    assert errs["exact_step_max_err"] < 1e-11
    assert errs["rk4_max_err"] < 1e-8
    assert errs["forward_euler_max_err"] < 0.1

    conv = pd.read_csv(RAW_DIR / "e01_convergence.csv")
    rk4_01 = conv[(conv["method"] == "RK4") & (conv["dt_s"] == 0.1)]["max_abs_error_c"].iloc[0]
    rk4_10 = conv[(conv["method"] == "RK4") & (conv["dt_s"] == 10.0)]["max_abs_error_c"].iloc[0]
    assert rk4_01 < rk4_10 * 1e-6


def test_e02_open_loop_outputs_and_plots() -> None:
    summary = json.loads((RAW_DIR / "e02_summary.json").read_text(encoding="utf-8"))
    assert summary["experiment_id"] == "E02"
    assert 109.8 < summary["u0_analytical_warning_crossing_s"] < 110.0
    assert summary["u0_first_warning_sample_s"] == 110.0
    assert 54.8 < summary["u0_final_temp_c"] < 55.0
    assert summary["des_engine_events_dispatched"] == 603

    df = pd.read_csv(RAW_DIR / "e02_open_loop.csv")
    assert df["time_s"].is_monotonic_increasing
    assert len(df) == 601

    assert (PLOTS_DIR / "plot01_open_loop_thermal_response.png").stat().st_size > 10_000
    assert (PLOTS_DIR / "plot02_analytical_vs_simulated_thermal.png").stat().st_size > 10_000
