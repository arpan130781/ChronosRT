#!/usr/bin/env bash
set -euo pipefail

PRESET="${1:-dev}"
BUILD_DIR="build/${PRESET}"
PYTHON_BIN=".venv/bin/python"

if [ ! -x "${BUILD_DIR}/experiments/thermal/chronos_exp_thermal" ] || \
   [ ! -x "${BUILD_DIR}/experiments/control/chronos_exp_control" ] || \
   [ ! -x "${BUILD_DIR}/experiments/scheduling/chronos_exp_scheduling" ] || \
   [ ! -x "${BUILD_DIR}/experiments/communication/chronos_exp_network" ]; then
    cmake --preset "${PRESET}"
    cmake --build --preset "${PRESET}"
fi

mkdir -p results/raw results/plots

"${BUILD_DIR}/experiments/thermal/chronos_exp_thermal" \
    --config configs/baseline/thermal_default.json \
    --output-dir results/raw

"${BUILD_DIR}/experiments/control/chronos_exp_control" \
    --output-dir results/raw

"${BUILD_DIR}/experiments/scheduling/chronos_exp_scheduling" \
    --output-dir results/raw

"${BUILD_DIR}/experiments/communication/chronos_exp_network" \
    --output-dir results/raw

if [ -x "${PYTHON_BIN}" ]; then
    "${PYTHON_BIN}" analysis/plotting/plot_phase1_thermal.py \
        --raw-dir results/raw \
        --plots-dir results/plots
    "${PYTHON_BIN}" analysis/plotting/plot_phase2_control.py \
        --raw-dir results/raw \
        --plots-dir results/plots
    "${PYTHON_BIN}" analysis/plotting/plot_phase4_rt_network.py \
        --raw-dir results/raw \
        --plots-dir results/plots
    "${PYTHON_BIN}" -m pytest \
        tests/unit/test_phase1_outputs.py \
        tests/unit/test_phase2_outputs.py \
        tests/unit/test_phase4_outputs.py -v
else
    echo "[WARN] .venv not found; skipping Python plotting and schema checks."
fi
