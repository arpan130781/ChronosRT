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

if [ -x "${BUILD_DIR}/experiments/cosimulation/chronos_exp_cosimulation" ]; then
    "${BUILD_DIR}/experiments/cosimulation/chronos_exp_cosimulation"
fi

if [ -x "${BUILD_DIR}/experiments/fault_tolerance/chronos_exp_faults" ]; then
    "${BUILD_DIR}/experiments/fault_tolerance/chronos_exp_faults"
fi

if [ -x "${BUILD_DIR}/devs/chronos_rt_cadmium_eval" ]; then
    "${BUILD_DIR}/devs/chronos_rt_cadmium_eval" \
        --output results/raw/e22_rt_cadmium_probe.json --duration 1.0
fi

if [ -x "${BUILD_DIR}/experiments/realtime/chronos_exp_realtime" ]; then
    "${BUILD_DIR}/experiments/realtime/chronos_exp_realtime" --output-dir results/raw
fi

if [ -x "${BUILD_DIR}/experiments/scalability/chronos_exp_scalability" ]; then
    "${BUILD_DIR}/experiments/scalability/chronos_exp_scalability" --output-dir results/raw
fi

if [ -x "${BUILD_DIR}/experiments/integrated/chronos_exp_integrated" ]; then
    "${BUILD_DIR}/experiments/integrated/chronos_exp_integrated" --output-dir results/raw
fi

if [ -f "third_party/oss-cad-suite/environment" ]; then
    # shellcheck disable=SC1091
    source "third_party/oss-cad-suite/environment"
fi

if command -v verilator >/dev/null 2>&1 && command -v yosys >/dev/null 2>&1 && command -v nextpnr-himbaechel >/dev/null 2>&1; then
    RTL_PYTHON="python3"
    if [ -x "third_party/oss-cad-suite/bin/tabbypy3" ]; then
        RTL_PYTHON="third_party/oss-cad-suite/bin/tabbypy3"
    elif [ -x "${PYTHON_BIN}" ]; then
        RTL_PYTHON="${PYTHON_BIN}"
    fi
    "${RTL_PYTHON}" fpga/testbench/run_rtl_tests.py
    bash fpga/synthesis/run_fpga_flow.sh
fi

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
    if [ -f "results/waveforms/e16_watchdog.vcd" ]; then
        "${PYTHON_BIN}" analysis/plotting/plot_phase5_fpga.py
    fi
    if [ -f "results/raw/e20_e21_cosim_summary.json" ]; then
        "${PYTHON_BIN}" analysis/plotting/plot_phase6_cosim.py
    fi
    if [ -f "results/raw/e07_e25_fault_summary.json" ]; then
        "${PYTHON_BIN}" analysis/plotting/plot_phase7_faults.py
    fi
    if [ -f "results/raw/e23_e24_scalability_summary.json" ]; then
        "${PYTHON_BIN}" analysis/plotting/plot_phase8_hpc.py
    fi
    if [ -f "results/raw/e26_e33_integrated_summary.json" ]; then
        "${PYTHON_BIN}" analysis/plotting/plot_phase9_integrated.py
        "${PYTHON_BIN}" analysis/python/generate_experiment_tables.py
    fi
    "${PYTHON_BIN}" -m pytest \
        tests/unit/test_phase1_outputs.py \
        tests/unit/test_phase2_outputs.py \
        tests/unit/test_phase4_outputs.py \
        tests/unit/test_phase5_outputs.py \
        tests/unit/test_phase6_outputs.py \
        tests/unit/test_phase7_outputs.py \
        tests/unit/test_phase8_outputs.py \
        tests/unit/test_phase9_outputs.py -v
else
    echo "[WARN] .venv not found; skipping Python plotting and schema checks."
fi
