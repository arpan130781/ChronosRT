#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "${ROOT_DIR}"

PYTHON_BIN=".venv/bin/python"
if [ ! -x "${PYTHON_BIN}" ]; then
    echo "[ERROR] ${PYTHON_BIN} not found. Run setup instructions in docs/toolchain_compatibility.md." >&2
    exit 1
fi

mkdir -p results/plots results/processed

"${PYTHON_BIN}" analysis/plotting/plot_phase1_thermal.py --raw-dir results/raw --plots-dir results/plots
"${PYTHON_BIN}" analysis/plotting/plot_phase2_control.py --raw-dir results/raw --plots-dir results/plots
"${PYTHON_BIN}" analysis/plotting/plot_phase4_rt_network.py --raw-dir results/raw --plots-dir results/plots
[ -f "results/waveforms/e16_watchdog.vcd" ] && "${PYTHON_BIN}" analysis/plotting/plot_phase5_fpga.py
[ -f "results/raw/e20_e21_cosim_summary.json" ] && "${PYTHON_BIN}" analysis/plotting/plot_phase6_cosim.py
[ -f "results/raw/e07_e25_fault_summary.json" ] && "${PYTHON_BIN}" analysis/plotting/plot_phase7_faults.py
[ -f "results/raw/e23_e24_scalability_summary.json" ] && "${PYTHON_BIN}" analysis/plotting/plot_phase8_hpc.py
[ -f "results/raw/e26_e33_integrated_summary.json" ] && "${PYTHON_BIN}" analysis/plotting/plot_phase9_integrated.py
"${PYTHON_BIN}" analysis/python/generate_experiment_tables.py

"${PYTHON_BIN}" - <<'PY'
import json
from pathlib import Path

raw = Path("results/raw")
plots = Path("results/plots")
synth = Path("results/synthesis_reports")
summary = {
    "raw_json_files": sorted(p.name for p in raw.glob("*.json")),
    "raw_csv_files": sorted(p.name for p in raw.glob("*.csv")),
    "plot_files": sorted(p.name for p in plots.glob("*.png")),
    "synthesis_files": sorted(p.name for p in synth.iterdir() if p.is_file()),
}
Path("results/processed/artifact_index.json").write_text(
    json.dumps(summary, indent=2) + "\n", encoding="utf-8"
)
print(f"[OK] Indexed {len(summary['raw_json_files'])} JSON, {len(summary['raw_csv_files'])} CSV, {len(summary['plot_files'])} PNG plots.")
PY
