#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$ROOT_DIR"

if [[ -f "$ROOT_DIR/third_party/oss-cad-suite/environment" ]]; then
  # shellcheck disable=SC1091
  source "$ROOT_DIR/third_party/oss-cad-suite/environment"
elif [[ -d "$ROOT_DIR/third_party/oss-cad-suite/bin" ]]; then
  export PATH="$ROOT_DIR/third_party/oss-cad-suite/bin:$ROOT_DIR/third_party/oss-cad-suite/py3bin:$PATH"
fi

mkdir -p results/synthesis_reports

echo "[1/5] Verilator RTL Lint (-Wall)..."
verilator --lint-only -Wall --assert -Ifpga/rtl \
  fpga/rtl/reset_sync.sv \
  fpga/rtl/clock_enable.sv \
  fpga/rtl/counter.sv \
  fpga/rtl/pwm.sv \
  fpga/rtl/watchdog.sv \
  fpga/rtl/deadline_monitor.sv \
  fpga/rtl/threshold_comparator.sv \
  fpga/rtl/fault_latch.sv \
  fpga/rtl/safety_fsm.sv \
  fpga/rtl/spi_slave.sv \
  fpga/rtl/register_bank.sv \
  fpga/rtl/top.sv \
  --top-module top \
  2>&1 | tee results/synthesis_reports/verilator_lint.log

echo "[2/5] Yosys + slang Synthesis (Gowin GW1N-9C / Tang Nano 9K)..."
yosys -m slang -s fpga/synthesis/synth_tangnano9k.ys \
  2>&1 | tee results/synthesis_reports/yosys_synth.log

echo "[3/5] nextpnr-himbaechel Place & Route + Static Timing Analysis..."
nextpnr-himbaechel \
  --device GW1NR-LV9QN88PC6/I5 \
  --vopt family=GW1N-9C \
  --vopt cst=fpga/constraints/tangnano9k.cst \
  --freq 27 \
  --json results/synthesis_reports/top_tangnano9k.json \
  --write results/synthesis_reports/top_tangnano9k_pnr.json \
  --report results/synthesis_reports/top_tangnano9k_timing.json \
  2>&1 | tee results/synthesis_reports/nextpnr_pnr.log

echo "[4/5] gowin_pack Bitstream Generation..."
gowin_pack -d GW1N-9C \
  -o results/synthesis_reports/top_tangnano9k.fs \
  results/synthesis_reports/top_tangnano9k_pnr.json \
  2>&1 | tee results/synthesis_reports/gowin_pack.log

echo "[5/5] Summary of Tang Nano 9K synthesis & timing written to results/synthesis_reports/"
