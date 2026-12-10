#!/usr/bin/env python3
"""Automated RTL verification runner using cocotb + Verilator (--assert) + VCD generation."""

from __future__ import annotations

import inspect
import os
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent.parent
RTL_DIR = ROOT / "fpga" / "rtl"
TB_DIR = ROOT / "fpga" / "testbench"
ASSERT_DIR = ROOT / "fpga" / "assertions"
BUILD_ROOT = ROOT / "build" / "fpga_sim"


def ensure_oss_cad_path() -> None:
    oss_root = ROOT / "third_party" / "oss-cad-suite"
    oss_bin = oss_root / "bin"
    oss_py3 = oss_root / "py3bin"
    if oss_bin.exists():
        os.environ["PATH"] = f"{oss_bin}:{oss_py3}:{os.environ.get('PATH', '')}"
        oss_lib = oss_root / "lib"
        if oss_lib.exists():
            os.environ["DYLD_LIBRARY_PATH"] = f"{oss_lib}:{os.environ.get('DYLD_LIBRARY_PATH', '')}"
        verilator_root = oss_root / "share" / "verilator"
        if verilator_root.exists():
            os.environ.setdefault("VERILATOR_ROOT", str(verilator_root))


def get_runner():
    # Support both cocotb 1.9 (`cocotb.runner`) and cocotb 2.0 (`cocotb_tools.runner`)
    try:
        from cocotb_tools.runner import get_runner as _get_runner
    except ImportError:
        from cocotb.runner import get_runner as _get_runner
    return _get_runner("verilator")


def run_cocotb_suite() -> None:
    runner = get_runner()

    suites = [
        {
            "name": "pwm",
            "sources": [RTL_DIR / "pwm.sv"],
            "toplevel": "pwm",
            "test_module": "test_pwm_wdt_dl",
            "testcase": "test_pwm_boundaries_and_override",
            "defines": [],
        },
        {
            "name": "watchdog",
            "sources": [RTL_DIR / "watchdog.sv"],
            "toplevel": "watchdog",
            "test_module": "test_pwm_wdt_dl",
            "testcase": "test_watchdog_boundary_and_random_scoreboard",
            "defines": [],
        },
        {
            "name": "deadline_monitor",
            "sources": [RTL_DIR / "deadline_monitor.sv"],
            "toplevel": "deadline_monitor",
            "test_module": "test_pwm_wdt_dl",
            "testcase": "test_deadline_monitor_exact_boundaries",
            "defines": [],
        },
        {
            "name": "counter",
            "sources": [RTL_DIR / "counter.sv"],
            "toplevel": "counter",
            "test_module": "test_pwm_wdt_dl",
            "testcase": "test_counter_wrap_and_saturate",
            "defines": [],
        },
        {
            "name": "clock_enable",
            "sources": [RTL_DIR / "clock_enable.sv"],
            "toplevel": "clock_enable",
            "test_module": "test_pwm_wdt_dl",
            "testcase": "test_clock_enable_period",
            "defines": [],
            "parameters": {"DIV_COUNT": 10},
        },
        {
            "name": "reset_sync",
            "sources": [RTL_DIR / "reset_sync.sv"],
            "toplevel": "reset_sync",
            "test_module": "test_pwm_wdt_dl",
            "testcase": "test_reset_sync_async_assert_sync_deassert",
            "defines": [],
        },
        {
            "name": "threshold_comparator",
            "sources": [RTL_DIR / "threshold_comparator.sv"],
            "toplevel": "threshold_comparator",
            "test_module": "test_thresh_latch_fsm",
            "testcase": "test_threshold_comparator_boundaries_and_random",
            "defines": [],
        },
        {
            "name": "fault_latch",
            "sources": [RTL_DIR / "fault_latch.sv"],
            "toplevel": "fault_latch",
            "test_module": "test_thresh_latch_fsm",
            "testcase": "test_fault_latch_sticky_w1c_and_clear_all",
            "defines": [],
        },
        {
            "name": "safety_fsm",
            "sources": [RTL_DIR / "safety_fsm.sv"],
            "toplevel": "safety_fsm",
            "test_module": "test_thresh_latch_fsm",
            "testcase": "test_safety_fsm_priority_and_override",
            "defines": [],
        },
        {
            "name": "register_bank",
            "sources": [RTL_DIR / "register_bank.sv"],
            "toplevel": "register_bank",
            "test_module": "test_spi_regbank",
            "testcase": "test_register_bank_directed_and_invalid_addr",
            "defines": [],
        },
        {
            "name": "spi_top",
            "sources": sorted(RTL_DIR.glob("*.sv")),
            "toplevel": "top",
            "test_module": "test_spi_regbank",
            "testcase": "test_spi_mode0_transactions_and_abort_recovery",
            "defines": ["CHRONOS_COSIM"],
            "parameters": {"TICK_CE_DIV": 10},
        },
        {
            "name": "top_integrated_sva",
            "sources": [*sorted(RTL_DIR.glob("*.sv")), ASSERT_DIR / "safety_sva.sv", TB_DIR / "chronos_top_tb.sv"],
            "toplevel": "chronos_top_tb",
            "test_module": "test_top_integrated",
            "testcase": None,
            "defines": ["CHRONOS_COSIM"],
        },
    ]

    for suite in suites:
        bdir = BUILD_ROOT / suite["name"]
        bdir.mkdir(parents=True, exist_ok=True)
        print(f"\n=== Running cocotb suite: {suite['name']} ===")

        build_kwargs = {
            "sources": [str(s) for s in suite["sources"]],
            "hdl_toplevel": suite["toplevel"],
            "build_dir": str(bdir),
            "always": True,
            "build_args": ["--assert", "-Wall", "-Wno-DECLFILENAME"],
        }
        if suite.get("defines"):
            build_kwargs["defines"] = {d: "1" for d in suite["defines"]}
        if suite.get("parameters"):
            build_kwargs["parameters"] = suite["parameters"]

        # Filter to runner.build signature compatibility
        sig = inspect.signature(runner.build)
        if "hdl_toplevel" not in sig.parameters and "toplevel" in sig.parameters:
            build_kwargs["toplevel"] = build_kwargs.pop("hdl_toplevel")
        if "sources" not in sig.parameters and "verilog_sources" in sig.parameters:
            build_kwargs["verilog_sources"] = build_kwargs.pop("sources")

        runner.build(**build_kwargs)

        test_kwargs = {
            "hdl_toplevel": suite["toplevel"],
            "test_module": suite["test_module"],
            "build_dir": str(bdir),
            "extra_env": {"PYTHONPATH": str(TB_DIR)},
        }
        if suite.get("testcase"):
            test_kwargs["testcase"] = suite["testcase"]

        tsig = inspect.signature(runner.test)
        if "hdl_toplevel" not in tsig.parameters and "toplevel" in tsig.parameters:
            test_kwargs["toplevel"] = test_kwargs.pop("hdl_toplevel")

        runner.test(**test_kwargs)


def run_waveform_generator() -> None:
    print("\n=== Generating E16/E17/E18 VCD waveforms with Verilator --assert --trace ===")
    wdir = BUILD_ROOT / "waveforms_cpp"
    wdir.mkdir(parents=True, exist_ok=True)

    verilator = shutil.which("verilator")
    if not verilator:
        raise RuntimeError("verilator executable not found on PATH")

    rtl_files = [str(p) for p in sorted(RTL_DIR.glob("*.sv"))]
    cmd = [
        verilator,
        "--cc",
        "--exe",
        "--build",
        "--trace",
        "--assert",
        "-Wall",
        "-Wno-DECLFILENAME",
        "-DCHRONOS_COSIM",
        "-CFLAGS",
        "-std=c++17",
        f"-I{RTL_DIR}",
        "--top-module",
        "chronos_top_tb",
        "--Mdir",
        str(wdir),
        *rtl_files,
        str(ASSERT_DIR / "safety_sva.sv"),
        str(TB_DIR / "chronos_top_tb.sv"),
        str(TB_DIR / "gen_waveforms.cpp"),
        "-o",
        "gen_waveforms",
    ]
    subprocess.run(cmd, cwd=ROOT, check=True)
    subprocess.run([str(wdir / "gen_waveforms")], cwd=ROOT, check=True)


def main() -> int:
    ensure_oss_cad_path()
    os.chdir(ROOT)
    run_cocotb_suite()
    run_waveform_generator()
    print("\nAll RTL unit, integration, SVA, randomized scoreboard, and waveform tests PASSED.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
