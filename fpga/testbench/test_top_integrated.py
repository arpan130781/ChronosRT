"""Integrated cocotb tests for chronos_top_tb (RTL top + safety_sva assertions + seeded random scoreboard)."""

from __future__ import annotations

import random
import sys
from pathlib import Path

import cocotb
from cocotb.triggers import RisingEdge

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "reference_models"))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from safety_golden import (
    DeadlineMonitorModel,
    FaultLatchModel,
    PwmModel,
    SafetyFsmModel,
    WatchdogModel,
    eval_threshold_comparator,
)
from tb_helpers import sig_uint, spi_transfer24, start_clock, step_cycles, wait_ns


async def mmio_write(dut, addr: int, data: int) -> None:
    dut.mmio_addr_i.value = addr
    dut.mmio_wdata_i.value = data
    dut.mmio_wr_en_i.value = 1
    await RisingEdge(dut.clk_sys)
    dut.mmio_wr_en_i.value = 0


async def mmio_read(dut, addr: int) -> int:
    dut.mmio_addr_i.value = addr
    dut.mmio_rd_en_i.value = 1
    await RisingEdge(dut.clk_sys)
    dut.mmio_rd_en_i.value = 0
    await wait_ns(1)
    return sig_uint(dut.mmio_rdata_o)


@cocotb.test()
async def test_top_fault_priority_simultaneous_and_recovery(dut):
    """Verify startup settle, warning, simultaneous WDT+overtemp override, persistent fault hold, and recovery."""
    cocotb.start_soon(start_clock(dut.clk_sys, 10).start())

    dut.rst_n_async.value = 0
    dut.spi_cs_n_i.value = 1
    dut.spi_sclk_i.value = 0
    dut.spi_mosi_i.value = 0
    dut.mmio_wr_en_i.value = 0
    dut.mmio_rd_en_i.value = 0
    dut.mmio_addr_i.value = 0
    dut.mmio_wdata_i.value = 0
    await step_cycles(dut.clk_sys, 5)
    dut.rst_n_async.value = 1

    # Wait through reset_sync (2) + INIT_SETTLE_CYCLES (2) -> ST_NORMAL
    await step_cycles(dut.clk_sys, 10)
    await wait_ns(1)
    assert sig_uint(dut.safety_state_o) == 1  # NORMAL
    assert sig_uint(dut.override_active_o) == 0

    # At TICK_CE_DIV=10, one 24-bit SPI frame takes ~24 ticks (> DEFAULT_WDT_TIMEOUT=8), so we
    # set WDT_TIMEOUT=100 ticks and clear any startup SPI watchdog trip before normal operation.
    await spi_transfer24(dut.clk_sys, dut.spi_cs_n_i, dut.spi_sclk_i, dut.spi_mosi_i, dut.spi_miso_o, True, 0x00, 0xA507)
    await spi_transfer24(dut.clk_sys, dut.spi_cs_n_i, dut.spi_sclk_i, dut.spi_mosi_i, dut.spi_miso_o, True, 0x20, 100)
    await spi_transfer24(dut.clk_sys, dut.spi_cs_n_i, dut.spi_sclk_i, dut.spi_mosi_i, dut.spi_miso_o, True, 0x04, 0x0001)  # kick
    await spi_transfer24(dut.clk_sys, dut.spi_cs_n_i, dut.spi_sclk_i, dut.spi_mosi_i, dut.spi_miso_o, True, 0x04, 0x0008)  # fault_clear
    await spi_transfer24(dut.clk_sys, dut.spi_cs_n_i, dut.spi_sclk_i, dut.spi_mosi_i, dut.spi_miso_o, True, 0x0C, 350)
    await wait_ns(1)
    assert sig_uint(dut.safety_state_o) == 1  # NORMAL
    assert sig_uint(dut.eff_duty_o) == 350

    # Set WARNING temperature (45.0C = 0x2D00) via MMIO -> enters WARNING without override
    await mmio_write(dut, 0x08, 0x2D00)
    await RisingEdge(dut.clk_sys)
    await wait_ns(1)
    assert sig_uint(dut.safety_state_o) == 2  # WARNING
    assert sig_uint(dut.override_active_o) == 0
    assert sig_uint(dut.eff_duty_o) == 350
    assert (sig_uint(dut.fault_flags_o) & (1 << 4)) != 0

    # Tighten WDT to 3 ticks and wait for BOTH WDT timeout AND set CRITICAL temperature (55.0C = 0x3700)
    await mmio_write(dut, 0x20, 3)
    await mmio_write(dut, 0x08, 0x3700)
    await step_cycles(dut.clk_sys, 50)
    await wait_ns(1)
    assert sig_uint(dut.safety_state_o) == 3  # FAIL_SAFE
    assert sig_uint(dut.override_active_o) == 1
    assert sig_uint(dut.eff_duty_o) == 1000
    assert sig_uint(dut.pwm_o) == 1
    flags = sig_uint(dut.fault_flags_o)
    assert (flags & (1 << 0)) != 0  # CRIT_OVERTEMP
    assert (flags & (1 << 2)) != 0  # WDT_TIMEOUT

    # Attempt fault_clear BEFORE clearing live faults -> FAIL_SAFE persists!
    await mmio_write(dut, 0x04, 0x0008)
    await step_cycles(dut.clk_sys, 3)
    await wait_ns(1)
    assert sig_uint(dut.safety_state_o) == 3

    # Clear root causes: cool to 25.0C, lengthen WDT + kick, then issue fault_clear
    await mmio_write(dut, 0x08, 0x1900)
    await mmio_write(dut, 0x20, 50)
    await mmio_write(dut, 0x04, 0x0001)  # kick WDT
    await RisingEdge(dut.clk_sys)
    await mmio_write(dut, 0x04, 0x0008)  # fault_clear
    await step_cycles(dut.clk_sys, 3)
    await wait_ns(1)
    assert sig_uint(dut.safety_state_o) == 1  # Recovered cleanly to NORMAL!
    assert sig_uint(dut.override_active_o) == 0
    assert sig_uint(dut.eff_duty_o) == 350


@cocotb.test()
async def test_top_seeded_random_regression_with_sva(dut):
    """Run 600-cycle seeded random MMIO regression on top+safety_sva with exact coupled scoreboard."""
    cocotb.start_soon(start_clock(dut.clk_sys, 10).start())

    dut.rst_n_async.value = 0
    dut.spi_cs_n_i.value = 1
    dut.spi_sclk_i.value = 0
    dut.spi_mosi_i.value = 0
    dut.mmio_wr_en_i.value = 0
    dut.mmio_rd_en_i.value = 0
    dut.mmio_addr_i.value = 0
    dut.mmio_wdata_i.value = 0
    await step_cycles(dut.clk_sys, 4)

    # Track exact coupled top state starting from reset
    wdt = WatchdogModel()
    dl = DeadlineMonitorModel()
    latch = FaultLatchModel()
    fsm = SafetyFsmModel(INIT_SETTLE_CYCLES=2, MAX_DUTY=1000)
    pwm = PwmModel(PERIOD_STEPS=1000)

    # Register bank mirrored state
    ctrl_reg = 0x0007
    temp_in = 0x1900
    req_duty = 0
    safe_duty = 1000
    warn_thresh = 0x2D00
    crit_thresh = 0x3700
    wdt_timeout = 8
    dl_limit = 4
    wdt_kick_q = False
    task_start_q = False
    task_done_q = False
    task_job_id_q = 0
    fault_clear_q = False
    soft_reset_q = False
    w1c_mask_q = 0
    bus_err_q = False
    bus_err_cnt = 0

    VALID_ADDRS = {0x00, 0x04, 0x08, 0x0C, 0x10, 0x14, 0x18, 0x1C, 0x20, 0x24, 0x28, 0x2C, 0x30, 0x34, 0x38, 0x3C}

    async def cycle_and_check(wr_en: int, rd_en: int, addr: int, wdata: int, rst_async: int, rst_sync: bool):
        nonlocal ctrl_reg, temp_in, req_duty, safe_duty, warn_thresh, crit_thresh, wdt_timeout, dl_limit
        nonlocal wdt_kick_q, task_start_q, task_done_q, task_job_id_q, fault_clear_q, soft_reset_q, w1c_mask_q, bus_err_q, bus_err_cnt

        dut.rst_n_async.value = rst_async
        dut.mmio_wr_en_i.value = wr_en
        dut.mmio_rd_en_i.value = rd_en
        dut.mmio_addr_i.value = addr
        dut.mmio_wdata_i.value = wdata

        cur_tick_ce = bool(sig_uint(dut.tick_ce_o))
        await RisingEdge(dut.clk_sys)

        # Compute pre-edge combinational wires seen at rising edge
        sup_en = bool(ctrl_reg & 0x1)
        wdt_en = bool(ctrl_reg & 0x2)
        dl_en = bool(ctrl_reg & 0x4)
        sw_fault = bool(ctrl_reg & 0x8)
        sensor_inv, temp_warn, temp_crit = eval_threshold_comparator(temp_in, warn_thresh, crit_thresh)
        live_faults = (
            ((1 if bus_err_q else 0) << 6)
            | ((1 if sw_fault else 0) << 5)
            | ((1 if temp_warn else 0) << 4)
            | ((1 if dl.dl_miss else 0) << 3)
            | ((1 if wdt.wdt_expired else 0) << 2)
            | ((1 if sensor_inv else 0) << 1)
            | (1 if temp_crit else 0)
        )
        crit_latched = bool((latch.latched_faults & 0x2F) != 0)
        fsm_target_duty = fsm.target_duty(req_duty, safe_duty)
        fsm_ovr = bool(fsm.override_active)

        # Step submodules concurrently using pre-edge values
        pwm.step(rst_sync, True, True, fsm_target_duty, fsm_ovr, safe_duty)
        fsm.step(rst_sync, sup_en, soft_reset_q, crit_latched, temp_warn)
        latch.step(rst_sync, live_faults, fault_clear_q or soft_reset_q, w1c_mask_q, width=7)
        wdt.step(rst_sync, wdt_en and sup_en, cur_tick_ce, wdt_kick_q or soft_reset_q, wdt_timeout)
        dl.step(rst_sync, dl_en and sup_en and (not soft_reset_q), cur_tick_ce, task_start_q, task_done_q, dl_limit, task_job_id_q)

        # Update register_bank registered outputs on this rising edge
        if not rst_sync:
            ctrl_reg, temp_in, req_duty, safe_duty = 0x0007, 0x1900, 0, 1000
            warn_thresh, crit_thresh, wdt_timeout, dl_limit = 0x2D00, 0x3700, 8, 4
            wdt_kick_q = task_start_q = task_done_q = fault_clear_q = soft_reset_q = bus_err_q = False
            task_job_id_q = 0
            w1c_mask_q = bus_err_cnt = 0
        else:
            wdt_kick_q = task_start_q = task_done_q = fault_clear_q = soft_reset_q = bus_err_q = False
            task_job_id_q = 0
            w1c_mask_q = 0
            if rd_en and addr not in VALID_ADDRS:
                bus_err_q = True
                if bus_err_cnt != 0xFF:
                    bus_err_cnt += 1
            if wr_en:
                if addr == 0x00:
                    ctrl_reg = wdata & 0xFFFF
                elif addr == 0x04 and ((ctrl_reg >> 8) & 0xFF) == 0xA5:
                    wdt_kick_q = bool(wdata & 0x1)
                    task_start_q = bool(wdata & 0x2)
                    task_done_q = bool(wdata & 0x4)
                    fault_clear_q = bool(wdata & 0x8)
                    soft_reset_q = bool(wdata & 0x10)
                    task_job_id_q = (wdata >> 8) & 0xFF
                elif addr == 0x08:
                    temp_in = wdata & 0xFFFF
                elif addr == 0x0C:
                    req_duty = wdata & 0xFFFF
                elif addr == 0x14:
                    warn_thresh = wdata & 0xFFFF
                elif addr == 0x18:
                    crit_thresh = wdata & 0xFFFF
                elif addr == 0x1C:
                    safe_duty = wdata & 0xFFFF
                elif addr == 0x20:
                    wdt_timeout = wdata & 0xFFFF
                elif addr == 0x24:
                    dl_limit = wdata & 0xFFFF
                elif addr == 0x2C:
                    w1c_mask_q = wdata & 0x7F
                elif addr not in VALID_ADDRS:
                    bus_err_q = True
                    if bus_err_cnt != 0xFF:
                        bus_err_cnt += 1

        await wait_ns(1)
        assert sig_uint(dut.safety_state_o) == fsm.state
        assert sig_uint(dut.override_active_o) == fsm.override_active
        assert sig_uint(dut.fault_flags_o) == latch.latched_faults
        assert sig_uint(dut.eff_duty_o) == fsm.target_duty(req_duty, safe_duty)
        assert sig_uint(dut.pwm_o) == pwm.pwm_o

    # Wait 2 clocks for 2-FF reset_sync release (during both clocks rst_n_sync == 0)
    await cycle_and_check(0, 0, 0, 0, 1, False)
    await cycle_and_check(0, 0, 0, 0, 1, False)

    # Now synchronous logic is active
    await cycle_and_check(1, 0, 0x00, 0xA507, 1, True)
    await cycle_and_check(1, 0, 0x20, 6, 1, True)
    await cycle_and_check(1, 0, 0x0C, 400, 1, True)

    rng = random.Random(20261214)
    for _ in range(600):
        op = rng.random()
        if op < 0.14:
            await cycle_and_check(1, 0, 0x08, rng.choice([0x1900, 0x2D00, 0x3700, 0x8000, 0xF600]), 1, True)
        elif op < 0.28:
            await cycle_and_check(1, 0, 0x0C, rng.randint(0, 1100), 1, True)
        elif op < 0.44:
            jid = rng.randint(0, 3) << 8
            await cycle_and_check(1, 0, 0x04, jid | rng.choice([0x0001, 0x0002, 0x0004, 0x0008, 0x0010]), 1, True)
        elif op < 0.52:
            await cycle_and_check(1, 0, 0x00, rng.choice([0xA507, 0xA50F, 0xA503]), 1, True)
        elif op < 0.60:
            await cycle_and_check(1, 0, 0x2C, rng.randint(0, 0x7F), 1, True)
        elif op < 0.66:
            await cycle_and_check(0, 1, rng.choice([0x28, 0x3C, 0x55]), 0, 1, True)
        else:
            await cycle_and_check(0, 0, 0, 0, 1, True)
