"""Cocotb tests for register_bank and spi_slave (including SPI Mode-0 framing through top)."""

from __future__ import annotations

import sys
from pathlib import Path

import cocotb
from cocotb.triggers import RisingEdge

sys.path.insert(0, str(Path(__file__).resolve().parent))
from tb_helpers import sig_uint, spi_transfer24, start_clock, step_cycles, wait_ns


@cocotb.test()
async def test_register_bank_directed_and_invalid_addr(dut):
    """Verify reset defaults, RW/RO/W1P magic-key gating, and invalid address 0xDEAD + BUS_ERR."""
    cocotb.start_soon(start_clock(dut.clk_sys, 10).start())

    dut.rst_n_sync.value = 0
    dut.wr_en_i.value = 0
    dut.rd_en_i.value = 0
    dut.addr_i.value = 0
    dut.wdata_i.value = 0
    dut.safety_state_i.value = 1
    dut.override_active_i.value = 0
    dut.temp_warn_live_i.value = 0
    dut.temp_crit_live_i.value = 0
    dut.sensor_invalid_live_i.value = 0
    dut.wdt_expired_live_i.value = 0
    dut.eff_duty_i.value = 420
    dut.latched_faults_i.value = 0x15
    dut.diag_wdt_cnt_i.value = 3
    dut.override_cnt_i.value = 2
    dut.heartbeat_age_i.value = 17
    await step_cycles(dut.clk_sys, 2)
    await wait_ns(1)

    assert sig_uint(dut.supervisor_en_o) == 1
    assert sig_uint(dut.wdt_en_o) == 1
    assert sig_uint(dut.dl_en_o) == 1
    assert sig_uint(dut.temp_q8_8_o) == 0x1900
    assert sig_uint(dut.warn_thresh_o) == 0x2D00
    assert sig_uint(dut.crit_thresh_o) == 0x3700
    assert sig_uint(dut.safe_duty_o) == 1000

    dut.rst_n_sync.value = 1
    await RisingEdge(dut.clk_sys)

    # Read ID_VERSION (0x3C)
    dut.addr_i.value = 0x3C
    dut.rd_en_i.value = 1
    await RisingEdge(dut.clk_sys)
    await wait_ns(1)
    assert sig_uint(dut.rdata_o) == 0x4301
    assert sig_uint(dut.bus_err_pulse_o) == 0
    dut.rd_en_i.value = 0

    # CMD_CTRL without 0xA5 magic key must NOT strobe wdt_kick_o
    dut.addr_i.value = 0x04
    dut.wdata_i.value = 0x001F
    dut.wr_en_i.value = 1
    await RisingEdge(dut.clk_sys)
    dut.wr_en_i.value = 0
    await RisingEdge(dut.clk_sys)
    await wait_ns(1)
    assert sig_uint(dut.wdt_kick_o) == 0
    assert sig_uint(dut.soft_reset_o) == 0

    # Set magic key CTRL_REG = 0xA507, then send wdt_kick (bit 0)
    dut.addr_i.value = 0x00
    dut.wdata_i.value = 0xA507
    dut.wr_en_i.value = 1
    await RisingEdge(dut.clk_sys)
    dut.addr_i.value = 0x04
    dut.wdata_i.value = 0x0001
    await RisingEdge(dut.clk_sys)
    dut.wr_en_i.value = 0
    await wait_ns(1)
    assert sig_uint(dut.wdt_kick_o) == 1
    await RisingEdge(dut.clk_sys)
    await wait_ns(1)
    assert sig_uint(dut.wdt_kick_o) == 0  # single-cycle pulse!

    # Repeated writes to REQ_DUTY
    for val in (100, 500, 777):
        dut.addr_i.value = 0x0C
        dut.wdata_i.value = val
        dut.wr_en_i.value = 1
        await RisingEdge(dut.clk_sys)
    dut.wr_en_i.value = 0
    dut.rd_en_i.value = 1
    await RisingEdge(dut.clk_sys)
    await wait_ns(1)
    assert sig_uint(dut.rdata_o) == 777
    dut.rd_en_i.value = 0

    # Writes to RO register (ID_VERSION 0x3C) ignored without bus_err
    dut.addr_i.value = 0x3C
    dut.wdata_i.value = 0x1234
    dut.wr_en_i.value = 1
    await RisingEdge(dut.clk_sys)
    dut.wr_en_i.value = 0
    dut.rd_en_i.value = 1
    await RisingEdge(dut.clk_sys)
    await wait_ns(1)
    assert sig_uint(dut.rdata_o) == 0x4301
    assert sig_uint(dut.bus_err_pulse_o) == 0
    dut.rd_en_i.value = 0

    # Invalid address read -> 0xDEAD and bus_err_pulse_o == 1
    dut.addr_i.value = 0x44
    dut.rd_en_i.value = 1
    await RisingEdge(dut.clk_sys)
    dut.rd_en_i.value = 0
    await wait_ns(1)
    assert sig_uint(dut.rdata_o) == 0xDEAD
    assert sig_uint(dut.bus_err_pulse_o) == 1

    # Invalid address write -> bus_err_pulse_o == 1 and bus_err_cnt == 2
    dut.addr_i.value = 0x7E
    dut.wdata_i.value = 0xBEEF
    dut.wr_en_i.value = 1
    await RisingEdge(dut.clk_sys)
    dut.wr_en_i.value = 0
    await wait_ns(1)
    assert sig_uint(dut.bus_err_pulse_o) == 1
    dut.addr_i.value = 0x34
    dut.rd_en_i.value = 1
    await RisingEdge(dut.clk_sys)
    dut.rd_en_i.value = 0
    await wait_ns(1)
    assert (sig_uint(dut.rdata_o) & 0xFF) == 2


@cocotb.test()
async def test_spi_mode0_transactions_and_abort_recovery(dut):
    """Verify bit-level SPI Mode-0 reads/writes, invalid address response, and aborted frame recovery on top."""
    cocotb.start_soon(start_clock(dut.clk_sys, 10).start())

    dut.rst_n_async.value = 0
    dut.spi_cs_n_i.value = 1
    dut.spi_sclk_i.value = 0
    dut.spi_mosi_i.value = 0
    if hasattr(dut, "mmio_wr_en_i"):
        dut.mmio_wr_en_i.value = 0
        dut.mmio_rd_en_i.value = 0
        dut.mmio_addr_i.value = 0
        dut.mmio_wdata_i.value = 0
    await step_cycles(dut.clk_sys, 5)
    dut.rst_n_async.value = 1
    await step_cycles(dut.clk_sys, 8)

    # Read ID_VERSION via SPI
    echo, val = await spi_transfer24(dut.clk_sys, dut.spi_cs_n_i, dut.spi_sclk_i, dut.spi_mosi_i, dut.spi_miso_o, False, 0x3C)
    assert (echo & 0xF0) == 0xA0
    assert val == 0x4301

    # Repeated SPI writes & readback on REQ_DUTY (0x0C) and WARN_THRESH (0x14)
    await spi_transfer24(dut.clk_sys, dut.spi_cs_n_i, dut.spi_sclk_i, dut.spi_mosi_i, dut.spi_miso_o, True, 0x0C, 333)
    await spi_transfer24(dut.clk_sys, dut.spi_cs_n_i, dut.spi_sclk_i, dut.spi_mosi_i, dut.spi_miso_o, True, 0x0C, 650)
    _, req_rb = await spi_transfer24(dut.clk_sys, dut.spi_cs_n_i, dut.spi_sclk_i, dut.spi_mosi_i, dut.spi_miso_o, False, 0x0C)
    assert req_rb == 650

    # Aborted partial SPI frame (CS raised after 6 SCLK pulses) must NOT corrupt next transaction
    dut.spi_cs_n_i.value = 0
    await step_cycles(dut.clk_sys, 4)
    for _ in range(6):
        dut.spi_mosi_i.value = 1
        await step_cycles(dut.clk_sys, 4)
        dut.spi_sclk_i.value = 1
        await step_cycles(dut.clk_sys, 4)
        dut.spi_sclk_i.value = 0
        await step_cycles(dut.clk_sys, 4)
    dut.spi_cs_n_i.value = 1
    await step_cycles(dut.clk_sys, 6)

    # Clean transaction immediately succeeds
    _, id_rb = await spi_transfer24(dut.clk_sys, dut.spi_cs_n_i, dut.spi_sclk_i, dut.spi_mosi_i, dut.spi_miso_o, False, 0x3C)
    assert id_rb == 0x4301

    # Invalid address over SPI returns 0xDEAD and sets BUS_ERR flag (bit 6)
    _, inv_rb = await spi_transfer24(dut.clk_sys, dut.spi_cs_n_i, dut.spi_sclk_i, dut.spi_mosi_i, dut.spi_miso_o, False, 0x55)
    assert inv_rb == 0xDEAD
    _, flags = await spi_transfer24(dut.clk_sys, dut.spi_cs_n_i, dut.spi_sclk_i, dut.spi_mosi_i, dut.spi_miso_o, False, 0x2C)
    assert (flags & (1 << 6)) != 0
