"""Shared cocotb 1.x / 2.x compatible testbench utilities and SPI Mode-0 driver."""

from __future__ import annotations

import inspect
from cocotb.clock import Clock
from cocotb.triggers import ReadOnly, RisingEdge, Timer


def start_clock(clk_signal, period_ns: int = 10) -> Clock:
    """Create a Clock compatible with both cocotb 1.x (units=) and 2.x (unit=)."""
    sig = inspect.signature(Clock.__init__)
    if "unit" in sig.parameters:
        return Clock(clk_signal, period_ns, unit="ns")
    return Clock(clk_signal, period_ns, units="ns")


async def wait_ns(ns: int = 1):
    sig = inspect.signature(Timer.__init__)
    if "unit" in sig.parameters:
        await Timer(ns, unit="ns")
    else:
        await Timer(ns, units="ns")


async def sample_settled(clk_signal) -> None:
    """Await clock edge and advance 1 ns past delta cycles so outputs are settled and writes allowed."""
    await RisingEdge(clk_signal)
    await wait_ns(1)


def sig_uint(sig) -> int:
    """Read unsigned int from cocotb Signal value across 1.x and 2.x."""
    val = sig.value
    if hasattr(val, "to_unsigned"):
        return int(val.to_unsigned())
    return int(val)


def sig_sint(sig) -> int:
    """Read two's-complement signed int from cocotb Signal value across 1.x and 2.x."""
    val = sig.value
    if hasattr(val, "to_signed"):
        return int(val.to_signed())
    return int(val)


async def step_cycles(clk_signal, cycles: int = 1) -> None:
    for _ in range(cycles):
        await RisingEdge(clk_signal)


async def spi_transfer24(
    clk_sys,
    cs_n,
    sclk,
    mosi,
    miso,
    rw_write: bool,
    addr: int,
    wdata: int = 0,
    clk_div_half: int = 3,
) -> tuple[int, int]:
    """Perform a bit-level 24-bit SPI Mode-0 transaction oversampled on clk_sys.

    Returns (status_echo_byte, rdata_16bit).
    """
    frame = ((1 if rw_write else 0) << 23) | ((addr & 0x7F) << 16) | (wdata & 0xFFFF)

    cs_n.value = 1
    sclk.value = 0
    mosi.value = 0
    await step_cycles(clk_sys, clk_div_half)

    # Pull CS low and wait for 2-FF synchronizer + setup before first SCLK rising edge
    cs_n.value = 0
    await step_cycles(clk_sys, clk_div_half + 2)

    rx_word = 0
    for bit_idx in range(23, -1, -1):
        mosi.value = (frame >> bit_idx) & 0x1
        await step_cycles(clk_sys, clk_div_half)
        sclk.value = 1
        # Master samples MISO on SCLK rising edge
        await step_cycles(clk_sys, 1)
        miso_bit = sig_uint(miso) & 0x1
        rx_word = (rx_word << 1) | miso_bit
        await step_cycles(clk_sys, max(1, clk_div_half))
        sclk.value = 0
        await step_cycles(clk_sys, max(1, clk_div_half))

    cs_n.value = 1
    await step_cycles(clk_sys, clk_div_half + 2)
    status_echo = (rx_word >> 16) & 0xFF
    rdata = rx_word & 0xFFFF
    return status_echo, rdata
