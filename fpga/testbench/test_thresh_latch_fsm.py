"""Cocotb directed, boundary, and seeded-random tests for threshold_comparator, fault_latch, and safety_fsm."""

from __future__ import annotations

import random
import sys
from pathlib import Path

import cocotb
from cocotb.triggers import ReadOnly, RisingEdge, Timer

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "reference_models"))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from safety_golden import FaultLatchModel, SafetyFsmModel, eval_threshold_comparator
from tb_helpers import sig_uint, start_clock, wait_ns


@cocotb.test()
async def test_threshold_comparator_boundaries_and_random(dut):
    """Verify Q8.8 warning/critical boundaries, signed negatives, 0x8000 sentinel, and seeded random values."""
    cases = [
        # (temp_q8_8, warn, crit, min_v, max_v, sensor_valid)
        (0x1900, 0x2D00, 0x3700, 0xEC00, 0x7800, 1),  # 25.0C normal
        (0x2CFF, 0x2D00, 0x3700, 0xEC00, 0x7800, 1),  # 44.996C just below warn
        (0x2D00, 0x2D00, 0x3700, 0xEC00, 0x7800, 1),  # 45.000C exact warn
        (0x36FF, 0x2D00, 0x3700, 0xEC00, 0x7800, 1),  # 54.996C just below crit
        (0x3700, 0x2D00, 0x3700, 0xEC00, 0x7800, 1),  # 55.000C exact crit (implies warn+crit)
        (0xF600, 0x2D00, 0x3700, 0xEC00, 0x7800, 1),  # -10.0C valid signed negative
        (0xEC00, 0x2D00, 0x3700, 0xEC00, 0x7800, 1),  # -20.0C min valid boundary
        (0xEBFF, 0x2D00, 0x3700, 0xEC00, 0x7800, 1),  # -20.004C out of range -> invalid
        (0x7800, 0x2D00, 0x3700, 0xEC00, 0x7800, 1),  # +120.0C max valid boundary
        (0x7801, 0x2D00, 0x3700, 0xEC00, 0x7800, 1),  # +120.004C out of range -> invalid
        (0x8000, 0x2D00, 0x3700, 0xEC00, 0x7800, 1),  # Sentinel invalid
        (0x2D00, 0x2D00, 0x3700, 0xEC00, 0x7800, 0),  # sensor_valid=0 overrides valid reading
    ]

    rng = random.Random(2026)
    for _ in range(250):
        cases.append((
            rng.randint(0, 0xFFFF),
            0x2D00,
            0x3700,
            0xEC00,
            0x7800,
            1 if rng.random() > 0.1 else 0,
        ))

    for temp, warn, crit, vmin, vmax, valid in cases:
        dut.temp_q8_8_i.value = temp
        dut.warn_thresh_i.value = warn
        dut.crit_thresh_i.value = crit
        dut.min_valid_i.value = vmin
        dut.max_valid_i.value = vmax
        dut.sensor_valid_i.value = valid
        await Timer(1, unit="ns") if "unit" in Timer.__init__.__code__.co_varnames else await Timer(1, units="ns")

        exp_inv, exp_warn, exp_crit = eval_threshold_comparator(temp, warn, crit, vmin, vmax, bool(valid))
        assert sig_uint(dut.sensor_invalid_o) == int(exp_inv)
        assert sig_uint(dut.temp_warn_o) == int(exp_warn)
        assert sig_uint(dut.temp_crit_o) == int(exp_crit)


@cocotb.test()
async def test_fault_latch_sticky_w1c_and_clear_all(dut):
    """Verify sticky latching, clear-all retention of persistent live faults, and W1C semantics."""
    cocotb.start_soon(start_clock(dut.clk_sys, 10).start())
    model = FaultLatchModel()

    async def apply_step(rst_n: int, live: int, clear_all: int, w1c: int):
        dut.rst_n_sync.value = rst_n
        dut.live_faults_i.value = live
        dut.clear_all_i.value = clear_all
        dut.w1c_mask_i.value = w1c
        await RisingEdge(dut.clk_sys)
        await wait_ns(1)
        model.step(bool(rst_n), live, bool(clear_all), w1c)
        assert sig_uint(dut.latched_faults_o) == model.latched_faults

    await apply_step(0, 0, 0, 0)
    await apply_step(1, 0b0000101, 0, 0)  # bit0 + bit2 latched
    await apply_step(1, 0b0000000, 0, 0)  # must stay latched!
    assert model.latched_faults == 0b0000101

    # Clear bit2 via W1C while bit0 remains 0 live -> only bit0 left
    await apply_step(1, 0b0000000, 0, 0b0000100)
    assert model.latched_faults == 0b0000001

    # clear_all retains active live fault bit1
    await apply_step(1, 0b0000010, 1, 0)
    assert model.latched_faults == 0b0000010

    # Random sequence
    rng = random.Random(20261212)
    for _ in range(200):
        await apply_step(
            1 if rng.random() > 0.05 else 0,
            rng.randint(0, 0x7F) if rng.random() < 0.25 else 0,
            1 if rng.random() < 0.1 else 0,
            rng.randint(0, 0x7F) if rng.random() < 0.2 else 0,
        )


@cocotb.test()
async def test_safety_fsm_priority_and_override(dut):
    """Verify state transitions, priority FAIL_SAFE > WARNING > NORMAL, and override counter."""
    cocotb.start_soon(start_clock(dut.clk_sys, 10).start())
    model = SafetyFsmModel(INIT_SETTLE_CYCLES=2, MAX_DUTY=1000)

    async def apply_step(rst_n: int, sup_en: int, soft_rst: int, crit: int, warn: int, req: int, safe: int):
        dut.rst_n_sync.value = rst_n
        dut.supervisor_en_i.value = sup_en
        dut.soft_reset_i.value = soft_rst
        dut.crit_fault_i.value = crit
        dut.temp_warn_i.value = warn
        dut.req_duty_i.value = req
        dut.safe_duty_i.value = safe
        await RisingEdge(dut.clk_sys)
        await wait_ns(1)
        model.step(bool(rst_n), bool(sup_en), bool(soft_rst), bool(crit), bool(warn))
        assert sig_uint(dut.safety_state_o) == model.state
        assert sig_uint(dut.override_active_o) == model.override_active
        assert sig_uint(dut.target_duty_o) == model.target_duty(req, safe)
        assert sig_uint(dut.override_count_o) == model.override_count

    for _ in range(2):
        await apply_step(0, 1, 0, 0, 0, 300, 1000)

    # INITIALIZE holds for INIT_SETTLE_CYCLES=2 -> NORMAL on settle
    for _ in range(3):
        await apply_step(1, 1, 0, 0, 0, 300, 1000)
    assert model.state == 1 and model.override_active == 0

    # WARNING when warn=1 and crit=0
    await apply_step(1, 1, 0, 0, 1, 450, 1000)
    assert model.state == 2 and model.override_active == 0

    # Simultaneous warn=1 + crit=1 -> FAIL_SAFE overrides WARNING; override_count updates 1 cycle later
    await apply_step(1, 1, 0, 1, 1, 450, 1000)
    assert model.state == 3 and model.override_active == 1
    await apply_step(1, 1, 0, 1, 1, 450, 1000)
    assert model.state == 3 and model.override_active == 1 and model.override_count == 1

    # Random stimulus vs SafetyFsmModel
    rng = random.Random(20261213)
    for _ in range(300):
        await apply_step(
            1 if rng.random() > 0.03 else 0,
            1 if rng.random() > 0.1 else 0,
            1 if rng.random() < 0.05 else 0,
            1 if rng.random() < 0.15 else 0,
            1 if rng.random() < 0.3 else 0,
            rng.randint(0, 1200),
            rng.choice([800, 1000, 1200]),
        )
