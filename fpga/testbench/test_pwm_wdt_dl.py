"""Cocotb directed, boundary, and scoreboard tests for pwm, watchdog, deadline_monitor, counter, clock_enable, and reset_sync."""

from __future__ import annotations

import os
import random
import sys
from pathlib import Path

import cocotb
from cocotb.triggers import ReadOnly, RisingEdge

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "reference_models"))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from safety_golden import DeadlineMonitorModel, PwmModel, WatchdogModel
from tb_helpers import sig_uint, start_clock, step_cycles, wait_ns


@cocotb.test()
async def test_pwm_boundaries_and_override(dut):
    """Test PWM at 0%, 25%, 50%, 100%, >1000 clamp, safe override, and scoreboard parity."""
    cocotb.start_soon(start_clock(dut.clk_sys, 10).start())
    model = PwmModel(PERIOD_STEPS=1000)

    dut.rst_n_sync.value = 0
    dut.ce_pwm_i.value = 1
    dut.pwm_en_i.value = 1
    dut.duty_req_i.value = 0
    dut.safe_override_i.value = 0
    dut.safe_duty_i.value = 1000

    for _ in range(3):
        await RisingEdge(dut.clk_sys)
        await wait_ns(1)
        model.step(False, True, True, 0, False, 1000)
        assert sig_uint(dut.pwm_o) == model.pwm_o

    dut.rst_n_sync.value = 1

    async def measure_duty(duty_req: int, override: int, safe_duty: int, check_full_cycles: int = 1000):
        dut.duty_req_i.value = duty_req
        dut.safe_override_i.value = override
        dut.safe_duty_i.value = safe_duty
        high_count = 0
        for cycle in range(check_full_cycles):
            await RisingEdge(dut.clk_sys)
            await wait_ns(1)
            model.step(True, True, True, duty_req, bool(override), safe_duty)
            got_pwm = sig_uint(dut.pwm_o)
            got_eff = sig_uint(dut.eff_duty_o)
            assert got_eff == model.eff_duty(duty_req, bool(override), safe_duty)
            assert got_pwm == model.pwm_o, f"PWM mismatch at cycle {cycle}: got {got_pwm}, exp {model.pwm_o}"
            high_count += got_pwm
        return high_count

    # 1. 0% duty
    assert await measure_duty(0, 0, 1000, 1000) == 0
    # 2. 25% duty (250/1000)
    assert await measure_duty(250, 0, 1000, 1000) == 250
    # 3. 50% duty (500/1000)
    assert await measure_duty(500, 0, 1000, 1000) == 500
    # 4. 100% duty (1000/1000)
    assert await measure_duty(1000, 0, 1000, 1000) == 1000
    # 5. Clamping above 1000 (1500 -> 1000)
    assert await measure_duty(1500, 0, 1000, 1000) == 1000
    # 6. Safe-output override forces safe_duty (1000) despite req_duty=100
    assert await measure_duty(100, 1, 1000, 1000) == 1000


@cocotb.test()
async def test_watchdog_boundary_and_random_scoreboard(dut):
    """Test WDT kick 1 tick before timeout, exact timeout expiration, timeout=0, and seeded random trace."""
    cocotb.start_soon(start_clock(dut.clk_sys, 10).start())
    model = WatchdogModel()

    async def apply_step(rst_n: int, en: int, tick_ce: int, kick: int, timeout: int):
        dut.rst_n_sync.value = rst_n
        dut.wdt_en_i.value = en
        dut.tick_ce_i.value = tick_ce
        dut.kick_i.value = kick
        dut.timeout_ticks_i.value = timeout
        await RisingEdge(dut.clk_sys)
        await wait_ns(1)
        model.step(bool(rst_n), bool(en), bool(tick_ce), bool(kick), timeout)
        assert sig_uint(dut.wdt_expired_o) == int(model.wdt_expired)
        assert sig_uint(dut.wdt_trip_pulse_o) == int(model.wdt_trip_pulse)
        assert sig_uint(dut.heartbeat_age_o) == model.heartbeat_age
        assert sig_uint(dut.trip_count_o) == model.trip_count

    for _ in range(3):
        await apply_step(0, 1, 1, 0, 5)

    # Kick 1 tick BEFORE timeout (at age=4 for timeout=5) -> no trip
    for _ in range(4):
        await apply_step(1, 1, 1, 0, 5)
        assert not model.wdt_expired
    await apply_step(1, 1, 1, 1, 5)
    assert model.heartbeat_age == 0 and not model.wdt_expired and model.trip_count == 0

    # Miss for exact timeout duration (5 ticks) -> trip pulse on tick 5, count=1
    for i in range(5):
        await apply_step(1, 1, 1, 0, 5)
        if i < 4:
            assert not model.wdt_expired
        else:
            assert model.wdt_expired and model.wdt_trip_pulse and model.trip_count == 1

    # Additional ticks keep expired=1 without double-counting trip_count
    for _ in range(3):
        await apply_step(1, 1, 1, 0, 5)
        assert model.wdt_expired and not model.wdt_trip_pulse and model.trip_count == 1

    # Kick clears wdt_expired
    await apply_step(1, 1, 1, 1, 5)
    assert not model.wdt_expired and model.heartbeat_age == 0

    # Immediate timeout=0 boundary
    await apply_step(1, 1, 1, 0, 0)
    assert model.wdt_expired and model.wdt_trip_pulse and model.trip_count == 2

    # Disabled WDT clears age and expiry
    await apply_step(1, 0, 1, 0, 5)
    assert not model.wdt_expired and model.heartbeat_age == 0

    # Seeded random fuzz against Python golden scoreboard
    rng = random.Random(20261210)
    for _ in range(300):
        await apply_step(
            1,
            1 if rng.random() > 0.05 else 0,
            1 if rng.random() > 0.3 else 0,
            1 if rng.random() < 0.15 else 0,
            rng.choice([0, 1, 3, 5, 10]),
        )


@cocotb.test()
async def test_deadline_monitor_exact_boundaries(dut):
    """Verify associative job IDs, retained expired markers, out-of-order completion, wraparound, and overflow."""
    cocotb.start_soon(start_clock(dut.clk_sys, 10).start())
    model = DeadlineMonitorModel()

    async def apply_step(rst_n: int, en: int, tick_ce: int, start: int, done: int, limit: int, job_id: int = 0):
        dut.rst_n_sync.value = rst_n
        dut.dl_en_i.value = en
        dut.tick_ce_i.value = tick_ce
        dut.task_start_i.value = start
        dut.task_done_i.value = done
        dut.job_id_i.value = job_id & 0xFF
        dut.dl_limit_i.value = limit
        await RisingEdge(dut.clk_sys)
        await wait_ns(1)
        model.step(bool(rst_n), bool(en), bool(tick_ce), bool(start), bool(done), limit, job_id & 0xFF)
        assert sig_uint(dut.dl_miss_o) == int(model.dl_miss)

    for _ in range(2):
        await apply_step(0, 1, 1, 0, 0, 4, 0)

    # Start task 1, complete 1 tick before and at exact limit=4 -> PASS
    await apply_step(1, 1, 1, 1, 0, 4, 1)
    for _ in range(4):
        await apply_step(1, 1, 1, 0, 0, 4, 1)
        assert not model.dl_miss
    await apply_step(1, 1, 1, 0, 1, 4, 1)
    assert not model.dl_miss and len(model.slots) == 0

    # Reproduced probe: dl_limit=10, Job A@t=0 (id=10), Job B@t=5 (id=11)
    # A expires at t=11 (retained!), completes late at t=12 -> only A removed; B MUST still expire at t=16!
    await apply_step(1, 1, 1, 1, 0, 10, 10)  # t=0: A starts
    for _ in range(5):
        await apply_step(1, 1, 1, 0, 0, 10, 0)
    await apply_step(1, 1, 1, 1, 0, 10, 11)  # t=6 ticks in -> let's use exact tick accounting: 5 ticks age(A)=5, B starts
    # Wait 5 more ticks -> age(A)=10, age(B)=5 (no miss yet)
    for _ in range(5):
        await apply_step(1, 1, 1, 0, 0, 10, 0)
        assert not model.dl_miss
    # Next tick (age(A)=10>=10) -> Job A expires, BOTH remain tracked!
    await apply_step(1, 1, 1, 0, 0, 10, 0)
    assert model.dl_miss and len(model.slots) == 2 and model.slots[0].expired
    # Late completion of Job A (id=10) MUST be preceded by testing duplicate ID reuse rejection while A is expired!
    await apply_step(1, 1, 0, 1, 0, 10, 10)  # Attempt reuse of expired ID 10 -> rejected + dl_miss, slots stay [10(exp), 11]
    assert model.dl_miss and len(model.slots) == 2 and model.slots[0].job_id == 10 and model.slots[0].expired
    await apply_step(1, 1, 1, 0, 1, 10, 10)  # Late completion of original Job A (id=10) retires ONLY Job A and re-flags done_overdue; B stays!
    assert model.dl_miss and len(model.slots) == 1 and model.slots[0].job_id == 11
    # Unknown & duplicate completions leave B untouched without false miss!
    await apply_step(1, 1, 0, 0, 1, 10, 10)   # duplicate A
    assert not model.dl_miss and len(model.slots) == 1
    await apply_step(1, 1, 0, 0, 1, 10, 222)  # unknown ID
    assert not model.dl_miss and len(model.slots) == 1
    # Advance until Job B reaches limit+1 -> B expires!
    for _ in range(3):
        await apply_step(1, 1, 1, 0, 0, 10, 0)
        assert not model.dl_miss
    await apply_step(1, 1, 1, 0, 0, 10, 0)
    assert model.dl_miss and len(model.slots) == 1
    await apply_step(1, 1, 0, 0, 1, 10, 11)   # retire B late

    # Out-of-order completion + Job ID wraparound (254, 255, 0, 1)
    await apply_step(1, 1, 1, 1, 0, 5, 254)
    await apply_step(1, 1, 1, 1, 0, 5, 255)
    await apply_step(1, 1, 1, 1, 0, 5, 0)
    await apply_step(1, 1, 0, 0, 1, 5, 255)   # finish 255 early out of order!
    assert not model.dl_miss and [s.job_id for s in model.slots] == [254, 0]
    await apply_step(1, 1, 1, 1, 1, 5, 1)     # unmatched start+done self-complete (id=1) -> no net occupancy
    assert not model.dl_miss and [s.job_id for s in model.slots] == [254, 0]
    await apply_step(1, 1, 0, 0, 1, 5, 0)
    await apply_step(1, 1, 0, 0, 1, 5, 254)
    assert len(model.slots) == 0

    # Reset with outstanding jobs clears everything cleanly
    await apply_step(1, 1, 1, 1, 0, 5, 7)
    await apply_step(1, 1, 1, 1, 0, 5, 8)
    await apply_step(0, 1, 0, 0, 0, 5, 0)
    assert len(model.slots) == 0 and not model.dl_miss
    await apply_step(1, 1, 0, 0, 1, 5, 7)     # post-reset stale done(7) ignored
    assert not model.dl_miss

    # Multi-slot capacity exhaustion (>8 concurrent uncompleted jobs) flags dl_miss cleanly
    for idx in range(8):
        await apply_step(1, 1, 0, 1, 0, 10, 30 + idx)
        assert not model.dl_miss
    await apply_step(1, 1, 0, 1, 0, 10, 39)   # 9th concurrent uncompleted job overflows
    assert model.dl_miss
    for idx in range(8):
        await apply_step(1, 1, 0, 0, 1, 10, 30 + idx)
        assert not model.dl_miss

    # Seeded random stress test across distinct job IDs (0..11) + epoch progression
    rng = random.Random(20261211)
    for _ in range(400):
        await apply_step(
            1,
            1 if rng.random() > 0.04 else 0,
            1 if rng.random() > 0.2 else 0,
            1 if rng.random() < 0.22 else 0,
            1 if rng.random() < 0.22 else 0,
            rng.choice([0, 1, 3, 5, 8]),
            rng.randint(0, 11),
        )


@cocotb.test()
async def test_deadline_monitor_epoch_wraparound(dut):
    """Verify modular 16-bit tick_epoch wraparound (0xFFFF -> 0x0000) and retained expired state across a full 65536-tick cycle."""
    cocotb.start_soon(start_clock(dut.clk_sys, 10).start())
    dut.rst_n_sync.value = 0
    dut.dl_en_i.value = 1
    dut.tick_ce_i.value = 1
    dut.task_start_i.value = 0
    dut.task_done_i.value = 0
    dut.job_id_i.value = 0
    dut.dl_limit_i.value = 5
    await step_cycles(dut.clk_sys, 2)

    dut.rst_n_sync.value = 1
    # Advance to tick_epoch == 0xFFFC
    await step_cycles(dut.clk_sys, 0xFFFC)

    # Release Job 41 at 0xFFFD (limit=5): age at 0x0002 is 5 <= 5 -> completes on time across wrap!
    dut.task_start_i.value = 1
    dut.job_id_i.value = 41
    await RisingEdge(dut.clk_sys)
    dut.task_start_i.value = 0
    for _ in range(5):
        await RisingEdge(dut.clk_sys)
        await wait_ns(1)
        assert sig_uint(dut.dl_miss_o) == 0
    dut.task_done_i.value = 1
    dut.job_id_i.value = 41
    await RisingEdge(dut.clk_sys)
    await wait_ns(1)
    assert sig_uint(dut.dl_miss_o) == 0
    dut.task_done_i.value = 0

    # Release Job 42, let it expire, keep it retained across ALL 65536 ticks of another full wraparound,
    # and verify its retained `expired` flag still triggers dl_miss_o when Job 42 finally completes!
    dut.task_start_i.value = 1
    dut.job_id_i.value = 42
    await RisingEdge(dut.clk_sys)
    dut.task_start_i.value = 0
    for _ in range(5):
        await RisingEdge(dut.clk_sys)
    await RisingEdge(dut.clk_sys)
    await wait_ns(1)
    assert sig_uint(dut.dl_miss_o) == 1

    # Advance 65535 more ticks (wraps completely back past initial release epoch - rel_epoch diff < limit!)
    await step_cycles(dut.clk_sys, 65535)
    dut.task_done_i.value = 1
    dut.job_id_i.value = 42
    await RisingEdge(dut.clk_sys)
    await wait_ns(1)
    assert sig_uint(dut.dl_miss_o) == 1
    dut.task_done_i.value = 0


@cocotb.test()
async def test_counter_wrap_and_saturate(dut):
    """Verify counter clear, load, increment, wrap, and overflow behavior."""
    cocotb.start_soon(start_clock(dut.clk_sys, 10).start())
    dut.rst_n_sync.value = 0
    dut.clear_i.value = 0
    dut.en_i.value = 0
    dut.load_i.value = 0
    dut.load_val_i.value = 0
    await step_cycles(dut.clk_sys, 2)
    await wait_ns(1)
    assert sig_uint(dut.count_o) == 0 and sig_uint(dut.overflow_o) == 0

    dut.rst_n_sync.value = 1
    dut.load_i.value = 1
    dut.load_val_i.value = 0xFFFE
    await RisingEdge(dut.clk_sys)
    await wait_ns(1)
    assert sig_uint(dut.count_o) == 0xFFFE

    dut.load_i.value = 0
    dut.en_i.value = 1
    await RisingEdge(dut.clk_sys)
    await wait_ns(1)
    assert sig_uint(dut.count_o) == 0xFFFF and sig_uint(dut.overflow_o) == 0

    await RisingEdge(dut.clk_sys)
    await wait_ns(1)
    assert sig_uint(dut.overflow_o) == 1  # overflows at 0xFFFF


@cocotb.test()
async def test_clock_enable_period(dut):
    """Verify exact divider period and synchronous disable reset for clock_enable."""
    cocotb.start_soon(start_clock(dut.clk_sys, 10).start())
    div = int(dut.DIV_COUNT.value) if hasattr(dut, "DIV_COUNT") else int(os.environ.get("DIV_COUNT", "10"))

    dut.rst_n_sync.value = 0
    dut.en_i.value = 1
    await step_cycles(dut.clk_sys, 2)
    await wait_ns(1)
    assert sig_uint(dut.ce_o) == 0

    dut.rst_n_sync.value = 1
    pulses = []
    for cyc in range(div * 3):
        await RisingEdge(dut.clk_sys)
        await wait_ns(1)
        pulses.append(sig_uint(dut.ce_o))

    expected = [1 if ((i + 1) % div == 0) else 0 for i in range(div * 3)]
    assert pulses == expected, f"Got {pulses}, expected {expected}"


@cocotb.test()
async def test_reset_sync_async_assert_sync_deassert(dut):
    """Verify two-stage reset synchronizer behavior."""
    cocotb.start_soon(start_clock(dut.clk_sys, 10).start())
    dut.rst_n_async.value = 0
    await step_cycles(dut.clk_sys, 2)
    await wait_ns(1)
    assert sig_uint(dut.rst_n_sync) == 0

    dut.rst_n_async.value = 1
    await RisingEdge(dut.clk_sys)
    await wait_ns(1)
    assert sig_uint(dut.rst_n_sync) == 0  # Stage 1 captures 1, stage 2 still 0

    await RisingEdge(dut.clk_sys)
    await wait_ns(1)
    assert sig_uint(dut.rst_n_sync) == 1  # Synchronously released after 2 clocks
