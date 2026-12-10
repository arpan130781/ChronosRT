# FPGA Safety Supervisor Reference Architecture

## 1. Target Hardware & Open-Source Synthesis Platform

- **Target Device (Virtual / No Physical Board):** Gowin `GW1NR-LV9QN88PC6/I5` (family `GW1N-9C`, Tang Nano 9K equivalent), chosen for verified support in `Yosys` (`+ slang`) + `nextpnr-himbaechel` + `Apicula`.
- **Primary Reference Clock (`clk_sys`):** Single synchronous clock domain (nominal `27 MHz` onboard Tang Nano 9K crystal constraint in `.cst`/SDC, or parameterized `CLK_HZ` for simulation/synthesis).
- **Clocking Discipline:** **No derived gated clocks.** All sub-second timing pulses (`ce_1mhz`, `ce_1khz`) are generated as synchronous single-cycle `clock_enable` pulses on the single `clk_sys` domain.

---

## 2. RTL Module Hierarchy (`fpga/rtl/`)

```text
top.sv
 ├── reset_sync.sv          (2-FF async-assert, sync-deassert reset synchronizer)
 ├── clock_enable.sv        (Parameterized tick divider generating synchronous CE strobes)
 ├── spi_slave.sv           (Mode 0 CPOL=0/CPHA=0 bit-level SPI slave -> reg bus)
 ├── register_bank.sv       (Configuration, status, fault-clear, diagnostic counters)
 ├── counter.sv             (Reusable saturation/wrap-safe synchronous counter primitive)
 ├── pwm.sv                 (10-bit 0..1000 counter PWM with safe-duty override mux)
 ├── watchdog.sv            (Heartbeat missing-pulse monitor driven by clock enable)
 ├── deadline_monitor.sv    (Task start-to-complete cycle counter against deadline limit)
 ├── threshold_comparator.sv (Signed Q8.8 warning/critical & invalid-sensor comparator)
 ├── fault_latch.sv         (Sticky fault flag latching with priority-safe clear logic)
 └── safety_fsm.sv          (4-state deterministic supervisor FSM driving override control)
```

---

## 3. Fixed-Point Numeric Representation

### 3.1 Temperature Format: Signed `Q8.8` (`logic signed [15:0]`)
- **Scaling:** $T_{\text{raw}} = \text{round}(T_{^\circ\text{C}} \times 256)$, resolution $1/256 = 0.00390625\,^\circ\text{C}$.
- **Range:** $[-128.0\,^\circ\text{C},\, +127.99609375\,^\circ\text{C}]$.
- **Key Constants:**
  - `25.0 °C` = `16'sh1900` (`6400`)
  - `35.0 °C` = `16'sh2300` (`8960`)
  - `45.0 °C` (Default `WARN_THRESH`) = `16'sh2D00` (`11520`)
  - `55.0 °C` (Default `CRIT_THRESH`) = `16'sh3700` (`14080`)
  - `TEMP_INVALID_SENTINEL` = `16'sh8000` (`-128.0 °C`), plus configurable physical sanity bounds `[T_MIN_VALID, T_MAX_VALID]` (default `[-20.0 °C, +120.0 °C]`, i.e., `16'shEC00`..`16'sh7800`). Any reading equal to `0x8000`, outside valid bounds, or accompanied by `sensor_valid == 0` raises `FAULT_SENSOR_INVALID`.

### 3.2 Duty Cycle Format: Unsigned `0..1000` (`logic [9:0]` inside `16-bit` register)
- Representing duty in per-mille (`0..1000`) with a `0..999` modulo-1000 PWM counter guarantees:
  - `duty == 0` $\implies$ `pwm_out = 0` for $100\%$ of cycles ($0.0\%$).
  - `duty == 500` $\implies$ `pwm_out = 1` for $500/1000$ cycles ($50.0\%$).
  - `duty >= 1000` (saturated to `1000`) $\implies$ `pwm_out = 1` for $1000/1000$ cycles ($100.0\%$).

---

## 4. Safety State Machine (`safety_fsm.sv`)

### States (`2'b00`..`2'b11`)
1. **`INITIALIZE` (`2'b00`):** Entered on reset. Outputs `eff_duty = safe_duty` (`1000` or configurable `INIT_DUTY`), `override_active = 1`. Transitions unconditionally to `NORMAL` after `INIT_SETTLE_CYCLES` once configuration valid and no critical fault active.
2. **`NORMAL` (`2'b01`):** Normal operation. `eff_duty = clamped(req_duty)`, `override_active = 0`.
3. **`WARNING` (`2'b10`):** Warning threshold exceeded (`temp_q8_8 >= warn_thresh`) with no critical/watchdog/deadline/sensor fault. `eff_duty = max(clamped(req_duty), warn_min_duty)` (or configurable pass-through + warning flag), `override_active = (eff_duty != req_duty)`.
4. **`FAIL_SAFE` (`2'b11`):** Entered immediately upon any latched critical fault (`CRIT_OVERTEMP`, `SENSOR_INVALID`, `WATCHDOG_TIMEOUT`, `DEADLINE_MISS`, `SW_FAULT_INJECT`). Forces `eff_duty = safe_duty` (default `1000` = 100% cooling under thermal model assumptions), `override_active = 1`.

### Strict Transition Priority (Simultaneous Faults)
1. **Reset (`!rst_sync_n`):** $\to$ `INITIALIZE`
2. **Any Latched Critical Fault (`|(fault_latched & CRIT_MASK)`):** $\to$ `FAIL_SAFE`
3. **Warning Condition (`temp_warn && !crit_active`):** $\to$ `WARNING`
4. **Clear & Healthy:** `FAIL_SAFE` can exit **only** if `clear_faults` strobe is written **and** live fault inputs are all inactive (if any critical condition persists, `fault_latch` prevents clearing and remains in `FAIL_SAFE`).
