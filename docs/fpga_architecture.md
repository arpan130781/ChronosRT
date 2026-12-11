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
 ├── deadline_monitor.sv    (Associative 8-slot job_id[7:0] release-to-completion deadline monitor)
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
1. **`INITIALIZE` (`2'b00`):** Entered on reset (`!rst_n_sync` or `soft_reset_i`). Outputs `target_duty_o = safe_clamped` (`1000` default) and `override_active_o = 1`. Transitions to `WARNING` or `NORMAL` after `INIT_SETTLE_CYCLES` once `supervisor_en_i == 1` and no latched critical fault is active.
2. **`NORMAL` (`2'b01`):** Normal operation. `target_duty_o = req_clamped`, `override_active_o = 0`.
3. **`WARNING` (`2'b10`):** Warning threshold exceeded (`temp_q8_8 >= warn_thresh`) with no critical/watchdog/deadline/sensor fault (`!crit_fault_latched`). Performs command pass-through (`target_duty_o = req_clamped`, `override_active_o = 0`) while latching `WARN_SEEN` (`bit 4`) and asserting live warning telemetry in `STATUS`.
4. **`FAIL_SAFE` (`2'b11`):** Entered immediately upon any latched critical fault (`CRIT_OVERTEMP`, `SENSOR_INVALID`, `WATCHDOG_TIMEOUT`, `DEADLINE_MISS`, `SW_FAULT_INJECT`). Forces `target_duty_o = safe_clamped` (default `1000` = 100% cooling under ChronosRT thermal plant model assumptions — not claimed to be safe for arbitrary industrial hardware) and `override_active_o = 1`.

### Strict Transition Priority (Simultaneous Faults)
1. **Reset (`!rst_n_sync || soft_reset_i`):** $\to$ `INITIALIZE`
2. **Any Latched Critical Fault (`latched_faults[5] || (|latched_faults[3:0])`):** $\to$ `FAIL_SAFE`
3. **Warning Condition (`temp_warn_live && !crit_fault_latched`):** $\to$ `WARNING`
4. **Clear & Healthy:** `FAIL_SAFE` can exit **only** if `fault_clear` (or per-bit `W1C` clearing all critical bits) is issued **and** all live critical fault inputs are inactive (`fault_latch` preserves any persistent live fault).

---

## 5. Clock-Cycle Timing Contract (`top.sv` & SPI Interface)

- **Reset Synchronization:** `reset_sync` uses asynchronous assertion and 2-flip-flop synchronous deassertion (`rst_n_sync` rises after 2 rising `clk_sys` edges once `rst_n_async` returns high).
- **Fault-to-Override Pipeline (Verilator E16/E18 Verified):**
  1. **Combinational Detection (`0` cycles after register write):** `threshold_comparator` asserts `temp_warn_live`, `temp_crit_live`, or `sensor_invalid_live` combinationally once `TEMP_IN` updates in `register_bank`.
  2. **Sticky Fault Capture (`1` cycle):** `fault_latch` registers active bits into `latched_faults` on the next `posedge clk_sys`, driving `crit_fault_latched` combinationally.
  3. **FSM Override Transition (`2` cycles from register update / WDT expiration):** `safety_fsm` transitions into `ST_FAIL_SAFE`, immediately asserting combinational `override_active_o = 1` and `eff_duty_o = safe_clamped`.
  4. **PWM Pin Response (`+1` cycle, total `3` cycles from register update):** `pwm_o` registers `cnt_q < eff_duty_o`, forcing the external PWM output pin high when `safe_duty >= 1000`.
- **Watchdog & Deadline Timing:** Driven by single-cycle `tick_ce` from `clock_enable` (`DIV_COUNT = 27000` on 27 MHz silicon for 1 kHz ticks; `DIV_COUNT = 10` in fast simulation). A heartbeat kick on tick $N-1$ resets `heartbeat_age` to `0` without tripping; missing tick $N$ sets `wdt_expired = 1` and emits a 1-cycle `wdt_trip_pulse`. A task completing at `elapsed == dl_limit` passes (`dl_miss = 0`), while exceeding `dl_limit` pulses `dl_miss = 1`.
- **Mode-0 SPI Oversampling (`spi_slave.sv`):** Uses 3-stage CS/SCLK synchronizers and 2-stage MOSI synchronizers on `clk_sys` (requiring $f_{\text{clk\_sys}} \ge 6\,f_{\text{SCLK}}$ and $\ge 3$ `clk_sys` cycles after `spi_cs_n_i` falling edge before SCLK0). Bit `[23]` captures R/W, `[22:16]` captures address at bit 7 rising edge (triggering combinational `rdata_o` pickup before bit 8 falling edge), and `[15:0]` transfers WDATA/RDATA.

---

## 6. Automated RTL Verification Results (Module H)

- **Lint & Assertion Suite:**
  - `verilator --lint-only -Wall --assert` on `top` and `chronos_top_tb` (with `fpga/assertions/safety_sva.sv` checking post-reset `INITIALIZE`, duty clamping $\le 1000$, override polarity, `crit -> FAIL_SAFE`, sticky fault monotonicity, and 0%/100% PWM bounds) completed with **0 warnings / 0 errors**.
  - `yosys -m slang` (`read_slang`) elaboration passed with **0 errors**.
- **Cocotb + Verilator 5.055 Automated Suites (`fpga/testbench/run_rtl_tests.py`):**

| Suite / Module | RTL Source | Testbench | Key Verified Cases & Scoreboard | Status |
|---|---|---|---|---|
| `pwm` | `fpga/rtl/pwm.sv` | `test_pwm_wdt_dl.py` | 0%, 25%, 50%, 100% (1000/1000), >1000 clamp, safe override vs `PwmModel` | **PASS** (1/1) |
| `watchdog` | `fpga/rtl/watchdog.sv` | `test_pwm_wdt_dl.py` | Kick at $N-1$ ticks, trip at exact $N$, timeout=0, enable gate, 300-cyc seeded random | **PASS** (1/1) |
| `deadline_monitor` | `fpga/rtl/deadline_monitor.sv` | `test_pwm_wdt_dl.py` | Exact boundary pass (`elapsed == dl_limit`), miss pulse, simultaneous start/done, 300-cyc random | **PASS** (1/1) |
| `counter`, `clock_enable`, `reset_sync` | `counter.sv`, `clock_enable.sv`, `reset_sync.sv` | `test_pwm_wdt_dl.py` | Load/wrap/overflow, exact `DIV_COUNT=10` strobe period, async assert / 2-FF sync release | **PASS** (3/3) |
| `threshold_comparator` | `fpga/rtl/threshold_comparator.sv` | `test_thresh_latch_fsm.py` | Exact Q8.8 bounds (`0x2CFF`/`0x2D00`, `0x36FF`/`0x3700`), `-10°C`/`-20°C`, `0x8000` sentinel, 250 random | **PASS** (1/1) |
| `fault_latch` | `fpga/rtl/fault_latch.sv` | `test_thresh_latch_fsm.py` | Sticky capture, `clear_all` retaining active live faults, per-bit `W1C`, 200-cyc random | **PASS** (1/1) |
| `safety_fsm` | `fpga/rtl/safety_fsm.sv` | `test_thresh_latch_fsm.py` | `INITIALIZE` settle, `WARNING` vs `FAIL_SAFE` priority, `override_count`, 300-cyc random | **PASS** (1/1) |
| `register_bank` & `spi_top` | `register_bank.sv`, `spi_slave.sv`, `top.sv` | `test_spi_regbank.py` | `ID_VERSION=0x4301`, `0xA5` magic-key gate, repeated writes, RO ignore, `0xDEAD` + `BUS_ERR`, aborted CS recovery | **PASS** (2/2) |
| `top_integrated_sva` | `chronos_top_tb.sv` + `safety_sva.sv` | `test_top_integrated.py` | Simultaneous WDT + overtemp priority, blocked premature clear, clean recovery, 600-cyc coupled scoreboard (`seed=20261214`) | **PASS** (2/2) |

- **VCD Waveform Experiments (`fpga/testbench/gen_waveforms.cpp`, `results/raw/e16_e18_rtl_metrics.json`):**
  - **E16 (`results/waveforms/e16_watchdog.vcd`, Plot 16):** Watchdog trip to `FAIL_SAFE` latency = **2 `clk_sys` cycles** (`e16_passed = true`).
  - **E17 (`results/waveforms/e17_pwm.vcd`, Plot 17):** Measured high cycles over 1000-step PWM windows = `0` (0%), `250` (25%), `650` (65%), `1000` (safe override) (`e17_passed = true`).
  - **E18 (`results/waveforms/e18_safety_fsm.vcd`, Plot 18):** Critical temperature write to `FAIL_SAFE` = **2 `clk_sys` cycles**; `FAIL_SAFE` to `pwm_o = 1` = **1 `clk_sys` cycle** (`e18_passed = true`).

---

## 7. Tang Nano 9K Synthesis, PnR & Static Timing Results (Module I)

All results below are **tool-derived synthesis, placement, routing, and static timing estimates** from OSS CAD Suite (`2026-12-09`) via `fpga/synthesis/run_fpga_flow.sh` (NOT physical board measurements):

- **Target Device & Part:** Gowin `GW1NR-LV9QN88PC6/I5` (`family = GW1N-9C`, Sipeed Tang Nano 9K constraint profile `fpga/constraints/tangnano9k.cst`)
- **Toolchain Versions:** `Yosys 0.71+220` (`slang`), `nextpnr-himbaechel` (`nextpnr_pnr.log`), `gowin_pack` (`apycula`)
- **Primary Clock Constraint:** `clk_sys = 27.00 MHz` (`37.037 ns` period, Pin `52`, `LVCMOS33`)
- **Post-Route Resource Utilization (`results/synthesis_reports/nextpnr_pnr.log`, Phase 11 unique-ID associative 8-slot `deadline_monitor`):**
  - `LUT4`: **`2670 / 8640`** (`30%`)
  - `MUX2_LUT5 / LUT6 / LUT7 / LUT8`: **`720 / 4320`** (`16%`), **`334 / 2160`** (`15%`), **`160 / 1080`** (`14%`), **`52 / 1080`** (`4%`)
  - `ALU`: **`600 / 6480`** (`9%`)
  - `DFF`: **`574 / 6480`** (`8%`)
  - `IOB`: **`17 / 71`** (`23%`, Banks 2/3 split `LVCMOS33` / `LVCMOS18`)
  - `GSR`: **`1 / 1`** (`100%`)
  - `BSRAM / DSP`: `0 / 26`, `0 / 20`
- **Static Timing Analysis (STA):**
  - **Timing Closure:** **PASS at `27.00 MHz`**
  - **Estimated Achievable Clock ($F_{\max}$):** **`48.11 MHz`** (pre-route estimate `72.19 MHz`)
  - **Critical Path Delay:** **`20.78 ns`** (`7.12 ns` logic + `13.66 ns` routing) from `u_deadline_mon.expired_q_DFFR_Q_3` / `u_reg_bank` into `u_deadline_mon.job_id_q_DFFRE_Q_13.D` (`setup 0.40 ns`)
  - **Worst Setup Slack:** **`+16.25 ns`** (`[16252, 17200) ps` minimum bin in `nextpnr-himbaechel` histogram)

---

## 8. Known RTL & Verification Limitations

1. **No Physical Hardware Validation:** All RTL tests, VCD waveforms, synthesis, PnR, and STA metrics are virtual simulation and tool estimates. Physical I/O timing, signal integrity, and board power-on reset characteristics remain unverified without hardware.
2. **SPI Oversampling Constraint:** `spi_slave` operates cleanly up to `clk_sys / 6`; higher SPI clock ratios or violating the 3-cycle `cs_n` setup delay before SCLK0 would drop edges unless a dedicated CDC FIFO is added.
3. **`CHRONOS_COSIM` Port Guard:** The synchronous single-cycle `mmio_*` test/co-simulation port mux in `top.sv` is guarded behind `` `ifdef CHRONOS_COSIM `` and omitted during Gowin synthesis so physical FPGA pin counts stay minimal (`17` IOBs).
4. **Formal Bounded Model Checking:** Invariants in `safety_sva.sv` are verified dynamically under directed and seeded-random Verilator simulation runs (`--assert`), not via exhaustive SMT/k-induction formal proof.
