# Simulation Timing Model & Co-Simulation Contract

## 1. Five Distinct Time Domains

ChronosRT strictly distinguishes five non-interchangeable notions of time:

| # | Time Domain | Representation | Unit & Range | Physical / Simulation Meaning |
|---|---|---|---|---|
| 1 | **Virtual Simulation Time ($t_{\text{sim}}$)** | `int64_t t_ns` (authoritative inside adapters); `double t_s` at Cadmium boundary | Nanoseconds (`1 ns` resolution, max $> 292$ years) | Logical event timeline shared across plant, sensors, network, and virtual MCU. |
| 2 | **Host Wall-Clock Time ($t_{\text{host}}$)** | `std::chrono::steady_clock::time_point` | Monotonic host nanoseconds | Elapsed real wall time on the Apple M2 Mac used for profiling and optional Module L pacing. |
| 3 | **Simulated CPU Execution Time ($t_{\text{cpu}}$)** | `int64_t exec_ns` | Assumed simulated MCU time (`ns`/`us`) | Virtual processor budget consumed by RTOS tasks (`Safety`: `0.5 ms`, `Control`: `3.0 ms`, etc.). |
| 4 | **RTL Clock-Cycle Time ($n_{\text{clk}}$)** | `uint64_t cycle_count` | Integer FPGA cycles ($T_{\text{clk}} = \frac{1}{f_{\text{clk}}}$) | Synchronous digital edge count driving `top.sv` inside Verilator (`clk_sys` edges). |
| 5 | **Tool-Estimated FPGA Timing ($t_{\text{sta}}$)** | Nanoseconds / MHz | Post-PnR `nextpnr-himbaechel` STA report | Static delay estimate across Gowin `GW1NR-LV9QN88PC6/I5` routing/logic (not measured silicon!). |

**Rule:** Never add $t_{\text{host}}$ directly into $t_{\text{sim}}$ during deterministic virtual simulation.

---

## 2. Floating-Point Drift Prevention

Cadmium v2 (`main`) stores `timeLast`, `timeNext`, and `timeAdvance()` as `double` (seconds). Repeated additions like `t += 0.005` in IEEE-754 binary64 do not represent $5\,\text{ms}$ exactly (`0.005` is non-terminating in base 2).

**ChronosRT Mitigation:**
- All periodic timers, RTOS task releases, CAN frame durations, and RTL synchronizers maintain authoritative integer nanosecond schedules (`next_release_ns += period_ns`).
- When returning `timeAdvance()` to Cadmium, models compute:
  $$\Delta t_{\text{double}} = \frac{t_{\text{next\_ns}} - t_{\text{curr\_ns}}}{10^9}$$
  where `t_curr_ns` is tracked via integer step accumulation rather than summing `double e`.
- Synchronization checks verify event-to-clock alignment error $\le 1\,\text{ns}$ (or $\le 1\,T_{\text{clk}}$ in Cycle-Accurate mode).

---

## 3. C++ / Verilator RTL Co-Simulation Timing Contract

Let the FPGA reference clock period be $T_{\text{clk}}$ (configured as an exact integer number of nanoseconds, e.g., $T_{\text{clk}} = 40\,\text{ns}$ for $25\,\text{MHz}$ or $100\,\text{ns}$ for $10\,\text{MHz}$, or explicit fractional accumulator for $27\,\text{MHz} \approx 37.037\,\text{ns}$ via integer `cycle * 1e9 / f_clk_hz`):

### 3.1 Cycle-Accurate Evaluation Ordering (Per Clock Cycle $k$)
1. **Event Arrival Mapping:** Any DEVS input event with timestamp $t_{\text{ev}} \in ((k-1)T_{\text{clk}},\, k T_{\text{clk}}]$ is staged on `Vtop` primary inputs **before** the rising edge of cycle $k$ (modeling setup prior to `posedge clk_sys`).
2. **Rising-Edge Sequence:**
   ```cpp
   top->clk_sys = 0; top->eval(); // Settle inputs & combinational paths before edge
   if (trace) tfp->dump(time_ps);
   top->clk_sys = 1; top->eval(); // Sample synchronous inputs & update always_ff registers
   if (trace) tfp->dump(time_ps + half_period_ps);
   ```
3. **Output Visibility:**
   - Synchronous registered outputs (`safety_state`, `fault_flags`, `eff_duty`, `pwm_out`) become visible immediately after the `clk_sys = 1; eval();` phase of cycle $k$.
   - The adapter emits a DEVS output event ONLY when monitored RTL outputs change or when a requested SPI read transaction completes, avoiding flooding Cadmium with redundant events every cycle.
4. **Reset Synchronization:** At $t = 0$, the adapter holds `rst_n_async = 0` for $N_{\text{rst}} \ge 4$ `clk_sys` cycles, releases `rst_n_async = 1`, and advances through the `reset_sync` 2-stage synchronizer before marking the RTL domain ready for DEVS traffic.

### 3.2 Complementary Execution Modes (Avoiding Blind Billions-of-Cycles Simulation)

| Mode | Clocking Granularity | When Used | Equivalence / Fidelity Guarantee |
|---|---|---|---|
| **Cycle-Accurate Mode** | Every single `clk_sys` cycle stepped via `Vtop->eval()` | E16, E17, E18, E20, E21, SPI bit-level tests, short fault windows (ms to ~1 s) | Exact 1-to-1 RTL clock cycle accuracy; zero skipped cycles. |
| **Abstract Behavioural Mode** | Pure event-driven C++/DEVS `SafetySupervisor` | Long 300–1800 s thermal sweeps, 1,000–10,000 node scalability | Zero RTL overhead; verified equivalent on fault traces via E20. |
| **Documented Hybrid Mode** | Event-driven RTL step: explicit scaled clock enable or Verilator fast-forward ONLY with exact `watchdog`/`pwm` timer equivalence documented | Multi-minute closed-loop co-simulation | Explicitly documented effective virtual RTL clock ($f_{\text{sim\_clk}} = 100\,\text{kHz}$, $T_{\text{sim\_clk}} = 10\,\mu\text{s}$, `TICK_CE_DIV = 100`, **never** mislabeled as 25 MHz cycle-accurate). |

**Strict Invariant:** ChronosRT **never** skips RTL clock cycles silently while labeling a run as "Cycle-Accurate".

---

## 4. Implemented Architecture & E20/E21 Findings (`cosimulation/`)

- **128-Bit Integer Rational Sync (`VirtualTimeSync`):** Computes $\text{cycles}(t_{\text{ns}}) = \lfloor t_{\text{ns}} \cdot f_{\text{clk}} / 10^9 \rfloor$ in `unsigned __int128`, verified drift-free across 1-hour ($9.72 \times 10^{10}$ cycles at 27 MHz) horizons and zero cumulative timing residual across `e21_timing_alignment.csv` ($240\,\text{ns}$ steady 6-cycle MMIO + FSM + PWM latency at 25 MHz).
- **Zero-Time Cadmium Rounding Guard (`SafetySupervisorRtlDevs`):** Prefers authoritative integer `msg.time_ns` over floating-point accumulated `double e` in Cadmium external transitions to avoid 1 ns backward timestamps across multi-second co-simulations.
- **Hardware Parallel-FF Sequencing Hazard (E20 Catch):** Issuing `wdt_kick` and `fault_clear` inside one `CMD_CTRL` cycle leaves `wdt_expired_live = 1` when `fault_latch` samples `live_faults_i` on the same clock edge. `VerilatorSafetyBridge::evaluate_at_ns()` cleanly models realistic HAL driver sequencing by writing heartbeat/task completion one cycle prior to `fault_clear`.
- **Measured Co-Simulation Trade-Offs (Apple M2 Host, `e21_cosim_modes_benchmark.csv`):**
  - Verilator sustains **`~12.2–12.8 million RTL cycles/sec`** across both `Vtop_cycle` (`25 MHz`) and `Vtop_hybrid` (`100 kHz`).
  - `Cycle-Accurate MMIO (25 MHz)` executes at **`~0.49–0.51x` real time** (`3.94 s` wall time for `2.00 s` simulated), `Cycle-Accurate SPI Mode-0 (25 MHz)` at **`~0.51x` real time** (including bit-serialized `9.6 us` transactions), `Hybrid RTL DEVS (100 kHz)` at **`~124–128x` real time** (`15.8 ms` for `2.00 s`), and `Abstract DEVS` at **`~7,281–13,180x` real time** (`0.15 ms` for `2.00 s`), all achieving **`100.0%` (`0` mismatch)** observable equivalence in `E20`.
