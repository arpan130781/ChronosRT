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

## 4. Implemented Architecture, RTL Observation Contract & Phase 10–11 Semantics (`cosimulation/`)

- **Portable ISO C++17 128-Bit Integer Rational Sync (`VirtualTimeSync`):** Computes $\text{cycles}(t_{\text{ns}}) = \lfloor t_{\text{ns}} \cdot f_{\text{clk}} / 10^9 \rfloor$ using pure ISO C++17 unsigned `64+64` -> `128`-bit shift-subtract division (`Uint128` with zero `__int128` GNU extension under `-Wpedantic -Werror`), verified drift-free across `0 ns`, sub-cycle boundaries, $1$-hour / $1$-year horizons, $1\text{ Hz}$ to $100\text{ GHz}$ clocks, and checked `std::overflow_error` / `std::out_of_range` rejection in `seconds_to_ticks`.
- **Serialized Transaction Queue & Explicit RTL Observation Contract (`SafetySupervisorRtlDevs` / `VerilatorSafetyBridge`):**
  1. **Arrival Ordering:** Incoming DEVS bags at timestamp $t$ are canonically ordered via `build_ordered_safety_steps` (`task_done`/clear before coincident faults and ordered `HeartbeatMsg::event_order` replays) into `queued_tx` (bounded capacity `4096`).
  2. **Causal Bus Window:** When idle at $t_{\text{start}} = \max(t_{\text{now}}, t_{\text{busy\_until}})$, `VerilatorSafetyBridge` runs `advance_to(t_start)` + bus register writes (`in_final_flush_ == false`) followed by a `3`-cycle pipeline settle (`in_final_flush_ == true`), advancing `bus_busy_until_ns = comp_ns = max(t_start + 1, last_completion_ns)`.
  3. **Observable vs. Suppressed Internal Transitions:** Autonomous pin/state transitions occurring **before** the final pipeline flush (`ed.before_final_flush == true` — specifically idle-interval timeouts and watchdog/deadline trips firing mid-transfer during busy SPI frames) are captured per cycle by `VerilatorSafetyBridge::step_cycles()` and published by `SafetySupervisorRtlDevs` strictly causally at their exact virtual RTL clock edges (`emit_t < comp_ns`). Conversely, transient half-settled Cycle-1 pipeline stages during `in_final_flush_` (`step_cycles(3)` settling across `register_bank -> fault_latch -> safety_fsm`) are **held until `comp_ns`** so transient states (e.g., Cycle-1 `latched_faults != 0` while `safety_state` has not yet clocked into `FAIL_SAFE` on Cycle-2) are never leaked as spurious external DEVS actuator commands.
  4. **Targeted Assertions:** [`safety_sva.sv`](file:///Users/arpankailashgupta/Desktop/ChronosRT/fpga/assertions/safety_sva.sv) asserts zero duplicate active deadline IDs (`sva_dl_ids_unique`) and `<= 1` cycle fault capture (`sva_live_crit_latches_1cyc` -> `sva_crit_forces_failsafe` -> `sva_pwm_full`), while `test_cosimulation` verifies bounded observation skew and suppression of half-settled flush transients.
- **Unique-ID Associative Hardware Deadline Monitor (`deadline_monitor.sv`):** Supervises up to `NUM_SLOTS = 8` concurrent release-to-completion response times keyed by strictly unique outstanding 8-bit `job_id[7:0]` (`CMD_CTRL[15:8]`). Any attempt to start a duplicate active or already-expired `job_id` triggers an explicit collision policy (`do_push = 0`, preserves the existing active/expired slot untouched, increments C++ ref/bridge `id_collision_count()`, and raises `dl_miss_o` / `FAIL_SAFE`), while `VirtualSchedulerDevs` allocates collision-free 8-bit IDs across active/stalled jobs. Tang Nano 9K `27.00 MHz` timing closes at **`48.11 MHz`** (`+16.25 ns` slack).
- **Hardware Parallel-FF Sequencing Hazard (E20 Catch):** Issuing `wdt_kick` and `fault_clear` inside one `CMD_CTRL` cycle leaves `wdt_expired_live = 1` when `fault_latch` samples `live_faults_i` on the same clock edge. `VerilatorSafetyBridge::evaluate_at_ns()` cleanly sequences heartbeat/task completion one cycle prior to `fault_clear`.
- **Measured Co-Simulation Trade-Offs (Apple M2 Host, `e21_cosim_modes_benchmark.csv`, plus `E32`/`E33`):**
  - Verilator sustains **`~12.2–12.8 million RTL cycles/sec`** across both `Vtop_cycle` (`25 MHz`) and `Vtop_hybrid` (`100 kHz`).
  - `Cycle-Accurate MMIO (25 MHz)` executes at **`~0.49–0.51x` real time**, `Cycle-Accurate SPI Mode-0 (25 MHz)` at **`~0.51x` real time**, `Hybrid RTL DEVS (100 kHz)` at **`~124–128x` real time**, and `Abstract DEVS` at **`~7,281–13,180x` real time**.
  - Event-level trace matching (`EquivalenceChecker::compare_event_transitions` in `E33`) verifies `5/5` ordered closed-loop safety-state/fault/duty transitions match between Abstract DEVS and Verilator Hybrid RTL within `max_causal_delay_ns = 1,000,000 ns` (observed worst-case skew `80,000 ns`). **This establishes bounded trace-level agreement along tested traces, NOT exhaustive symbolic formal equivalence.**
