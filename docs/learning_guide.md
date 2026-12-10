# ChronosRT Complete Engineering Learning Guide

This progressive study guide covers every theoretical pillar, implementation pattern, design trade-off, MITACS interview question, and independent exercise spanning **Modules A through N** of ChronosRT.

---

## Module 1: Modern C++17, OOP & RAII in ChronosRT

1. **Value Semantics, `const`-Correctness, and Strong Types:**
   - ChronosRT defines `using SimTimeNs = std::int64_t;` ([simulation_clock.hpp](file:///Users/arpankailashgupta/Desktop/ChronosRT/core/simulation_clock/include/chronos/core/simulation_clock.hpp)) rather than raw `double` seconds inside scheduling queues so timestamps never drift due to binary floating-point rounding.
   - Read-only queries are marked `[[nodiscard]]` and `const` (e.g., `ThermalPlant::equilibrium_temperature(...) const`) so accidental ignored return values fail `-Werror` compilation.
2. **RAII Resource Management:**
   - `EventLogger` ([event_logger.hpp](file:///Users/arpankailashgupta/Desktop/ChronosRT/core/logging/include/chronos/core/event_logger.hpp)) and `TcpTelemetryServer` ([tcp_server.cpp](file:///Users/arpankailashgupta/Desktop/ChronosRT/visualization/server/src/tcp_server.cpp)) acquire file handles, sockets, and `std::thread` lifetimes cleanly in constructors/`start()` and release them deterministically in destructors (`~TcpTelemetryServer()` calls `stop()`, joining threads and closing POSIX descriptors).
3. **`std::variant` & Zero-RTTI Type Safety:**
   - `EventPayload` uses `std::variant<std::monostate, double, std::int64_t, bool, std::string>` visited by `std::visit` without unsafe `void*` casts.

---

## Module 2: Discrete-Event Simulation (DES) Internals vs. Time-Stepped Loops

- **Time-Stepped Integration:** Advances fixed $\Delta t$ steps regardless of activity; simple for smooth ODEs, wasteful during idle waiting.
- **Event-Driven DES:** Jumps directly from event timestamp $t_k$ to the min-heap root $t_{k+1}$.
  - See `EventEngine` ([event_engine.cpp](file:///Users/arpankailashgupta/Desktop/ChronosRT/core/event_engine/src/event_engine.cpp)): total deterministic event ordering sorts by `(timestamp_ns, priority, sequence_id)`, supports O(1) lazy cancellation (`CancelledEventSet`), and guards against zero-time infinite event cascades (`ZeroTimeLoopException`).
- **Analytical Step Integration Between Events:** `ThermalPlant::step()` solves the inhomogeneous first-order ODE analytically across arbitrary $\Delta t = t_{k+1} - t_k$, matching exact math to $6.39 \times 10^{-14}\,^\circ\text{C}$.

---

## Module 3: Mathematical Plant Modelling & Feedback Control

1. **First-Order Lumped Thermal Equation:**
   $$C_{\text{th}}\frac{dT}{dt} = P_{\text{heat}} - \frac{T - T_{\text{amb}}}{R_{\text{th}}} - P_{\text{cool}} u, \quad u \in [0, 1]$$
   Thermal time constant $\tau_{\text{th}} = R_{\text{th}} C_{\text{th}} = 100\,\text{s}$; equilibrium $T_\infty(u) = T_{\text{amb}} + R_{\text{th}}(P_{\text{heat}} - P_{\text{cool}} u)$.
2. **Feedback Polarity & Anti-Windup:**
   - Because cooling *lowers* $T$, error is defined as $e = T_{\text{meas}} - T_{\text{sp}}$ (reverse-acting direct cooling polarity in [controllers.cpp](file:///Users/arpankailashgupta/Desktop/ChronosRT/models/controllers/src/controllers.cpp)).
   - **Conditional integration (clamping) anti-windup** halts integral accumulation whenever raw output exceeds $[0, 1]$ and $e$ drives deeper into saturation, slashing startup overshoot from $6.39^\circ\text{C}$ to $4.56^\circ\text{C}$ in **E04**.
3. **Stale & Disconnected Sensor Fallbacks:** When `valid == false` or packets age past timeout, `PIController` refuses to blind-freeze at $0\%$ cooling and transitions safely.

---

## Module 4: DEVS & Parallel DEVS Formalism in Cadmium v2

1. **Atomic PDEVS 8-Tuple:** $M = \langle X, Y, S, \delta_{\text{int}}, \delta_{\text{ext}}, \delta_{\text{con}}, \lambda, ta \rangle$:
   - **`ta(s)`** schedules next autonomous internal transition.
   - **`lambda(s)`** executes **before** `delta_int(s)` when `e == ta(s)`.
   - **`delta_ext(s, e, x_b)`** processes bags of simultaneous external inputs.
   - **`delta_con(s, x_b)`** arbitrates collisions when internal timeout coincides with external input (`ThermalPlantDevs` in [thermal_plant_devs.hpp](file:///Users/arpankailashgupta/Desktop/ChronosRT/devs/atomic/include/chronos/devs/atomic/thermal_plant_devs.hpp) advances plant physics up to the step boundary cleanly before applying the incoming disturbance).
2. **Cadmium v2 Subtle Findings in Practice:**
   - `Coupled::flatten()` used by `ParallelRootCoordinator` preserves raw leaf names; unique `component_id_prefix` prevents collisions when tiling sub-systems.
   - Flat-vector `Coordinator` scans all sub-models per distinct timestamp ($O(N^2)$ when async jitter misaligns `1,000` nodes in **E23**).

---

## Module 5: Real-Time Systems, Scheduling Theory & RTOS Concepts

1. **CPU Utilization & Liu–Layland Bound (`[realtime/response_time_analysis]`):**
   $$U = \sum_{i=1}^{n}\frac{C_i}{T_i} \le U_{\text{LL}}(n) = n\left(2^{1/n} - 1\right)$$
   - Remember: $U \le U_{\text{LL}}(n)$ is **sufficient, NOT necessary**. Our harmonic $U = 85\%$ task set in **E12** fails $U_{\text{LL}}(6) = 0.7798$ yet passes Joseph & Pandya Exact RTA:
     $$R_i^{(k+1)} = C_i + \sum_{j \in hp(i)} \left\lceil \frac{R_i^{(k)}}{T_j} \right\rceil C_j$$
2. **EDF Optimality vs. Overload Behavior (`E13`, `E14`):** EDF achieves 100% feasible bound up to $U \le 1.0$, beating RMS cleanly at $U = 91.67\%$ (`0` vs `100` misses). Under overload ($U > 1.0$), however, dynamic deadlines cause EDF domino failures across critical safety tasks (`95.25%` misses), whereas RMS protects highest-priority safety jobs (`0.0%` safety misses).
3. **Priority Inversion & Priority Inheritance (PIP):** Blocking shared mutexes without inheritance stalls high-priority tasks behind unrelated medium-priority preemptions (`10 ms` response $\rightarrow$ `4 ms` cleanly under PIP).

---

## Module 6: Distributed Protocols (CAN, SPI, UART)

- **CAN Fixed-Priority Non-Preemptive Bus ([virtual_can_bus.cpp](file:///Users/arpankailashgupta/Desktop/ChronosRT/network/can/src/virtual_can_bus.cpp)):** Standard 11-bit identifiers arbitrate non-destructively (lowest numerical COB-ID wins); once transmission begins (`tx_duration_us`), lower-priority frames hold the bus non-preemptively until EOF (blocking factor $B_i$), matching **Davis et al. (2007)** analytical WCRT bounds cleanly (**E11**).
- **SPI Mode 0 & UART 8N1:** Transaction-level framing verifies register addresses, byte serialization latency (`10 bits/byte`), and valid command checks before bit-level Verilator RTL verification (`spi_slave.sv`).

---

## Module 7: Digital Electronics, FPGA Architecture & Synthesizable SystemVerilog

1. **Clock-Enable Discipline (`clock_enable.sv`):** Never divide clocks in LUT logic (causes clock skew & STA hazards); run all registers on a single global `clk` gated by registered synchronous `ce` pulses.
2. **Fixed-Point Q8.8 Arithmetic (`threshold_comparator.sv`):** Signed `16`-bit temperature representation (`1 LSB = 1/256 °C = 0.00390625 °C`; `0x2300 = 35.0 °C`, `0x3700 = 55.0 °C`, `0x8000 = invalid sentinel`) eliminates floating-point hardware bloat (`602/8640` LUT4 on Tang Nano 9K).
3. **Registered Latching & FSM Arbitration (`fault_latch.sv`, `safety_fsm.sv`):**
   - Sticky fault flags ignore software `clear_faults` whenever a hardware fault remains **live**, guaranteeing software cannot clear an ongoing overtemperature or missing-heartbeat condition.
   - Note the subtle sequential hazard discovered in Phase 6: clearing `wdt_kick` and `fault_clear` in the *same* clock edge causes `fault_latch` to re-capture old `wdt_expired` before `watchdog` clears it (`1`-cycle clear sequence solves it cleanly!).

---

## Module 8: Automated RTL Verification, Synthesis & Co-Simulation

1. **Cocotb + Golden Scoreboards (`fpga/reference_models/safety_golden.py`):** Verifies zero-percent/100% PWM boundaries, $N-1$ vs. $N$ watchdog cycle exactness (`2`-cycle trip), invalid SPI accesses, and randomized fault combinations.
2. **Yosys (`slang`) + `nextpnr-himbaechel`:** Distinguishes logic synthesis from placement, routing, and STA estimates (`60.91 MHz` post-route $F_{\max}$ on `GW1NR-LV9QN88PC6/I5`, `+20.62 ns` slack vs. `27 MHz`).
3. **5-Clock Co-Simulation (`cosimulation/`):** Fixed-point rational integer accumulators (`VirtualTimeSync`) step Verilator `Vtop` deterministically without floating-point drift; Hybrid `100 kHz` scaled clock accelerates `E20` by **`249.5x`** over full `25 MHz` cycle-accurate clocking while maintaining `0` state mismatches.

---

## Module 9: Fault Injection, Wall-Clock Pacing & JavaFX Thread Separation

- **Fault Observability (`E07` vs. `E08`):** Disconnection sends an invalid flag/sentinel (`kSensorInvalid`), immediately detected. Stuck ADC (`Frozen` with incrementing sequence counter) proves undetectable to single-channel range comparators — motivating analytical redundancy / dual-sensor checking.
- **Wall-Clock Pacing (`E22`):** `ChronosWallClockPacer` (`condition_variable::wait_until`) uses `0.14%` host CPU vs. `RT-Cadmium dev-rt ChronoClock` (`82.20%` CPU yield spin) while cleanly documenting macOS ~`3.6 ms` kernel timer-coalescing jitter.
- **JavaFX Concurrency (`SimulationClient.java` + `ChronosDashboardApp.java`):** All blocking TCP I/O runs on a daemon socket reader thread; only `Platform.runLater()` mutates JavaFX scene-graph properties, keeping UI responsive even under fast 10x bursts and completely separable from headless CI builds.

---

## Module 10: Multicore Parallelism & Scientific Methodology

- **Independent Replications vs. Intra-Step OpenMP (`E24`):** Independent runs scale up to **`3.97x`** (`8` cores on Apple M2 `4P+4E`), whereas single-model OpenMP `ParallelRootCoordinator` suffers repeated per-step `#pragma omp barrier` synchronization, peaking at **`2.17x` (`4P`)** and falling to **`1.43x`** on `8` cores (`4E` straggler bottleneck). Never conflate PDEVS event parallelism with free multicore speedup.

---

## Module 11: Practice Technical Interview Questions (MITACS / ARSLab Prep)

1. *Explain why $\lambda(s)$ must execute BEFORE $\delta_{\text{int}}(s)$ in DEVS, and what happens during a confluent transition $\delta_{\text{con}}$.*
2. *Why is $U \le n(2^{1/n}-1)$ sufficient but not necessary under RMS? Construct a task set above $U_{\text{LL}}$ that passes Joseph & Pandya RTA.*
3. *Under overload ($U > 1$), why is fixed-priority RMS often preferred over EDF in safety-critical embedded controllers?*
4. *How did ChronosRT bridge discrete continuous-time DEVS timestamps cleanly to synchronous SystemVerilog clock edges without `double` drift or simulating $1.6 \times 10^{10}$ idle cycles?*
5. *Explain why `SensorFaultMode::Frozen` evaded your threshold comparator in E08 while `SensorDisconnect` and `CanFrameLoss` tripped `FAIL_SAFE`, and design a detector for stuck ADCs.*
6. *Why did `ParallelRootCoordinator` slow down from 4 threads to 8 threads on an Apple M2 while `256` independent replications kept speeding up?*

---

## Module 12: Independent Hands-On Extension Exercises

1. **Dual-Sensor Plausibility Monitor (C++ & RTL):** Add a redundant second temperature channel `T2_q8_8` to `threshold_comparator.sv` and assert a disagreement fault flag whenever $|T_1 - T_2| > 2.0^\circ\text{C}$ for $> 5$ samples, fixing E08 frozen-sensor blindness.
2. **CAN Bit-Stuffing Stress & EDF Bus Arbitration:** Replace static 135-bit worst-case CAN frame length with CRC-seeded payload bit-stuffing variance inside `VirtualCanBus` and plot jitter histograms against `E11`.
3. **Exact Signed-Q8.8 Derivative Kick Elimination:** Add a filtered derivative (`PID`) controller option cleanly in `models/controllers/` with anti-windup and compare disturbance settling vs. tuned `PI`.
4. **Calendar-Queue Coordinator Optimization:** Prototype a `std::priority_queue` child-event heap replacing linear `Coordinator` scans inside a custom DEVS coordinator and re-run E23 `async_jitter_devs` at $N=1,000$ to eliminate the $O(N^2)$ cliff.
5. **SymbiYosys Bounded Model Checking:** Author formal `.sby` properties proving `failsafe_implies_safe_duty` across *all* reachable states of `top.sv` rather than bounded trace suites.
