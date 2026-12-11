# ChronosRT: A DEVS-Based Real-Time Embedded System and FPGA RTL Co-Simulation Framework for Fault-Tolerant Distributed Control

**Final Research Report**
**Author:** Undergraduate Electrical Engineering Researcher (VJTI Mumbai) — Pre-Internship Preparation for ARSLab, Carleton University (Ottawa, Canada)
**Repository:** `/Users/arpankailashgupta/Desktop/ChronosRT`
**Date:** December 2026

---

## 1. Abstract

We present **ChronosRT**, an open-source, 100% software-only model-continuous simulation, real-time scheduling, and FPGA RTL co-simulation research framework targeting a distributed industrial enclosure thermal control application. Addressing whether a formally specified distributed control application can be progressively refined from abstract mathematical ODEs and Parallel DEVS (`cadmium_v2`) models into executable software and synthesizable IEEE 1800 SystemVerilog RTL while preserving functional and temporal properties, ChronosRT spans 14 modular subsystems (**Modules A–N**, feature-frozen `v1.0.0` local release candidate). Quantitative experiments across **34 controlled scenarios (E01–E34)** verify: (1) closed-form DEVS thermal convergence within `6.39e-14 °C` of analytical solutions plus physical forced-air ceiling modeling (`ConvectiveAmbientLimited`); (2) conditional anti-windup PI reducing startup overshoot by `28.6%` (`6.39 °C` $\rightarrow$ `4.56 °C`) and EMA noise filtering lowering control variation by `91.3%`; (3) exact agreement with Liu–Layland/RTA scheduling theory, integrated multi-taskset RMS vs. EDF trade-offs (`E26`: EDF avoiding constrained-deadline misses on Set B vs. RMS shielding `safety_mon` under overload Set C), and separated control vs. background CAN contention showing dropped-frame survivor bias (`E27`); (4) bounded event-level observable equivalence (`5/5` ordered closed-loop transitions within `80,000 ns` skew in `E33`, plus dense `500 ns` serialized SPI burst co-simulation in `E32`) between `SafetySupervisorDevs` and Verilator-compiled `12`-module synthesizable SystemVerilog (`48.11 MHz` post-route $F_{\max}$ at `27.00 MHz` constraint with `+16.25 ns` slack on Gowin `GW1NR-LV9QN88PC6/I5`, `13/13` cocotb tests) with a unique-ID associative 8-slot `job_id[7:0]` deadline monitor preserving expired markers and rejecting active/expired ID reuse, autonomous busy-SPI pin transition publishing, and integrated `FrozenSensorMonitorDevs` (`E34`); and (5) empirical characterization of macOS wall-clock sleep pacing (`0.14%` CPU vs. RT-Cadmium `dev-rt` busy-yield spin), `N = 10,000` coupled DEVS scalability, and multicore replication speedups on Apple M2, backed by full resolved config exports (`resolved_configs/*.json`) and tamper-evident two-stage RAII SHA-256 execution-provenance manifests (`E26–E34`; `E01–E25` explicitly tagged `legacy_unverified_provenance`).

---

## 2. Introduction

Designing fault-tolerant distributed real-time embedded systems requires balancing physical plant dynamics, periodic task scheduling on resource-constrained processors, non-preemptive network arbitration, and independent digital safety interlocks implemented in programmable hardware. Conventional embedded development defers timing, scheduling, and hardware/software interface verification until physical prototypes exist, masking systemic coupling failures such as integrator windup under sensor dropout or priority inversion behind unverified assumptions. Simulation-based system development grounded in Discrete Event System Specification (**DEVS**) — pioneered at Carleton University's Advanced Real-Time Simulation Laboratory (ARSLab) — provides a disciplined, model-continuous engineering alternative in which abstract behavioral models are formally verified first and systematically replaced with software tasks and Register Transfer Level (RTL) hardware descriptions inside the same causal harness.

---

## 3. Motivation

This project bridges classical microcontroller firmware practice (such as physical CAN motion control on STM32/Teensy MCUs) with formal simulation-based embedded systems research. By constructing every layer cleanly from first principles in open-source software on an Apple Silicon workstation (`macOS 27.2.1`, `arm64`) — from a custom priority-queue DES kernel through formal Cadmium v2 Parallel DEVS, virtual RMS/EDF schedulers, CAN/SPI models, synthesizable SystemVerilog, Verilator co-simulation, TCP-decoupled JavaFX telemetry, and multicore benchmarks — ChronosRT builds verifiable fluency across the full hardware/software co-design spectrum required for doctoral/internship-level ARSLab research.

---

## 4. Research Objectives & Hypotheses

**Primary Research Question:**
*Can a formally specified distributed real-time control application be progressively refined from abstract DEVS behavioural models into executable software and synthesizable FPGA RTL while preserving functional behaviour and specified temporal requirements?*

**Secondary Research Questions & Measurable Hypotheses:**
1. **RMS vs. EDF Scheduling:** EDF prevents deadline misses up to $U \le 1.0$ where static-priority RMS misses deadlines ($U = 91.67\%$), while RMS protects highest-priority safety jobs under overload ($U > 1.0$) where EDF suffers domino failures.
2. **Network Delay & Loss:** Transport latency above `~6–8 s` relative to plant time constant $\tau_{\text{th}} = 100\text{ s}$ degrades PI phase margin monotonically (`E09`), while packet loss $\ge 85\%$ introduces measurable steady-state bias under hold fallback (`E10`).
3. **Independent FPGA Safety Supervision:** An independently clocked RTL safety supervisor detects watchdog timeouts within $\le 3$ clock cycles (`80–120 ns`) of threshold expiry and forces $100\%$ fail-safe actuator override regardless of frozen MCU commands (`E15–E19`).
4. **Abstract DEVS vs. Synthesizable RTL Continuity:** Under synchronous cycle-to-event integer alignment (`VirtualTimeSync`), Verilator RTL reproduces the abstract `SafetySupervisorRef` state machine with zero FSM/flag/duty discrepancies (`E20`).
5. **Fidelity vs. Execution Cost:** Cycle-accurate `25 MHz` RTL simulation incurs $O(10^3\times)$ slowdown vs. abstract DEVS, whereas justified scaled-clock co-simulation preserves state parity while recovering two orders of magnitude throughput (`E21`).
6. **Multicore Parallelism & Scalability:** Embarrassingly parallel simulation replications scale cleanly across host Performance cores (`E24`), whereas intra-step Parallel DEVS OpenMP encounters barrier overheads and heterogeneous efficiency drop-off beyond `4` cores; furthermore, unaligned async DEVS timestamps expose flat-coordinator $O(N^2)$ scaling (`E23`).

---

## 5. Literature Review Summary

Foundational methodology synthesizes Zeigler's **DEVS / Parallel DEVS** formalism ([`literature_review.md`](file:///Users/arpankailashgupta/Desktop/ChronosRT/docs/literature_review.md)), Carleton ARSLab's **Cadmium v2** header-only PDEVS simulator and **RT-Cadmium** (`dev-rt` `ChronoClock`), **Liu & Layland (1973)** RMS/EDF utilization bounds, **Joseph & Pandya (1986)** exact Response-Time Analysis, **Sha et al. (1990)** Priority Inheritance Protocol, **Davis et al. (2007)** CAN bus worst-case response analysis, **Verilator** cycle-based SystemVerilog compilation, **cocotb** coroutine testbenches, and open-source **Yosys (`slang`) + `nextpnr-himbaechel`** Gowin FPGA implementation flows. ChronosRT adds domain-specific architectural choices — 128-bit rational RTL time synchronization, fault-ID isolated concurrent campaign tracking, non-spinning `condition_variable` wall-clock pacing, and loopback TCP JSON decoupling — which are explicitly separated from established literature.

---

## 6. Problem Formulation

An industrial electronic enclosure accumulates heat generated internally ($P_{\text{heat}} = 60\text{ W}$ nominal; surges up to $95\text{ W}$) above ambient ($T_{\text{amb}} = 25^\circ\text{C}$) across thermal capacitance $C_{\text{th}} = 200\text{ J/K}$ and resistance $R_{\text{th}} = 0.5\text{ K/W}$. A remote controller regulates temperature near $T_{\text{sp}} = 35^\circ\text{C}$ via normalized active cooling power $u \in [0, 1]$ ($P_{\text{cool}} = 100\text{ W}$) over a virtual CAN/sensor link and SPI safety bridge. An independent FPGA hardware supervisor must monitor temperature thresholds ($45^\circ\text{C}$ warning, $55^\circ\text{C}$ critical), sensor validity (`0x8000` / out-of-range), controller heartbeats (`250 ms` WDT), and controller execution deadlines (`25–50 ms`), asserting $u_{\text{safe}} = 1.0$ whenever a critical fault latches.

---

## 7. System Requirements Summary

Core and Advanced requirements (`FR-01..FR-14`, `SR-01..SR-05`, `NFR-01..NFR-06`) defined in [`requirements.md`](file:///Users/arpankailashgupta/Desktop/ChronosRT/docs/requirements.md) and mapped end-to-end in [`verification_plan.md`](file:///Users/arpankailashgupta/Desktop/ChronosRT/docs/verification_plan.md) demand: deterministic seeded replay, strict C++17 `-Werror` compilation with zero ASan/UBSan findings, analytical validation, hardware synthesis closure (`GW1NR-LV9QN88PC6/I5`), co-simulation observable equivalence, headless CLI automation independent of JavaFX, and complete transparency regarding software-only non-hardware scope.

---

## 8. Mathematical Plant & Control Models

The enclosure thermodynamics follow:
$$C_{\text{th}}\frac{dT(t)}{dt} = P_{\text{heat}}(t) - \frac{T(t) - T_{\text{amb}}(t)}{R_{\text{th}}} - P_{\text{cool}}u_{\text{eff}}(t), \qquad \tau_{\text{th}} = R_{\text{th}}C_{\text{th}} = 100\,\text{s}$$
For piecewise-constant inputs over $\Delta t$, the exact closed-form discrete update implemented in [`thermal_plant.hpp`](file:///Users/arpankailashgupta/Desktop/ChronosRT/models/thermal_plant/include/chronos/models/thermal_plant.hpp) is:
$$T(t + \Delta t) = T_\infty + \left(T(t) - T_\infty\right)e^{-\Delta t/\tau_{\text{th}}}, \qquad T_\infty = T_{\text{amb}} + R_{\text{th}}\left(P_{\text{heat}} - P_{\text{cool}}u_{\text{eff}}\right)$$
Control laws include Open-Loop, On/Off Hysteresis ($\Delta \in \{0.5, 1.0, 2.0\}^\circ\text{C}$), and Discrete Anti-Windup PI (`Kp = 0.252, Ki = 0.0128` nominal pole-placement gains) with cooling-polarity error $e_k = T_{\text{filt},k} - T_{\text{sp}}$, conditional integral freezing on actuator saturation, EMA noise filtering, and safe fallback upon invalid sensor packets ([`control_theory.md`](file:///Users/arpankailashgupta/Desktop/ChronosRT/docs/control_theory.md)).

---

## 9. Formal Parallel DEVS Specification

ChronosRT formalizes 9 Cadmium v2 atomic PDEVS models (`ThermalPlantDevs`, `TemperatureSensorDevs`, `CoolingActuatorDevs`, `ControllerDevs`, `CommunicationNetworkDevs`, `SafetySupervisorDevs`, `FaultInjectorDevs`, `ExperimentControllerDevs`, `LoggerDevs`) wired inside hierarchical coupled containers (`PlantLoopCoupled` $\rightarrow$ `ControlSafetyCoupled` $\rightarrow$ `ChronosDevsSystem`, [`devs_model_specifications.md`](file:///Users/arpankailashgupta/Desktop/ChronosRT/docs/devs_model_specifications.md)). An optional `LiveControlDevs` bridge injects interactive UI/TCP operator commands strictly at scheduled DEVS transition timestamps without mutating asynchronous state mid-step, preserving causality when disabled (`nullptr`) and enabling real-time control when active.

---

## 10. System Architecture

Architecture separates mathematical models (`models/`), discrete-event orchestration (`core/`, `devs/`), real-time scheduling and pacing (`realtime/`), protocol simulation (`network/`), RTL & synthesis (`fpga/`), C++/Verilator co-simulation (`cosimulation/`), decoupled campaign fault injection (`fault_injection/`), and visualization (`visualization/server` TCP bridge $\leftrightarrow$ `visualization/javafx` UI), orchestrated via CMake (`dev` & `asan` presets) and reproducible shell/Python pipelines ([`architecture.md`](file:///Users/arpankailashgupta/Desktop/ChronosRT/docs/architecture.md)). Five distinct time domains are explicitly separated: (1) virtual DEVS nanoseconds (`int64_t`), (2) host monotonic `steady_clock`, (3) simulated MCU CPU execution ticks, (4) RTL clock cycles, and (5) `nextpnr-himbaechel` post-route timing estimates.

---

## 11. Real-Time Scheduling & Wall-Clock Methodology

Module E (`realtime/scheduler/`, `realtime/response_time_analysis/`) simulates fixed-priority preemptive **RMS**, **EDF**, configurable context-switch overhead slices, resource mutex contention, **Priority Inheritance Protocol (PIP)**, and exact **Joseph & Pandya RTA** over the 6-task thermal controller workload ($U = 38.0\%$, assumed parameters: $5\text{ ms}/0.5\text{ ms}$ safety, $10\text{ ms}/1\text{ ms}$ comms, $20\text{ ms}/1\text{ ms}$ sampling, $50\text{ ms}/3\text{ ms}$ control, $100\text{ ms}/5\text{ ms}$ telemetry, $500\text{ ms}/10\text{ ms}$ logging). Module L (`realtime/wall_clock/`) adds `WallClockPacer` using interruptible `std::condition_variable::wait_until` and empirically benchmarks `cadmium_v2` `dev-rt`'s `RealTimeRootCoordinator<ChronoClock<>>` via isolated [`rt_cadmium_eval.cpp`](file:///Users/arpankailashgupta/Desktop/ChronosRT/devs/runners/rt_cadmium_eval.cpp).

---

## 12. Distributed Communication Models

Module F implements: (1) message-level **VirtualCanBus** (`500 kbps` nominal, deterministic `135`-bit worst-case frame timing, strict non-preemptive 11-bit ID arbitration, Davis WCRT verification, tunable queuing/drops); (2) transaction-level **VirtualSpiBus** (Mode 0, register address validation, word framing, invalid-address fault counters) paired with synthesizable bit-level `spi_slave.sv`; and (3) **VirtualUartChannel** (`8N1` baud-rate serialization latency modeling). Physical transceiver electrical characteristics and bit-stuffing jitter remain outside model scope ([`network_design.md`](file:///Users/arpankailashgupta/Desktop/ChronosRT/docs/network_design.md)).

---

## 13. FPGA Hardware Architecture

Target subsystem integrates 12 modular SystemVerilog blocks (`fpga/rtl/*.sv`) clocked synchronously on a single reference clock gated by registered enables (`clock_enable.sv`, `reset_sync.sv`): programmable-period counter PWM (`pwm.sv`), missing-heartbeat cycle watchdog (`watchdog.sv`), signed Q8.8 range & threshold comparator (`threshold_comparator.sv`), single-shot task deadline monitor (`deadline_monitor.sv`), sticky priority-preserving `fault_latch.sv`, strict 4-state `safety_fsm.sv` (`INITIALIZE > FAIL_SAFE > WARNING > NORMAL`), APB-like synchronous `register_bank.sv` ([`register_map.md`](file:///Users/arpankailashgupta/Desktop/ChronosRT/docs/register_map.md)), Mode-0 `spi_slave.sv`, and `top.sv`.

---

## 14. RTL Implementation Highlights

Careful RTL safeguards eliminate inferred latches, multiple drivers, asynchronous clock-domain hazards, and Q8.8 sign errors (`0x8000` invalid sentinel). Notably, both `fault_latch.sv` and reference model `SafetySupervisorRef` enforce that `fault_clear` pulses only clear fault bits whose live conditions are *inactive*, preventing software clear commands from masking persistent overtemperature or stopped heartbeats. To resolve the single-cycle parallel flip-flop re-latch hazard identified during Phase 6 integration (`wdt_kick` + `fault_clear` asserted simultaneously), software sequences `pre_cmd` heartbeat recovery one clock edge ahead of `fault_clear`.

---

## 15. Multi-Level Verification Methodology

ChronosRT enforces verification across 5 independent tiers rather than relying on code coverage percentages alone:
1. **C++ Catch2 Unit & Integration Tests (`ctest --preset dev`, strict `g++-14`, & `asan`):** **`76 / 76` passing** across all three local compiler/sanitizer toolchains (`0` failures), including AddressSanitizer & UndefinedBehaviorSanitizer checks, unique-ID deadline collision rejection, busy-SPI autonomous transition contract assertions, and scheduler unique 8-bit `hw_job_id` allocation.
2. **Automated RTL Scoreboard (`fpga/testbench/run_rtl_tests.py`):** **13 / 13 cocotb + Verilator 5.055 tests passing** against Python golden model [`safety_golden.py`](file:///Users/arpankailashgupta/Desktop/ChronosRT/fpga/reference_models/safety_golden.py), covering 0/25/50/100% PWM boundaries, `N-1`/`N` watchdog boundaries, invalid register accesses, SPI Mode-0 boundaries, unique-ID collision rejection, SVA pipeline latency bounds (`sva_dl_ids_unique` / `sva_live_crit_latches_1cyc`), and VCD inspection.
3. **Synthesis, PnR & Static Timing (`fpga/synthesis/run_fpga_flow.sh`):** Yosys `0.71+220` (`slang`) + `nextpnr-himbaechel` + `gowin_pack` on Tang Nano 9K (`GW1NR-LV9QN88PC6/I5`).
4. **Java Headless TCP Client & GUI Test (`ChronosJavaClientTest`):** Verifies JSON parsing and live TCP fault/recovery loopback against `chronos_live_server`, plus verified Apple Silicon JavaFX `17.0.13` window instantiation.
5. **Reproducible Schema & Tamper Verification (`pytest tests/unit/`):** **`21 / 21` passing**, verifying schema invariants (`E01–E34`, Plots `01–26` & `fig26–fig31`), full resolved configuration exports (`resolved_configs/<EID>_resolved_config.json`), two-stage RAII provenance manifests (`E26–E34`), legacy classification (`E01–E25`), and 7 adversarial tamper tests (`test_provenance_tamper_detection`).

---

## 16. C++ / RTL Co-Simulation Architecture

`VerilatorSafetyBridge` (`cosimulation/`) wraps compiled `Vtop` inside `SafetySupervisorRtlDevs`, matching the exact DEVS port signature of abstract `SafetySupervisorDevs`. `VirtualTimeSync` converts 64-bit integer DEVS nanoseconds into exact RTL clock edges via 128-bit rational arithmetic without accumulated floating-point error ([`cosimulation_design.md`](file:///Users/arpankailashgupta/Desktop/ChronosRT/docs/cosimulation_design.md)). Two explicit modes eliminate silent cycle skipping:
- **`CycleAccurate` (`25 MHz`, `40 ns` tick):** True edge-by-edge Verilator verification; MMIO alignment bounded to exactly `240 ns` (`6` RTL cycles) and SPI Mode-0 to `7` cycles.
- **`HybridScaledClock` (`100 kHz` / `TICK_CE_DIV = 100`):** Documented discrete-time abstraction scaling timeout thresholds identically (`25,000` ticks vs. `6,250,000` for `250 ms` WDT), cutting `60`-step co-simulation runtime from `2351.23 ms` to `9.42 ms` (`249.5x` speedup) with `0` mismatches.

---

## 17. Experimental Methodology

All 25 scenarios (`E01–E25`) use JSON/CLI-pinned deterministic seeds and are reproducible end-to-end via `./scripts/run_experiments.sh dev`. Complete per-experiment definitions (objectives, hypotheses, independent/dependent variables, initial states, metrics, and statistical summaries) are cataloged in [`experiment_methodology.md`](file:///Users/arpankailashgupta/Desktop/ChronosRT/docs/experiment_methodology.md).

---

## 18. Verified Experimental Results (E01–E25)

### 18.1 Thermal & Control Baseline (`E01–E06`, Plots 01–08)
| Scenario / Variant | Provenance | Max Temp [°C] | Steady Err [°C] | Overshoot [°C] | Settling [s] | IAE [°C·s] | TV(u) | Key Observation |
|---|---|---:|---:|---:|---:|---:|---:|---|
| E01 Exact Step ($\Delta t=1\text{s}$) | `[Simulated / Math]` | 55.0 eq | — | — | — | — | — | `6.39e-14 °C` max error vs analytical (`RK4: 9.27e-10 °C`; `Euler: 0.0554 °C`) |
| E03 Hysteresis (`1.0 °C` band) | `[Simulated Result]` | 36.01 | 0.0621 | 1.01 | 499.70 | 420.34 | 55.0 | `55` hard actuator switches (limit cycle chatter) |
| E04 PI Nominal (`Kp=0.252, Ki=0.0128`) | `[Simulated Result]` | 36.02 | 4.3e-6 | 1.02 | 73.40 | 220.74 | 0.83 | Eliminates limit cycles (`0` relay switches) |
| E04 PI Aggressive (`Kp=0.37, Ki=0.045`) | `[Simulated Result]` | 35.64 | 7.0e-9 | 0.64 | 53.35 | 199.25 | 0.77 | Fastest clean response |
| E04 Anti-Windup (`OFF` vs `ON`) | `[Simulated Result]` | 41.39 vs 39.56 | 7.3e-4 vs 1.5e-6 | **6.39 vs 4.56** | 302.9 vs 234.3 | **849.98 vs 400.09** | 4.23 vs 2.45 | Conditional clamping cuts overshoot by `28.6%` & IAE by `52.9%` |
| E06 Noise $\sigma=0.35^\circ\text{C}$ (`Unfilt` vs `EMA`) | `[Simulated Result]` | 36.02 vs 36.04 | 0.0013 vs 0.0013 | 1.02 vs 1.04 | 73.76 vs 73.46 | 223.30 vs 223.63 | **1289.7 vs 112.8** | EMA cuts control actuator churn by **`91.3%`** |

### 18.2 Real-Time Scheduling & Virtual Networking (`E09–E14`, Plots 09–14)
- **E09 Communication Delay:** Rising end-to-end transport delay (`0` $\rightarrow$ `4000 ms` $\rightarrow$ `8000 ms` $\rightarrow$ `10000 ms`) raises overshoot (`1.02` $\rightarrow$ `1.46` $\rightarrow$ `2.15` $\rightarrow$ `2.50 °C`) and degrades settling (`73.25 s` $\rightarrow$ fails to settle within 2% band at `10,000 ms`, $\text{IAE} = 472.59$).
- **E10 Packet Loss:** Up to `50%` frame drop keeps steady error `< 0.01 °C`; at `85%` error rises to `0.386 °C`; at `95%` to `0.962 °C`.
- **E11 CAN Arbitration (`500 kbps`):** `390` frames (`52.65%` utilization, `1950 fps`), mean `535.6 us`, p95 `1021.1 us`, p99 `1161.8 us` — 100% bounded by Davis et al. (2007) WCRT (`540..1350 us`).
- **E12 Harmonic RTA & PIP:** Baseline `U = 38.0%` (`0` misses). Harmonic `U = 85.0% > U_LL (0.780)` passes exact RTA (`0` misses). Priority Inversion delays High task to `10.0 ms` (`1` miss); PIP restores `4.0 ms` response (`0` misses).
- **E13 & E14 EDF vs. RMS:** At `U = 91.67%`, EDF completes `0` misses (`0.0%`) while RMS suffers `100` misses (`20.0%`). Across overload (`U = 100.7% .. 121.6%`), EDF safety-task miss ratio escalates (`4.5%` $\rightarrow$ **`95.25%`**), while RMS maintains **`0.0%` safety misses**.

### 18.3 FPGA Synthesis, Fault Tolerance & Co-Simulation (`E07–E08, E15–E21, E25`, Plots 15–20, 25)
- **Module I (`[Synthesis / STA Estimate]` for Tang Nano 9K `GW1NR-LV9QN88PC6/I5`):** `2670 / 8640` LUT4 (`30%`), `574 / 6480` DFF (`8%`), `600 / 6480` ALU (`9%`), `720 / 4320` MUX2_LUT5 (`16%`), `17 / 71` IOB (`23%`); post-route $F_{\max} = \mathbf{48.11\text{ MHz}}$ with **`+16.25 ns` (`+16,252 ps`) slack** against the `27.00 MHz` (`37.037 ns`) clock constraint after enforcing unique-ID associative 8-slot `job_id[7:0]` supervision with retained expired-job flags.
- **Module H (`[RTL-Derived Result]` E16–E18):** `13/13` cocotb tests pass; `wdt_trip_to_failsafe_cycles = 2`, `temp_crit_to_failsafe_cycles = 2`, `failsafe_to_pwm_override_cycles = 1`.
- **Module J (`[RTL-Derived Result]` E20–E21):** `0/60` mismatches across both Cycle-Accurate (`30,000,004` ticks, `2351.23 ms`, max alignment err `280 ns` SPI / `240 ns` MMIO) and Hybrid (`120,004` ticks, `9.42 ms`); `0/401` closed-loop DEVS mismatches (`0.0 °C` plant diff, `79.62 ms` RTL vs `0.68 ms` abstract).
- **Module K (`[Simulated / RTL Result]` E07, E08, E15, E19, E25):** E07 sensor disconnect caught in `0.000 s` (`T_max = 35.86 °C`); E08a frozen ADC misses surge (`36.30 °C`) vs. E08b blackout WDT mitigation (`36.02 °C`); E15 WDT detected at `0.200 s` (`35.99 °C`); E19 5-fault overlap holds `FAIL_SAFE` until final clear at `45.200 s` (`36.02 °C`); E25 90 s RTL regression yields `0` RTL-vs-abstract mismatches and bit-exact deterministic replay.

---

## 19. Host Performance, Wall-Clock & HPC Scalability Analysis (`E22–E24`, Plots 21–24, 26)

**Benchmark Environment (`[Host Measurement]`):** Apple M2 (`8` cores: `4 Performance + 4 Efficiency`), `8 GiB` unified RAM, `macOS 27.2.1` (`Darwin 27.2.0 arm64`), `Apple Clang 21.0.0 -O2` + Homebrew `libomp 20.1.2`. *(Workstation measurements — not an HPC cluster).*

| Metric / Case | Wall Time | Host CPU Util | Median Jitter / Speedup | Key Finding |
|---|---:|---:|---:|---|
| E22 `ChronosPacer` 1x (sleep_until) | 2.0041 s | **0.14%** | `3.64 ms` jitter (RTF `0.9980`) | macOS kernel timer coalescing jitter vs near-zero CPU |
| E22 `ChronosPacer` 10x (sleep_until) | 0.3010 s | 1.43% | `1.03 ms` jitter (RTF `9.967`) | Clean speed scaling via `condition_variable` (`0` overruns) |
| E22 `ChronosPacer` Overload (`65 ms/step`) | 0.7464 s | 0.16% | `98.5%` overrun (RTF `0.670`) | Explicit lag accumulation (`246.4 ms` sync lag) |
| E22 `RT-Cadmium dev-rt` (`ChronoClock`) | 1.0000 s | **82.20%** | `0.006 ms` jitter (RTF `1.0000`) | Busy-yield spin achieves `6.5 us` median jitter via continuous polling |
| E23 Aligned `N=1 -> 10,000` (1.0 s) | `0.45 ms -> 3.76 s` | ~100% | `215.3k–716.2k ev/s` (`262.5 MB` peak) | Linear batching handles 10,000 systems (`117.0 MB` delta) |
| E23 Async Jitter `N=1 -> 500` | `0.074 ms -> 7.41 s` | ~100% | `5.46k ev/s` at `N=500` | Exposes Cadmium flat-vector `Coordinator` $O(N^2)$ scan |
| E24 Replications `256 x 30s` (`W = 1/2/4/8`) | `0.521 -> 0.131 s` | Multi-core | **`1.00x / 1.53x / 3.03x / 3.97x`** | `1952.1 reps/s` at 8W; `49.7%` eff due to 4E heterogeneity |
| E24 OpenMP `ParallelRootCoordinator` (`N=1000`) | `91.7 -> 42.2 -> 63.9 ms` | Multi-core | **`1.00x / 1.55x / 2.17x / 1.43x`** | Peaks on 4P (`54.4%` eff); regresses on 8T (`17.9%`) from barriers |

---

## 20. Discussion: Answering the Research Questions

All primary and secondary research hypotheses are strongly supported by reproducible evidence. Progressive refinement from `ThermalPlant` $\rightarrow$ `ChronosDevsSystem` $\rightarrow$ `VerilatorSafetyBridge` preserves functional equivalence (`0` mismatches) and deterministic execution across software and synthesizable RTL boundaries, provided clock-domain boundaries are explicitly modeled via exact rational cycle mapping (`VirtualTimeSync`) and 1-cycle sequential latch-clear ordering is respected. Meanwhile, three non-trivial emergent discoveries illustrate why empirical verification at every abstraction layer is indispensable: (1) single-sensor frozen-ADC blindness under stuck registers (`E08`), (2) Cadmium `Coupled::flatten()` leaf-ID collisions and flat `Coordinator` $O(N^2)$ degradation under unaligned async jitter (`E23–E24`), and (3) `dev-rt` busy-spin CPU saturation vs. barrier regression across heterogeneous `4P+4E` cores (`E22`, `E24`).

---

## 21. Limitations & Threats to Validity

ChronosRT maintains explicit scope boundaries ([`known_limitations.md`](file:///Users/arpankailashgupta/Desktop/ChronosRT/docs/known_limitations.md)):
1. **No Physical Hardware or HIL Claims:** All plants, CAN frames, MCUs, and FPGAs execute purely in software and Verilator RTL simulation; synthesis STA reflects `nextpnr-himbaechel` device models, not physical silicon.
2. **No Functional Safety Certification:** Maximum-cooling fail-safe behavior assumes the simplified enclosure thermal model and makes no IEC 61508 / ISO 26262 / DO-254 compliance claims.
3. **Soft Non-RT Host OS:** General-purpose macOS user-space threads suffer `~1–7 ms` timer coalescing/scheduling jitter and cannot enforce hard real-time bounds.
4. **Trace Equivalence $\neq$ Formal Proof:** Passing `E20` proves zero discrepancy along tested closed-loop and scripted traces, not exhaustive symbolic model checking across unbounded state spaces.
5. **Single-Channel Fault Blindness (`E08`):** Single-sensor architecture cannot catch stuck readings with advancing counters without model residuals or redundant sensors.

---

## 22. Future Work

Natural extensions aligned with ARSLab research include: (1) migrating the optional MCU task layer to **FreeRTOS** running on `qemu-system-arm` (`mps2-an385` / `lm3s6965evb`); (2) implementing **SymbiYosys (`sby`)** formal bounded model checking assertions on `safety_fsm.sv` & `fault_latch.sv`; (3) adding dual-channel temperature plausibility checking to detect `E08`-style stuck ADCs; and (4) evaluating priority-heap event coordinators to eliminate flat-list `O(N^2)` overhead under asynchronous multi-thousand-node network traffic.

---

## 23. Conclusion

ChronosRT delivers a feature-frozen, end-to-end open-source DEVS and FPGA RTL co-simulation testbed unifying control theory, discrete-event simulation, real-time OS scheduling, CAN/SPI communication, SystemVerilog hardware synthesis, fault injection, local TCP JSON visualization, and multicore scalability analysis across 34 documented experiments (`E01–E34`) and 32 data-backed plots (`plot01–plot26`, `fig26–fig31`). All Phase 10–11 temporal-refinement hardening, ISO C++17 `Uint128` portability (`77/77` CTest across Apple Clang `dev`/ASan+UBSan, Ubuntu GCC/Clang `dev`/ASan+UBSan in CI Run `48812653676`, and local strict `g++-14`), serialized RTL burst semantics with autonomous busy-SPI pin publishing, unique-ID associative 8-slot `job_id[7:0]` hardware deadline monitoring (`48.11 MHz` STA), integrated frozen-sensor monitoring (`E34`), event-level transition matching (`E33`), full resolved config export (`resolved_configs/`), and tamper-evident two-stage RAII SHA-256 provenance (`21/21` pytest) preserve complete methodological transparency and cross-platform reproducibility across Apple Silicon macOS and Ubuntu Linux (`7/7` CI jobs passing).

---

## 24. References

Full citations, DOIs, arXiv links, and pinned tool versions are maintained in [`references.md`](file:///Users/arpankailashgupta/Desktop/ChronosRT/docs/references.md), covering Zeigler et al. (PDEVS), ARSLab Cadmium v2 (`main: f0f3ed24`, `dev-rt: f7d8409b`), Liu & Layland (1973), Joseph & Pandya (1986), Sha et al. (1990), Davis et al. (2007), Verilator (`5.055`), cocotb (`2.1.0`), Yosys (`0.71+220`) / `slang` / `nextpnr-himbaechel` (`0.11.1`), and OpenJFX (`17.0.13`).

---

## 25. Appendices

- **Appendix A — Experiment Output & Plot Index:** `results/raw/e01_summary.json` .. `results/raw/e26_e33_integrated_summary.json`, `results/raw/execution_manifests/E26_manifest.json` .. `E34_manifest.json`, `results/processed/generated_tables.md`, and `results/plots/` (`26` core `plot01–plot26` + `6` Phase 9/10 `fig26–fig31`).
- **Appendix B — Verification Artifacts:** `ctest --preset dev` (`77/77`), `ctest --preset asan` (`77/77`), GitHub Actions CI Run `48812653676` (`7/7` jobs passing: `ubuntu-gcc`, `ubuntu-clang`, `macos-apple-silicon`, `rtl-lint-and-cocotb`, `fpga-synthesis`, `python-verification`, `java-client-and-javafx`), `fpga/testbench/run_rtl_tests.py` (`13/13` cocotb suites), `pytest tests/unit/` (`21/21`), `visualization/javafx/test/ChronosJavaClientTest.java` (`JAVA_LIVE_TCP_ROUNDTRIP_PASS`), `results/synthesis_reports/nextpnr_pnr.log`.
- **Appendix C — Reproduction Commands:**
  ```bash
  ./scripts/check_environment.sh
  ./scripts/build.sh dev && ./scripts/run_tests.sh dev
  ./scripts/run_experiments.sh dev && ./scripts/generate_reports.sh
  bash visualization/javafx/build_javafx.sh && bash visualization/javafx/run_dashboard.sh
  ```
