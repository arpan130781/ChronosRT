# Project Overview, Feasibility Assessment & Roadmap

## 1. Executive Feasibility Assessment

**Conclusion:** **Feasible on Apple Silicon macOS (`arm64`)** for all Core and most Advanced deliverables using 100% free and open-source software, provided two verified platform boundaries are respected:

1. **FPGA & Verification Toolchain Strategy:** While `verilator`, `yosys`, `nextpnr-himbaechel`, `cocotb`, and `gtkwave` are not currently installed on the host `PATH`, YosysHQ distributes a single native Apple Silicon binary bundle (`oss-cad-suite-darwin-arm64`) that includes Verilator, Yosys (+ `yosys-slang` for SystemVerilog), `nextpnr-himbaechel` + Apicula (supporting the Gowin `GW1NR-LV9QN88PC6/I5` Tang Nano 9K target), `iverilog`, `cocotb`, GTKWave, and Surfer. Linux GitHub Actions CI (`ubuntu-latest`) serves as a secondary reproducible verification environment.
2. **Real-Time & RTOS Execution Boundaries:**
   - **Cadmium v2 RT Clock (`dev-rt`):** Inspection of `SimulationEverywhere/cadmium_v2` confirms that the `main` branch (`f0f3ed24`) implements virtual-time sequential and OpenMP parallel PDEVS (`RootCoordinator`, `ParallelRootCoordinator`), whereas the `dev-rt` branch (`f7d8409b`) introduces `RealTimeRootCoordinator` and `ChronoClock` (`std::chrono::steady_clock`) explicitly supporting Linux, macOS, and Windows. Because `dev-rt` modifies header paths relative to `main`, ChronosRT treats Cadmium `main` as the pinned deterministic simulation core and isolates host wall-clock pacing behind a dedicated adapter/branch evaluation.
   - **Hard Real-Time & QEMU/FreeRTOS:** General-purpose macOS is not a hard real-time operating system. Core real-time scheduling experiments (RMS, EDF, priority inversion, response-time analysis) execute deterministically inside our virtual event-driven processor model (Module E). Optional FreeRTOS execution under QEMU (`qemu-system-arm`) is classified strictly as an Advanced extension so it cannot block core research milestones.
3. **Host Hardware Capacity:** The host machine provides an Apple M2 (8 cores: 4 performance + 4 efficiency) and 8 GiB unified RAM.
   - **Impact on Module N (Scalability):** 8 GiB RAM is ample for 1 to 1,000 coupled thermal/controller instances (~few KB per model instance), and potentially 10,000 lightweight instances if logging is disabled or buffered, though 10,000 instances with full CSV tracing or Verilator RTL instances would become memory- and I/O-bound. Scalability benchmarks will explicitly measure RSS memory and separate simulation compute cost from logger I/O overhead.

---

## 2. Core vs. Advanced Feature Classification

| Scope Tier | Subsystem / Capability | Rationale |
|---|---|---|
| **Core (Must Complete First)** | **Module B:** Analytical & ODE thermal plant | Mathematical ground truth for all downstream validation |
| **Core** | **Module A:** Educational standalone C++ DES engine | First-principles understanding of event queues & simultaneous ordering |
| **Core** | **Module C:** Open-loop, Hysteresis, Anti-windup PI controller | Baseline and closed-loop control verification |
| **Core** | **Module D:** Cadmium v2 formal atomic & coupled DEVS models | Core Carleton ARSLab PDEVS methodology |
| **Core** | **Module E:** Virtual RTOS scheduler (RMS, EDF, RTA, priority inversion) | Quantitative verification of scheduling theory vs. simulated execution |
| **Core** | **Module F (Core):** Message-level Virtual CAN, transaction-level SPI/UART | Distributed network delay/jitter/loss impact without premature electrical complexity |
| **Core** | **Module G:** Synthesizable SystemVerilog FPGA safety supervisor (12 modules) | Actual hardware-description implementation of safety override & monitors |
| **Core** | **Module H:** Verilator + cocotb automated RTL verification & VCD/FST waveforms | Automated scoreboard, boundary, fault-priority, and regression verification |
| **Core** | **Module I:** Yosys (`slang`) + `nextpnr-himbaechel` synthesis/PnR/STA (Tang Nano 9K) | Resource, critical-path, and timing-slack metrics |
| **Core** | **Module J:** Verilator C++/Cadmium co-simulation + abstract-vs-RTL equivalence | Answers the primary research question on model continuity |
| **Core** | **Module K:** Reproducible Fault Injection framework | Controlled evaluation of sensor, network, CPU, and watchdog faults |
| **Core** | **Experiments E01–E21, E25 & Core Plots + Research Report** | Evidence-based answers to research questions |
| **Advanced (Post-Core)** | **Module F (Adv):** Detailed CAN bit-stuffing / bit-level SPI RTL protocol stress | Refinement beyond transaction-level bus latency |
| **Advanced** | **Module L:** Wall-clock-paced simulation (`ChronoClock` / RT-Cadmium `dev-rt`) | Host pacing, overrun, and synchronization-error characterization (E22) |
| **Advanced** | **Module M:** JavaFX real-time telemetry & control dashboard (JSON over TCP) | Interactive visualization decoupled from headless simulation core |
| **Advanced** | **Module N:** 1–10,000 instance scalability + multicore worker pools | Throughput, speedup, and efficiency analysis (E23, E24) |
| **Advanced** | **Optional Extensions:** FreeRTOS on `qemu-system-arm` (`lm3s6965evb`/`mps2-an385`), SymbiYosys formal assertions | Stretch goals only after core thesis is complete and verified |

---

## 3. Milestone-Based Implementation Roadmap

Schedule calibrated for systematic single-engineer progression (~20 weeks notional, executed incrementally by verified milestones):

| Phase | Target Modules | Key Exit Criteria | Status |
|---|---|---|---|
| **Phase 0** | Research, Planning, Environment, Scaffold | 14 deliverables authored, environment verified, CMake/CTest scaffold compiles & passes | **Completed** |
| **Phase 1** | Modules B & A (Thermal Plant + Educational DES) | Analytical vs. numerical thermal error $< 10^{-4}\,\text{K}$; DES unit tests (tie-break, cancellation, zero-time guard) pass; E01/E02 plots generated | **Completed** |
| **Phase 2** | Module C (Open-loop, Hysteresis, PI Control) | PI tuning report, anti-windup & stale-sensor safety verified (E03–E06, Plots 3–8) | **Completed** |
| **Phase 3** | Module D (Cadmium v2 Formal DEVS System) | All 9 atomic + hierarchical coupled models match Phase 1–2 traces deterministically | **Completed** |
| **Phase 4** | Modules E & F-Core (Virtual RT Scheduler + Network) | RMS/EDF/RTA match Liu & Layland / Joseph & Pandya predictions; CAN/SPI latency models verified (E09–E14, Plots 9–14) | **Completed** |
| **Phase 5** | Modules G, H, I (FPGA RTL, Verification, Synthesis) | All 12 SV modules pass Verilator + cocotb scoreboards; Yosys + nextpnr-himbaechel complete for `GW1NR-LV9QN88PC6/I5` (E16–E18, Plots 16–18) | **Completed** |
| **Phase 6** | Module J (C++/Verilator Co-Simulation) | Cycle-accurate & hybrid modes execute; abstract vs. RTL observable equivalence verified (E20–E21, Plots 19, 20, 25) | **Completed** |
| **Phase 7** | Module K (Fault Injection & Core Experiments) | E01–E21 & E25 automated, reproducible CSV/JSON outputs + publication plots generated | **Completed** |
| **Phase 8** | Modules L, M, N (Wall-Clock RT, JavaFX, HPC Scaling) | E22–E24 benchmarked; JavaFX dashboard streams live local TCP telemetry; full research report finalized | **Completed (Current)** |

---

## 4. Living Progress Tracker

- **Completed Tasks:**
  - **Phase 0:** Verified macOS 27.2.1 Apple Silicon M2 environment, `SimulationEverywhere/cadmium_v2` branches, CMake/Ninja/Clang+libomp build, and architecture documentation.
  - **Phase 1:** Created `.venv` (`numpy`, `scipy`, `pandas`, `matplotlib`, `pytest`), implemented **Module B** (`ThermalPlant` with closed-form exponential, RK4, Forward Euler solvers) and **Module A** (`SimulationClock`, `EventQueue`, `MessageBus`, `EventLogger`, `EventEngine`), passed 15/15 Catch2/CTest tests across `dev` and `asan`, and ran Experiments **E01** & **E02** generating Plots 1 & 2.
  - **Phase 2:** Implemented **Module C** (`TemperatureSensor`, `CoolingActuator`, `OpenLoopController`, `HysteresisController`, `PIController` with pole-placement tuning, conditional anti-windup, EMA filtering, and invalid/stale sensor fallbacks), passed 21/21 Catch2/CTest checks (`dev` & `asan`) + 6/6 pytest schema checks, and executed **E03–E06** generating Plots 3–8.
  - **Phase 3:** Pinned `SimulationEverywhere/cadmium_v2` (`f0f3ed248f4f847b819a0e07e5865136b1d23cc9`), implemented **Level 4 `SafetySupervisorRef`** (`models/safety_reference/`), all **9 formal PDEVS atomic models**, and **3 hierarchical coupled levels** (`PlantLoopCoupled`, `ControlSafetyCoupled`, `ChronosDevsSystem`), verifying `< 1e-11 °C` equivalence to Phase 2, deterministic stochastic replay, confluent transitions, hierarchical/flattened/OpenMP `ParallelRootCoordinator` agreement, and **30/30** Catch2/CTest passes across `dev` and `asan`.
  - **Phase 4:** Implemented **Module E** (`VirtualCpuScheduler` for RMS, EDF, context-switch overhead, Priority Inversion vs. Priority Inheritance Protocol, and `ResponseTimeAnalyzer` for Joseph & Pandya exact RTA) and **Module F-Core** (`VirtualCanBus` with Davis et al. 2007 WCRT, `VirtualSpiBus`, `VirtualUartChannel`), passed **39/39** Catch2/CTest checks (`dev` & `asan`) + **8/8** pytest output checks, and completed **E09–E14** generating Plots 9–14.
  - **Phase 5:** Installed native `oss-cad-suite-darwin-arm64` (`2026-12-09`), authored **Module G** (`12` synthesizable SystemVerilog RTL modules in `fpga/rtl/`), **Module H** (`safety_sva.sv`, `safety_golden.py`, `12` cocotb+Verilator 5.055 suites `13/13` passing, VCD waveform suite `E16–E18`, Plots 16–18), and **Module I** (Tang Nano 9K `GW1NR-LV9QN88PC6/I5` synthesis, PnR, STA achieving `60.91 MHz` post-route $F_{\max}$ / `+20.62 ns` slack vs. `27 MHz` constraint, and `top_tangnano9k.fs` generation).
  - **Phase 6:** Implemented **Module J** (`cosimulation/` C++/Verilator co-simulation engine with `VirtualTimeSync` 128-bit rational sync, `RtlRegisterBridge`, `VerilatorSafetyBridge` supporting `25 MHz` Cycle-Accurate MMIO & SPI Mode-0 and `100 kHz` Hybrid Scaled-Clock RTL modes, `SafetySupervisorRtlDevs` + `ChronosDevsRtlSystem`, and `EquivalenceChecker`), verified **44/44** Catch2/CTest passes and `100.0%` observable equivalence across **E20** & **E21** (Plots 19, 20, 25).
  - **Phase 7:** Implemented **Module K** (`fault_injection/` standalone `FaultCampaignEngine` with JSON campaign loader/serializer, fault-ID isolated multi-fault tracking in `devs/adapters/include/chronos/devs/fault_tracker.hpp`, deterministic schedule compiler, and fault lifecycle timeline analyzer covering initiation/detection/override/recovery), passed **47/47** Catch2/CTest checks across `dev` and `asan` + **13/13** cocotb + **15/15** pytest, and completed **E07, E08, E15, E19, E25** (including `0` RTL-vs-abstract mismatches across end-to-end 90 s regression) with **Plot 15**.
  - **Phase 8 (Final):** Implemented **Module L** (`realtime/wall_clock/` zero-spin `WallClockPacer`, isolated `chronos_rt_cadmium_eval` benchmarking real `dev-rt ChronoClock`, Experiment **E22**), **Module M** (`visualization/server/` POSIX TCP JSON bridge + `visualization/javafx/` OpenJFX 17 interactive monitoring/control dashboard), **Module N** (`experiments/scalability/` **E23** 1–10,000 model scaling & **E24** multicore worker pools vs. `ParallelRootCoordinator` OpenMP), **Plots 21–24 & 26** (completing all 25 mandatory plots + supplementary E22 visualization), **docs/experiment_methodology.md**, expanded **docs/learning_guide.md**, and final 25-section **docs/research_report.md**.
- **Pending Immediate Next Task:** All Core and scoped Advanced phases complete; optional future hardware-adjacent extensions (`FreeRTOS/QEMU` & formal `sby`) documented in `docs/research_report.md` Future Work.
- **Current Blockers:** Homebrew API `curl` shim returns SSL error 60 on this host (resolved cleanly for Python/C++/FPGA via `.venv`, CMake `FetchContent`, and `/usr/bin/curl` OSS CAD Suite tarball).
