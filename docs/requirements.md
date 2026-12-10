# System Requirements Specification

All requirements use stable identifiers (`FR-*`, `NFR-*`, `SR-*`, `TR-*`) tracked in [`docs/verification_plan.md`](verification_plan.md).

---

## 1. Functional Requirements (`FR`)

| ID | Category | Requirement |
|---|---|---|
| **FR-01** | Thermal Plant | Implement a first-order lumped thermal model $C_{\text{th}}\frac{dT}{dt} = P_{\text{heat}} - \frac{T - T_{\text{amb}}}{R_{\text{th}}} - P_{\text{cool}} u$ supporting time-varying $P_{\text{heat}}$, $T_{\text{amb}}$, and $u \in [0, 1]$, validated against closed-form analytical step solutions. |
| **FR-02** | DES Engine | Implement a standalone pedagogical C++ discrete-event simulation engine (Module A) with integer timestamps, deterministic priority-queue ordering, event cancellation, reproducible RNG, tracing, and Zeno (zero-time loop) protection. |
| **FR-03** | Controllers | Implement open-loop, on/off hysteresis, and anti-windup PI cooling controllers in C++ with configurable sample time, output clamping $u \in [0, 1]$, reset, and safe handling of invalid/stale sensor readings. |
| **FR-04** | DEVS Models | Implement all 9 formal atomic PDEVS models (`ThermalPlant`, `TemperatureSensor`, `Controller`, `CoolingActuator`, `CommunicationNetwork`, `SafetySupervisor`, `FaultInjector`, `ExperimentController`, `Logger`) and hierarchical coupled models in Cadmium v2. |
| **FR-05** | Real-Time Scheduler | Implement an event-driven virtual CPU scheduler supporting fixed-priority preemptive RMS, dynamic-priority EDF, configurable context-switch overhead, shared-resource blocking (priority inversion vs. inheritance), and analytical RTA comparison. |
| **FR-06** | Communication | Implement virtual CAN (11-bit arbitration, non-preemptive frame duration, queueing delay, drops/retransmission), transaction-level/bit-level SPI interface, and configurable UART diagnostic channel. |
| **FR-07** | FPGA RTL | Implement a synthesizable SystemVerilog safety supervisor (`clock_enable`, `reset_sync`, `counter`, `pwm`, `watchdog`, `threshold_comparator`, `safety_fsm`, `deadline_monitor`, `register_bank`, `spi_slave`, `fault_latch`, `top`) supporting `INITIALIZE`, `NORMAL`, `WARNING`, and `FAIL_SAFE` states. |
| **FR-08** | RTL Verification | Verify all FPGA RTL modules using Verilator and cocotb with directed tests, boundary tests, recorded-seed randomized tests, reference-model scoreboards, and VCD/FST waveform dumps. |
| **FR-09** | FPGA Synthesis | Synthesize, place, route, and perform static timing analysis on the RTL subsystem using open-source tooling (`Yosys` + `slang` + `nextpnr-himbaechel` + `Apicula`) targeting `GW1NR-LV9QN88PC6/I5` (Tang Nano 9K). |
| **FR-10** | Co-Simulation | Couple Verilator-compiled C++ RTL (`Vtop`) into Cadmium v2 via a deterministic Co-Simulation Adapter supporting both Cycle-Accurate and documented Hybrid/Abstract modes, verifying observable equivalence against the DEVS `SafetySupervisor`. |
| **FR-11** | Fault Injection | Support reproducible timestamped fault injection (sensor disconnect/freeze/bias/invalid, thermal spike, CAN delay/jitter/loss, CPU overload, deadline miss, missing heartbeat, controller crash, simultaneous faults, mid-run reset) with recovery policies. |
| **FR-12** | Experiment Suite | Execute automated, reproducible experiments `E01`–`E25` generating machine-readable CSV/JSON outputs and publication-quality plots. |
| **FR-13** | Visualization (Adv) | Provide a decoupled JavaFX dashboard communicating over local TCP NDJSON with live telemetry plots and runtime control/fault injection while keeping headless CLI simulation independent of JavaFX. |
| **FR-14** | HPC & RT (Adv) | Provide wall-clock-paced simulation benchmarking (`ChronoClock`/pacer) and scalability/multicore replication throughput benchmarks (`1` to `10,000` systems, `1..8` workers). |

---

## 2. Safety-Model & Fault-Handling Requirements (`SR`)

*(Note: These specify simulated model behavior and must **not** be represented as compliance with industrial functional safety standards.)*

| ID | Simulated Safety Rule |
|---|---|
| **SR-01** | Normal controller commands (`u_ctrl` / `req_duty`) shall only drive the actuator when the FPGA Safety FSM is in `NORMAL` or `WARNING` state and no active critical/latch fault requires override. |
| **SR-02** | Upon missing controller heartbeat for $\ge N_{\text{wdt}}$ watchdog clock-enable cycles, missing deadline completion, invalid sensor sentinel (`0x8000` / invalid flag), or temperature $T \ge T_{\text{crit}}$ (`55.0°C`), the FPGA Safety FSM shall transition to `FAIL_SAFE` within $\le 2$ `clk_sys` cycles of event detection and force `eff_duty = safe_duty` (default `1000`, i.e., 100% cooling). |
| **SR-03** | Critical faults shall latch in `FAULT_FLAGS` (`fault_latch`) and persist in `FAIL_SAFE` even after the transient fault condition disappears, until (a) no active fault condition persists AND (b) an explicit valid software fault-clear/recovery write occurs in accordance with configured recovery policy. |
| **SR-04** | Simultaneous faults shall follow deterministic strict priority: `INVALID_SENSOR / CRIT_OVERTEMP` $\ge$ `WATCHDOG_TIMEOUT / DEADLINE_MISS` $>$ `WARN_OVERTEMP`. |
| **SR-05** | Controller software or stale sensor measurements ($t - t_{\text{last\_valid}} > \tau_{\text{stale}}$) must default to a deterministic safe local command (`u = 1.0` or last-bounded hold per policy) without integral windup. |

---

## 3. Non-Functional & Engineering Requirements (`NFR`)

| ID | Category | Requirement |
|---|---|---|
| **NFR-01** | Software-Only Constraint | 100% executable locally on Apple Silicon macOS using FOSS tools; zero physical hardware, zero paid software dependencies. |
| **NFR-02** | Determinism | Given identical configuration JSON and PRNG seed, virtual simulations and RTL co-simulations shall produce bit-identical state/event outputs across repeated runs. |
| **NFR-03** | Time Integrity | Core timing adapters shall represent time as exact integer nanoseconds (`int64_t`) or exact RTL clock cycles (`uint64_t`) to prevent cumulative floating-point drift. |
| **NFR-04** | Build & Sanitizers | Clean compilation under C++17 with `-Wall -Wextra -Wpedantic -Wconversion -Wsign-conversion -Werror` and clean runs under ASan + UBSan. |
| **NFR-05** | Decoupling | Headless simulation, fault injection, and regression tests must run without JavaFX or GUI dependencies; fault injection must remain external to models under test. |
| **NFR-06** | Scientific Integrity | Every published metric and plot must clearly state its provenance (mathematical prediction, DEVS simulation, RTL simulation, synthesis estimate, or host wall-clock measurement) and derive directly from saved experiment files. |
