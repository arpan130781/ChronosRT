# System Architecture & Subsystem Interfaces

## 1. High-Level Layered Architecture

ChronosRT strictly separates **modeling**, **simulation execution**, **real-time/network infrastructure**, **RTL verification/co-simulation**, **fault injection**, and **visualization**.

```text
+-----------------------------------------------------------------------+
|                       Experiment & Presentation                       |
|   JavaFX GUI (TCP NDJSON Client)  |  Python Analysis & Plot Suite     |
+-----------------------------------+-----------------------------------+
                                    | Local TCP (127.0.0.1) / CSV & JSON
+-----------------------------------v-----------------------------------+
|                   Experiment Orchestration & Config                   |
|   ExperimentController | CLI Runner | FaultInjector | Metrics Logger  |
+-----------------------------------+-----------------------------------+
                                    |
+-----------------------------------v-----------------------------------+
|               Cadmium v2 PDEVS Simulation Engine (main)               |
|         RootCoordinator / ParallelRootCoordinator (or WallPacer)      |
+-----------+-----------------------+-----------------------+-----------+
            |                       |                       |
+-----------v-----------+ +---------v-----------+ +---------v-----------+
|  Physical Environment | |  Virtual MCU Node   | | Virtual Network     |
|  - ThermalPlant       | |  - RMS/EDF Scheduler| | - Virtual CAN Bus   |
|  - TemperatureSensor  | |  - Hysteresis/PI    | | - Virtual SPI Bus   |
|  - CoolingActuator    | |  - Heartbeat Task   | | - Virtual UART      |
+-----------+-----------+ +---------+-----------+ +---------+-----------+
            ^                       | SPI Transactions        |
            |                       v                         |
            |        +--------------+---------------+         |
            |        |   FPGA Safety Arbitration    |         |
            |        |  Mode A: Abstract DEVS Model |         |
            |        |  Mode B: Verilator C++ Bridge|         |
            |        +--------------+---------------+         |
            |                       |                         |
            |        +--------------v---------------+         |
            |        | Synthesizable SystemVerilog  |         |
            |        | Watchdog | SafetyFSM | PWM   |         |
            |        | Comparator | RegBank | SPI   |         |
            |        +--------------+---------------+         |
            |                       |                         |
            +-----------------------+ (Effective Duty u_eff)  |
```

---

## 2. Subsystem Responsibilities & Dependency Direction

1. **`core/` (Module A — Standalone Educational DES Engine):**
   - Zero dependency on Cadmium or Verilator.
   - Provides `SimulationClock` (`int64_t` ns), `EventQueue` (min-heap with `(timestamp_ns, sequence_id, priority)` deterministic tie-breaking), `EventEngine` (loop protection + cancellation), and `EventLogger`.
2. **`models/` (Modules B & C + Reference Logic):**
   - Pure C++17 domain math and control algorithms decoupled from DEVS wrappers so unit tests can validate physics and control directly against analytical formulas before DEVS integration:
     - `ThermalPlantModel`: closed-form exponential step integration over arbitrary $\Delta t$ for piecewise-constant $(P_{\text{heat}}, T_{\text{amb}}, u)$ plus RK4 cross-check mode.
     - `SensorModel`: quantization, Gaussian noise (seeded `std::mt19937_64`), bias, disconnect, freeze.
     - `HysteresisController` & `PIController`: anti-windup back-calculation/clamping, stale-measurement safety fallback.
     - `SafetySupervisorRef`: bit-exact behavioural reference matching FPGA Q8.8 fixed-point thresholds and FSM priority rules.
3. **`realtime/` (Module E):**
   - Virtual CPU scheduler (`Scheduler`, `RMSScheduler`, `EDFScheduler`, `ResponseTimeAnalyzer`, `WallClockPacer`).
   - Models task release, execution budget consumption, preemption, priority inversion / PIP mutexes, and deadline misses as discrete events consumed by Cadmium wrapper models.
4. **`network/` (Module F):**
   - `VirtualCanBus`: priority queue keyed by 11-bit CAN ID, non-preemptive frame serialization, bit-stuffing approximation, delay/jitter/loss fault injection.
   - `VirtualSpiMaster` & `VirtualUartChannel`.
5. **`devs/` (Module D):**
   - Thin Cadmium v2 `Atomic<S>` adapters wrapping `models/`, `realtime/`, `network/`, and `cosimulation/`, assembled into hierarchical `Coupled` models (`ThermalPlantSubsystem`, `VirtualMcuSubsystem`, `SafetySubsystem`, `ChronosSystem`).
   - **Rule:** Atomic models do **not** read global variables or call `std::rand()`; all parameters and RNG seeds are injected via immutable config structs at construction.
6. **`fpga/` & `cosimulation/` (Modules G, H, I, J):**
   - `fpga/rtl/`: 12 synthesizable SystemVerilog modules (`top.sv` integrating `clock_enable`, `reset_sync`, `counter`, `pwm`, `watchdog`, `threshold_comparator`, `safety_fsm`, `deadline_monitor`, `register_bank`, `spi_slave`, `fault_latch`).
   - `cosimulation/`: `VerilatorBridge` wrapping `Vtop`, `TimeSynchronizer` converting between `int64_t` simulation nanoseconds and RTL clock ticks, `SpiRegisterAdapter`, and `EquivalenceChecker`.
7. **`fault_injection/` (Module K):**
   - External scenario injector producing scheduled fault events (`FaultEvent`) routed into sensor, network, scheduler, controller, and FPGA input ports without modifying internal model logic.
8. **`visualization/` (Module M):**
   - Standalone JavaFX client connecting over local TCP (`127.0.0.1:9090` configurable) receiving NDJSON state snapshots and sending control/fault commands.

---

## 3. Typed Inter-Subsystem Message Contracts

All Cadmium ports use strongly typed immutable structs supporting `operator<<` for deterministic logging:

- `TemperatureSample { int64_t timestamp_ns; double temp_c; int16_t temp_q8_8; bool valid; uint64_t seq; }`
- `ControlCommand { int64_t timestamp_ns; double duty_norm; uint16_t duty_per_mille; uint64_t seq; bool valid; }`
- `HeartbeatMsg { int64_t timestamp_ns; uint32_t seq; bool task_completed_on_time; }`
- `CanFrame { uint16_t cob_id_11bit; uint8_t dlc; std::array<uint8_t, 8> payload; int64_t enqueue_ns; int64_t tx_done_ns; }`
- `SpiTransaction { bool write; uint8_t addr; uint16_t wdata; uint16_t rdata; int64_t timestamp_ns; }`
- `ActuatorOutput { int64_t timestamp_ns; uint16_t effective_duty_per_mille; double u_effective; uint8_t safety_state; uint16_t fault_flags; bool override_active; }`
- `FaultCommand { uint32_t fault_id; FaultTarget target; FaultType type; int64_t start_ns; int64_t duration_ns; double param; uint64_t seed; }`

---

## 4. Deviation Policy from Proposed Template Layout

Per project guidelines, **no empty directories or placeholder files** are created in Phase 0. Subsystem directories (`core/`, `models/`, `devs/`, `realtime/`, `network/`, `fpga/`, `cosimulation/`, `fault_injection/`, `visualization/`, `configs/`, `experiments/`, `analysis/`, `results/`) will be materialized cleanly in the exact phase where their verified implementation begins.
