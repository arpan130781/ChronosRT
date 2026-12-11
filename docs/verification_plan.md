# Verification, Validation & Requirement Traceability Plan

## 1. Multi-Level Verification Strategy

1. **Level 1 (Mathematical Validation):** Compare C++ thermal plant states against closed-form analytical exponential solutions $T(t)$ over step and piece-wise inputs (`|T_sim - T_exact| < 1e-6 °C`).
2. **Level 2 (DES & Controller Unit Tests):** Automated Catch2/CTest suites testing event ordering, simultaneous timestamps, cancellation, Zeno termination, PI anti-windup, and stale-sensor safety fallbacks.
3. **Level 3 (DEVS Formal & Determinism Checks):** Cadmium v2 atomic/coupled trace tests verifying identical CSV logs across repeated runs and checking confluent transitions ($\delta_{\text{con}}$) when internal and external events collide.
4. **Level 4 (Scheduling & Network Verification):** Cross-check virtual RMS/EDF simulated response times and CAN queuing delays against Python reference implementations of Liu & Layland (1973), Joseph & Pandya (1986), and Davis et al. (2007).
5. **Level 5 (RTL Automated Verification):** Verilator + cocotb directed, boundary, and seeded randomized testbenches with a Python golden scoreboard verifying every module (`pwm` 0/50/100%, `watchdog` boundary $N-1$ vs $N$, `threshold_comparator` signed Q8.8, simultaneous faults, invalid SPI addresses, reset recovery) + VCD/FST inspection.
6. **Level 6 (Synthesis & Co-Simulation Equivalence):** Yosys (`slang`) + `nextpnr-himbaechel` clean synthesis/PnR/STA on `GW1NR-LV9QN88PC6/I5` (`48.11 MHz` post-route at `27.00 MHz` target, `+16.25 ns` slack), followed by event-level transition trace comparison (`E33`, `EquivalenceChecker::compare_event_transitions`) and scripted verification (`E20`) between Abstract `SafetySupervisor` and Verilator `Vtop`.
7. **Level 7 (System Regression & Reproducibility):** End-to-end `E01`–`E34` automation scripts regenerating all CSV/JSON artifacts, execution manifests (`execution_manifests/*.json`), and plots with deterministic seeds.

---

## 2. Requirement-to-Test & Experiment Traceability Matrix

| Req ID | Implementing Module(s) | Automated Verification Suite | Mapped Experiments |
|---|---|---|---|
| **FR-01** | `models/thermal_plant` | `test_thermal_plant` (exact analytical, `ConvectiveAmbientLimited` ambient floor, ASan/UBSan) | `E01`, `E02`, `E26` |
| **FR-02** | `core/` | `test_event_engine`, `core/logging/provenance.hpp` (tie-break, cancel, Zeno loop, SHA-256 provenance) | `E26`–`E34` |
| **FR-03** | `models/controllers`, `models/sensors` | `test_control_system` (anti-windup, polarity, stale fallback, `FrozenSensorMonitor`) | `E03`–`E06`, `E34` |
| **FR-04** | `devs/atomic`, `devs/coupled` | `test_devs_system` (determinism, confluent check, `FrozenSensorMonitorDevs`, `OnlineCpuSchedulerDevs`) | `E01`–`E10`, `E25`–`E34` |
| **FR-05** | `realtime/` | `test_realtime_scheduler` (multi-taskset RMS/EDF/PIP vs Joseph–Pandya RTA) | `E12`–`E14`, `E26`, `E28` |
| **FR-06** | `network/` | `test_network_models` (CAN per-COB stats/drop/arbitration, SPI, UART) | `E09`–`E11`, `E27` |
| **FR-07** | `fpga/rtl/*.sv` | Verilator `--lint-only -Wall --assert` (`top` & `chronos_top_tb` + SVA `sva_dl_ids_unique`/`sva_live_crit_latches_1cyc`) + `yosys -m slang` elaboration (unique-ID associative `job_id[7:0]` `deadline_monitor.sv`) | `E16`–`E18`, `E28`, `E29` |
| **FR-08** | `fpga/testbench/` | `cocotb` + Verilator testbenches + scoreboard + VCD/FST (`13/13` suites, incl. expired-ID reuse rejection & 65,536-tick wraparound) | `E16`–`E19` |
| **FR-09** | `fpga/synthesis/`, `fpga/constraints/` | `yosys` + `nextpnr-himbaechel` (`48.11 MHz` vs `27.00 MHz`, `+16.25 ns` slack) + `gowin_pack` | `N/A (Build/STA)` |
| **FR-10** | `cosimulation/` | `test_cosimulation` (ISO `Uint128` `VirtualTimeSync`, serialized `SafetySupervisorRtlDevs` queue + autonomous busy-SPI pin capture + observation assertions, event matcher) | `E20`, `E21`, `E32`, `E33` |
| **FR-11** | `fault_injection/` | `test_fault_injection` | `E07`–`E10`, `E14`–`E19`, `E25`, `E29`, `E31` |
| **FR-12** | `experiments/`, `analysis/` | `scripts/run_experiments.sh` + `pytest` (`21/21`, incl. `resolved_configs/` full config verification & 7 tamper tests) + two-stage RAII manifests | `E01`–`E34` |
| **FR-13** | `visualization/server`, `visualization/javafx` | `test_live_server` (loopback TCP), `ChronosJavaClientTest` (`JAVA_LIVE_TCP_ROUNDTRIP_PASS`), native JavaFX build | Live TCP / Interactive Dashboard |
| **FR-14** | `realtime/wall_clock`, `experiments/scalability` | `test_wall_clock`, `test_scalability`, `chronos_rt_cadmium_eval` | `E22`, `E23`, `E24` |
| **FR-15** | `devs/atomic/virtual_scheduler_devs`, `can_network_devs` | Integrated `OnlineCpuScheduler` (`VirtualSchedulerDevs` unique 8-bit `hw_job_id` allocator) + `VirtualCanBus` + associative 8-slot `deadline_monitor.sv` (`test_devs_system` `job_id_uniqueness`) | `E26`–`E29`, `E33` |
| **FR-16** | `models/controllers`, `models/sensors`, `devs/atomic/frozen_sensor_monitor_devs` | Packet ordering, wraparound/reset, elapsed-`dt` PI, integrated `FrozenSensorMonitorDevs` (`test_control_system`, `test_devs_system`) | `E08`, `E30`, `E34` |
| **FR-17** | `devs/atomic`, `fault_tracker`, `cosimulation` | Fault-ID isolation (`999U` unknown / repeated clear invariance), no silent timeout truncation, serialized RTL completion (`test_devs_system`, `test_cosimulation`) | `E29`, `E31`, `E32` |
| **SR-01..05** | `models/safety_reference`, `fpga/rtl/`, `cosimulation/` | Fault-priority, unique-ID collision rejection (`id_collision_count` + `dl_miss`), expired-slot retention across clears, simultaneous `task_start`/`task_done`, `test_safety_reference`, `test_cosimulation`, `13/13` cocotb | `E15`–`E20`, `E28`, `E29` |
| **NFR-01..06** | Build / CI / Scripts | `77/77` CTest locally on clean Clang `dev` & `ASan+UBSan` (and `76/76` on GNU `g++-14` before VCD smoke test); all `7/7` GitHub Actions CI jobs (`ubuntu-gcc`, `ubuntu-clang`, `macos-apple-silicon`, `rtl-lint-and-cocotb`, `fpga-synthesis`, `python-verification`, `java-client-and-javafx`) passed in Run `48812653676` (`5c57577`) | `All` |
