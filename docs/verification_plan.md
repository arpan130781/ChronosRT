# Verification, Validation & Requirement Traceability Plan

## 1. Multi-Level Verification Strategy

1. **Level 1 (Mathematical Validation):** Compare C++ thermal plant states against closed-form analytical exponential solutions $T(t)$ over step and piece-wise inputs (`|T_sim - T_exact| < 1e-6 °C`).
2. **Level 2 (DES & Controller Unit Tests):** Automated Catch2/CTest suites testing event ordering, simultaneous timestamps, cancellation, Zeno termination, PI anti-windup, and stale-sensor safety fallbacks.
3. **Level 3 (DEVS Formal & Determinism Checks):** Cadmium v2 atomic/coupled trace tests verifying identical CSV logs across repeated runs and checking confluent transitions ($\delta_{\text{con}}$) when internal and external events collide.
4. **Level 4 (Scheduling & Network Verification):** Cross-check virtual RMS/EDF simulated response times and CAN queuing delays against Python reference implementations of Liu & Layland (1973), Joseph & Pandya (1986), and Davis et al. (2007).
5. **Level 5 (RTL Automated Verification):** Verilator + cocotb directed, boundary, and seeded randomized testbenches with a Python golden scoreboard verifying every module (`pwm` 0/50/100%, `watchdog` boundary $N-1$ vs $N$, `threshold_comparator` signed Q8.8, simultaneous faults, invalid SPI addresses, reset recovery) + VCD/FST inspection.
6. **Level 6 (Synthesis & Co-Simulation Equivalence):** Yosys (`slang`) + `nextpnr-himbaechel` clean synthesis/PnR/STA on `GW1NR-LV9QN88PC6/I5`, followed by trace-driven observable equivalence comparison (`E20`) between Abstract `SafetySupervisor` and Verilator `Vtop`.
7. **Level 7 (System Regression & Reproducibility):** End-to-end `E01`–`E25` automation scripts regenerating all CSV/JSON artifacts and plots with deterministic seeds.

---

## 2. Requirement-to-Test & Experiment Traceability Matrix

| Req ID | Implementing Module(s) | Automated Verification Suite | Mapped Experiments |
|---|---|---|---|
| **FR-01** | `models/thermal_plant` | `unit_thermal_plant` (analytical comparison + ASan/UBSan) | `E01`, `E02` |
| **FR-02** | `core/` | `unit_event_engine` (tie-break, cancel, Zeno loop, RNG seed) | `N/A (Core Engine)` |
| **FR-03** | `models/controllers`, `models/sensors` | `unit_controllers` (anti-windup, polarity, stale fallback) | `E03`, `E04`, `E05`, `E06` |
| **FR-04** | `devs/atomic`, `devs/coupled` | `integration_devs_coupled` (determinism, confluent check) | `E01`–`E10`, `E25` |
| **FR-05** | `realtime/` | `unit_scheduler`, `integration_rta` (RMS/EDF/PIP vs theory) | `E12`, `E13`, `E14` |
| **FR-06** | `network/` | `unit_can_spi_uart` (arbitration, serialization, loss) | `E09`, `E10`, `E11` |
| **FR-07** | `fpga/rtl/*.sv` | Verilator `--lint-only` + `yosys -m slang` elaboration | `E16`, `E17`, `E18` |
| **FR-08** | `fpga/testbench/` | `cocotb` + Verilator testbenches + scoreboard + VCD/FST | `E16`, `E17`, `E18`, `E19` |
| **FR-09** | `fpga/synthesis/`, `fpga/constraints/` | `yosys` + `nextpnr-himbaechel` + `gowin_pack` report check | `N/A (Build/STA)` |
| **FR-10** | `cosimulation/` | `integration_verilator_cosim` + `equivalence_tests` | `E20`, `E21` |
| **FR-11** | `fault_injection/` | `integration_fault_scenarios` | `E07`–`E10`, `E14`–`E19`, `E25` |
| **FR-12** | `experiments/`, `analysis/` | `scripts/run_experiments.sh` + `pytest` (`18/18` passed) | `E01`–`E25` |
| **FR-13** | `visualization/server`, `visualization/javafx` | `test_live_server` (loopback TCP), `ChronosJavaClientTest` (`JAVA_LIVE_TCP_ROUNDTRIP_PASS`), native GUI startup check | Live TCP / Interactive Dashboard |
| **FR-14** | `realtime/wall_clock`, `experiments/scalability` | `test_wall_clock`, `test_scalability`, `chronos_rt_cadmium_eval` | `E22`, `E23`, `E24` |
| **SR-01..05** | `models/safety_reference`, `fpga/rtl/` | Fault-priority & recovery tests in C++ & cocotb (`13/13` passed) | `E15`–`E20`, `E25` |
| **NFR-01..06** | Build / CI / Scripts | `.github/workflows/ci.yml` + `ctest` (`53/53` `dev` & `asan`) | `All` |
