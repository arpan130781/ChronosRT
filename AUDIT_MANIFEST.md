# ChronosRT Full Technical Audit Manifest (Phase 11 Feature-Frozen Final Release)

**Project:** ChronosRT — *A DEVS-Based Real-Time Embedded System and FPGA RTL Co-Simulation Framework for Fault-Tolerant Distributed Control*  
**Platform Verified:** Apple Silicon macOS (`arm64-apple-darwin27.2.0`, Apple M2 8-core) with Apple Clang `21.0.0`, GNU `g++-14` `14.2.0` (`-Werror`), ASan/UBSan, Verilator `5.055`/cocotb/Yosys/`nextpnr`, Python `3.13.3`, OpenJDK `11` + OpenJFX `17`; plus **GitHub Actions Cross-Platform CI (`ubuntu-gcc`, `ubuntu-clang`, `macos-apple-silicon`, `rtl-lint-and-cocotb`, `fpga-synthesis`, `python-verification`, `java-client-and-javafx`) — 7/7 jobs passed on `5c57577` (Run `48812653676`)**.  
**Scope Constraint:** 100% software-only virtual prototyping (Model-in-the-Loop, Software-in-the-Loop, Cycle-Accurate & Hybrid RTL Co-Simulation). No physical hardware validation or functional safety certification is claimed.

---

## 1. Repository Architecture & Directory Structure

Top-level organization (excluding `.git/`, `build/`, `.venv/`, `third_party/`, and intermediate caches):

```text
ChronosRT/
├── CMakeLists.txt                       # Top-level C++17 build (WARNINGS_AS_ERRORS=ON, version metadata defines)
├── CMakePresets.json                    # Presets: dev (-Werror), asan (ASan+UBSan+-Werror), release
├── AUDIT_MANIFEST.md                    # This audit manifest & Phase 9/10/11 traceability record
├── README.md                            # Quick-start & project overview
├── .clang-format                        # Formatting specification
├── .github/workflows/ci.yml             # Cross-platform CI workflow (Ubuntu GCC/Clang + macOS + RTL/STA + Python + Java)
│
├── core/                                # Module A: Pedagogical DES engine + SHA-256 provenance utilities
├── models/                              # Plant (Active & ConvectiveAmbientLimited), Sensors, FrozenSensorMonitor, PI/Hyst, SafetyRef
├── devs/                                # Cadmium v2 PDEVS atomics (including FrozenSensorMonitorDevs, VirtualSchedulerDevs, CanNetworkDevs) & coupled topology
├── realtime/                            # Module E: RMS/EDF/PIP Online/Virtual CPU schedulers, Joseph-Pandya RTA, WallClockPacer
├── network/                             # Module F: VirtualCanBus (per-COB metrics + arbitration), VirtualSpiBus, VirtualUartChannel
├── fpga/                                # Modules G, H, I: 12 SV RTL modules (associative job_id[7:0] deadline_monitor), SVA, 13 cocotb suites, Tang Nano 9K synthesis/STA
├── cosimulation/                        # Module J: ISO Uint128 VirtualTimeSync, VerilatorSafetyBridge, SafetySupervisorRtlDevs queue + autonomous pin capture, event-level EquivalenceChecker
├── fault_injection/                     # Module K: FaultCampaignEngine (JSON fault scripts, campaign metrics)
├── visualization/                       # Module M: Loopback C++ TCP NDJSON server & JavaFX 17 UI / ChronosJavaClientTest
├── configs/                             # Experiment & fault campaign JSON configurations
├── experiments/                         # Executable suites E01–E34 across 9 subdirectories
├── analysis/                            # Provenance-preserving generate_experiment_tables.py + 32 plots (plot01–26, fig26–31)
├── tests/unit/                          # Catch2 C++ test suites (77 registered CTest cases) + pytest scripts (21 tests)
├── scripts/                             # bootstrap, check_environment, build, run_tests, run_experiments, generate_reports
├── docs/                                # 22 architectural, mathematical, learning, verification & research docs
└── results/
    ├── raw/                             # CSV/JSON outputs (E01–E34) + execution_manifests/E26_manifest.json..E34_manifest.json
    ├── processed/                       # experiment_master_registry.json, generated_tables.md, artifact_index.json
    ├── plots/                           # 32 publication figures (plot01–plot26 + fig26–fig31)
    ├── synthesis_reports/               # Verilator lint, Yosys, nextpnr PnR/STA, gowin_pack reports + top_tangnano9k.fs
    └── waveforms/                       # Representative VCD captures (e16_watchdog, e17_pwm, e18_safety_fsm)
```

---

## 2. Implemented vs. Scoped / Platform-Bound Boundaries

### Fully Implemented & Verified
- **Modules A–N** and **Phase 9–11 Integrated Suites (`E01`–`E34`, Feature-Frozen `v1.0.0` release)**.
- Strict ISO C++17 compilation (`-Wall -Wextra -Wpedantic -Wconversion -Wsign-conversion -Wshadow -Wnon-virtual-dtor -Wold-style-cast -Werror`) verified cleanly (`77 / 77` CTest) across clean local Apple Clang `dev` + `ASan/UBSan` and remote GitHub Actions (`ubuntu-gcc` + `ubuntu-clang` with Verilator `5.032` and `macos-apple-silicon`, both `dev` and `ASan+UBSan`, Run `48812653676`). Local Homebrew `g++-14` also passed `76 / 76` prior to adding the VCD trace smoke test.
- Synthesizable SystemVerilog RTL (`12` modules, unique-ID associative `job_id[7:0]` 8-slot `deadline_monitor.sv` with duplicate active/expired ID collision rejection and retained expired markers), SVA bindings (`sva_dl_ids_unique`, `sva_live_crit_latches_1cyc`), `13 / 13` cocotb + Verilator suites (including full 65,536-tick epoch wraparound & expired-ID reuse rejection), and Gowin Tang Nano 9K synthesis/PnR/STA closing timing at **`48.11 MHz`** (`PASS at 27.00 MHz`, **`+16.25 ns` slack**).
- Integrated `FrozenSensorMonitorDevs` inside `ChronosDevsSystem` (`E34`), unique 8-bit `hw_job_id` allocation across scheduler/sequencer/bridge/RTL, autonomous busy-SPI pin transition capture vs. suppressed flush-settling intermediates in `SafetySupervisorRtlDevs`, event-level `EquivalenceChecker::compare_event_transitions` (`E33`), separated CAN per-COB statistics (`VirtualCanBus::compute_stats_for_cob`), physical forced-air ceiling (`CoolingModelMode::ConvectiveAmbientLimited`), full resolved config exports (`resolved_configs/<EID>_resolved_config.json`) distinct from partial `config_summary`, tamper-evident two-stage RAII pre/post execution manifests, and explicit `E01–E25` legacy classification.

### Intentionally Scoped / Platform-Bound / Not Executed Locally
- **FreeRTOS / QEMU ARM Virtual MCU:** Optional extension not required for the core simulation framework; virtual MCU scheduling runs inside event-driven `OnlineCpuScheduler`.
- **Hard Real-Time Host Guarantee:** macOS `arm64` is a general-purpose OS; `E22` and `rt_cadmium_eval` measure soft user-space jitter (`~0.5 ms` median pacer, `~6–12 us` `dev-rt` busy-yield).
- **Equivalence Scope:** Event-level transition matching (`E33`) establishes **bounded observable temporal equivalence** across executed traces, not exhaustive symbolic formal proof (e.g. SymbiYosys `sby`).
- **Cross-Platform Ubuntu Linux & macOS CI:** All **7/7 GitHub Actions jobs** passed in Run `48812653676` (`5c57577`) after fixing Verilator `5.032` (`TRACE`) vs `>=5.036` (`TRACE_VCD`) detection in `cosimulation/CMakeLists.txt` and updating `.github/workflows/ci.yml` (`CHRONOS_BUILD_TESTS`, separated steps, Node 24 actions). Locally, `docker` and `gh` remain absent on the workstation.

---

## 3. Pinned Dependencies & Exact Verified Versions

| Component | Exact Verified Version / Revision | Role |
|---|---|---|
| Host OS / CPU | `macOS arm64-apple-darwin27.2.0` (Apple M2, 8 logical cores) | Local verification host |
| Apple Clang Compiler | `AppleClang 21.0.0` (`clang-2100.4.1.1`) | Primary macOS C++17 & ASan/UBSan builds |
| GNU GCC Compiler | `g++-14 (Homebrew GCC 14.2.0_1) 14.2.0` | Strict ISO `-Wpedantic -Werror` C++17 check |
| CMake / Ninja | `cmake 4.0.0`, `ninja 1.12.1` | Build configuration & execution |
| Cadmium v2 | `SimulationEverywhere/cadmium_v2` `f0f3ed248f4f847b819a0e07e5865136b1d23cc9` | PDEVS simulation engine |
| RT-Cadmium (`dev-rt` probe) | `SimulationEverywhere/cadmium_v2` `f7d8409b8c8afb9e8d1a021cbe08501d84cc6e3b` | `ChronoClock` real-time pacing probe (`E22`) |
| Catch2 / `nlohmann/json` | `v3.16.1` / `v3.11.3` | C++ unit/integration tests & JSON |
| OSS CAD Suite | `20261209` | Pinned FOSS FPGA toolchain |
| Verilator / cocotb | `Verilator 5.055 devel rev v5.054-582-g3b026d650 (mod)`, `cocotb 2.1.0.dev0+41564633` | RTL lint, VCD, C++ co-sim, scoreboards |
| Yosys / `nextpnr` / Apicula | `Yosys 0.71+220`, `nextpnr-0.11.1-147-g4a262a28`, `gowin_pack` | Synthesis, PnR, STA & `.fs` packing |
| Python Analysis Stack | Python `3.13.3`, `pytest 9.2.0`, `numpy 2.5.5`, `scipy 1.18.1`, `pandas 3.1.2`, `matplotlib 3.1.2` | Verification, manifests & 32 plots |
| Java / JavaFX | OpenJDK `11.0.33.1 LTS`, OpenJFX `17.0.13-mac-aarch64` | Headless TCP client & live dashboard |

---

## 4. Phase 11 Actual Build, Test & Workflow Execution Matrix

| Verification Suite / CI Job | Execution Status & Environment | Observed Result | Notes / Missing Evidence |
|---|---|---|---|
| **C++ Strict Clang (`dev`)** | Executed locally (`cmake --build --preset dev && ctest --preset dev`) | **`77 / 77 Passed`** | Clean build (`-Werror`, Verilator `5.055`, VCD smoke test) |
| **C++ Strict GNU `g++-14` (`14.2.0`)** | Executed locally (`MACOSX_DEPLOYMENT_TARGET=15.0` `/tmp/build-gcc-base`) | **`76 / 76 Passed`** (`52.83 s`) | `-std=c++17 -Wpedantic -Wshadow -Werror` (prior to VCD smoke test; Linux GCC `5c57577` passed `77/77` in CI) |
| **C++ ASan + UBSan (`asan`)** | Executed locally (`cmake --build --preset asan && ctest --preset asan`) | **`77 / 77 Passed`** | Clean build, zero sanitizer/UB findings |
| **Verilator RTL Lint (`top` + `chronos_top_tb` SVA)** | Executed locally & CI (`verilator --lint-only -Wall --assert`) | **Passed (`0` warnings)** | Verified unique-ID SVA + pipeline timing bounds |
| **FPGA RTL cocotb + Waveforms (`rtl-lint-and-cocotb`)** | Executed locally & CI Run `48812653676` (`run_rtl_tests.py`) | **`13 / 13 Suites Passed`** | Incl. duplicate/expired-ID reuse rejection & 65,536-tick wraparound |
| **FPGA Synthesis & STA (`fpga-synthesis`)** | Executed locally & CI Run `48812653676` (`run_fpga_flow.sh`) | **Passed timing (`48.11 MHz`)** | `27.00 MHz` constraint (`+16.25 ns` slack), `top_tangnano9k.fs` packed |
| **Experiments + Resolved Configs + Reports (`python-verification`)** | Executed locally & CI Run `48812653676` | **Exit `0`** | `9` full resolved configs (`resolved_configs/*.json`), `9` clean RAII manifests |
| **Python Schema & Tamper Suite** | Executed locally & CI Run `48812653676` (`pytest tests/unit/ -v`) | **`21 / 21 Passed`** | Verifies `E01–E34`, resolved configs & 7 tamper tests |
| **JavaFX & Live TCP Roundtrip (`java-client-and-javafx`)** | Executed locally & CI Run `48812653676` | **`JAVA_LIVE_TCP_ROUNDTRIP_PASS`** | Compiled `-Xlint:all -Werror`, live fault/recovery over loopback |
| **GitHub Actions Full CI (`5c57577`, Run `48812653676`)** | Executed remotely across Ubuntu GCC, Ubuntu Clang & macOS arm64 | **`7 / 7 Jobs Passed`** | `ubuntu-gcc`, `ubuntu-clang`, `macos-apple-silicon`, `rtl-lint-and-cocotb`, `fpga-synthesis`, `python-verification`, `java-client-and-javafx` |

---

## 5. FPGA Synthesis & Static Timing Summary (`GW1NR-LV9QN88PC6/I5`)

- **Tooling:** `Yosys 0.71+220` + `slang` -> `nextpnr-himbaechel` -> `gowin_pack` ([`tangnano9k.sdc`](file:///Users/arpankailashgupta/Desktop/ChronosRT/fpga/constraints/tangnano9k.sdc), `27.00 MHz`).
- **Utilisation (`nextpnr_pnr.log`):** `LUT4 = 2670 / 8640 (30%)`, `ALU = 600 / 6480 (9%)`, `DFF = 574 / 6480 (8%)`, `MUX2_LUT5 = 720 / 4320 (16%)`, `MUX2_LUT6 = 334 / 2160 (15%)`, `MUX2_LUT7 = 160 / 1080 (14%)`, `MUX2_LUT8 = 52 / 1080 (4%)`, `IOB = 17 / 71 (23%)`, `BSRAM = 0 / 26`.
- **Timing Closure:** Pre-route estimate `72.19 MHz`; **post-route achieved `Fmax = 48.11 MHz` (`PASS at 27.00 MHz`)** with critical path `20.78 ns` (`7.12 ns` logic + `13.66 ns` routing into `u_deadline_mon.job_id_q_DFFRE_Q_13.D`) and minimum positive setup slack **`+16.25 ns`** (`[16252, 17200) ps` slack bin).
- *(Engineering note: replacing the Phase 10 circular pointer/popcount chain before `.CE` with associative shift-on-retire-only slot registers eliminated combinatorial routing bottlenecks and raised Fmax from `28.50 MHz` -> `48.11 MHz` while enforcing unique active IDs.)*

---

## 6. Phase 10–11 Engineering Change Log & Root-Cause Analyses

### Final Maintenance Patch (`v1.0.0` Feature-Frozen Clean Revision)
| Maintenance Item | Root Cause Diagnosed | Corrected Files | Regression Evidence |
|---|---|---|---|
| **Unique Outstanding 8-bit `job_id` Enforcement & Collision Policy** | Associative 8-slot monitor accepted duplicate active/expired IDs and `VirtualSchedulerDevs` truncated `job_seq & 0xFF` blindly after 256 releases. | `deadline_monitor.sv`, `safety_golden.py`, `safety_supervisor_ref.{hpp,cpp}`, `verilator_safety_bridge.{hpp,cpp}`, `virtual_scheduler_devs.hpp`, `safety_sva.sv`, `chronos_top_tb.sv` | `test_safety_reference` (active + expired ID reuse rejection), `test_cosimulation` #62, `test_devs_system` >260-job uniqueness, `13/13` cocotb (`sva_dl_ids_unique` + reuse test), `48.11 MHz` STA |
| **RTL Observation Contract & Pipeline Latency Assertions** | Need explicit contract separating observable pre-flush/busy-SPI autonomous edges from 3-cycle pipeline settling transients held until `comp_ns`, without overclaiming formal proof. | `safety_sva.sv`, `test_cosimulation.cpp`, `docs/cosimulation_design.md`, `docs/known_limitations.md` | `sva_live_crit_latches_1cyc` under Verilator `--assert` + `test_cosimulation` observation-skew assertions |
| **Full Resolved Config Export (`resolved_configs/`)** | `canonical_config` previously captured partial sweep summaries instead of complete plant/controller/CAN/scheduler/safety/CoSim configs. | `run_integrated_experiments.cpp` (`serialize_devs_config`, `serialize_cosim_config`), `generate_experiment_tables.py`, `test_phase9_outputs.py` | `resolved_configs/E26..E34_resolved_config.json` SHA-256 + equality checks + 7th tamper test in `21/21` pytest |
| **Verilator 5.032 / Node 24 CI Compatibility & VCD Smoke Test** | Debian/Ubuntu `verilator 5.032` omits `TRACE_VCD` in `verilate()` (`TRACE` required), `.github/workflows/ci.yml` passed `-DCHRONOS_ENABLE_TESTS=ON`, combined configure/build/ctest, and used Node 20 actions. | `cosimulation/CMakeLists.txt`, `verilator_safety_bridge.{hpp,cpp}`, `tests/unit/test_cosimulation.cpp`, `.github/workflows/ci.yml`, `docs/toolchain_compatibility.md` | Clean `dev` + `ASan+UBSan` (`77/77` CTest incl. Cycle+Hybrid VCD file verification) + **all 7/7 GitHub Actions jobs passing in Run `48812653676`** |

### Phase 11 Corrections (Final Correctness & Feature Freeze)
| Phase 11 Item | Root Cause Diagnosed | Corrected Files | Regression Evidence |
|---|---|---|---|
| **Associative Deadline Job Tracking (`job_id[7:0]`) & Expired Slot Retention** | Phase 10 deleted expired slots on deadline crossing so late `task_done(A)` retired uncompleted Job B (`active=1,2,1,0,0,0`), masking B's timeout after clear. | `safety_supervisor_ref.{hpp,cpp}`, `deadline_monitor.sv`, `register_bank.sv`, `top.sv`, `rtl_register_map.{hpp,cpp}`, `safety_input_sequencer.hpp`, `verilator_safety_bridge.cpp`, `safety_golden.py`, `register_map.md` | `test_safety_reference` (133 assertions: reproduced probe + all 14 cases), `test_cosimulation` #61 (MMIO+SPI parity), `13/13` cocotb (incl. 65,536-tick wraparound) |
| **Autonomous Busy-SPI Pin Transitions** | `VerilatorSafetyBridge::step_cycles()` did not record autonomous WDT/deadline edges during multi-cycle SPI transfers; later flushing 3-cycle pipeline intermediates before `comp_ns` would misalign transitions. | `verilator_safety_bridge.{hpp,cpp}`, `safety_supervisor_rtl_devs.hpp`, `run_integrated_experiments.cpp` (`E29` post-backlog clear), `test_cosimulation.cpp` | `test_cosimulation` #59–60 (`[phase11]`, 105 assertions) + `E29` (`recovered=True`) + `E33` (`5/5` transitions, `max_skew=80,000 ns`) |
| **Two-Stage RAII Provenance & Tamper Detection** | Post-hoc `attach_provenance` stamped IDs/timestamps after run completion and dirty-tree diffs could capture `results/` artifacts; legacy `E01–E25` lacked manifest separation. | `provenance.hpp` (excludes `results/`/`build/`/`.venv/`, hashes untracked sources), `run_integrated_experiments.cpp` (`ExperimentRunSession`), `generate_experiment_tables.py`, `test_phase9_outputs.py` | `E26–E34` exit `0` only on real acceptance checks; `pytest` `21/21` including 6 tamper scenarios in `test_provenance_tamper_detection` |
| **Feature Freeze & Tang Nano 9K STA Re-Closure** | RTL deadline refactor changed register-bank & slot timing; verification matrix required post-edit re-run. | `fpga/synthesis/run_fpga_flow.sh`, `docs/{fpga_architecture,cosimulation_design,verification_plan,known_limitations,research_report}.md`, `README.md`, `AUDIT_MANIFEST.md` | `44.03 MHz` (`+14.33 ns` slack), `75/75` CTest (`Clang`/`GCC`/`ASan`), `13/13` cocotb, `21/21` pytest, `JAVA_LIVE_TCP_ROUNDTRIP_PASS` |

### Prior Phase 10 Corrections (Retained Baseline)

| Phase 10 Item | Root Cause Diagnosed | Corrected Files | Regression Evidence |
|---|---|---|---|
| **Baseline & Strict GCC (`__int128` + `-Wshadow`)** | GNU extensions (`unsigned __int128`) fail `-std=c++17 -Wpedantic -Werror`, and DEVS atomic/coupled constructors named `id` shadowed `cadmium::Component::id`. | `virtual_time_sync.{hpp,cpp}` (`Uint128` shift-subtract division), 19 DEVS/runner headers | Zero-error build + `71/71` CTest under `g++-14 14.2.0`; `test_cosimulation` #59–61 (`0ns`, `1yr`, `1Hz`, `100GHz`, overflow) |
| **Serialized RTL Transaction Queue** | `SafetySupervisorRtlDevs` single `pending_emit` allowed dense `< SPI_duration` bursts to overwrite in-flight pending outputs or expose future RTL state early. | `safety_supervisor_rtl_devs.hpp`, `verilator_safety_bridge.cpp` | `queued_tx` FIFO + immutable `PendingRtlEmission` + busy-interval serialization; `test_cosimulation` #57 (`500ns` SPI burst + autonomous WDT) |
| **Multi-Slot Hardware Deadline Monitor & STA Closure** | `deadline_monitor.sv` tracked only 1 armed job (`> 1` overlapping job dropped); naive shifting 8-slot array failed 27 MHz STA (`23.54 MHz`). | `deadline_monitor.sv` (8-slot modular `tick_epoch_q` ring), `safety_golden.py`, `safety_supervisor_ref.cpp` | `13/13` cocotb + `nextpnr` **`28.50 MHz` (`+1.95 ns` slack)** + `test_safety_reference` overlapping/overflow tests |
| **Simultaneous Task & Fault Event Ordering** | Boolean-OR aggregation erased concurrent `task_start`/`task_done` ordering and job identity; `clear_faults` vs new faults could collide. | `messages.hpp` (`event_order`), `safety_input_sequencer.hpp`, `virtual_scheduler_devs.hpp`, `safety_supervisor_devs.hpp` | `test_devs_system` same-timestamp completion+release & simultaneous fault tests |
| **Integrated `FrozenSensorMonitorDevs` (`E34`)** | `FrozenSensorMonitor` existed only standalone and was disconnected from closed-loop safety path in `ChronosDevsSystem`. | `frozen_sensor_monitor_devs.hpp`, `chronos_system.hpp`, `fault_framework.cpp` | `E34` 5-scenario validation (`healthy`, `frozen_ramp` 6.95s detect/recover, `bias`, `unmodeled_heat_dual`, `disagreement` 3.65s FailSafe) |
| **Event-Level Temporal Equivalence (`E33`)** | E33 previously sampled 50 ms buckets without validating ordered transitions or detecting missing/duplicated/reordered edges. | `equivalence_checker.{hpp,cpp}` (`compare_event_transitions`), `run_integrated_experiments.cpp` | `test_cosimulation` #53 adversarial failure injections + `E33` (`5/5` transitions matched, max skew `80,000 ns`) |
| **Execution Provenance Architecture** | `generate_experiment_tables.py` hashed summary outputs into `config_hash`; additionally `E26`/`E27` hashed CSVs while `std::ofstream` buffers remained unclosed. | `core/logging/.../provenance.hpp`, `generate_experiment_tables.py`, `run_integrated_experiments.cpp` (`csv.close()`) | `test_phase9_outputs.py::test_provenance_registry_preserves_manifests_and_plots` (`raw_files_verified == True` across all 9 manifests) |
| **Experiment & Thermal Rigor (`E26`, `E27`, Fan Floor)** | Single EDF-favorable E26 taskset risked overgeneralization; `VirtualCanBus::cob_counters_` omitted `enqueued`/`dropped` counts and `reset()` clear; active cooling lacked ambient ceiling contrast. | `virtual_can_bus.cpp`, `thermal_plant.{hpp,cpp}` (`ConvectiveAmbientLimited`), `run_integrated_experiments.cpp`, `plot_phase9_integrated.py` | `E26` Sets A/B/C + `33.44 °C >= 25.0 °C` fan check; `E27` `0x120` vs `0x040` survivor bias (`467.38 -> 448.49 ms` at `12,429 -> 138,143` drops); `test_network_models` CAN per-COB unit test |

---

## 7. Experimental Summary (`E01`–`E34`)

Highlights directly from [`generated_tables.md`](file:///Users/arpankailashgupta/Desktop/ChronosRT/results/processed/generated_tables.md) and [`e26_e33_integrated_summary.json`](file:///Users/arpankailashgupta/Desktop/ChronosRT/results/raw/e26_e33_integrated_summary.json):
- **`E01`–`E25` Core & Advanced:** Exact thermal convergence (`< 1e-13 °C`), anti-windup PI + EMA noise suppression (`-91.3%` TV), CAN Davis WCRT & RMS/EDF bounds, Verilator `E16`–`E21` RTL/abstract parity, `E22` host pacing + `dev-rt` probe, `E23` `N=10,000` scalability, and `E24` parallel replications (`8` cores).
- **`E26` (Multi-Taskset RMS vs. EDF):** Set A (`0`/`0` misses); Set B tight `D_ctrl=15ms < T=50ms` (`RMS` `1600` ctrl misses / `IAE=2201.82` vs. `EDF` `0` misses / `IAE=220.56`); Set C overload `U=1.16` (`RMS` isolates `safety_mon` to **`0`** misses vs. `EDF` **`11,991`** domino safety misses). Contrast `ConvectiveAmbientLimited` physical fan (`33.44 °C >= 25.0 °C` vs. active refrigeration `11.03 °C`).
- **`E27` (Separated CAN `0x120` vs. `0x040` + Survivor Bias):** Control `0x120` delivers `1600/1600` frames cleanly through `heavy_sub_sat` (`91.1%` util, `mean = 0.880 ms`, `p95 = 1.080 ms`, `IAE = 217.11`), then suffers `77.0%–92.4%` drops and zero completed frames under `500 us` / `280 us` overload, while aggregate delivered mean latency spuriously *drops* from `467.38 ms` to `448.49 ms` as dropped frames rise `12,429 -> 138,143` (survivor bias).
- **`E28`–`E34` Integrated Verification:** Genuine Verilator deadline latch at `55 ms` overload (`E28`), combined CAN+CPU+WDT recovery (`E29`), packet duplicate/out-of-order/wraparound/reset enforcement (`E30`), fault-ID isolation (`E31`), `40`-burst SPI causal serialization (`E32`, `max_lat = 985,740 ns`), `5/5` event-level Abstract-vs-RTL transition parity within `80,000 ns` skew (`E33`), and 5 closed-loop frozen-sensor scenarios (`E34`).

---

## 8. Requirement-to-Test Traceability Matrix

| Req ID | Modules | Verification Suites & Tests | Experiments | Status |
|---|---|---|---|---|
| **FR-01** | `models/thermal_plant` | `test_thermal_plant` (`ConvectiveAmbientLimited`, exact, RK4/Euler, saturation) | `E01`, `E02`, `E26` | Pass |
| **FR-02** | `core/` | `test_event_engine`, `provenance.hpp` | Core & `E26`–`E34` | Pass |
| **FR-03 / FR-16** | `models/controllers`, `models/sensors`, `FrozenSensorMonitorDevs` | `test_control_system`, `test_devs_system` | `E03`–`E08`, `E30`, `E34` | Pass |
| **FR-04 / FR-15** | `devs/atomic`, `devs/coupled` | `test_devs_system` (Cadmium parity, scheduler/CAN integration, event ordering) | `E01`–`E34` | Pass |
| **FR-05** | `realtime/` | `test_realtime_scheduler` | `E12`–`E14`, `E26`, `E28` | Pass |
| **FR-06** | `network/` | `test_network_models` (per-COB CAN drops/reset, SPI Mode-0, UART 8N1) | `E09`–`E11`, `E27` | Pass |
| **FR-07 / FR-08** | `fpga/rtl`, `fpga/assertions`, `fpga/testbench` | Verilator `--lint-only`, `13/13` cocotb + SVA (`run_rtl_tests.py`, 65,536-tick wraparound) | `E16`–`E19` | Pass |
| **FR-09** | `fpga/synthesis`, `fpga/constraints` | `run_fpga_flow.sh` (`48.11 MHz` > `27.00 MHz`, `+16.25 ns` slack) | STA / Bitstream | Pass |
| **FR-10 / FR-17** | `cosimulation/`, `devs/adapters` | `test_cosimulation` (ISO `Uint128`, burst FIFO + busy-SPI autonomous WDT/DL, unique-ID bridge parity, observation assertions, fault-ID isolation) | `E20`, `E21`, `E31`–`E33` | Pass |
| **FR-11..14** | `fault_injection/`, `experiments/`, `analysis/`, `visualization/` | `test_fault_injection`, `test_wall_clock`, `test_scalability`, `test_live_server`, `pytest` (`21/21` incl. full resolved configs & 7 tamper tests), `ChronosJavaClientTest` | `E01`–`E34`, TCP GUI | Pass |
| **SR-01..05** | `models/safety_reference`, `fpga/rtl/`, `cosimulation/` | `test_safety_reference` (unique-ID collision + expired retention), `test_cosimulation`, `13/13` cocotb + SVA | `E15`–`E20`, `E28`–`E29` | Pass |
| **NFR-01..06** | Root CMake, Presets, CI | `77/77` clean CTest locally on Clang `dev` & ASan/UBSan (`76/76` GNU `g++-14` prior to VCD test); **7/7 GitHub Actions CI jobs passed in Run `48812653676`** | All | Pass (Local & CI) |

---

## 9. Excluded Files & Reproduction Instructions

### Excluded from `ChronosRT_Phase11_Final_Audit.zip`
| Excluded Path | Reason for Exclusion |
|---|---|
| `.git/` | Full Git history excluded per lightweight archive policy |
| `third_party/` (`oss-cad-suite`, `javafx`, `_deps/`) | Reinstallable SDKs & CMake FetchContent sources (~1.8 GB) |
| `build/` (`dev`, `asan`, `/tmp/build-gcc-base`, `fpga_sim`) | Regenerable binaries, object files, and Verilator C++ outputs |
| `.venv/`, `visualization/javafx/build/`, `*/__pycache__/`, `.pytest_cache/` | Reinstallable Python venv and compiled `.class`/`.pyc` caches |
| `results/waveforms/` | Retained representative `e16_watchdog.vcd`, `e17_pwm.vcd`, `e18_safety_fsm.vcd` only |

### Reproduction Commands
```bash
# 1. Toolchain bootstrap & verification
./scripts/bootstrap.sh && ./scripts/check_environment.sh

# 2. Strict C++ Clang dev & ASan/UBSan builds + 77-test CTest suites
cmake --preset dev -DCHRONOS_REQUIRE_VERILATOR=ON -DCHRONOS_WARNINGS_AS_ERRORS=ON
cmake --build --preset dev -j && ctest --preset dev --output-on-failure
cmake --preset asan -DCHRONOS_REQUIRE_VERILATOR=ON -DCHRONOS_WARNINGS_AS_ERRORS=ON
cmake --build --preset asan -j && ctest --preset asan --output-on-failure

# 3. Strict ISO C++17 GNU GCC-14 check on macOS
MACOSX_DEPLOYMENT_TARGET=15.0 cmake -S . -B /tmp/build-gcc-base -G Ninja \
  -DCMAKE_CXX_COMPILER=/opt/homebrew/bin/g++-14 -DCMAKE_OSX_SYSROOT=$(xcrun --show-sdk-path) \
  -DCMAKE_BUILD_TYPE=Release -DCHRONOS_REQUIRE_VERILATOR=ON -DCHRONOS_WARNINGS_AS_ERRORS=ON
cmake --build /tmp/build-gcc-base -j && ctest --test-dir /tmp/build-gcc-base --output-on-failure

# 4. Full experiment, cocotb RTL, Tang Nano 9K synthesis, plots & pytest suite
bash scripts/run_experiments.sh dev && bash scripts/generate_reports.sh && .venv/bin/pytest tests/unit/ -v

# 5. Headless Java client / live TCP loopback test
bash visualization/javafx/build_javafx.sh
./build/dev/visualization/server/chronos_live_server --port 19193 --no-autostart &
java -cp visualization/javafx/build/classes:visualization/javafx/build/test-classes chronos.vis.ChronosJavaClientTest --port 19193
```
