# ChronosRT

**A DEVS-Based Real-Time Embedded System and FPGA RTL Co-Simulation Framework for Fault-Tolerant Distributed Control**

> **Project Status:** **Complete & Feature-Frozen (`v1.0.0` Release)** — Core + Advanced Modules A–N Verified Locally (`77/77` CTest across Clang `dev` and `ASan/UBSan`, strict `g++-14`, `13/13` cocotb, `21/21` pytest, Tang Nano 9K `48.11 MHz` post-route STA, JavaFX Live TCP Dashboard, `E01–E34`, Plots `01–31`) and **7/7 GitHub Actions CI Jobs Passing** (Run [`48812653676`](https://github.com/arpan130781/ChronosRT/actions/runs/48812653676): `ubuntu-gcc`, `ubuntu-clang`, `macos-apple-silicon`, `rtl-lint-and-cocotb`, `fpga-synthesis`, `python-verification`, `java-client-and-javafx`)
> **Platform Target:** Apple Silicon macOS (`arm64`) with reproducible Linux/CI fallback
> **Constraint:** 100% software-only virtual prototyping (Model-in-the-Loop, Software-in-the-Loop, RTL Co-Simulation); no physical hardware required or claimed.

---

## 1. Research Purpose & Primary Question

ChronosRT investigates model-continuous, simulation-based embedded systems engineering using the Discrete Event System Specification (**DEVS**) and Parallel DEVS (**PDEVS**) formalisms (Cadmium v2), real-time scheduling theory (RMS and EDF), distributed network modelling (virtual CAN/SPI/UART), and synthesizable SystemVerilog FPGA safety supervision co-simulated with Verilator.

**Primary Research Question:**
*Can a formally specified distributed real-time control application be progressively refined from abstract DEVS behavioural models into executable software and synthesizable FPGA RTL while preserving functional behaviour and specified temporal requirements?*

Target Benchmark Application: A distributed industrial enclosure thermal monitoring and control system consisting of a continuous-time lumped thermal plant, noisy/fault-prone virtual sensors, a C++ PI controller (benchmarked against on/off hysteresis and open-loop baselines) scheduled on a virtual MCU, a virtual CAN/SPI communication fabric, and an independent synthesizable SystemVerilog FPGA safety supervisor (watchdog, deadline monitor, threshold comparator, register bank, PWM override, and safety FSM).

---

## 2. Implemented Core Subsystems & Documentation

Phase 0 delivers the verified architectural specification, feasibility assessment, literature review, requirements traceability plan, and a minimal buildable C++17 CMake scaffold without premature subsystem stubs:

- [`docs/project_overview.md`](docs/project_overview.md) — Feasibility assessment, core vs. advanced classification, and 20-week roadmap.
- [`docs/literature_review.md`](docs/literature_review.md) — Theoretical foundations (DEVS/PDEVS, Cadmium v2, RT-Cadmium, Model Continuity, RMS/EDF/RTA, CAN schedulability, RTL co-simulation).
- [`docs/references.md`](docs/references.md) — Verified references, DOIs, arXiv identifiers, and official repository links.
- [`docs/technology_selection.md`](docs/technology_selection.md) — Technology decisions, pinned versions, and rationale.
- [`docs/toolchain_compatibility.md`](docs/toolchain_compatibility.md) — Verified Apple Silicon (`arm64`) local environment audit and installation plan.
- [`docs/requirements.md`](docs/requirements.md) — Functional, non-functional, timing, safety-model, and traceability requirements.
- [`docs/architecture.md`](docs/architecture.md) — Layered system architecture, component contracts, and interface boundaries.
- [`docs/cosimulation_design.md`](docs/cosimulation_design.md) — Five-clock timing model, integer time base, and cycle-accurate/hybrid Verilator synchronization contract.
- [`docs/fpga_architecture.md`](docs/fpga_architecture.md) — Synthesizable SystemVerilog safety supervisor architecture (`GW1NR-LV9QN88PC6/I5` / Tang Nano 9K target).
- [`docs/register_map.md`](docs/register_map.md) — Controller-to-FPGA SPI register interface specification.
- [`docs/verification_plan.md`](docs/verification_plan.md) — Multi-level verification strategy and requirement-to-test traceability matrix.
- [`docs/known_limitations.md`](docs/known_limitations.md) — Technical risks, explicit non-claims, and validity boundaries.
- [`docs/experiment_methodology.md`](docs/experiment_methodology.md) — Complete experimental specification (`E01`–`E34`) and provenance taxonomy.
- [`docs/learning_guide.md`](docs/learning_guide.md) — Progressive first-principles study guide across C++, DEVS, RTS, RTL, co-simulation, JavaFX, and HPC.
- [`docs/research_report.md`](docs/research_report.md) — Complete 25-section final technical research report backed by executed experiment outputs.

---

## 3. Quick Start (Phase 0 Scaffold)

### Check Host Environment

```bash
chmod +x scripts/*.sh
./scripts/check_environment.sh
```

### Build & Run Phase 0 Verification Smoke Tests

```bash
./scripts/build.sh dev
./scripts/run_tests.sh dev
./scripts/run_experiments.sh dev

# Optional: Sanitizer build (AddressSanitizer + UndefinedBehaviorSanitizer)
./scripts/build.sh asan
./scripts/run_tests.sh asan

# Optional: Interactive JavaFX Dashboard + Live C++ TCP Simulation Server
bash visualization/javafx/build_javafx.sh
bash visualization/javafx/run_dashboard.sh
```

---

## 4. Academic & Engineering Disclaimers

- **Virtual Prototyping Only:** All results produced by ChronosRT come from mathematical models, discrete-event simulations, RTL simulations, and synthesis/static-timing estimates. They do **not** constitute physical hardware-in-the-loop (HIL) validation or industrial functional-safety certification.
- **No Unverified Claims:** Timing estimates reported by `nextpnr-himbaechel` / Apicula reflect tool models for the target FPGA device rather than physical silicon measurements. Host wall-clock experiments on macOS reflect general-purpose OS scheduling behaviour rather than deterministic hard real-time execution.
