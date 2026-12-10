# Technology Selection & Dependency Plan

## 1. Core Design Decisions & Pinned Versions

| Subsystem | Selected Technology | Target / Pinned Version | Rationale & Alternatives Considered |
|---|---|---|---|
| Core Language & Build | C++17, CMake, Ninja | C++17 (`std=c++17`), CMake $\ge 3.19$ (Host: 4.0.0), Ninja (Host: 1.12.1) | Matches `cadmium_v2` C++17 requirement; Ninja speeds incremental builds |
| DEVS Engine | `SimulationEverywhere/cadmium_v2` | `main` commit `f0f3ed24` (pinned via git submodule / FetchContent in Phase 3) | Header-only MIT-licensed PDEVS engine; `dev-rt` (`f7d8409b`) reserved separately for Module L host pacing due to incompatible header path changes |
| JSON & Formatting | `nlohmann/json`, `fmt` | Host Homebrew: `nlohmann-json` 3.11.3, `fmt` 12.2.0 | Already installed; clean CMake `find_package` with FetchContent fallback |
| C++ Unit Testing | Catch2 v3 (or GoogleTest) | Catch2 `v3.7.x`/`3.16.1` or GoogleTest `1.18.0` (Phase 1); Zero-dep CTest in Phase 0 | Catch2 v3 offers clean header/static integration + BDD/property-style sections; CMake FetchContent pinned by tag ensures reproducibility across macOS and Ubuntu CI |
| FPGA HDL | IEEE 1800 SystemVerilog (synthesizable subset) | IEEE 1800-2017 subset supported by both Verilator and `yosys-slang` | Avoids SystemVerilog constructs unsupported by Yosys native Verilog frontend by explicitly using `slang` or clean synthesizable SV (`logic`, `always_ff`, `always_comb`, `typedef enum`) |
| RTL Co-Simulation | Verilator | $\ge 5.0$ (OSS CAD Suite / Brew 5.054) | Generates fast native C++ (`Vtop`) models linked directly into C++17 Cadmium adapter |
| RTL Testbench | cocotb + Python 3.13 + pytest | cocotb `2.1.0` (or OSS CAD Suite bundled cocotb) | Clean coroutine scoreboards, randomized seeded testing, direct waveform generation (VCD/FST) |
| FPGA Synthesis & PnR | Yosys (`yosys-slang`) + `nextpnr-himbaechel` + Apicula | OSS CAD Suite `2026-12-09` (`darwin-arm64`) | Native Apple Silicon binary bundle targeting Gowin `GW1NR-LV9QN88PC6/I5` (Tang Nano 9K) |
| Waveform Inspection | GTKWave / Surfer | Bundled in OSS CAD Suite | Supports `.vcd` and `.fst`; Surfer offers faster Apple Silicon GUI rendering |
| Data Analysis & Plotting | Python 3 + NumPy, SciPy, pandas, Matplotlib | Python 3.13 venv (`numpy`, `scipy`, `pandas`, `matplotlib`, `pytest`) | Reproducible statistical analysis and publication-quality plots from raw CSV/JSON outputs |
| Visualization GUI (Adv) | OpenJDK 11+ & OpenJFX (`mac-aarch64`) | Corretto 11 (installed) + JavaFX `17.0.x` (`mac-aarch64` Maven) or JDK 21 + JavaFX 21 | JavaFX 17 is the latest LTS supporting JDK 11 natively on Apple Silicon (`mac-aarch64`) |
| IPC (C++ <-> JavaFX) | Structured JSON over local TCP socket (`127.0.0.1`) | Custom newline-delimited JSON (NDJSON) protocol | Zero external middleware (no Kafka/ZeroMQ broker overhead); trivial to log, replay, and test headless |
| CI/CD | GitHub Actions | `macos-latest` (`arm64`) & `ubuntu-latest` (`x86_64`) | Verifies cross-platform reproducibility of C++ tests, RTL lint/sim, and synthesis |

---

## 2. Cadmium v2 `main` vs. `dev-rt` Compatibility Decision

Inspection of `SimulationEverywhere/cadmium_v2` revealed a critical architectural divergence between branches:

- **`main` (`f0f3ed24`):**
  - Header layout: `<cadmium/core/modeling/atomic.hpp>`, `<cadmium/core/modeling/coupled.hpp>`, `<cadmium/core/simulation/root_coordinator.hpp>`, `<cadmium/core/simulation/parallel_root_coordinator.hpp>`.
  - Provides OpenMP parallel execution (`ParallelRootCoordinator`) for flattened models.
- **`dev-rt` (`f7d8409b`):**
  - Header layout refactored to `<cadmium/modeling/devs/atomic.hpp>`, `<cadmium/simulation/rt_root_coordinator.hpp>`, `<cadmium/simulation/rt_clock/chrono.hpp>`.
  - Adds `RealTimeRootCoordinator<ChronoClock>` using `std::chrono::steady_clock` (compatible with Linux, macOS, and Windows).

**ChronosRT Decision:**
1. Core DEVS models (Modules D, J, K, N) will pin `cadmium_v2` `main` (`f0f3ed24`) so virtual simulation, deterministic testing, and `ParallelRootCoordinator` OpenMP scaling use one stable header API.
2. For Module L (Wall-Clock-Paced Execution), ChronosRT will provide a clean `WallClockPacer` wrapper over simulation time advance **and** evaluate `cadmium_v2` `dev-rt` (`f7d8409b`) via an isolated CMake target/experiment so that `dev-rt`'s refactored directory layout never breaks core builds.

---

## 3. Dependency Installation & Repository Isolation Plan

1. **No global `pip install`:** Python dependencies (`numpy`, `scipy`, `pandas`, `matplotlib`, `pytest`, `cocotb`) live inside project-local `.venv` (`/opt/homebrew/opt/python@3.13/bin/python3.13 -m venv .venv`).
2. **No bloated vendored binaries inside Git:** Large external SDKs (`oss-cad-suite-darwin-arm64`, third-party checkouts) remain outside git tracking (`.gitignore` excludes `third_party/`, `oss-cad-suite/`, `.venv/`, `build/`).
3. **Bootstrap & Verification:** `scripts/check_environment.sh` reports exact availability and versions before every build/experiment phase; CI installs pinned dependencies deterministically on `ubuntu-latest` and `macos-latest`.
