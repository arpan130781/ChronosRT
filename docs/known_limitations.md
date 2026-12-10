# Known Limitations, Technical Risks & Non-Claims

## 1. Technical Risk Register

| Risk ID | Risk Description | Likelihood | Impact | Mitigation Strategy |
|---|---|---|---|---|
| **R-01** | Homebrew API `curl` SSL error 60 blocks `brew install` on macOS 27.2.1 | Observed | Medium | Use `oss-cad-suite-darwin-arm64` binary archive via `/usr/bin/curl`, local `.venv` via `pip`, and CMake `FetchContent` for Catch2/Cadmium. |
| **R-02** | `cadmium_v2` `main` and `dev-rt` have diverged header paths | Verified | Medium | Pin `main` (`f0f3ed24`) for core simulations; isolate `dev-rt` (`f7d8409b`) evaluation inside a separate target in Module L. |
| **R-03** | Cycle-accurate RTL co-simulation at 27 MHz over 600 s thermal runs is computationally prohibitive ($1.62 \times 10^{10}$ evals) | High | High | Implement dual/hybrid strategy: cycle-accurate bursts for fault/SPI verification + documented scaled clock or abstract model for minute-scale thermal sweeps. |
| **R-04** | Homebrew `g++-14` (built for Darwin 24) fails on macOS 27.2.1 (`-mmacosx-version-min=18.0` & missing SDK `<wchar.h>`) | Observed | Low | Use Apple Clang 21 + Homebrew `libomp 20.1.2` on macOS (verified 8-thread OpenMP reduction) and GCC on Ubuntu CI. |
| **R-05** | `JavaFX` 11 lacks Apple Silicon `arm64` native binaries while host JDK is Corretto 11 | Verified | Medium | Target OpenJFX `17.0.x` (`mac-aarch64` Maven classifier) compatible with JDK 11, or upgrade local JDK to 21 LTS. |
| **R-06** | 8 GiB RAM limits 10,000-model scalability sweep if verbose CSV logging is active | Medium | Medium | Measure memory scaling explicitly with buffered/summary-only logging modes vs. full CSV logging overhead. |
| **R-07** | macOS user-space process scheduling causes jitter in wall-clock-paced experiments | High | Low | Document macOS as a soft/non-RT host; measure and report host overrun distributions transparently. |

---

## 2. Explicit Scope Boundaries & Non-Claims

To preserve engineering integrity, ChronosRT explicitly states what it **does not** claim:

1. **No Physical Hardware Validation:** All tests use mathematical plant models, virtual networks, Verilator RTL simulation, and software mocks—never physical FPGAs, MCUs, CAN transceivers, or thermal chambers.
2. **Not Hardware-in-the-Loop (HIL):** C++/Verilator co-simulation is strictly **RTL Co-Simulation / Virtual Prototyping**, not physical HIL.
3. **Not Certified Functional Safety:** The `FAIL_SAFE` maximum-cooling rule is valid solely under the simplified enclosure thermal assumptions; ChronosRT does not claim IEC 61508, ISO 26262, or DO-254 compliance.
4. **Simplified Physics:** The lumped first-order thermal ODE ignores spatial temperature gradients, convective turbulence, fan spin-up inertia, and ambient-temperature clamping (active refrigeration assumption allowing cooling below $T_{\text{amb}}$ if commanded).
5. **Static Timing vs. Silicon Timing:** `nextpnr-himbaechel` STA metrics are tool estimates for `GW1NR-LV9QN88PC6/I5`, not measured silicon critical paths.
6. **Parallel DEVS vs. Multicore Execution:** Using Cadmium's PDEVS engine does not inherently yield multicore speedup unless independent replications or `ParallelRootCoordinator` OpenMP loops amortize barrier synchronization overhead.
7. **Formal Verification:** Trace-based equivalence testing (`E20`) demonstrates **observable equivalence on tested traces**, not exhaustive mathematical formal equivalence proof (unless bounded model checking via `sby` is separately completed and reported).
8. **Single-Sensor Frozen-ADC Blindness (`E08`):** Because `TemperatureSensor` increments `sequence_` while repeating a latched physical sample under `SensorFaultMode::Frozen`, a single-channel threshold/range comparator (`TempComparator`) cannot distinguish a frozen ADC register from a physically quiescent enclosure during a heat surge (`T` rose to `36.30°C` vs `36.02°C` under packet-drop WDT detection). Dual-sensor discrepancy checks or actuator-response model residuals are documented as an architectural extension.
