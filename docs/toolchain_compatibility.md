# Apple Silicon macOS Toolchain Compatibility Matrix

**Audit Date:** 2026-12-10
**Audited Host:** Mac (Apple M2, 8 cores, 8 GiB RAM), `macOS 27.2.1` (Build `26B131`), kernel `Darwin 27.2.0 RELEASE_ARM64_T8112 arm64`.

---

## 1. Verified Compatibility Matrix

| Tool / Library | Required Role | Host Status (Observed) | Apple Silicon (`arm64`) Support | Notes / Verified Workaround |
|---|---|---|---|---|
| **Apple Clang** | Primary C++17 compiler | **INSTALLED** (`Apple clang 21.0.0`, `arm64-apple-darwin27.2.0`) | Native `arm64` | Verified working with `-Werror`, ASan/UBSan, and Homebrew `libomp 20.1.2` (`-Xpreprocessor -fopenmp`, tested 8 threads) |
| **Homebrew GCC** | Secondary C++17 compiler | **INSTALLED BUT INCOMPATIBLE ON macOS 27.2.1** (`g++-14 14.2.0_1`, built for Darwin 24) | Broken on Darwin 27 | Fails during CMake probe (`clang: error: invalid version number in '-mmacosx-version-min=18.0'`) and lacks sysroot headers; use Apple Clang + `libomp` on host and GCC on Ubuntu CI |
| **CMake & Ninja** | Build orchestration | **INSTALLED** (`CMake 4.0.0`, `Ninja 1.12.1`) | Native `arm64` | Preset-driven builds (`dev`, `asan`) verified |
| **Git** | Version control | **INSTALLED** (`2.54.0`) | Native `arm64` | Ready |
| **Boost / Eigen / fmt / nlohmann-json** | C++ utility/math/JSON libs | **INSTALLED** (`Boost 1.87.0`, `Eigen 3.4.0`, `fmt 12.2.0`, `nlohmann-json 3.11.3`) | Native `arm64` | Detected via `find_package(... CONFIG QUIET)` in `/opt/homebrew` |
| **Catch2 / GoogleTest** | C++ unit testing | **MISSING locally** (Brew formulas `3.16.1` / `1.18.0` exist) | Native `arm64` | Use CMake `FetchContent` (pinned tag) or Homebrew once SSL shim fixed |
| **Cadmium v2** | PDEVS simulator | **VERIFIED REMOTE** (`main: f0f3ed24`, `dev-rt: f7d8409b`) | Header-only C++17 | Cloned/fetched into `third_party/cadmium_v2` in Phase 3 |
| **Python 3.13 + Scientific Stack** | Plotting, stats, cocotb | `python@3.13` **INSTALLED** (`numpy` present on both `3.9.6` and `3.13`); `scipy`, `pandas`, `matplotlib`, `pytest`, `cocotb` **MISSING** | Native `arm64` | Create `.venv` via `/opt/homebrew/opt/python@3.13/bin/python3.13 -m venv .venv` and `pip install` pinned packages |
| **Verilator** | SystemVerilog -> C++ RTL sim | **INSTALLED locally** (`5.055` via OSS CAD Suite `2026-12-09`) | Native `arm64` | CI tests BOTH Ubuntu `verilator 5.032` (`TRACE`) and macOS/OSS CAD Suite `>= 5.036` (`TRACE_VCD`); [`cosimulation/CMakeLists.txt`](../cosimulation/CMakeLists.txt) selects `TRACE_VCD` when `VERILATE_TRACE_VCD` is supported and `TRACE` otherwise |
| **Yosys + Slang Plugin** | SystemVerilog synthesis | **MISSING locally** (OSS CAD Suite bundled) | Native `arm64` | `yosys -m slang` required for clean IEEE 1800 SystemVerilog synthesis |
| **nextpnr-himbaechel + Apicula** | Gowin FPGA PnR & STA | **MISSING locally** (OSS CAD Suite bundled; `nextpnr-0.11.1`) | Native `arm64` | Targets `GW1NR-LV9QN88PC6/I5` (Tang Nano 9K) without proprietary Gowin EDA |
| **cocotb** | Python RTL verification | **MISSING locally** (Release `v2.1.0`; OSS CAD Suite bundled) | Native `arm64` | Pair with Verilator or Icarus Verilog |
| **GTKWave / Surfer** | VCD/FST waveform viewer | **MISSING locally** (OSS CAD Suite bundled) | Native `arm64` | Note: Standalone macOS GTKWave binaries have historically had GUI issues on newer macOS; Surfer in OSS CAD Suite provides native fallback |
| **OpenJDK & JavaFX** | Visualization client | **INSTALLED JDK:** Amazon Corretto `11.0.33.1` (`arm64`). **MISSING:** OpenJFX & Maven/Gradle | Native `arm64` since JavaFX 17 | JavaFX 11 lacks `arm64` binaries; use **OpenJFX `17.0.x` (`mac-aarch64` classifier)** for JDK 11 compatibility, or install JDK 21 + JavaFX 21 |
| **QEMU & ARM GCC** | Optional FreeRTOS MCU | **MISSING locally** (Brew `qemu 11.1.4` exists) | Native `arm64` | Optional Advanced extension only; not required for Core ChronosRT |
| **Docker** | Optional Linux containers | **MISSING locally** | Native `arm64` | GitHub Actions `ubuntu-latest` provides automated Linux CI verification |

---

## 2. Observed Host Anomalies & Verified Mitigations

### Anomaly A: Homebrew API SSL Certificate Error (Curl Exit Code 60)
During Phase 0 inspection, `brew info ...` failed because Homebrew's internal wrapper (`/opt/homebrew/Library/Homebrew/shims/shared/curl`) reported:
`curl: (60) SSL certificate problem: unable to get local issuer certificate` when accessing `https://formulae.brew.sh/api/internal/packages.arm64_golden_gate.jws.json`.
Meanwhile, direct invocations of both `/usr/bin/curl` and `/opt/homebrew/opt/curl/bin/curl` succeeded (`HTTP/2 200`).

**Impact & Mitigation:**
1. Core C++ builds do **not** require `brew` at runtime because `clang++`, `g++-14`, `cmake`, `ninja`, `boost`, `eigen`, `fmt`, and `nlohmann-json` are already installed.
2. FPGA tools (`verilator`, `yosys`, `nextpnr-himbaechel`, `apicula`, `iverilog`, `cocotb`, `gtkwave`, `surfer`) can be installed cleanly in one step from YosysHQ's official `oss-cad-suite-darwin-arm64-20261209.tgz` archive using `/usr/bin/curl -L`, bypassing Homebrew's API shim completely.
3. For diagnosing Homebrew separately (outside ChronosRT), inspect `brew doctor` or Homebrew's Ruby/curl CA trust configuration on macOS 27.

### Anomaly B: RT-Cadmium Platform Limitations on macOS
- **Original RT-Cadmium (v1 / Mbed OS):** Bound to Mbed OS / ARM hardware timers; **incompatible** with native macOS execution.
- **Cadmium v2 `dev-rt` (`f7d8409b`, `RealTimeRootCoordinator<ChronoClock<>>`):** Verified empirically in ChronosRT (`devs/runners/rt_cadmium_eval.cpp`): compiles cleanly on `AppleClang 21` (`arm64`) and achieves `6.5 us` median wake jitter (`RTF = 1.000`). However: (1) its header paths diverge (`cadmium/modeling/devs/` vs `cadmium/core/modeling/`), (2) when instantiated without an `InterruptHandler`, `ChronoClock::waitUntil` uses a busy-yield spin (`std::this_thread::yield()`) measured at **`82.20%` CPU core utilization**, and (3) `RealTimeRootCoordinator::simulate()` lacks pause/resume/speed scaling. ChronosRT isolates `dev-rt` in `chronos_rt_cadmium_eval` for empirical benchmarking and implements `ChronosWallClockPacer` (`condition_variable::wait_until`, **`0.14%` host CPU**) on top of pinned `cadmium_v2` `main` (`f0f3ed24`).

### Anomaly C: Java / OpenJFX Native Support
- Amazon Corretto OpenJDK `11.0.33.1` (`arm64`) pairs cleanly with OpenJFX `17.0.13` (`mac-aarch64` Maven artifacts bundled with native `.dylib`s via `scripts/fetch_javafx.sh`), verified via zero-warning `javac -Xlint:all -Werror`, live socket loopback round-trip (`ChronosJavaClientTest`), and Apple Silicon GUI window startup.

---

## 3. Recommended Phase 1–5 Installation Commands (User-Approved)

Before Phase 5 (FPGA RTL), install the native Apple Silicon OSS CAD Suite and Python virtual environment:

```bash
# 1. Project Python virtual environment (Analysis, Plotting, cocotb)
/opt/homebrew/opt/python@3.13/bin/python3.13 -m venv .venv
source .venv/bin/activate
pip install --upgrade pip
pip install numpy scipy pandas matplotlib pytest cocotb

# 2. OSS CAD Suite (Native Apple Silicon: Verilator, Yosys+Slang, nextpnr-himbaechel, Apicula, Surfer)
mkdir -p third_party
/usr/bin/curl -L -o third_party/oss-cad-suite-darwin-arm64-20261209.tgz \
  https://github.com/YosysHQ/oss-cad-suite-build/releases/download/2026-12-09/oss-cad-suite-darwin-arm64-20261209.tgz
tar -xzf third_party/oss-cad-suite-darwin-arm64-20261209.tgz -C third_party/
xattr -dr com.apple.quarantine third_party/oss-cad-suite
# Activate when running RTL/FPGA flows:
source third_party/oss-cad-suite/environment
```
