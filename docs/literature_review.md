# Literature Review & Theoretical Foundations

This document synthesizes the established scientific literature underpinning ChronosRT and explicitly separates **established research methods** from **ChronosRT-specific architectural decisions**.

---

## 1. Discrete Event System Specification (DEVS) & Parallel DEVS

### Definition
Introduced by Bernard P. Zeigler (1976; formalized comprehensively in Zeigler et al., 2018), **DEVS** is a set-theoretic, modular, hierarchical formalism for discrete-event dynamic systems. **Parallel DEVS (PDEVS)** (Chow & Zeigler, 1994) resolves serialization ambiguities in Classic DEVS by eliminating the `select` tie-breaker, introducing message **bags** (multisets) on input/output ports, and adding a **confluent transition function** ($\delta_{\text{con}}$) for simultaneous internal and external events.

### Mathematical Foundation
An atomic PDEVS model is defined as an 8-tuple:

$$M = \langle X, Y, S, \delta_{\text{int}}, \delta_{\text{ext}}, \delta_{\text{con}}, \lambda, ta \rangle$$

where:
- $X = \{(p, v) \mid p \in \text{IPorts}, v \in X_p\}$ is the set of input ports and values; $X^b$ is the bag (multiset) over $X$.
- $Y = \{(p, v) \mid p \in \text{OPorts}, v \in Y_p\}$ is the set of output ports and values; $Y^b$ is the bag over $Y$.
- $S$ is the sequential state set, with total state set $Q = \{(s, e) \mid s \in S, 0 \le e \le ta(s)\}$.
- $ta : S \to \mathbb{R}^+_{0,\infty}$ is the time advance function.
- $\lambda : S \to Y^b$ is the output function (executed immediately before $\delta_{\text{int}}$ or $\delta_{\text{con}}$ when $e = ta(s)$).
- $\delta_{\text{int}} : S \to S$ is the internal transition function.
- $\delta_{\text{ext}} : Q \times X^b \to S$ is the external transition function.
- $\delta_{\text{con}} : S \times X^b \to S$ is the confluent transition function when $e = ta(s)$ and $X^b \neq \emptyset$.

A coupled PDEVS model $N = \langle X, Y, D, \{M_d\}, \text{EIC}, \text{EOC}, \text{IC} \rangle$ composes subcomponents $\{M_d \mid d \in D\}$ via External Input Couplings ($\text{EIC}$), External Output Couplings ($\text{EOC}$), and Internal Couplings ($\text{IC}$), and is closed under coupling (a coupled PDEVS model behaves mathematically as an atomic PDEVS model).

### Engineering Significance & Relevance to ChronosRT
DEVS strictly separates **model specification** from the **abstract simulator** (coordinators and simulators). This makes it uniquely suited for simulation-based embedded development: the exact same formal controller specification can be tested in virtual simulation (as fast as CPU allows) and paced against a physical or real-time clock without rewriting state logic.

### Implementation Approach & Limitations
- **Established Method:** ChronosRT adopts standard PDEVS semantics implemented by Cadmium v2 (`cadmium::Atomic<S>`, `cadmium::Coupled`, `cadmium::RootCoordinator`).
- **ChronosRT Design Choice:** Before using Cadmium, Module A implements a compact pedagogical discrete-event simulator using a min-heap priority queue and explicit deterministic tie-breaking rules so the student learns the internal mechanics of event scheduling, event cancellation, and Zeno-loop protection without conflating it with full hierarchical PDEVS closure.
- **Limitation:** Standard PDEVS uses real-valued time ($\mathbb{R}^+_{0,\infty}$), represented in Cadmium v2 as IEEE-754 `double` seconds. Floating-point addition (`timeLast + ta`) can introduce cumulative rounding drift over millions of micro-steps; ChronosRT addresses this by maintaining integer nanosecond/cycle counters inside timing-critical adapters and verifying tolerance bounds.

**Supporting References:** Zeigler et al. (2018); Chow & Zeigler (1994).

---

## 2. Cadmium v2, RT-Cadmium, and Model Continuity (DEMES)

### Definition
- **Model Continuity** (Hu & Zeigler, 2005) is the property that the same formal behavioral model is preserved across lifecycle phases—from virtual simulation to real-time execution—by replacing only surrounding environment/interface components and the execution engine's time advance mechanism.
- **DEMES (Discrete Event Modeling of Embedded Systems)** (Castro & Wainer; Govind et al., 2023) applies DEVS model continuity specifically to embedded firmware and cyber-physical control.
- **Cadmium v2** (`SimulationEverywhere/cadmium_v2`) is a header-only C++17 object-oriented PDEVS and Cell-DEVS simulator developed at Carleton University's ARSLab (Cárdenas & Wainer, 2022).
- **RT-Cadmium** (Earle et al., 2020; Govind et al., 2023) extends Cadmium to execute DEVS models synchronized to wall-clock / hardware timers with slip tracking and asynchronous interrupt handlers (`rt_clock.hpp`, `ChronoClock`, `ESPclock`, `STM32clock`).

### Verified API & Branch Structure (Inspected Directly)
Direct inspection of `SimulationEverywhere/cadmium_v2` shows two distinct active branches:
1. **`main` branch (commit `f0f3ed24`, 2026-08-18):** MIT-licensed C++17 header-only simulator with `include/cadmium/core/modeling/{atomic,coupled,port,component}.hpp`, `include/cadmium/core/simulation/{root_coordinator,parallel_root_coordinator,coordinator,simulator}.hpp`, and CSV logger. `ParallelRootCoordinator` requires `model->flatten()` and uses OpenMP barriers across 4 phases (collection, IC propagation, transition, min-`timeNext` reduction).
2. **`dev-rt` branch (commit `f7d8409b`, 2026-12-02):** Refactors headers into `include/cadmium/modeling/devs/...` and `include/cadmium/simulation/...`, adding `RealTimeRootCoordinator<Clock>` and `ChronoClock` (based on `std::chrono::steady_clock`, supporting Linux, macOS, and Windows with optional `maxJitter` exception enforcement). Note that `cadmium_v2` `dev-rt` replaces the legacy Mbed-OS-coupled v1 RT-Cadmium kernel (`Earle et al., 2020`) and aligns with the HAL abstraction work in `arXiv:2304.07961` (`Govind et al., 2023`).

### Relevance & ChronosRT Design Choice
- **Established Method:** Progressive refinement (virtual DEVS -> paced RT-DEVS -> target software/RTL) and Cadmium's `Atomic<S>`/`Coupled` abstractions.
- **ChronosRT Design Choice:** Because `ParallelRootCoordinator` in `cadmium_v2` parallelizes *across subcomponents inside a single flattened coupled model* using OpenMP, it is beneficial only when a single simulation contains many coupled subcomponents (`N >= 100..10,000`), whereas running independent experimental replications (Module N) uses a multi-worker process/thread pool. ChronosRT explicitly distinguishes **Parallel DEVS semantics**, **intra-model OpenMP parallelism**, and **embarrassingly parallel experiment replications** so they are never conflated.
- **Limitation:** `ChronoClock` on general-purpose macOS uses `std::this_thread::yield()` or `sleep_for(1 us)`, which cannot provide hard real-time jitter guarantees due to non-RT kernel preemption.

**Supporting References:** Cárdenas & Wainer (2022); Cárdenas et al. (2022); Earle et al. (2020); Govind et al. (2023, arXiv:2304.07961); Winstanley & Wainer (2024); Hu & Zeigler (2005).

---

## 3. Real-Time Scheduling Theory (RMS, EDF, RTA, Synchronization)

### Definition & Mathematical Foundations
Consider a periodic independent task set $\Gamma = \{\tau_1, \dots, \tau_n\}$ where each task has worst-case execution time $C_i$, period $T_i$, and relative deadline $D_i = T_i$.

1. **Processor Utilization:**
   $$U = \sum_{i=1}^{n} \frac{C_i}{T_i}$$
2. **Rate Monotonic Scheduling (RMS)** (Liu & Layland, 1973): Fixed static priority inversely proportional to $T_i$.
   - *Sufficient (not necessary) utilization bound:*
     $$U \le n \left(2^{1/n} - 1\right) \xrightarrow{n \to \infty} \ln 2 \approx 0.6931$$
   - For ChronosRT's baseline 6-task set ($T = \{5, 10, 20, 50, 100, 500\}\,\text{ms}$, $C = \{0.5, 1.0, 1.0, 3.0, 5.0, 10.0\}\,\text{ms}$):
     $$U = 0.10 + 0.10 + 0.05 + 0.06 + 0.05 + 0.02 = 0.38 = 38.0\%$$
     while the Liu & Layland bound for $n=6$ is $6(2^{1/6}-1) \approx 0.7348$ ($73.48\%$). Notice also that $\{5, 10, 20, 50, 100, 500\}$ is **almost harmonic** (only $20$ and $50$ are non-harmonic pairs), meaning higher utilization regimes can still be schedulable above $73.48\%$.
3. **Exact Fixed-Priority Response-Time Analysis (RTA)** (Joseph & Pandya, 1986; Audsley et al., 1993): Necessary and sufficient test for critical-instant schedulability with $D_i \le T_i$:
   $$R_i^{(k+1)} = C_i + B_i + \sum_{j \in hp(i)} \left\lceil \frac{R_i^{(k)}}{T_j} \right\rceil C_j$$
   starting from $R_i^{(0)} = C_i + B_i$ until $R_i^{(k+1)} = R_i^{(k)} \le D_i$ (schedulable) or $R_i^{(k+1)} > D_i$ (unschedulable), where $B_i$ is worst-case blocking time and $hp(i)$ is the set of higher-priority tasks.
4. **Earliest Deadline First (EDF)** (Liu & Layland, 1973): Dynamic priority equal to earliest absolute deadline $d_i$. For $D_i = T_i$ with zero preemption/blocking overhead, EDF is optimal and schedulable if and only if $U \le 1.0$.
5. **Priority Inversion & Inheritance** (Sha et al., 1990): When a lower-priority task holds a shared resource needed by a higher-priority task, medium-priority tasks can cause unbounded blocking unless Priority Inheritance Protocol (PIP) or Priority Ceiling Protocol (PCP) is enforced.

### Relevance, Approach, and Limitations
- **Implementation Approach:** ChronosRT Module E builds an event-driven virtual CPU scheduler simulating both RMS and EDF with configurable context-switch cost, resource locking (showing unbounded priority inversion vs. priority inheritance), and comparing observed worst-case response times against analytical Joseph & Pandya predictions.
- **Limitations:** Classical Liu & Layland assumes zero context-switch overhead, independent tasks, zero self-suspension, and exact periodic releases; ChronosRT explicitly relaxes these assumptions in overload and blocking experiments to quantify discrepancies between idealized bounds and simulated traces.

**Supporting References:** Liu & Layland (1973); Joseph & Pandya (1986); Sha, Rajkumar, & Lehoczky (1990).

---

## 4. Distributed Real-Time Communication (CAN, SPI, UART)

### Theoretical Foundation
- **Controller Area Network (CAN):** Non-preemptive, fixed-priority CSMA/CR bus where lower 11-bit standard identifier values win arbitration without collision loss. Davis et al. (2007) corrected the Tindell et al. (1994) CAN worst-case response time analysis:
  $$R_m = J_m + w_m + C_m$$
  where queueing delay $w_m$ includes blocking by at most one lower-priority frame $B_m = \max_{k \in lp(m)} C_k$ plus interference from higher-priority frames, evaluated over the full level-$m$ busy period rather than assuming the first instance is always worst-case.
- **SPI & UART:** Synchronous full-duplex chip-select framed peripheral bus (SPI Modes 0–3 defined by `CPOL`/`CPHA`) and asynchronous fixed-baud start/data/parity/stop serial link.

### Relevance & ChronosRT Design Choice
- **Established Method:** Davis et al. (2007) frame transmission timing and non-preemptive priority arbitration.
- **ChronosRT Design Choice:** Module F separates a **message-level CAN bus** (exact arbitration, priority queue, bit-rate-derived frame duration with configurable bit-stuffing factor, loss/retransmission fault injection) from **transaction-level and bit-level SPI** (verifying `spi_slave.sv` at Cycle-Accurate Level 5–6). This avoids wasting millions of simulation events on electrical bus edges during thermal experiments while still permitting bit-exact SPI RTL verification.
- **Limitations:** Virtual protocol models omit physical differential transceiver skew, EMI bit errors, clock oscillator drift, and termination reflections.

**Supporting References:** Davis, Burns, Bril, & Lukkien (2007); ISO 11898-1 (CAN data link concept).

---

## 5. Hardware/Software Co-Simulation & Open-Source FPGA Toolchains

### Theoretical Foundation & Tooling
- **Verilator** (Snyder et al.): Compiles synthesizable SystemVerilog into cycle-accurate multithreaded or single-threaded C++ models (`Vtop`), enabling native C++ linkage with DEVS coordinators. Unlike event-driven Verilog simulators (Icarus Verilog), Verilator achieves high speed on synchronous designs by flattening combinational/sequential evaluation into C++ methods (`eval()`).
- **cocotb** (Rosser et al.): Coroutine-based Python verification framework interacting with RTL simulators via VPI/VHPI/PLI, ideal for reference-model scoreboards, constrained-random stimulus with recorded seeds, and protocol BFMs.
- **Yosys + `yosys-slang` + `nextpnr-himbaechel` + Apicula:** Open-source RTL elaboration, SystemVerilog frontend parsing, Gowin LUT4/DFF/ALU technology mapping, timing-driven placement and routing, static timing analysis (STA), and bitstream packing for Gowin FPGAs such as the GW1NR-9 (`GW1NR-LV9QN88PC6/I5`, Tang Nano 9K).

### Relevance & ChronosRT Design Choice
- **ChronosRT Design Choice:** ChronosRT implements a **dual-mode co-simulation bridge** (Module J):
  1. **Cycle-Accurate Mode:** Advances `Vtop` on every clock half-cycle (`clk = 0`, `eval()`, `clk = 1`, `eval()`) for exact digital verification and fault-override latency counting.
  2. **Hybrid / Event-Triggered Burst Mode:** Because thermal dynamics evolve over seconds–minutes while a 27 MHz FPGA clock has a 37.037 ns period ($2.7 \times 10^7$ cycles/s), running pure cycle-by-cycle co-simulation for a 600 s thermal run would require $1.62 \times 10^{10}$ RTL evaluations. ChronosRT documents an explicit hybrid boundary (e.g., stepping RTL at an explicit slower FPGA enable clock such as 10 kHz / 100 kHz for long thermal runs *or* running pure abstract DEVS for thermal sweeps and cycle-accurate RTL bursts around state transitions/fault windows), **never** silently skipping cycles while claiming cycle-accurate execution.
- **Limitation:** Verilator compiles a 2-state (`0`/`1`) simulation model by default (`--x-initial` options aside), so uninitialized X-propagation bugs must also be checked with `--x-initial unique` / Icarus Verilog or Yosys synthesis linting.

**Supporting References:** Verilator User's Guide; cocotb Documentation; Yosys & Slang Documentation; nextpnr / Project Apicula Documentation.

---

## 6. Summary: Established Research vs. ChronosRT Design Decisions

| Concept | Established Research / Standard | ChronosRT-Specific Design Decision |
|---|---|---|
| DEVS Semantics | Zeigler PDEVS 8-tuple; Cadmium v2 `Atomic`/`Coupled` | Standalone educational DES engine (Module A) isolated from Cadmium; explicit `int64_t` ns timing adapter |
| Real-Time Continuity | DEMES / RT-Cadmium (`Earle 2020`, `Govind 2023`, `cadmium_v2/dev-rt`) | Virtual MCU scheduler (Module E) for deterministic RMS/EDF testing + optional `ChronoClock` host pacing (Module L) |
| Scheduling Analysis | Liu & Layland (1973), Joseph & Pandya (1986), Sha et al. (1990) | 6-task thermal controller workload table + experimental comparison of PIP vs. unbounded inversion |
| Network Modelling | Davis et al. (2007) CAN WCRT | Message-level CAN arbitration + bit-level SPI RTL verification in SystemVerilog |
| FPGA Co-Simulation | Verilator C++ compilation + cocotb scoreboards | Explicit Cycle-Accurate vs. Abstract vs. documented Hybrid synchronization modes with observable equivalence checker |
