# Experimental Methodology & Complete Campaign Matrix (E01–E25)

## 1. Scientific Method & Provenance Taxonomy

Every numerical metric reported in ChronosRT is classified explicitly into one of five epistemological categories:

| Tag | Meaning in ChronosRT | Example Metric |
|---|---|---|
| `[Mathematical Prediction]` | Exact closed-form or theorem-derived analytical bound | Thermal equilibrium $T_\infty = 55^\circ\text{C}$, Liu & Layland $U_{\text{LL}}(6) = 0.7348$, Joseph & Pandya RTA, Davis CAN WCRT |
| `[Simulated Result]` | Software C++ / Cadmium DEVS numerical trajectory under declared model parameters | E04 PI settling time `73.40 s`, E09–E10 IAE under network delay/loss |
| `[RTL-Derived Result]` | Output from Verilator-compiled IEEE 1800 SystemVerilog `top.sv` & submodules | `wdt_trip_to_failsafe_cycles = 2`, `E20` cycle-accurate 30M-cycle equivalence |
| `[Synthesis / STA Estimate]` | `yosys` + `nextpnr-himbaechel` post-route timing/utilization estimate for `GW1NR-LV9QN88PC6/I5` | `602/8640` LUT4, `60.91 MHz` $F_{\max}$, `+20.62 ns` slack vs. `27 MHz` |
| `[Host Measurement]` | Empirical runtime, memory, or host clock measurement on local workstation (`Apple M2, 8 GiB, macOS 27.2.1`) | E22 host wake jitter & CPU%, E23 `N=10,000` peak RSS, E24 worker speedup |

Control variables held constant across thermal baseline runs unless varied explicitly as the independent variable: $T_{\text{amb}} = 25^\circ\text{C}$, $T(0) = 25^\circ\text{C}$, $R_{\text{th}} = 0.5\text{ K/W}$, $C_{\text{th}} = 200\text{ J/K}$ ($\tau_{\text{th}} = 100\text{ s}$), $P_{\text{heat}} = 60\text{ W}$, $P_{\text{cool}} = 100\text{ W}$, setpoint $T_{\text{sp}} = 35^\circ\text{C}$, warning $45^\circ\text{C}$, critical $55^\circ\text{C}$.

---

## 2. Full Scenario Specification (E01–E25)

### E01: Analytical Thermal Plant Validation
- **Objective:** Verify discrete-time ODE solvers against the exact closed-form exponential solution.
- **Hypothesis:** Closed-form exponential integration achieves floating-point machine precision ($<10^{-11}\,\text{K}$), RK4 achieves $O(\Delta t^4)$ convergence, and Forward Euler scales linearly $O(\Delta t)$.
- **Variables:** Independent: integration method (`ExactAnalytical`, `RK4`, `ForwardEuler`), $\Delta t \in \{0.1, 1.0, 5.0\}\text{ s}$. Dependent: $\max |T_{\text{num}} - T_{\text{exact}}|$.
- **Results (`results/raw/e01_summary.json`):** At $\Delta t = 1\text{ s}$ over $500\text{ s}$, `ExactAnalytical` error = `6.39e-14 °C`, `RK4` = `9.27e-10 °C`, `ForwardEuler` = `0.0554 °C`; $T_\infty(u=0) = 55.0^\circ\text{C}$, $T_\infty(u=1) = 5.0^\circ\text{C}$.

### E02: Open-Loop Temperature Response
- **Objective:** Validate Module A DES dispatcher against closed-form open-loop predictions.
- **Hypothesis:** Stepped open-loop inputs match analytical trajectories and cross $45^\circ\text{C}$ warning at exact $t_w = -\tau_{\text{th}}\ln(10/30) = 109.8612\text{ s}$.
- **Results (`e02_summary.json`):** First warning sample observed at `110.0 s` (`2 s` sample grid; analytical `109.8612 s`); `603` DES events dispatched deterministically; $u=0.4$ terminal temperature = `34.9752 °C` at $600\text{ s}$.

### E03: Hysteresis On/Off Control Baseline
- **Objective:** Establish baseline bang-bang switching behavior across hysteresis bands $\Delta \in \{0.5, 1.0, 2.0\}^\circ\text{C}$.
- **Hypothesis:** Narrowing hysteresis reduces temperature ripple at the expense of higher actuator switching frequency and total variation.
- **Results (`e03_summary.json`):** $\Delta = 0.5^\circ\text{C}$ yields `108` major switches and $\text{IAE} = 306.09^\circ\text{C}\cdot\text{s}$; $\Delta = 1.0^\circ\text{C}$ yields `55` switches, `0.0621 °C` steady error, $\text{IAE} = 420.34$; $\Delta = 2.0^\circ\text{C}$ drops switches to `27` while ripple overshoot grows to `2.01 °C`.

### E04: PI Controller Response, Tuning & Anti-Windup
- **Objective:** Verify pole-placement PI tuning (`nominal`, `conservative`, `aggressive`) and conditional integration anti-windup vs. hysteresis.
- **Hypothesis:** Zero-pole/pole-placement PI eliminates steady-state limit cycles (`0` relay chatter switches) and anti-windup significantly curbs overshoot after actuator saturation during cold startup / clamp stress.
- **Results (`e04_summary.json`):** `pi_nominal` ($K_p = 0.252, K_i = 0.0128$) achieves `73.40 s` settling, `1.02 °C` overshoot, `4.3e-6 °C` steady-state error, $\text{IAE} = 220.74$; `pi_aggressive` ($K_p=0.37, K_i=0.045$) settles in `53.35 s` (`0.64 °C` overshoot). Turning anti-windup ON cuts overshoot from `6.39 °C` (`41.39 °C` peak) to `4.56 °C` (`39.56 °C` peak) and reduces $\text{IAE}$ by $52.9\%$ (`849.98` $\rightarrow$ `400.09`).

### E05: Thermal Disturbance Rejection
- **Objective:** Measure step disturbance recovery under sustained $P_{\text{heat}}$ elevation beyond nominal load.
- **Hypothesis:** Integral action eliminates steady-state disturbance offset while retaining smooth duty trajectories (`0` relay switches).
- **Results (`e05_summary.json`):** `pi_aggressive` recovers with $\text{IAE} = 446.97$ and `0.0101 °C` final error vs. `613.05` and `43` hard relay transitions for `hysteresis_1c`.

### E06: Sensor Noise Sensitivity & EMA Filtering
- **Objective:** Quantify control effort chatter vs. phase lag when Gaussian sensor noise ($\sigma = 0.35^\circ\text{C}$) is applied with and without EMA filtering.
- **Hypothesis:** EMA filtering sharply lowers actuator total variation $\text{TV}(u)$ while preserving settling speed.
- **Results (`e06_summary.json`):** With $\sigma = 0.35^\circ\text{C}$ (`seed = 4242`, $\Delta t = 20\text{ ms}$), unfiltered PI produces $\text{TV}(u) = 1289.71$, whereas EMA filtering cuts $\text{TV}(u)$ by **91.3%** (`112.79`) with near-identical IAE (`223.63` vs. `223.30`) and overshoot (`1.04 °C` vs. `1.02 °C`).

### E07: Sensor Disconnection Fault Injection
- **Objective:** Validate immediate detection and `FAIL_SAFE` mitigation when sensor becomes disconnected (`SensorDisconnect`).
- **Hypothesis:** Disconnection sets `sensor_valid = false` and `0x8000` Q8.8 sentinel, tripping `kSensorInvalid` within 1 sample and overriding duty to $100\%$ until restore + clear.
- **Results (`e07_e25_fault_summary.json`, `e07_timeline.csv`):** Detected at `0.000 s` upon first invalid sample (`observed_fault_bits = 2`), bounded $T_{\max} = 35.86^\circ\text{C}$, recovered to `NORMAL` cleanly at `45.150 s`.

### E08: Frozen vs. Stale Measurement Behaviour
- **Objective:** Contrast stuck ADC register (`SensorFaultMode::Frozen` with incrementing sequence counter) against stalled CAN delivery (`CanFrameLoss` packet blackout) during a $95\text{ W}$ thermal surge.
- **Hypothesis:** Stuck ADC registers evade single-channel range comparators while packet loss triggers controller/FPGA watchdog timeout (`WDT_TIMEOUT`).
- **Results (`e07_e25_fault_summary.json`):** In E08a (frozen ADC), $T_{\max}$ rose unmitigated to `36.30 °C`; in E08b (blackout), watchdog override detected stale packets (`e08_stale_override_detected = true`) and held $T_{\max} = 36.02^\circ\text{C}$.

### E09: Communication Delay Sensitivity (Cadmium DEVS)
- **Objective:** Measure closed-loop control degradation across network delay sweep $d \in [0, 10{,}000]\text{ ms}$.
- **Hypothesis:** Closed-loop phase margin degrades as transport delay grows relative to plant time constant $\tau_{\text{th}} = 100\text{ s}$, driving oscillatory overshoot and failure to settle.
- **Results (`e09_summary.json`):** At $d = 0\text{ ms}$, $\text{IAE} = 220.70$, overshoot $= 1.02^\circ\text{C}$, $T_s = 73.25\text{ s}$. At $d = 6000\text{ ms}$, overshoot reaches `1.80 °C`; at $d = 8000\text{ ms}$, $T_s$ jumps to `124.0 s` ($\text{IAE} = 276.90$); at $d = 10{,}000\text{ ms}$, the loop fails to settle within $2\%$ (`settling_time = -1`, $\text{IAE} = 472.59$).

### E10: Network Packet Loss Sensitivity
- **Objective:** Evaluate Bernoulli frame loss $p_{\text{drop}} \in [0.0, 0.95]$ using controller sample-and-hold fallback.
- **Hypothesis:** Below complete dropout, low sample loss minimally impacts slow thermal loops ($\tau_{\text{th}} = 100\text{ s}$), whereas $> 70\%$ loss causes measurable steady error.
- **Results (`e10_summary.json`):** Up to $p = 0.50$, steady-state error remains `< 0.01 °C` ($\text{IAE} = 252.66$ vs. `220.73` at $p=0$); at $p = 0.85$ error climbs to `0.386 °C`, and at $p = 0.95$ reaches `0.962 °C` ($\text{IAE} = 430.01$).

### E11: CAN Bus Priority Arbitration & Contention (500 kbps)
- **Objective:** Verify deterministic non-preemptive fixed-priority CAN frame scheduling against Davis et al. (2007) analytical WCRT.
- **Hypothesis:** Observed worst-case queuing + transmission latency stays strictly within Davis WCRT bounds across all active COB-IDs.
- **Results (`e11_summary.json`):** `390` frames delivered at `52.65%` bus utilization (`1950 fps`), mean `535.56 us`, p95 `1021.10 us`, p99 `1161.81 us`, all `5` COB-IDs (`0x100..0x600`) strictly bounded below analytical Davis WCRT (`540 us..1350 us`).

### E12: RMS Schedulability, Exact RTA & Priority Inheritance
- **Objective:** Verify Liu & Layland bound ($U_{\text{LL}} = 0.7348$), Joseph & Pandya exact RTA, harmonic $U=85\%$ schedulability above $U_{\text{LL}}$, and Priority Inheritance Protocol (PIP).
- **Hypothesis:** Task sets exceeding $U_{\text{LL}}$ can still pass exact RTA & simulation cleanly, and PIP eliminates unbounded priority inversion blocking.
- **Results (`e12_summary.json`):** Baseline $U = 38.0\%$ (`0` misses). Harmonic $U = 85.0\%$ fails Liu & Layland ($0.85 > 0.7798$) yet passes exact RTA (`harmonic_passes_exact_rta = true`) with `0` simulated misses. Without PIP, high-priority response hits `10.0 ms` (`1` miss); with PIP enabled, response drops to `4.0 ms` (`0` misses).

### E13: EDF vs. RMS Schedulability at $U = 91.67\%$
- **Objective:** Demonstrate EDF optimality ($U \le 1.0$) over fixed-priority RMS on a non-harmonic high-utilization task set.
- **Results (`e13_summary.json`):** At $U = 91.67\%$, RMS violates exact RTA and incurs `100` deadline misses (`20.0%` miss ratio over `1200 ms`), whereas EDF incurs `0` misses (`0.0%` miss ratio).

### E14: Processor Overload Sweep
- **Objective:** Compare RMS critical-task protection vs. EDF domino effect as utilization scales from $38\%$ to $121.6\%$.
- **Results (`e14_summary.json`):** Above $U = 100\%$ (`scale >= 2.65`), EDF suffers cascading safety-task misses (`4.5%` at $U=100.7\%$ climbing to `95.25%` at $U=121.6\%$), whereas RMS keeps safety-task miss ratio at **`0.0%`** across the entire overload sweep by isolating overloads strictly to lower-priority telemetry/logging (`100%` logging misses).

### E15: Controller Heartbeat Loss & Watchdog Response
- **Objective:** Verify watchdog detection latency and thermal protection under halted controller heartbeats + concurrent $85\text{ W}$ heat surge.
- **Results (`e07_e25_fault_summary.json`, `e15_timeline.csv`):** `MissingHeartbeat` (`12 s` window at `30.0 s`) detected at `30.200 s` (`0.200 s` latency), forcing `FAIL_SAFE` maximum cooling ($T_{\max} = 35.99^\circ\text{C}$) and recovering cleanly at `42.150 s`.

### E16–E18: FPGA RTL Watchdog, Threshold & PWM Safety Verification
- **Objective:** Verify synthesizable SystemVerilog (`watchdog.sv`, `threshold_comparator.sv`, `pwm.sv`, `safety_fsm.sv`, `top.sv`) under Verilator + cocotb scoreboards and trace VCD waveforms.
- **Results (`e16_e18_rtl_metrics.json`, cocotb `13/13` PASS):** Watchdog timeout to `FAIL_SAFE` takes `2` clock cycles (`80 ns` @ $25\text{ MHz}$); critical overtemperature ($55.0^\circ\text{C} = \text{0x3700}$) to `FAIL_SAFE` takes `2` cycles; `FAIL_SAFE` to PWM `100%` override takes `1` cycle; PWM high cycles = `0/250/650/1000` cleanly matching `0% / 25% / 65% / override`. Tang Nano 9K (`GW1NR-LV9QN88PC6/I5`) PnR/STA closes timing at **`60.91 MHz`** (`+20.62 ns` slack vs. `27 MHz`, `602/8640` LUT4, `355/6480` DFF).

### E19: Multiple Simultaneous & Overlapping Faults
- **Objective:** Validate strict fault-latch priority arbitration and suppression of premature recovery when fault windows overlap.
- **Results (`e19_timeline.csv`):** Five faults including mid-run soft reset (`18 s`) plus overlapping `SensorInvalidValue` (`30–40 s`), `ThermalDisturbance` (`31–45 s`), `ControllerDeadlineMiss` (`32–42 s`, `26 ms` detection), and `MissingHeartbeat` (`34–45 s`, `200 ms` latency) hold `FAIL_SAFE` (`0x0E`) until the final fault expires and clears at `45.200 s` ($T_{\max} = 36.02^\circ\text{C}$).

### E20–E21: Abstract DEVS vs. Verilator RTL Co-Simulation & Trade-Offs
- **Objective:** Measure observable equivalence across cycle-accurate (`25 MHz`) and hybrid (`100 kHz`) Verilator RTL co-simulation vs. `SafetySupervisorRef`, plus runtime cost across modes.
- **Results (`e20_e21_cosim_summary.json`):** `60`-step scripted fault trace achieves **100.0% equivalence (`0` mismatches)** in both Cycle-Accurate (`30,000,004` RTL ticks, `2351.23 ms`) and Hybrid Scaled-Clock (`120,004` ticks, `9.42 ms`, **$249.5\times$ speedup**). Closed-loop 10 s Cadmium DEVS (`401` telemetry samples) matches abstract DEVS with **`0` mismatches** and `0.0 °C` max temp diff (`79.62 ms` RTL vs. `0.68 ms` abstract), with exact `240 ns` (`6`-cycle MMIO) alignment offset.

### E22: Wall-Clock-Paced Simulation & RT-Cadmium Evaluation
- **Objective:** Compare kernel-sleep wall-clock pacing (`ChronosWallClockPacer`) across speed scaling and forced CPU overload against `cadmium_v2` `dev-rt` (`ChronoClock`).
- **Results (`e22_wall_clock_summary.json`, `e22_rt_cadmium_probe.json`):** `ChronosWallClockPacer` achieves $\text{RTF} = 0.9980$ (`1x`), `1.990` (`2x`), `4.988` (`5x`), `9.967` (`10x`) at `0.14%–1.43%` CPU utilization with `~1.0–4.6 ms` macOS timer-coalescing jitter; forced `65 ms` task load per `50 ms` frame reduces $\text{RTF}$ to `0.670` with `98.5%` overruns (`246.4 ms` lag). Meanwhile `dev-rt ChronoClock` achieves `6.5 us` median jitter at **`82.20%` host CPU utilization** due to busy-spin `std::this_thread::yield()`.

### E23: Model Count Scalability (`1` to `10,000` Systems)
- **Objective:** Measure runtime, throughput, resident memory, CSV logging overhead, and event-coordination complexity scaling.
- **Results (`e23_scalability.csv`):** Synchronized `summary_only` scales to `10,000` coupled systems (`810,000` events/1.0 s) in **`3.763 s`** (`117.0 MB` live delta RSS, `262.5 MB` peak RSS, `215.3k events/s`). Unaligned continuous nanosecond jitter (`async_jitter_devs`) defeats batching and exposes Cadmium flat-list `Coordinator` $O(N^2)$ scan complexity (`297.4 ms` at `N=100` $\rightarrow$ `7,414 ms` at `N=500`). Full CSV serialization at `N=1,000` adds `14.88 ms` write overhead.

### E24: Multicore Parallel Throughput vs. Parallel DEVS OpenMP
- **Objective:** Contrast independent experiment replication parallelism against intra-step OpenMP `ParallelRootCoordinator` on the 8-core Apple M2 (`4P + 4E`).
- **Results (`e23_e24_scalability_summary.json`):** Across `256 × 30 s` independent runs (`3` trials each), `std::thread` pool achieves **`1.53x`** (`2W`), **`3.03x`** (`4W`), and **`3.97x`** (`8W`, `1,952.1 reps/s`, `49.7%` efficiency). By contrast, `ParallelRootCoordinator` OpenMP on `1,000` flattened sub-models peaks at **`2.17x`** on `4P` threads and drops to **`1.43x`** (`17.9%` efficiency) on `8` threads due to repeated `#pragma omp barrier` stalls across slower `E` cores.

### E25: End-to-End Staged Multi-Domain RTL Regression
- **Objective:** Validate full integrated closed-loop determinism and abstract-vs-RTL parity across 90 s with staged bias, CAN blackout, FPGA SW fault, and concurrent disconnect + $85\text{ W}$ thermal disturbance.
- **Results (`e07_e25_fault_summary.json`, `e25_timeline.csv`):** Deterministic replay verified (`true`), **`0` abstract-vs-RTL mismatches**, bounded enclosure peak $T_{\max} = 35.92^\circ\text{C}$, and complete automated recovery after all fault windows clear.
