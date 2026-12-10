# Module E: Virtual Real-Time Execution Environment & Scheduling Theory

---

## 1. Periodic Task Model & Baseline Assumptions

Each task $\tau_i$ is characterized by assumed simulation parameters $(C_i, T_i, D_i)$ representing simulated worst-case execution time, period, and relative deadline ($D_i = T_i$ by default):

| Task | Period $T_i$ (ms) | Assumed Execution Time $C_i$ (ms) | Utilization $C_i/T_i$ |
|---|---:|---:|---:|
| `SafetyMonitoring` | 5 | 0.5 | 10.0% |
| `CommProcessing` | 10 | 1.0 | 10.0% |
| `TempSampling` | 20 | 1.0 | 5.0% |
| `ControlCompute` | 50 | 3.0 | 6.0% |
| `Telemetry` | 100 | 5.0 | 5.0% |
| `Logging` | 500 | 10.0 | 2.0% |
| **Total** | — | — | **38.0%** |

*(All execution times are assumed virtual CPU parameters for scheduling research, not cycle counts measured on physical silicon.)*

---

## 2. Theoretical Bounds vs. Exact Response-Time Analysis

1. **Utilization & Liu–Layland Sufficient Bound (1973):**
   $$U = \sum_{i=1}^n \frac{C_i}{T_i}, \qquad U_{\text{LL}}(n) = n\left(2^{1/n} - 1\right)$$
   For $n = 6$, $U_{\text{LL}}(6) \approx 73.48\%$. Exceeding $U_{\text{LL}}$ does **not** prove unschedulability—for harmonic or favorably phased periods, fixed-priority RMS remains schedulable up to $100\%$.
2. **Exact Fixed-Priority Response-Time Analysis (Joseph & Pandya, 1986):**
   $$R_i^{(k+1)} = C_i + B_i + \sum_{j \in hp(i)} \left\lceil \frac{R_i^{(k)}}{T_j} \right\rceil C_j$$
   Implemented in `ResponseTimeAnalyzer::analyze_rms` using integer nanosecond ceiling division.
3. **Earliest Deadline First (EDF):** Optimal among single-core preemptive schedulers for $D_i = T_i$, guaranteeing zero misses whenever $U \le 100\%$ (ignoring context-switch/blocking overhead), but degrading unpredictably across *all* tasks when $U > 100\%$.
4. **Priority Inversion & Priority Inheritance Protocol (Sha et al., 1990):** Without inheritance (`ResourceProtocol::None`), medium-priority tasks preempting a low-priority lock-holder inflict unbounded delay on blocked high-priority tasks. `ResourceProtocol::PriorityInheritance` elevates the lock-holder dynamically to the highest waiting requester's priority.

---

## 3. Timing & Jitter Metric Definitions

- **Release Jitter:** Deviation of actual release from nominal periodic instant $r_{i,k} - k T_i$.
- **Start-Time Jitter:** $\max_k(t_{\text{start},k} - r_{i,k}) - \min_k(t_{\text{start},k} - r_{i,k})$.
- **Response Time ($R_{i,k}$):** $t_{\text{finish},k} - r_{i,k}$.
- **Response-Time Variation:** $\max_k R_{i,k} - \min_k R_{i,k}$.
- **End-to-End Control Latency:** Sensor sampling + network delay + controller execution + safety arbitration + actuator update.

---

## 4. Limitations, Mitacs Relevance & Exercises

- **Limitations:** Single-core execution model; assumes constant WCETs rather than stochastic cache/branch variation; ignores interrupt-service-routine nesting separate from tasks.
- **Interview Questions:**
  1. Why can a task set with $U = 85\%$ pass exact RTA under RMS despite failing Liu & Layland's $77.98\%$ bound?
  2. Why does RMS protect high-priority safety tasks under CPU overload ($U > 100\%$) whereas EDF spreads misses across priorities?
  3. Explain step-by-step how Priority Inheritance resolves a 3-task priority inversion scenario.
- **Exercises:**
  1. Add non-zero context-switch overhead (`context_switch_overhead_ns = 50000`) to `E14` and observe how preemption-heavy EDF compares against RMS near $U \approx 95\%$.
  2. Implement the **Priority Ceiling Protocol (PCP)** inside `VirtualCpuScheduler` and compare deadlock prevention against PIP.
