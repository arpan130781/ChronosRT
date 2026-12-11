# Module B: Mathematical Thermal Plant & Module A Educational DES Engine

This document covers the first-principles theory, mathematical derivation, implementation choices, and educational exercises for Phase 1 (**Module B** and **Module A**).

---

## Part I — Module B: First-Order Lumped Thermal Enclosure Model

### 1. Problem & Physical Conservation Equation
An industrial electronic enclosure accumulates thermal energy from internal electronics ($P_{\text{heat}}$), loses heat passively across its walls to ambient air through thermal resistance $R_{\text{th}}$, and rejects heat actively via a cooling actuator scaled by normalized duty $u \in [0, 1]$:

$$C_{\text{th}} \frac{dT(t)}{dt} = P_{\text{heat}} - \frac{T(t) - T_{\text{amb}}}{R_{\text{th}}} - P_{\text{cool}} u$$

**Dimensional Verification:**
- Left-hand side: $[C_{\text{th}} \frac{dT}{dt}] = (\text{J}/\text{K})(\text{K}/\text{s}) = \text{J}/\text{s} = \text{W}$.
- Conductive/convective term: $[\frac{T - T_{\text{amb}}}{R_{\text{th}}}] = \text{K} / (\text{K}/\text{W}) = \text{W}$.
- Thermal time constant: $[\tau_{\text{th}}] = [R_{\text{th}} C_{\text{th}}] = (\text{K}/\text{W})(\text{J}/\text{K}) = \text{J}/\text{W} = \text{s}$.

### 2. Analytical Derivations (Default Initial Parameters)
Using $T_{\text{amb}} = 25^\circ\text{C}$, $T(0) = 25^\circ\text{C}$, $T_{\text{set}} = 35^\circ\text{C}$, $R_{\text{th}} = 0.5\,\text{K/W}$, $C_{\text{th}} = 200\,\text{J/K}$, $P_{\text{heat}} = 60\,\text{W}$, $P_{\text{cool}} = 100\,\text{W}$:

1. **Thermal Time Constant:**
   $$\tau_{\text{th}} = R_{\text{th}} C_{\text{th}} = 0.5 \times 200 = 100\,\text{s}$$
2. **Steady-State Equilibrium ($\frac{dT}{dt} = 0$):**
   $$T_{\infty}(T_{\text{amb}}, P_{\text{heat}}, u) = T_{\text{amb}} + R_{\text{th}}\left(P_{\text{heat}} - P_{\text{cool}} u_{\text{clamped}}\right)$$
   - Open-loop uncooled ($u = 0$): $T_{\infty}(0) = 25 + 0.5(60) = 55.0^\circ\text{C}$ (exact critical threshold).
   - Full cooling ($u = 1$): $T_{\infty}(1) = 25 + 0.5(60 - 100) = 5.0^\circ\text{C}$.
   - Required steady-state command for $T_{\text{set}} = 35^\circ\text{C}$:
     $$u^* = \frac{P_{\text{heat}} - (T_{\text{set}} - T_{\text{amb}})/R_{\text{th}}}{P_{\text{cool}}} = \frac{60 - 20}{100} = 0.40$$
3. **Closed-Form Step & Piecewise-Constant Evolution:**
   On any interval $[t_0, t_0 + \Delta t]$ where inputs $(T_{\text{amb}}, P_{\text{heat}}, u)$ remain constant, rearranging gives $\frac{dT}{dt} + \frac{1}{\tau_{\text{th}}} T = \frac{1}{\tau_{\text{th}}} T_{\infty}$:
   $$T(t_0 + \Delta t) = T_{\infty} + \left(T(t_0) - T_{\infty}\right)e^{-\Delta t/\tau_{\text{th}}} = T(t_0) + \left(T_{\infty} - T(t_0)\right)\left(1 - e^{-\Delta t/\tau_{\text{th}}}\right)$$
   In `ThermalPlant::analytical_temperature_after`, ChronosRT evaluates `1 - exp(-dt/tau)` via `-std::expm1(-dt_s / tau)` so tiny event intervals (e.g., $\Delta t = 1\,\text{ms}$) avoid floating-point catastrophic cancellation.
4. **Warning Crossing Time (Open-Loop $u = 0$):**
   Setting $T(t_{\text{warn}}) = 45^\circ\text{C}$ from $T(0) = 25^\circ\text{C}$ toward $T_{\infty} = 55^\circ\text{C}$:
   $$t_{\text{warn}} = -\tau_{\text{th}} \ln\!\left(1 - \frac{45 - 25}{55 - 25}\right) = 100 \ln(3) \approx 109.8612\,\text{s}$$

### 3. Numerical Solvers & Stability Comparison
`ThermalPlant` also provides `ForwardEuler` ($O(\Delta t)$ local truncation / global error) and `RK4` ($O(\Delta t^4)$ global error). For stability on this first-order linear ODE $\frac{dT}{dt} = -\frac{1}{\tau_{\text{th}}}(T - T_{\infty})$:
- Explicit Forward Euler amplifies $|1 - \Delta t/\tau_{\text{th}}|$ unless $\Delta t < 2\tau_{\text{th}} = 200\,\text{s}$ (oscillatory for $\Delta t > 100\,\text{s}$).
- Exact exponential analytical stepping is **unconditionally stable** for any $\Delta t \ge 0$ and preserves exact semigroup composition across arbitrary event intervals—making it ideal for event-driven DEVS steps in Module D!

### 4. Model Limitations & Cooling Abstraction Modes (`CoolingModelMode`)
- Single-node lumped thermal mass ignores spatial hot spots, PCB-to-air gradients, and transport delay.
- **Active Refrigeration (`CoolingModelMode::ActiveConstantPower`, default):** Cooling power `-P_cool * u` can pull enclosure temperature below `T_amb` (e.g., `11.03 °C` under sustained `u = 1.0` fail-safe with `T_amb = 25 °C`). ChronosRT retains this linear term for exact analytical exponential verification (`E01`–`E05`) and treats it strictly as an active-sink mathematical abstraction.
- **Physical Ambient-Limited Fan (`CoolingModelMode::ConvectiveAmbientLimited`, Phase 10):** Models forced-air cooling whose heat removal scales linearly with `(T - T_amb)` when `T > T_amb` (`q_fan = k_fan * u * max(0, T - T_amb)`), guaranteeing physically bounded steady temperature `T >= T_amb` (verified in `E26`: `33.44 °C >= 25.0 °C` at `u = 1.0`, `k_fan = 5.0 W/K`).
- Actuator rate limits and fan spin-up inertia are omitted at Level 1.

---

## Part II — Module A: Educational Discrete-Event Engine Mechanics

### 1. Problem Solved
Before embedding models inside Cadmium v2, `core/` exposes how an event-driven kernel advances virtual time without fixed polling ticks:
- **Integer Nanosecond Clock (`SimulationClock`):** Eliminates `double` accumulation drift across millions of updates.
- **Deterministic Ordering (`EventLater`):** Guarantees total order via `(timestamp_ns, priority, sequence_id)` so simultaneous events never depend on heap memory layout or undefined `std::priority_queue` tie-breaking.
- **Lazy Cancellation (`EventQueue::cancel`):** Avoids $O(N)$ heap search by erasing `event_id` from an $O(1)$ `unordered_set` of live IDs and compacting dead heap entries only when stale records dominate.
- **Zeno Loop Protection (`EventEngine`):** Rejects pathological infinite chains of `delay_ns == 0` events once consecutive same-timestamp dispatches exceed `max_zero_time_consecutive_events`, raising `ZeroTimeLoopException`.

---

## Part III — Relevance to Mitacs Internship, Interview Questions & Exercises

### Relevance to Carleton ARSLab Research
Understanding analytical piecewise-constant integration vs. discrete-time Euler/RK4 steps prepares directly for quantized/hybrid DEVS (QSS / DEV&DESS) discussions, while Module A's event priority queue cleanly contrasts with Parallel DEVS's bag-based simultaneous transition model ($\delta_{\text{con}}$) in Cadmium v2.

### Technical Interview Questions
1. Why is `-std::expm1(-dt / tau)` superior to `1.0 - std::exp(-dt / tau)` in event-driven physical models?
2. Why does `std::priority_queue<Event>` require an explicit `sequence_id` tie-breaker for deterministic simulation?
3. What is the difference between a Zeno (zero-time) infinite loop in DES and legitimate confluent simultaneous events in Parallel DEVS?
4. When is Forward Euler unstable for a thermal RC system, and why does closed-form piecewise-constant integration avoid that limit?

### Independent Student Exercises
1. Extend `ThermalPlant` with an optional passive-air fan mode where cooling power scales as $P_{\text{cool}} \cdot u \cdot \max(0, \frac{T - T_{\text{amb}}}{30})$ and verify why closed-form piecewise linearity no longer holds directly (requiring RK4 substepping).
2. Measure the time complexity scaling of `EventQueue` when pushing and cancelling $10^5$ random events with and without `compact_if_needed()`.
