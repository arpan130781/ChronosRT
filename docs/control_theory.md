# Module C: Thermal Control Theory, Sensor Conditioning & Tuning Analysis

---

## 1. Control Problem & Feedback Polarity

From Module B, the enclosure thermal dynamics around any operating point satisfy:

$$C_{\text{th}} \frac{dT}{dt} + \frac{T - T_{\text{amb}}}{R_{\text{th}}} = P_{\text{heat}} - P_{\text{cool}} u$$

Treating $-P_{\text{cool}} u$ as the control input and $(P_{\text{heat}}, T_{\text{amb}})$ as disturbances yields the first-order transfer function from normalized cooling effort $-\Delta u(s)$ to temperature $\Delta T(s)$:

$$G_p(s) = \frac{\Delta T(s)}{-\Delta u(s)} = \frac{K_{\text{dc}}}{\tau_{\text{th}} s + 1}, \qquad K_{\text{dc}} = P_{\text{cool}} R_{\text{th}} = 50.0\,^\circ\text{C}, \qquad \tau_{\text{th}} = R_{\text{th}} C_{\text{th}} = 100.0\,\text{s}$$

**Cooling Polarity:** Because increasing $u$ **reduces** enclosure temperature, the control error is defined as:

$$e(t) = T_{\text{meas}}(t) - T_{\text{set}}$$

When $T_{\text{meas}} > T_{\text{set}}$ ($e > 0$), cooling command $u$ increases; when $T_{\text{meas}} < T_{\text{set}}$ ($e < 0$), $u$ decreases toward zero.

---

## 2. Control Strategies Implemented

1. **Open-Loop Control (`OpenLoopController`):** Applies constant $u \in [0, 1]$ without feedback (`E02`, `E04`). Unable to reject changes in $P_{\text{heat}}$ or $T_{\text{amb}}$.
2. **On/Off Hysteresis Baseline (`HysteresisController`):** Switches $u \in \{0, 1\}$ with deadband $[T_{\text{set}} - \Delta_h,\, T_{\text{set}} + \Delta_h]$. Guarantees bounded oscillation without tuning gains, at the expense of persistent temperature ripple and frequent actuator switching (`E03`).
3. **Discrete PI Control with Anti-Windup & EMA Filtering (`PIController`):**
   - Optional first-order sensor Exponential Moving Average filter:
     $$T_{\text{filt}}[k] = \alpha T_{\text{meas}}[k] + (1 - \alpha) T_{\text{filt}}[k-1], \qquad \alpha \in (0, 1]$$
   - Discrete-time control law with sample interval $T_s$:
     $$u_{\text{raw}}[k] = K_p e[k] + I[k-1] + K_i e[k] T_s, \qquad u[k] = \text{clamp}(u_{\text{raw}}[k],\, u_{\min},\, u_{\max})$$
   - **Conditional Anti-Windup:** Integration is inhibited whenever $u_{\text{raw}}[k]$ violates $[u_{\min}, u_{\max}]$ in the same direction as $e[k]$, and $I[k]$ is bounded inside $[u_{\min}, u_{\max}]$.
   - **Invalid/Stale Sensor Protection:** Upon `reading.valid == false`, non-finite reading, or sample age $> \tau_{\text{stale}}$, `PIController` and `HysteresisController` freeze $I[k]$ and emit `safe_fallback_duty = 1.0`.

---

## 3. Systematic Analytical Pole-Placement Tuning

Combining $C(s) = K_p + \frac{K_i}{s}$ with $G_p(s) = \frac{K_{\text{dc}}}{\tau_{\text{th}} s + 1}$ produces the closed-loop characteristic polynomial:

$$\tau_{\text{th}} s^2 + \left(1 + K_{\text{dc}} K_p\right) s + K_{\text{dc}} K_i = 0 \iff s^2 + 2\zeta\omega_n s + \omega_n^2 = 0$$

Matching coefficients gives exact analytical design equations (`PIController::tune_pole_placement`):

$$K_p = \frac{2\zeta\omega_n \tau_{\text{th}} - 1}{K_{\text{dc}}}, \qquad K_i = \frac{\omega_n^2 \tau_{\text{th}}}{K_{\text{dc}}}$$

| Design Profile | $\zeta$ | $\omega_n$ (rad/s) | $K_p$ ($\text{K}^{-1}$) | $K_i$ ($\text{K}^{-1}\text{s}^{-1}$) | Observed `E04` IAE ($^\circ\text{C}\cdot\text{s}$) | Observed Settling Time (s) |
|---|---:|---:|---:|---:|---:|---:|
| Conservative | 1.00 | 0.04 | 0.140 | 0.0032 | 314.21 | 130.00 |
| **Nominal** | **0.85** | **0.08** | **0.252** | **0.0128** | **220.74** | **73.40** |
| Aggressive | 0.65 | 0.15 | 0.370 | 0.0450 | 199.25 | 53.35 |

---

## 4. Quantitative Experimental Findings (`E03`–`E06`)

- **E03 (Hysteresis Trade-Off):** Narrowing the half-band from $\pm 2.0\,^\circ\text{C}$ to $\pm 0.5\,^\circ\text{C}$ reduced IAE from `650.42` to `306.09 °C·s` while increasing major actuator switches from `27` to `108` over `500 s`.
- **E04 (PI vs. Hysteresis & Anti-Windup):** Pole-placed Nominal PI achieved `4.32e-6 °C` steady-state error with `0` hard switches (`total_variation_u = 0.834` vs. `43.0` for Hysteresis). During `25 -> 35 °C` warm-up plus a `140 W` saturation overload (`150..200 s`), disabling anti-windup caused peak overshoot to `41.39 °C` and cold recovery undershoot to `28.0 °C` (`IAE = 849.98 °C·s`), whereas anti-windup cut IAE by **52.9%** (`400.09 °C·s`). *(Note: in multi-step setpoint tracking `35 -> 40 -> 30 °C`, the `10.0 °C` instant error metric reflects the step-down discontinuity at `t = 400 s` rather than dynamic overshoot.)*
- **E05 (Disturbance Rejection):** Nominal and Aggressive PI recovered zero-offset tracking across simultaneous `P_heat` (`60 -> 90 W`) and `T_amb` (`25 -> 32 °C`) steps plus a `130 W` overload pulse (`steady_state_error = 0.016 °C` and `0.010 °C`).
- **E06 (Sensor Noise & Filtering at `Ts = 20 ms`):** Without filtering (`alpha = 1.0`), $\sigma = 0.70\,^\circ\text{C}$ drove `total_variation_u = 2556.58`. Adding EMA filtering (`alpha = 0.12`) reduced actuator chatter by **91.2%** (`total_variation_u = 225.59`) while preserving `0.0026 °C` steady-state error.

---

## 5. Limitations, Mitacs Relevance & Exercises

- **Limitations:** Fixed `PIParameters` do not adapt if $R_{\text{th}}$ or $P_{\text{cool}}$ change drastically (gain scheduling omitted); EMA filtering adds slight phase lag $\approx \frac{1-\alpha}{\alpha} T_s \approx 0.147\,\text{s}$ at `Ts = 20 ms` (negligible relative to $\tau_{\text{th}} = 100\,\text{s}$, but material if pushed to slow sampling periods).
- **Interview Questions:**
  1. Why does positive temperature error $e = T - T_{\text{set}}$ require positive $u$ in cooling systems?
  2. Why does a plant with $\tau_{\text{th}} = 100\,\text{s}$ experience large integrator windup during a cold start from $25^\circ\text{C}$ to $35^\circ\text{C}$?
  3. How do you verify closed-loop stability margins when an EMA filter and discrete sampling delay $T_s$ are added?
- **Independent Exercises:**
  1. Replace conditional integration with pure back-calculation tracking $K_b (u_{\text{sat}} - u_{\text{raw}})$ and plot phase margin / recovery time vs. $K_b$.
  2. Sweep `ema_alpha` from `0.01` to `1.0` at `Ts = 1.0 s` to locate the stability boundary where filter phase lag destabilizes the aggressive PI loop.
