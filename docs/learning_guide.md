# ChronosRT Learning Guide (Progressive Reference)

This living guide teaches core software engineering, modeling, real-time, and digital-design principles from first principles using concrete code from ChronosRT.

---

## Module 1: Modern C++17 & RAII in ChronosRT

1. **Value Semantics, `const`-Correctness, and Strong Types:**
   - ChronosRT defines `using SimTimeNs = std::int64_t;` ([simulation_clock.hpp](file:///Users/arpankailashgupta/Desktop/ChronosRT/core/simulation_clock/include/chronos/core/simulation_clock.hpp)) rather than raw `double` seconds inside scheduling components.
   - Read-only queries are marked `[[nodiscard]]` and `const` (e.g., `ThermalPlant::equilibrium_temperature(...) const`) so accidental ignored return values trigger compiler warnings under `-Werror`.
2. **RAII Resource Management:**
   - `EventLogger` ([event_logger.hpp](file:///Users/arpankailashgupta/Desktop/ChronosRT/core/logging/include/chronos/core/event_logger.hpp)) manages its `std::ofstream` automatically in `~EventLogger()`, guaranteeing CSV buffers flush even if a `ZeroTimeLoopException` aborts a run.
3. **`std::variant` for Type-Safe Event Payloads:**
   - Rather than unsafe `void*` casts or heavy `std::any` heap allocations, `EventPayload` uses `std::variant<std::monostate, double, std::int64_t, bool, std::string>` visited cleanly by `std::visit` in `format_payload()`.

---

## Module 2: Event-Driven Simulation vs. Time-Stepped Loops

- **Time-Stepped Simulation:** Advances fixed $\Delta t$ steps regardless of whether anything changed (`for t = 0; t < T; t += dt`). Fast for dense continuous integration, wasteful when subsystems sit idle.
- **Discrete-Event Simulation (DES):** Jumps directly from event timestamp $t_k$ to $t_{k+1} = \text{queue.peek\_next\_time()}$.
  - Look at `ScheduledThermalModel` in [run_thermal_experiments.cpp](file:///Users/arpankailashgupta/Desktop/ChronosRT/experiments/thermal/src/run_thermal_experiments.cpp): whenever an input change (`SET_COOLING`, `SET_HEAT`) or sample tick arrives at $t_k$, the model computes `dt_ns = ctx.now_ns() - last_update_ns_` and advances the continuous thermal state analytically across that exact interval in one $O(1)$ call!
- **Why Tie-Breaking Matters:** When `SET_HEAT` and `SET_AMBIENT` are both scheduled at `t = 400 s`, deterministic execution requires an explicit total order `(timestamp_ns, priority, sequence_id)` implemented in `EventLater` ([event.hpp](file:///Users/arpankailashgupta/Desktop/ChronosRT/core/event_queue/include/chronos/core/event.hpp)). In Phase 3, we will contrast this sequential tie-breaking rule against Parallel DEVS message bags in Cadmium v2.
