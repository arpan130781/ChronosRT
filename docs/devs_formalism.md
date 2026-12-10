# Parallel DEVS Formalism & Cadmium v2 Architecture

---

## 1. Classic DEVS vs. Parallel DEVS (PDEVS)

In Classic DEVS (Zeigler, 1976), when multiple subcomponents become imminent simultaneously, a coupled model relies on a heuristic `select` tie-breaking function to serialize one transition at a time—creating order-dependent artifacts and blocking parallel evaluation.

**Parallel DEVS (PDEVS)** (Chow & Zeigler, 1994) resolves this cleanly:
1. All imminent components execute their output functions $\lambda(s)$ concurrently at time $t_{\text{next}}$ **before** any state transitions run.
2. Messages delivered to an input port form a **bag (multiset)** $X^b$ rather than a single event.
3. If an external bag arrives at component $M$ **strictly before** its next scheduled internal event ($e < ta(s)$), $\delta_{\text{ext}}(s, e, X^b)$ executes.
4. If an external bag arrives **at the exact instant** $e = ta(s)$, the **confluent transition** $\delta_{\text{con}}(s, X^b)$ executes instead of picking arbitrarily between $\delta_{\text{int}}$ and $\delta_{\text{ext}}$.

---

## 2. Cadmium v2 Abstract Simulator Execution Cycle

Inspected directly from `SimulationEverywhere/cadmium_v2` (`main` commit `f0f3ed24`):

```text
while timeNext < timeFinal:
  1. collection(timeNext):     All simulators with time == timeNext invoke model->output()
  2. propagate():              Coordinator routes EIC, IC, EOC message bags
  3. transition(timeNext):     For each simulator:
                                 - inEmpty && time < timeNext  -> skip
                                 - inEmpty && time >= timeNext -> model->internalTransition()
                                 - !inEmpty && time < timeNext -> model->externalTransition(time - timeLast)
                                 - !inEmpty && time >= timeNext-> model->confluentTransition(time - timeLast)
  4. clear():                  Empty all port bags; update timeLast = timeNext, timeNext = time + ta()
```

### Key Cadmium v2 Semantic Rules for ChronosRT
- **`output(const S& s) const` executes BEFORE `internalTransition(S& s)`:** Because `output` cannot mutate `s`, models that evolve continuously over `ta` (`ThermalPlantDevs`, `SafetySupervisorDevs` timeouts) evaluate the end-of-interval output purely from `const S& s`, and `internalTransition(s)` commits that state immediately afterward.
- **Model Flattening (`model->flatten()`):** Collapses hierarchical `PlantLoopCoupled` and `ControlSafetyCoupled` shells into a single flat coordinator with resolved direct couplings (`EIC`/`IC`/`EOC` bridged cleanly). Required by `cadmium::ParallelRootCoordinator`.
- **OpenMP `ParallelRootCoordinator` vs. Independent Replications:** `ParallelRootCoordinator` parallelizes Steps 1–4 across subcomponents inside a single simulation using OpenMP barriers. For small coupled models (9 atomic components), thread barrier overhead dominates; multicore acceleration shines either when $N \ge 10^2$–$10^4$ components exist in one model **or** across independent experiment replications (Module N).

---

## 3. Mitacs Research Relevance, Interview Questions & Exercises

- **ARSLab Continuity:** ChronosRT directly exercises Cadmium v2's `Atomic<S>`, `Coupled`, `Port<T>`, `RootCoordinator`, `ParallelRootCoordinator`, `CSVLogger`, and `flatten()` internals.
- **Potential Technical Interview Questions:**
  1. Why does Parallel DEVS replace Classic DEVS's `select` function with $\delta_{\text{con}}$ and input bags?
  2. In Cadmium v2, why is `output(const S&)` marked `const` and invoked prior to `internalTransition(S&)`?
  3. What happens in `ThermalPlantDevs` if `output()` emits `T(t)` while an actuator command arrives simultaneously at `t = 50 ms`?
  4. Why does `ParallelRootCoordinator` require `model->flatten()`, and why doesn't PDEVS automatically yield speedup for a 9-component model?
- **Independent Exercises:**
  1. Override `confluentTransition` in `SafetySupervisorDevs` to prefer an arriving `HeartbeatMsg` over an expiring `watchdog_timeout` and compare safety behavior against the default `internal -> external` policy.
  2. Export a `cadmium::CSVLogger` trace via `chronos_devs_runner --csv trace.csv` and verify every timestamp, port, and state transition matches the formal state diagrams in `docs/devs_model_specifications.md`.
