# Formal DEVS Atomic & Coupled Model Specifications

Every ChronosRT model obeys the PDEVS 8-tuple $M = \langle X, Y, S, \delta_{\text{int}}, \delta_{\text{ext}}, \delta_{\text{con}}, \lambda, ta \rangle$.

---

## 1. Coupled System Topology

```mermaid
flowchart LR
    EXP["ExperimentControllerDevs"] -->|out_ctrl| CS
    FI["FaultInjectorDevs"] -->|out_sensor_fault| PL
    FI -->|out_plant_disturbance| PL
    FI -->|out_network_fault| NET
    FI -->|out_controller_fault| CS
    FI -->|out_safety_fault| CS

    subgraph PL ["PlantLoopCoupled"]
        TP["ThermalPlantDevs"] -->|out_temperature| TS["TemperatureSensorDevs"]
        ACT["CoolingActuatorDevs"] -->|out_plant_actuation| TP
    end

    PL -->|out_sensor_reading| NET["CommunicationNetworkDevs<SensorSampleMsg>"]
    NET -->|out_msg| CS

    subgraph CS ["ControlSafetyCoupled"]
        CTRL["ControllerDevs"] -->|out_command, out_heartbeat| SAF["SafetySupervisorDevs"]
    end

    CS -->|out_actuator_cmd| PL
    CS -->|out_telemetry| LOG["LoggerDevs (Passive ta=inf)"]
    PL -->|out_plant_temp| LOG
```

### Hierarchical Couplings
- **`PlantLoopCoupled`** ([chronos_system.hpp](file:///Users/arpankailashgupta/Desktop/ChronosRT/devs/coupled/include/chronos/devs/coupled/chronos_system.hpp)):
  - `EIC`: `in_actuator_cmd -> cooling_actuator.in_command`, `in_disturbance -> thermal_plant.in_disturbance`, `in_sensor_fault -> temperature_sensor.in_fault`.
  - `IC`: `thermal_plant.out_temperature -> temperature_sensor.in_plant_temp`, `cooling_actuator.out_plant_actuation -> thermal_plant.in_actuator`.
  - `EOC`: `temperature_sensor.out_reading -> out_sensor_reading`, `thermal_plant.out_temperature -> out_plant_temp`.
- **`ControlSafetyCoupled`**:
  - `EIC`: `in_sensor -> controller.in_sensor, safety_supervisor.in_sensor`; `in_ctrl -> controller.in_ctrl, safety_supervisor.in_ctrl`; `in_controller_fault -> controller.in_fault`; `in_safety_fault -> safety_supervisor.in_fault`.
  - `IC`: `controller.out_command -> safety_supervisor.in_command`, `controller.out_heartbeat -> safety_supervisor.in_heartbeat`.
  - `EOC`: `safety_supervisor.out_actuator -> out_actuator_cmd`, `safety_supervisor.out_telemetry -> out_telemetry`.

---

## 2. Atomic Model Specifications (All 9 Models)

### 2.1 `ThermalPlantDevs` ([thermal_plant_devs.hpp](file:///Users/arpankailashgupta/Desktop/ChronosRT/devs/atomic/include/chronos/devs/atomic/thermal_plant_devs.hpp))
- **Inputs ($X$):** `in_actuator` (`PlantActuationMsg`), `in_disturbance` (`ThermalDisturbanceMsg`).
- **Outputs ($Y$):** `out_temperature` (`PlantTemperatureMsg`).
- **State ($S$):** `{now_ns, report_period_ns, next_report_ns, initial_emit_done, ThermalPlant}`.
- **$\lambda(s)$:** At `initial_emit_done == false`, emits `T(0)`. Otherwise computes exact closed-form `analytical_temperature_after(T, next_report_ns - now_ns, inputs)` without mutating `s`.
- **$\delta_{\text{int}}(s)$:** Advances `plant.step(..., ExactAnalytical)` to `next_report_ns`, increments `next_report_ns += report_period_ns`.
- **$\delta_{\text{ext}}(s, e, X^b)$:** Advances `plant.step` over `seconds_to_ns(e)`, applies bag disturbances and actuator duty updates.
- **$\delta_{\text{con}}(s, X^b)$:** Executes $\delta_{\text{int}}(s)$ then $\delta_{\text{ext}}(s, 0, X^b)$ so pre-boundary `output()` reflects old inputs and post-boundary interval uses new inputs.
- **$ta(s)$:** `0.0` initially, then `(next_report_ns - now_ns) / 1e9`.

### 2.2 `TemperatureSensorDevs` ([temperature_sensor_devs.hpp](file:///Users/arpankailashgupta/Desktop/ChronosRT/devs/atomic/include/chronos/devs/atomic/temperature_sensor_devs.hpp))
- **Inputs ($X$):** `in_plant_temp` (`PlantTemperatureMsg`), `in_fault` (`FaultCommandMsg`).
- **Outputs ($Y$):** `out_reading` (`SensorSampleMsg`).
- **State ($S$):** `{TemperatureSensor, has_pending_output, pending_samples}`.
- **Transitions & $ta$:** Passive (`ta = inf`) until plant reading arrives; applies faults first, samples `TemperatureSensor::sample()`, schedules `ta = 0.0` to emit `SensorSampleMsg` bag, then clears and returns to `inf`.

### 2.3 `CommunicationNetworkDevs<MsgT>` ([communication_network_devs.hpp](file:///Users/arpankailashgupta/Desktop/ChronosRT/devs/atomic/include/chronos/devs/atomic/communication_network_devs.hpp))
- **Inputs ($X$):** `in_msg` (`MsgT`), `in_fault` (`FaultCommandMsg`).
- **Outputs ($Y$):** `out_msg` (`MsgT`).
- **State ($S$):** `{cfg, now_ns, extra_delay_ns, drop_all_fault, next_seq, delivered_count, dropped_count, rng, min_heap<NetworkQueuedItem>}`.
- **$\delta_{\text{ext}}$:** Applies fault actions (`NetworkDropAll`, `NetworkRestore`, `NetworkExtraDelayNs`); drops or timestamps arriving packets with `now_ns + base_delay_ns + extra_delay_ns + jitter_ns`.
- **$\lambda$ & $\delta_{\text{int}}$:** Emits and pops all items sharing earliest `deliver_time_ns`.
- **$ta(s)$:** `inf` if queue empty; else `(queue.top().deliver_time_ns - now_ns) / 1e9`.

### 2.4 `ControllerDevs` ([controller_devs.hpp](file:///Users/arpankailashgupta/Desktop/ChronosRT/devs/atomic/include/chronos/devs/atomic/controller_devs.hpp))
- **Inputs ($X$):** `in_sensor` (`SensorSampleMsg`), `in_ctrl` (`ExperimentCtrlMsg`), `in_fault` (`FaultCommandMsg`).
- **Outputs ($Y$):** `out_command` (`ControlCommandMsg`), `out_heartbeat` (`HeartbeatMsg`).
- **State ($S$):** `{mode, pi, hyst, open_loop, now_ns, compute_delay_ns, emit_time_ns, has_pending, frozen_fault, suppress_heartbeat_fault, hb_seq, active_setpoint_c, pending_cmd, pending_hb}`.
- **Behavior:** Executes configured controller upon `in_sensor` unless `frozen_fault` active; suppresses heartbeat if `suppress_heartbeat_fault` active; schedules emission after `compute_delay_ns`.

### 2.5 `SafetySupervisorDevs` ([safety_supervisor_devs.hpp](file:///Users/arpankailashgupta/Desktop/ChronosRT/devs/atomic/include/chronos/devs/atomic/safety_supervisor_devs.hpp))
- **Inputs ($X$):** `in_sensor`, `in_command`, `in_heartbeat`, `in_ctrl`, `in_fault`.
- **Outputs ($Y$):** `out_actuator` (`ActuatorCommandMsg`), `out_telemetry` (`TelemetryLogMsg`).
- **State ($S$):** `{SafetySupervisorRef ref, now_ns, latest_temp_q8_8, latest_sensor_valid, latest_req_duty_pm, sw_fault_active, pending_emit, last_status}`.
- **Behavior:** Evaluates `SafetySupervisorRef::evaluate()` on external arrivals (`ta = 0` immediate emission) and schedules autonomous internal timeout at `ref.next_timeout_time_s()` for watchdog/deadline expiration (`FAIL_SAFE` override without waiting for external events).

### 2.6 `CoolingActuatorDevs` ([cooling_actuator_devs.hpp](file:///Users/arpankailashgupta/Desktop/ChronosRT/devs/atomic/include/chronos/devs/atomic/cooling_actuator_devs.hpp))
- **Inputs ($X$):** `in_command` (`ActuatorCommandMsg`); **Outputs ($Y$):** `out_plant_actuation` (`PlantActuationMsg`).
- **Behavior:** Quantizes and forwards effective duty immediately (`ta = 0`) after external input; passive (`ta = inf`) otherwise.

### 2.7 `FaultInjectorDevs` ([fault_injector_devs.hpp](file:///Users/arpankailashgupta/Desktop/ChronosRT/devs/atomic/include/chronos/devs/atomic/fault_injector_devs.hpp))
- **Outputs ($Y$):** `out_sensor_fault`, `out_network_fault`, `out_controller_fault`, `out_safety_fault`, `out_plant_disturbance`.
- **Behavior:** Chronologically sorted fault event generator; emits simultaneous timestamped faults as bags and advances until exhausted (`ta = inf`).

### 2.8 `ExperimentControllerDevs` ([experiment_controller_devs.hpp](file:///Users/arpankailashgupta/Desktop/ChronosRT/devs/atomic/include/chronos/devs/atomic/experiment_controller_devs.hpp))
- **Outputs ($Y$):** `out_ctrl` (`ExperimentCtrlMsg`).
- **Behavior:** Emits scheduled setpoint steps, fault-clear recovery commands, and soft resets at exact integer timestamps.

### 2.9 `LoggerDevs` ([logger_devs.hpp](file:///Users/arpankailashgupta/Desktop/ChronosRT/devs/atomic/include/chronos/devs/atomic/logger_devs.hpp))
- **Inputs ($X$):** `in_telemetry` (`TelemetryLogMsg`), `in_plant_temp` (`PlantTemperatureMsg`).
- **Outputs ($Y$):** $\emptyset$; **$ta(s) = \infty$ always** (non-intrusive timing guarantee).
