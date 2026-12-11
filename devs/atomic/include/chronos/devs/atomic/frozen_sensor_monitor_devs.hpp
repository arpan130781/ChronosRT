#ifndef CHRONOS_DEVS_ATOMIC_FROZEN_SENSOR_MONITOR_DEVS_HPP
#define CHRONOS_DEVS_ATOMIC_FROZEN_SENSOR_MONITOR_DEVS_HPP

#include "chronos/core/simulation_clock.hpp"
#include "chronos/devs/messages.hpp"
#include "chronos/models/frozen_sensor_monitor.hpp"

#include <cadmium/core/modeling/atomic.hpp>

#include <algorithm>
#include <cstdint>
#include <limits>
#include <ostream>
#include <string>
#include <vector>

namespace chronos::devs {

enum class FrozenMonitorMode : std::uint8_t {
    AutoDualOrResidual = 0U,
    DualOnly = 1U,
    ResidualOnly = 2U,
    DualAndResidual = 3U
};

struct FrozenMonitorDevsConfig {
    bool enabled = true;
    FrozenMonitorMode mode = FrozenMonitorMode::AutoDualOrResidual;
    models::FrozenMonitorConfig monitor_cfg{};
    std::uint32_t fault_id = 0xF001U;
    bool auto_clear_on_recovery = false;
};

struct FrozenSensorMonitorDevsState {
    FrozenMonitorDevsConfig cfg;
    models::FrozenSensorMonitor monitor;
    core::SimTimeNs now_ns = 0;
    double latest_cooling_u = 0.0;
    bool has_primary = false;
    bool has_redundant = false;
    models::TemperatureReading last_primary{};
    models::TemperatureReading last_redundant{};
    bool fault_asserted = false;
    std::uint64_t detection_count = 0U;
    core::SimTimeNs first_detection_ns = -1;
    std::vector<FaultCommandMsg> pending_faults{};

    FrozenSensorMonitorDevsState(FrozenMonitorDevsConfig c, models::FrozenSensorMonitor m)
        : cfg(std::move(c)), monitor(std::move(m)) {}
};

inline std::ostream& operator<<(std::ostream& os, const FrozenSensorMonitorDevsState& s) {
    const auto& st = s.monitor.status();
    return os << "FrozenMonState(t_ns=" << s.now_ns
              << ",fault=" << (s.fault_asserted ? 1 : 0)
              << ",dual=" << (st.dual_discrepancy_fault ? 1 : 0)
              << ",res=" << (st.residual_frozen_fault ? 1 : 0)
              << ",resC=" << st.model_residual_c << ")";
}

/**
 * @brief Cadmium PDEVS atomic adapter wrapping FrozenSensorMonitor for closed-loop safety supervision.
 *
 * Evaluates both dual-sensor discrepancy (when redundant readings are routed) and first-order
 * thermal-model residuals with configurable excitation and persistence thresholds, emitting fault
 * commands to SafetySupervisor on state changes. Note: dual disagreement detects a discrepancy
 * without identifying which of the two sensors is faulty unless corroborated by a model or third voter.
 */
class FrozenSensorMonitorDevs : public cadmium::Atomic<FrozenSensorMonitorDevsState> {
  public:
    cadmium::Port<SensorSampleMsg> in_primary;
    cadmium::Port<SensorSampleMsg> in_redundant;
    cadmium::Port<ActuatorCommandMsg> in_actuator;
    cadmium::Port<ExperimentCtrlMsg> in_ctrl;
    cadmium::Port<FaultCommandMsg> out_fault;

    explicit FrozenSensorMonitorDevs(const std::string& component_id,
                                     FrozenMonitorDevsConfig cfg = FrozenMonitorDevsConfig{})
        : cadmium::Atomic<FrozenSensorMonitorDevsState>(
              component_id,
              FrozenSensorMonitorDevsState{
                  cfg, models::FrozenSensorMonitor(cfg.monitor_cfg)}) {
        in_primary = addInPort<SensorSampleMsg>("in_primary");
        in_redundant = addInPort<SensorSampleMsg>("in_redundant");
        in_actuator = addInPort<ActuatorCommandMsg>("in_actuator");
        in_ctrl = addInPort<ExperimentCtrlMsg>("in_ctrl");
        out_fault = addOutPort<FaultCommandMsg>("out_fault");
    }

    [[nodiscard]] const FrozenSensorMonitorDevsState& current_state() const noexcept { return state; }

    void internalTransition(FrozenSensorMonitorDevsState& s) const override {
        s.pending_faults.clear();
    }

    void externalTransition(FrozenSensorMonitorDevsState& s, double e) const override {
        s.now_ns += core::seconds_to_ns(std::max(0.0, e));

        for (const auto& act : in_actuator->getBag()) {
            s.latest_cooling_u = act.effective_duty_norm;
        }

        for (const auto& ctrl : in_ctrl->getBag()) {
            if (ctrl.soft_reset) {
                s.monitor.reset(s.has_primary ? s.last_primary.temperature_c
                                              : s.cfg.monitor_cfg.plant_params.initial_temp_c);
                s.has_redundant = false;
                if (s.fault_asserted) {
                    s.fault_asserted = false;
                    s.pending_faults.push_back(FaultCommandMsg{
                        s.now_ns,
                        s.cfg.fault_id,
                        FaultTarget::SafetySupervisor,
                        FaultAction::SafetySwFault,
                        0.0,
                    });
                }
            } else if (ctrl.has_setpoint) {
                // Re-anchor residual baseline cleanly after deliberate setpoint shifts if healthy.
                if (!s.fault_asserted && s.has_primary) {
                    s.monitor.reset(s.last_primary.temperature_c);
                }
            }
        }

        bool new_redundant = false;
        if (!in_redundant->getBag().empty()) {
            auto sorted_red = in_redundant->getBag();
            std::stable_sort(sorted_red.begin(),
                             sorted_red.end(),
                             [](const SensorSampleMsg& a, const SensorSampleMsg& b) {
                                 return (a.time_ns != b.time_ns) ? (a.time_ns < b.time_ns)
                                                                 : (a.sequence < b.sequence);
                             });
            const auto& r = sorted_red.back();
            s.last_redundant = models::TemperatureReading{
                core::ns_to_seconds(r.time_ns), r.temperature_c, r.temp_q8_8, r.valid, r.sequence};
            s.has_redundant = true;
            new_redundant = true;
        }

        auto sorted_pri = in_primary->getBag();
        std::stable_sort(sorted_pri.begin(),
                         sorted_pri.end(),
                         [](const SensorSampleMsg& a, const SensorSampleMsg& b) {
                             return (a.time_ns != b.time_ns) ? (a.time_ns < b.time_ns)
                                                             : (a.sequence < b.sequence);
                         });

        if (!s.cfg.enabled) {
            return;
        }

        auto evaluate_active_fault = [&](const models::FrozenDetectionStatus& st) -> bool {
            switch (s.cfg.mode) {
            case FrozenMonitorMode::DualOnly:
                return s.has_redundant && st.dual_discrepancy_fault;
            case FrozenMonitorMode::ResidualOnly:
                return st.residual_frozen_fault;
            case FrozenMonitorMode::DualAndResidual:
                return (s.has_redundant && st.dual_discrepancy_fault) || st.residual_frozen_fault;
            case FrozenMonitorMode::AutoDualOrResidual:
            default:
                return s.has_redundant ? st.dual_discrepancy_fault : st.residual_frozen_fault;
            }
        };

        auto process_reading = [&](const models::TemperatureReading& pri, bool update_res) {
            if (s.has_redundant &&
                (s.cfg.mode == FrozenMonitorMode::AutoDualOrResidual ||
                 s.cfg.mode == FrozenMonitorMode::DualOnly ||
                 s.cfg.mode == FrozenMonitorMode::DualAndResidual)) {
                (void)s.monitor.update_dual(pri, s.last_redundant);
            }
            if (update_res &&
                (s.cfg.mode == FrozenMonitorMode::ResidualOnly ||
                 s.cfg.mode == FrozenMonitorMode::DualAndResidual ||
                 (s.cfg.mode == FrozenMonitorMode::AutoDualOrResidual && !s.has_redundant))) {
                (void)s.monitor.update_residual(pri.timestamp_s, pri, s.latest_cooling_u);
            }

            const bool next_fault = evaluate_active_fault(s.monitor.status());
            if (next_fault != s.fault_asserted) {
                s.fault_asserted = next_fault;
                if (next_fault) {
                    ++s.detection_count;
                    if (s.first_detection_ns < 0) {
                        s.first_detection_ns = s.now_ns;
                    }
                    s.pending_faults.push_back(FaultCommandMsg{
                        s.now_ns,
                        s.cfg.fault_id,
                        FaultTarget::SafetySupervisor,
                        FaultAction::SafetySwFault,
                        1.0,
                    });
                } else {
                    s.pending_faults.push_back(FaultCommandMsg{
                        s.now_ns,
                        s.cfg.fault_id,
                        FaultTarget::SafetySupervisor,
                        FaultAction::SafetySwFault,
                        0.0,
                    });
                    if (s.cfg.auto_clear_on_recovery) {
                        s.pending_faults.push_back(FaultCommandMsg{
                            s.now_ns,
                            s.cfg.fault_id,
                            FaultTarget::SafetySupervisor,
                            FaultAction::SafetyClearFaults,
                            0.0,
                        });
                    }
                }
            }
        };

        for (const auto& p_msg : sorted_pri) {
            s.last_primary = models::TemperatureReading{
                core::ns_to_seconds(p_msg.time_ns),
                p_msg.temperature_c,
                p_msg.temp_q8_8,
                p_msg.valid,
                p_msg.sequence};
            s.has_primary = true;
            process_reading(s.last_primary, true);
        }

        if (sorted_pri.empty() && new_redundant && s.has_primary) {
            process_reading(s.last_primary, false);
        }
    }

    void confluentTransition(FrozenSensorMonitorDevsState& s, double e) const override {
        (void)e;
        internalTransition(s);
        externalTransition(s, 0.0);
    }

    void output(const FrozenSensorMonitorDevsState& s) const override {
        for (const auto& f : s.pending_faults) {
            out_fault->addMessage(f);
        }
    }

    [[nodiscard]] double timeAdvance(const FrozenSensorMonitorDevsState& s) const override {
        return s.pending_faults.empty() ? std::numeric_limits<double>::infinity() : 0.0;
    }
};

} // namespace chronos::devs

#endif // CHRONOS_DEVS_ATOMIC_FROZEN_SENSOR_MONITOR_DEVS_HPP
