#ifndef CHRONOS_DEVS_SAFETY_INPUT_SEQUENCER_HPP
#define CHRONOS_DEVS_SAFETY_INPUT_SEQUENCER_HPP

#include "chronos/core/simulation_clock.hpp"
#include "chronos/devs/fault_tracker.hpp"
#include "chronos/devs/messages.hpp"
#include "chronos/models/safety_supervisor_ref.hpp"

#include <algorithm>
#include <cstdint>
#include <vector>

namespace chronos::devs {

struct SafetyLatchState {
    std::int16_t latest_temp_q8_8 = 0x1900;
    double latest_temp_c = 25.0;
    bool latest_sensor_valid = true;
    std::uint16_t latest_req_duty_pm = 0U;
    double latest_setpoint_c = 35.0;
    bool sw_fault_active = false;
    ActiveFaultSet active_sw_fault_ids{};
};

struct OrderedSafetyMicroStep {
    models::SafetyInputs inputs{};
    double temp_c = 25.0;
    double setpoint_c = 35.0;
    std::uint16_t req_duty_pm = 0U;
};

namespace detail {

[[nodiscard]] inline int heartbeat_kind_rank(const HeartbeatMsg& hb) noexcept {
    if (hb.task_done && !hb.task_start) {
        return 0; // Job completion retires oldest active deadline slot first.
    }
    if (hb.task_done && hb.task_start) {
        return 1;
    }
    if (hb.task_start) {
        return 2; // New job release pushes onto FIFO after same-timestamp completion.
    }
    return 3;
}

[[nodiscard]] inline int safety_fault_rank(const FaultCommandMsg& f) noexcept {
    if (f.action == FaultAction::SafetyClearFaults) {
        return 0; // Clear old faults before applying new same-timestamp fault activations.
    }
    if (f.action == FaultAction::SafetySoftReset) {
        return 1;
    }
    return 2;
}

} // namespace detail

/**
 * @brief Deterministically orders simultaneous sensor, control, fault, and task-heartbeat bags
 *        without Boolean-OR erasure or hash-order non-determinism.
 */
[[nodiscard]] inline std::vector<OrderedSafetyMicroStep> build_ordered_safety_steps(
    core::SimTimeNs now_ns,
    SafetyLatchState& latch,
    const std::vector<SensorSampleMsg>& sensor_bag,
    const std::vector<ControlCommandMsg>& command_bag,
    const std::vector<HeartbeatMsg>& heartbeat_bag,
    const std::vector<ExperimentCtrlMsg>& ctrl_bag,
    const std::vector<FaultCommandMsg>& fault_bag) {
    if (!sensor_bag.empty()) {
        std::vector<SensorSampleMsg> sorted_sensors = sensor_bag;
        std::stable_sort(sorted_sensors.begin(),
                         sorted_sensors.end(),
                         [](const SensorSampleMsg& a, const SensorSampleMsg& b) {
                             if (a.time_ns != b.time_ns) {
                                 return a.time_ns < b.time_ns;
                             }
                             return a.sequence < b.sequence;
                         });
        const auto& latest = sorted_sensors.back();
        latch.latest_temp_q8_8 = latest.temp_q8_8;
        latch.latest_temp_c = latest.temperature_c;
        latch.latest_sensor_valid = latest.valid;
    }

    if (!command_bag.empty()) {
        std::vector<ControlCommandMsg> sorted_cmds = command_bag;
        std::stable_sort(sorted_cmds.begin(),
                         sorted_cmds.end(),
                         [](const ControlCommandMsg& a, const ControlCommandMsg& b) {
                             if (a.time_ns != b.time_ns) {
                                 return a.time_ns < b.time_ns;
                             }
                             return a.duty_per_mille < b.duty_per_mille;
                         });
        const auto& latest = sorted_cmds.back();
        latch.latest_req_duty_pm = latest.duty_per_mille;
        latch.latest_setpoint_c = latest.setpoint_c;
    }

    bool ctrl_clear = false;
    bool ctrl_reset = false;
    for (const auto& ctrl : ctrl_bag) {
        if (ctrl.has_setpoint) {
            latch.latest_setpoint_c = ctrl.setpoint_c;
        }
        ctrl_clear = ctrl_clear || ctrl.clear_faults;
        ctrl_reset = ctrl_reset || ctrl.soft_reset;
    }

    std::vector<FaultCommandMsg> sorted_faults;
    for (const auto& f : fault_bag) {
        if (f.target == FaultTarget::SafetySupervisor) {
            sorted_faults.push_back(f);
        }
    }
    std::stable_sort(sorted_faults.begin(),
                     sorted_faults.end(),
                     [](const FaultCommandMsg& a, const FaultCommandMsg& b) {
                         if (a.time_ns != b.time_ns) {
                             return a.time_ns < b.time_ns;
                         }
                         const int ra = detail::safety_fault_rank(a);
                         const int rb = detail::safety_fault_rank(b);
                         if (ra != rb) {
                             return ra < rb;
                         }
                         return a.fault_id < b.fault_id;
                     });

    bool saw_clear = ctrl_clear;
    bool saw_reset = ctrl_reset;
    std::vector<FaultCommandMsg> post_clear_activates;
    for (const auto& f : sorted_faults) {
        if (f.action == FaultAction::SafetyClearFaults) {
            if (f.fault_id == 0U) {
                latch.active_sw_fault_ids.clear();
            } else {
                latch.active_sw_fault_ids.deactivate(f.fault_id);
            }
            saw_clear = true;
        } else if (f.action == FaultAction::SafetySoftReset) {
            latch.active_sw_fault_ids.clear();
            saw_reset = true;
        } else if (f.action == FaultAction::SafetySwFault) {
            if (saw_clear && f.param >= 0.5) {
                // Stage new activations right after the clearance evaluation at the same timestamp.
                post_clear_activates.push_back(f);
            } else if (f.param >= 0.5) {
                latch.active_sw_fault_ids.activate(f.fault_id);
            } else {
                latch.active_sw_fault_ids.deactivate(f.fault_id);
            }
        }
    }
    latch.sw_fault_active = latch.active_sw_fault_ids.active();

    std::vector<HeartbeatMsg> sorted_hb = heartbeat_bag;
    std::stable_sort(sorted_hb.begin(),
                     sorted_hb.end(),
                     [](const HeartbeatMsg& a, const HeartbeatMsg& b) {
                         if (a.time_ns != b.time_ns) {
                             return a.time_ns < b.time_ns;
                         }
                         if (a.event_order != b.event_order) {
                             return a.event_order < b.event_order;
                         }
                         const int ra = detail::heartbeat_kind_rank(a);
                         const int rb = detail::heartbeat_kind_rank(b);
                         if (ra != rb) {
                             return ra < rb;
                         }
                         return a.sequence < b.sequence;
                     });

    auto make_step = [&](bool hb_kick,
                         bool t_start,
                         bool t_done,
                         std::uint8_t job_id,
                         bool clr,
                         bool rst,
                         bool sw_f) -> OrderedSafetyMicroStep {
        OrderedSafetyMicroStep step;
        step.inputs.current_time_s = core::ns_to_seconds(now_ns);
        step.inputs.temp_q8_8 = latch.latest_temp_q8_8;
        step.inputs.sensor_valid = latch.latest_sensor_valid;
        step.inputs.requested_duty_per_mille = latch.latest_req_duty_pm;
        step.inputs.heartbeat_kick = hb_kick;
        step.inputs.task_start = t_start;
        step.inputs.task_done = t_done;
        step.inputs.task_job_id = job_id;
        step.inputs.sw_fault_inject = sw_f;
        step.inputs.clear_faults = clr;
        step.inputs.soft_reset = rst;
        step.temp_c = latch.latest_temp_c;
        step.setpoint_c = latch.latest_setpoint_c;
        step.req_duty_pm = latch.latest_req_duty_pm;
        return step;
    };

    std::vector<OrderedSafetyMicroStep> steps;
    if (!post_clear_activates.empty()) {
        // Phase A: perform clear/reset cleanly before applying simultaneous new fault activation.
        steps.push_back(make_step(false, false, false, 0U, saw_clear, saw_reset, latch.sw_fault_active));
        for (const auto& f : post_clear_activates) {
            latch.active_sw_fault_ids.activate(f.fault_id);
        }
        latch.sw_fault_active = latch.active_sw_fault_ids.active();
        if (sorted_hb.empty()) {
            steps.push_back(make_step(false, false, false, 0U, false, false, latch.sw_fault_active));
        } else {
            for (const auto& hb : sorted_hb) {
                steps.push_back(make_step(hb.heartbeat_kick,
                                          hb.task_start,
                                          hb.task_done,
                                          static_cast<std::uint8_t>(hb.sequence & 0xFFU),
                                          false,
                                          false,
                                          latch.sw_fault_active));
            }
        }
        return steps;
    }

    if (sorted_hb.empty()) {
        steps.push_back(make_step(false, false, false, 0U, saw_clear, saw_reset, latch.sw_fault_active));
    } else {
        for (std::size_t i = 0U; i < sorted_hb.size(); ++i) {
            const auto& hb = sorted_hb[i];
            steps.push_back(make_step(hb.heartbeat_kick,
                                      hb.task_start,
                                      hb.task_done,
                                      static_cast<std::uint8_t>(hb.sequence & 0xFFU),
                                      (i == 0U) ? saw_clear : false,
                                      (i == 0U) ? saw_reset : false,
                                      latch.sw_fault_active));
        }
    }
    return steps;
}

} // namespace chronos::devs

#endif // CHRONOS_DEVS_SAFETY_INPUT_SEQUENCER_HPP
