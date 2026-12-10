#ifndef CHRONOS_DEVS_ATOMIC_SAFETY_SUPERVISOR_HPP
#define CHRONOS_DEVS_ATOMIC_SAFETY_SUPERVISOR_HPP

#include "chronos/core/simulation_clock.hpp"
#include "chronos/devs/fault_tracker.hpp"
#include "chronos/devs/messages.hpp"
#include "chronos/models/safety_supervisor_ref.hpp"

#include <cadmium/core/modeling/atomic.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <ostream>
#include <string>

namespace chronos::devs {

struct SafetySupervisorDevsState {
    models::SafetySupervisorRef ref;
    core::SimTimeNs now_ns = 0;
    std::int16_t latest_temp_q8_8 = 0x1900;
    double latest_temp_c = 25.0;
    bool latest_sensor_valid = true;
    std::uint16_t latest_req_duty_pm = 0U;
    double latest_setpoint_c = 35.0;
    bool sw_fault_active = false;
    bool pending_emit = false;
    models::SafetyStatus last_status{};
    ActiveFaultSet active_sw_fault_ids{};

    [[nodiscard]] models::SafetyInputs make_inputs(core::SimTimeNs t_ns,
                                                   bool hb_kick = false,
                                                   bool t_start = false,
                                                   bool t_done = false,
                                                   bool clr_faults = false,
                                                   bool s_reset = false) const noexcept {
        models::SafetyInputs in;
        in.current_time_s = core::ns_to_seconds(t_ns);
        in.temp_q8_8 = latest_temp_q8_8;
        in.sensor_valid = latest_sensor_valid;
        in.requested_duty_per_mille = latest_req_duty_pm;
        in.heartbeat_kick = hb_kick;
        in.task_start = t_start;
        in.task_done = t_done;
        in.sw_fault_inject = sw_fault_active;
        in.clear_faults = clr_faults;
        in.soft_reset = s_reset;
        return in;
    }
};

inline std::ostream& operator<<(std::ostream& os, const SafetySupervisorDevsState& s) {
    return os << "SafetyState(t_ns=" << s.now_ns << ",fsm=" << models::to_string(s.last_status.state)
              << ",u_eff=" << s.last_status.effective_duty_norm
              << ",faults=0x" << std::hex << s.last_status.latched_faults << std::dec << ")";
}

/**
 * @brief Formal PDEVS atomic model wrapping SafetySupervisorRef (Level 4 behavioural FPGA).
 */
class SafetySupervisorDevs : public cadmium::Atomic<SafetySupervisorDevsState> {
  public:
    cadmium::Port<SensorSampleMsg> in_sensor;
    cadmium::Port<ControlCommandMsg> in_command;
    cadmium::Port<HeartbeatMsg> in_heartbeat;
    cadmium::Port<ExperimentCtrlMsg> in_ctrl;
    cadmium::Port<FaultCommandMsg> in_fault;
    cadmium::Port<ActuatorCommandMsg> out_actuator;
    cadmium::Port<TelemetryLogMsg> out_telemetry;

    explicit SafetySupervisorDevs(const std::string& id,
                                  models::SafetyConfig cfg = models::SafetyConfig{})
        : cadmium::Atomic<SafetySupervisorDevsState>(
              id, SafetySupervisorDevsState{models::SafetySupervisorRef(cfg)}) {
        state.last_status = state.ref.status();
        in_sensor = addInPort<SensorSampleMsg>("in_sensor");
        in_command = addInPort<ControlCommandMsg>("in_command");
        in_heartbeat = addInPort<HeartbeatMsg>("in_heartbeat");
        in_ctrl = addInPort<ExperimentCtrlMsg>("in_ctrl");
        in_fault = addInPort<FaultCommandMsg>("in_fault");
        out_actuator = addOutPort<ActuatorCommandMsg>("out_actuator");
        out_telemetry = addOutPort<TelemetryLogMsg>("out_telemetry");
    }

    [[nodiscard]] const SafetySupervisorDevsState& current_state() const noexcept { return state; }

    void internalTransition(SafetySupervisorDevsState& s) const override {
        if (s.pending_emit) {
            s.pending_emit = false;
            return;
        }
        const double t_next_s = s.ref.next_timeout_time_s();
        if (std::isfinite(t_next_s)) {
            s.now_ns = std::max(s.now_ns, core::seconds_to_ns(t_next_s));
            s.last_status = s.ref.evaluate(s.make_inputs(s.now_ns));
        }
    }

    void externalTransition(SafetySupervisorDevsState& s, double e) const override {
        s.now_ns += core::seconds_to_ns(std::max(0.0, e));

        bool hb_kick = false;
        bool t_start = false;
        bool t_done = false;
        bool clr_faults = false;
        bool s_reset = false;

        for (const auto& sample : in_sensor->getBag()) {
            s.latest_temp_q8_8 = sample.temp_q8_8;
            s.latest_temp_c = sample.temperature_c;
            s.latest_sensor_valid = sample.valid;
        }
        for (const auto& cmd : in_command->getBag()) {
            s.latest_req_duty_pm = cmd.duty_per_mille;
            s.latest_setpoint_c = cmd.setpoint_c;
        }
        for (const auto& hb : in_heartbeat->getBag()) {
            hb_kick = true;
            t_start = t_start || hb.task_start;
            t_done = t_done || hb.task_done;
        }
        for (const auto& ctrl : in_ctrl->getBag()) {
            if (ctrl.has_setpoint) {
                s.latest_setpoint_c = ctrl.setpoint_c;
            }
            clr_faults = clr_faults || ctrl.clear_faults;
            s_reset = s_reset || ctrl.soft_reset;
        }
        for (const auto& f : in_fault->getBag()) {
            if (f.target != FaultTarget::SafetySupervisor) {
                continue;
            }
            if (f.action == FaultAction::SafetySwFault) {
                if (f.param >= 0.5) {
                    s.active_sw_fault_ids.activate(f.fault_id);
                } else {
                    s.active_sw_fault_ids.deactivate(f.fault_id);
                }
                s.sw_fault_active = s.active_sw_fault_ids.active();
            } else if (f.action == FaultAction::SafetyClearFaults) {
                if (f.fault_id == 0U) {
                    s.active_sw_fault_ids.clear();
                } else {
                    s.active_sw_fault_ids.deactivate(f.fault_id);
                }
                s.sw_fault_active = s.active_sw_fault_ids.active();
                clr_faults = true;
            } else if (f.action == FaultAction::SafetySoftReset) {
                s.active_sw_fault_ids.clear();
                s.sw_fault_active = false;
                s_reset = true;
            }
        }

        s.last_status =
            s.ref.evaluate(s.make_inputs(s.now_ns, hb_kick, t_start, t_done, clr_faults, s_reset));
        s.pending_emit = true;
    }

    void confluentTransition(SafetySupervisorDevsState& s, double e) const override {
        (void)e;
        internalTransition(s);
        externalTransition(s, 0.0);
    }

    void output(const SafetySupervisorDevsState& s) const override {
        models::SafetyStatus st = s.last_status;
        core::SimTimeNs emit_ns = s.now_ns;

        if (!s.pending_emit) {
            const double t_next_s = s.ref.next_timeout_time_s();
            if (!std::isfinite(t_next_s)) {
                return;
            }
            emit_ns = std::max(s.now_ns, core::seconds_to_ns(t_next_s));
            auto probe = s.ref;
            st = probe.evaluate(s.make_inputs(emit_ns));
        }

        out_actuator->addMessage(ActuatorCommandMsg{
            emit_ns,
            st.effective_duty_per_mille,
            st.effective_duty_norm,
            st.state,
            st.latched_faults,
            st.override_active,
        });
        out_telemetry->addMessage(TelemetryLogMsg{
            emit_ns,
            getId(),
            s.latest_temp_c,
            s.latest_setpoint_c,
            static_cast<double>(s.latest_req_duty_pm) / 1000.0,
            st.effective_duty_norm,
            st.state,
            st.latched_faults,
            st.override_active,
        });
    }

    [[nodiscard]] double timeAdvance(const SafetySupervisorDevsState& s) const override {
        if (s.pending_emit) {
            return 0.0;
        }
        const double t_next_s = s.ref.next_timeout_time_s();
        if (!std::isfinite(t_next_s)) {
            return std::numeric_limits<double>::infinity();
        }
        const core::SimTimeNs rem_ns =
            std::max<core::SimTimeNs>(0LL, core::seconds_to_ns(t_next_s) - s.now_ns);
        return core::ns_to_seconds(rem_ns);
    }
};

} // namespace chronos::devs

#endif // CHRONOS_DEVS_ATOMIC_SAFETY_SUPERVISOR_HPP
