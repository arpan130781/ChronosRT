#ifndef CHRONOS_COSIM_SAFETY_SUPERVISOR_RTL_DEVS_HPP
#define CHRONOS_COSIM_SAFETY_SUPERVISOR_RTL_DEVS_HPP

#include "chronos/core/simulation_clock.hpp"
#include "chronos/cosim/verilator_safety_bridge.hpp"
#include "chronos/devs/fault_tracker.hpp"
#include "chronos/devs/messages.hpp"

#include <cadmium/core/modeling/atomic.hpp>

#include <algorithm>
#include <cstdint>
#include <limits>
#include <memory>
#include <ostream>
#include <string>

namespace chronos::cosim {

struct SafetySupervisorRtlDevsState {
    std::shared_ptr<VerilatorSafetyBridge> rtl;
    core::SimTimeNs now_ns = 0;
    std::int16_t latest_temp_q8_8 = 0x1900;
    double latest_temp_c = 25.0;
    bool latest_sensor_valid = true;
    std::uint16_t latest_req_duty_pm = 0U;
    double latest_setpoint_c = 35.0;
    bool sw_fault_active = false;
    bool pending_emit = false;
    models::SafetyStatus last_status{};
    devs::ActiveFaultSet active_sw_fault_ids{};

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

inline std::ostream& operator<<(std::ostream& os, const SafetySupervisorRtlDevsState& s) {
    return os << "SafetyRtlState(t_ns=" << s.now_ns
              << ",rtl_cyc=" << (s.rtl ? s.rtl->time_sync().stats().total_cycles : 0ULL)
              << ",fsm=" << models::to_string(s.last_status.state)
              << ",u_eff=" << s.last_status.effective_duty_norm
              << ",faults=0x" << std::hex << s.last_status.latched_faults << std::dec << ")";
}

/**
 * @brief Cadmium PDEVS atomic model wrapping the Verilator RTL safety supervisor (Level 6).
 *
 * Exposes identical input/output port signatures to SafetySupervisorDevs while stepping
 * top.sv inside Verilator in either CycleAccurate or HybridScaledClock mode.
 */
class SafetySupervisorRtlDevs : public cadmium::Atomic<SafetySupervisorRtlDevsState> {
  public:
    cadmium::Port<devs::SensorSampleMsg> in_sensor;
    cadmium::Port<devs::ControlCommandMsg> in_command;
    cadmium::Port<devs::HeartbeatMsg> in_heartbeat;
    cadmium::Port<devs::ExperimentCtrlMsg> in_ctrl;
    cadmium::Port<devs::FaultCommandMsg> in_fault;
    cadmium::Port<devs::ActuatorCommandMsg> out_actuator;
    cadmium::Port<devs::TelemetryLogMsg> out_telemetry;

    explicit SafetySupervisorRtlDevs(const std::string& id, CoSimConfig cfg = CoSimConfig{})
        : cadmium::Atomic<SafetySupervisorRtlDevsState>(
              id, SafetySupervisorRtlDevsState{std::make_shared<VerilatorSafetyBridge>(std::move(cfg))}) {
        state.last_status = state.rtl->status();
        in_sensor = addInPort<devs::SensorSampleMsg>("in_sensor");
        in_command = addInPort<devs::ControlCommandMsg>("in_command");
        in_heartbeat = addInPort<devs::HeartbeatMsg>("in_heartbeat");
        in_ctrl = addInPort<devs::ExperimentCtrlMsg>("in_ctrl");
        in_fault = addInPort<devs::FaultCommandMsg>("in_fault");
        out_actuator = addOutPort<devs::ActuatorCommandMsg>("out_actuator");
        out_telemetry = addOutPort<devs::TelemetryLogMsg>("out_telemetry");
    }

    [[nodiscard]] const SafetySupervisorRtlDevsState& current_state() const noexcept { return state; }

    void internalTransition(SafetySupervisorRtlDevsState& s) const override {
        if (s.pending_emit) {
            s.pending_emit = false;
            return;
        }
        const std::int64_t t_next_ns = s.rtl->next_timeout_ns();
        if (t_next_ns >= 0) {
            s.now_ns = std::max(s.now_ns, t_next_ns);
            s.last_status = s.rtl->evaluate_at_ns(s.now_ns, s.make_inputs(s.now_ns));
            // Emit updated state immediately at ta = 0 without shifting virtual timestamp
            s.pending_emit = true;
        }
    }

    void externalTransition(SafetySupervisorRtlDevsState& s, double e) const override {
        core::SimTimeNs candidate_ns = s.now_ns + core::seconds_to_ns(std::max(0.0, e));

        bool hb_kick = false;
        bool t_start = false;
        bool t_done = false;
        bool clr_faults = false;
        bool s_reset = false;

        for (const auto& sample : in_sensor->getBag()) {
            candidate_ns = std::max(candidate_ns, sample.time_ns);
            s.latest_temp_q8_8 = sample.temp_q8_8;
            s.latest_temp_c = sample.temperature_c;
            s.latest_sensor_valid = sample.valid;
        }
        for (const auto& cmd : in_command->getBag()) {
            candidate_ns = std::max(candidate_ns, cmd.time_ns);
            s.latest_req_duty_pm = cmd.duty_per_mille;
            s.latest_setpoint_c = cmd.setpoint_c;
        }
        for (const auto& hb : in_heartbeat->getBag()) {
            candidate_ns = std::max(candidate_ns, hb.time_ns);
            hb_kick = true;
            t_start = t_start || hb.task_start;
            t_done = t_done || hb.task_done;
        }
        for (const auto& ctrl : in_ctrl->getBag()) {
            candidate_ns = std::max(candidate_ns, ctrl.time_ns);
            if (ctrl.has_setpoint) {
                s.latest_setpoint_c = ctrl.setpoint_c;
            }
            clr_faults = clr_faults || ctrl.clear_faults;
            s_reset = s_reset || ctrl.soft_reset;
        }
        for (const auto& f : in_fault->getBag()) {
            candidate_ns = std::max(candidate_ns, f.time_ns);
            if (f.target != devs::FaultTarget::SafetySupervisor) {
                continue;
            }
            if (f.action == devs::FaultAction::SafetySwFault) {
                if (f.param >= 0.5) {
                    s.active_sw_fault_ids.activate(f.fault_id);
                } else {
                    s.active_sw_fault_ids.deactivate(f.fault_id);
                }
                s.sw_fault_active = s.active_sw_fault_ids.active();
            } else if (f.action == devs::FaultAction::SafetyClearFaults) {
                if (f.fault_id == 0U) {
                    s.active_sw_fault_ids.clear();
                } else {
                    s.active_sw_fault_ids.deactivate(f.fault_id);
                }
                s.sw_fault_active = s.active_sw_fault_ids.active();
                clr_faults = true;
            } else if (f.action == devs::FaultAction::SafetySoftReset) {
                s.active_sw_fault_ids.clear();
                s.sw_fault_active = false;
                s_reset = true;
            }
        }

        s.now_ns = std::max(candidate_ns, s.rtl->time_sync().stats().virtual_time_ns);
        s.last_status = s.rtl->evaluate_at_ns(
            s.now_ns, s.make_inputs(s.now_ns, hb_kick, t_start, t_done, clr_faults, s_reset));
        s.pending_emit = true;
    }

    void confluentTransition(SafetySupervisorRtlDevsState& s, double e) const override {
        (void)e;
        if (s.pending_emit) {
            s.pending_emit = false;
        }
        externalTransition(s, 0.0);
    }

    void output(const SafetySupervisorRtlDevsState& s) const override {
        if (!s.pending_emit) {
            return;
        }
        const auto& st = s.last_status;
        out_actuator->addMessage(devs::ActuatorCommandMsg{
            s.now_ns,
            st.effective_duty_per_mille,
            st.effective_duty_norm,
            st.state,
            st.latched_faults,
            st.override_active,
        });
        out_telemetry->addMessage(devs::TelemetryLogMsg{
            s.now_ns,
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

    [[nodiscard]] double timeAdvance(const SafetySupervisorRtlDevsState& s) const override {
        if (s.pending_emit) {
            return 0.0;
        }
        const std::int64_t t_next_ns = s.rtl->next_timeout_ns();
        if (t_next_ns < 0) {
            return std::numeric_limits<double>::infinity();
        }
        const core::SimTimeNs rem_ns = std::max<core::SimTimeNs>(0LL, t_next_ns - s.now_ns);
        return core::ns_to_seconds(rem_ns);
    }
};

} // namespace chronos::cosim

#endif // CHRONOS_COSIM_SAFETY_SUPERVISOR_RTL_DEVS_HPP
