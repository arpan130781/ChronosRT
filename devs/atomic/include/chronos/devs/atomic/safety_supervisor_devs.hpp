#ifndef CHRONOS_DEVS_ATOMIC_SAFETY_SUPERVISOR_HPP
#define CHRONOS_DEVS_ATOMIC_SAFETY_SUPERVISOR_HPP

#include "chronos/core/simulation_clock.hpp"
#include "chronos/devs/fault_tracker.hpp"
#include "chronos/devs/messages.hpp"
#include "chronos/devs/safety_input_sequencer.hpp"
#include "chronos/models/safety_supervisor_ref.hpp"

#include <cadmium/core/modeling/atomic.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <limits>
#include <ostream>
#include <string>

namespace chronos::devs {

struct PendingSafetyEmission {
    core::SimTimeNs emit_at_ns = 0;
    models::SafetyStatus status{};
    double temp_c = 25.0;
    double setpoint_c = 35.0;
    double req_duty_norm = 0.0;
};

struct SafetySupervisorDevsState {
    models::SafetySupervisorRef ref;
    core::SimTimeNs now_ns = 0;
    SafetyLatchState latch{};
    std::deque<PendingSafetyEmission> pending_outputs{};
    models::SafetyStatus last_status{};

    [[nodiscard]] models::SafetyInputs make_inputs(core::SimTimeNs t_ns,
                                                   bool hb_kick = false,
                                                   bool t_start = false,
                                                   bool t_done = false,
                                                   bool clr_faults = false,
                                                   bool s_reset = false) const noexcept {
        models::SafetyInputs in;
        in.current_time_s = core::ns_to_seconds(t_ns);
        in.temp_q8_8 = latch.latest_temp_q8_8;
        in.sensor_valid = latch.latest_sensor_valid;
        in.requested_duty_per_mille = latch.latest_req_duty_pm;
        in.heartbeat_kick = hb_kick;
        in.task_start = t_start;
        in.task_done = t_done;
        in.sw_fault_inject = latch.sw_fault_active;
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

    explicit SafetySupervisorDevs(const std::string& component_id,
                                  models::SafetyConfig cfg = models::SafetyConfig{})
        : cadmium::Atomic<SafetySupervisorDevsState>(
              component_id, SafetySupervisorDevsState{models::SafetySupervisorRef(cfg)}) {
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
        if (!s.pending_outputs.empty()) {
            s.pending_outputs.pop_front();
            return;
        }
        const std::int64_t t_next_ns = s.ref.next_timeout_ns();
        if (t_next_ns >= 0) {
            s.now_ns = std::max(s.now_ns, t_next_ns);
            s.last_status = s.ref.evaluate_at_ns(s.now_ns, s.make_inputs(s.now_ns));
        }
    }

    void externalTransition(SafetySupervisorDevsState& s, double e) const override {
        s.now_ns += core::seconds_to_ns(std::max(0.0, e));

        const auto steps = build_ordered_safety_steps(s.now_ns,
                                                      s.latch,
                                                      in_sensor->getBag(),
                                                      in_command->getBag(),
                                                      in_heartbeat->getBag(),
                                                      in_ctrl->getBag(),
                                                      in_fault->getBag());

        for (const auto& step : steps) {
            s.last_status = s.ref.evaluate_at_ns(s.now_ns, step.inputs);
            s.pending_outputs.push_back(PendingSafetyEmission{
                s.now_ns,
                s.last_status,
                step.temp_c,
                step.setpoint_c,
                static_cast<double>(step.req_duty_pm) / 1000.0,
            });
        }
    }

    void confluentTransition(SafetySupervisorDevsState& s, double e) const override {
        (void)e;
        internalTransition(s);
        externalTransition(s, 0.0);
    }

    void output(const SafetySupervisorDevsState& s) const override {
        PendingSafetyEmission em;
        if (!s.pending_outputs.empty()) {
            em = s.pending_outputs.front();
        } else {
            const std::int64_t t_next_ns = s.ref.next_timeout_ns();
            if (t_next_ns < 0) {
                return;
            }
            em.emit_at_ns = std::max(s.now_ns, t_next_ns);
            auto probe = s.ref;
            em.status = probe.evaluate_at_ns(em.emit_at_ns, s.make_inputs(em.emit_at_ns));
            em.temp_c = s.latch.latest_temp_c;
            em.setpoint_c = s.latch.latest_setpoint_c;
            em.req_duty_norm = static_cast<double>(s.latch.latest_req_duty_pm) / 1000.0;
        }

        out_actuator->addMessage(ActuatorCommandMsg{
            em.emit_at_ns,
            em.status.effective_duty_per_mille,
            em.status.effective_duty_norm,
            em.status.state,
            em.status.latched_faults,
            em.status.override_active,
        });
        out_telemetry->addMessage(TelemetryLogMsg{
            em.emit_at_ns,
            getId(),
            em.temp_c,
            em.setpoint_c,
            em.req_duty_norm,
            em.status.effective_duty_norm,
            em.status.state,
            em.status.latched_faults,
            em.status.override_active,
        });
    }

    [[nodiscard]] double timeAdvance(const SafetySupervisorDevsState& s) const override {
        if (!s.pending_outputs.empty()) {
            return 0.0;
        }
        const std::int64_t t_next_ns = s.ref.next_timeout_ns();
        if (t_next_ns < 0) {
            return std::numeric_limits<double>::infinity();
        }
        const core::SimTimeNs rem_ns = std::max<core::SimTimeNs>(0LL, t_next_ns - s.now_ns);
        return core::ns_to_seconds(rem_ns);
    }
};

} // namespace chronos::devs

#endif // CHRONOS_DEVS_ATOMIC_SAFETY_SUPERVISOR_HPP
