#ifndef CHRONOS_COSIM_SAFETY_SUPERVISOR_RTL_DEVS_HPP
#define CHRONOS_COSIM_SAFETY_SUPERVISOR_RTL_DEVS_HPP

#include "chronos/core/simulation_clock.hpp"
#include "chronos/cosim/verilator_safety_bridge.hpp"
#include "chronos/devs/fault_tracker.hpp"
#include "chronos/devs/messages.hpp"
#include "chronos/devs/safety_input_sequencer.hpp"

#include <cadmium/core/modeling/atomic.hpp>

#include <algorithm>
#include <cstdint>
#include <deque>
#include <limits>
#include <memory>
#include <ostream>
#include <stdexcept>
#include <string>

namespace chronos::cosim {

struct RtlTxRequest {
    core::SimTimeNs accepted_at_ns = 0;
    std::uint64_t tx_seq = 0U;
    models::SafetyInputs inputs{};
    double temp_c = 25.0;
    double setpoint_c = 35.0;
    std::uint16_t req_duty_pm = 0U;
};

struct PendingRtlEmission {
    core::SimTimeNs emit_at_ns = 0;
    models::SafetyStatus status{};
    double temp_c = 25.0;
    double setpoint_c = 35.0;
    double req_duty_norm = 0.0;
    std::uint64_t tx_seq = 0U;
};

struct SafetySupervisorRtlDevsState {
    static constexpr std::size_t kMaxQueuedTransactions = 4096U;

    std::shared_ptr<VerilatorSafetyBridge> rtl;
    core::SimTimeNs now_ns = 0;
    core::SimTimeNs bus_busy_until_ns = 0;
    std::uint64_t next_tx_seq = 1U;
    devs::SafetyLatchState latch{};
    std::deque<RtlTxRequest> queued_tx{};
    std::deque<PendingRtlEmission> pending_outputs{};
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

inline std::ostream& operator<<(std::ostream& os, const SafetySupervisorRtlDevsState& s) {
    return os << "SafetyRtlState(t_ns=" << s.now_ns
              << ",rtl_cyc=" << (s.rtl ? s.rtl->time_sync().stats().total_cycles : 0ULL)
              << ",q=" << s.queued_tx.size()
              << ",pend=" << s.pending_outputs.size()
              << ",fsm=" << models::to_string(s.last_status.state)
              << ",u_eff=" << s.last_status.effective_duty_norm
              << ",faults=0x" << std::hex << s.last_status.latched_faults << std::dec << ")";
}

/**
 * @brief Cadmium PDEVS atomic model wrapping the Verilator RTL safety supervisor (Level 6).
 *
 * Implements explicit SPI/MMIO transaction serialization with a bounded input request FIFO and
 * immutable timestamped completion snapshots so intermediate states are never overwritten or
 * exposed before virtual completion timestamps.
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

    explicit SafetySupervisorRtlDevs(const std::string& component_id, CoSimConfig cfg = CoSimConfig{})
        : cadmium::Atomic<SafetySupervisorRtlDevsState>(
              component_id, SafetySupervisorRtlDevsState{std::make_shared<VerilatorSafetyBridge>(std::move(cfg))}) {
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
        if (!s.pending_outputs.empty()) {
            const PendingRtlEmission done = s.pending_outputs.front();
            s.now_ns = std::max(s.now_ns, done.emit_at_ns);
            s.last_status = done.status;
            s.pending_outputs.pop_front();
            start_next_tx_if_idle(s);
            return;
        }
        const std::int64_t t_next_ns = s.rtl->next_timeout_ns();
        if (t_next_ns >= 0) {
            s.now_ns = std::max(s.now_ns, t_next_ns);
            enqueue_request(s,
                            s.now_ns,
                            s.make_inputs(s.now_ns),
                            s.latch.latest_temp_c,
                            s.latch.latest_setpoint_c,
                            s.latch.latest_req_duty_pm);
            start_next_tx_if_idle(s);
        }
    }

    void externalTransition(SafetySupervisorRtlDevsState& s, double e) const override {
        s.now_ns += core::seconds_to_ns(std::max(0.0, e));

        const auto steps = devs::build_ordered_safety_steps(s.now_ns,
                                                            s.latch,
                                                            in_sensor->getBag(),
                                                            in_command->getBag(),
                                                            in_heartbeat->getBag(),
                                                            in_ctrl->getBag(),
                                                            in_fault->getBag());

        for (const auto& step : steps) {
            enqueue_request(
                s, s.now_ns, step.inputs, step.temp_c, step.setpoint_c, step.req_duty_pm);
        }
        start_next_tx_if_idle(s);
    }

    void confluentTransition(SafetySupervisorRtlDevsState& s, double e) const override {
        (void)e;
        internalTransition(s);
        externalTransition(s, 0.0);
    }

    void output(const SafetySupervisorRtlDevsState& s) const override {
        if (s.pending_outputs.empty()) {
            return;
        }
        const PendingRtlEmission& em = s.pending_outputs.front();
        const core::SimTimeNs out_ns = std::max(s.now_ns, em.emit_at_ns);
        out_actuator->addMessage(devs::ActuatorCommandMsg{
            out_ns,
            em.status.effective_duty_per_mille,
            em.status.effective_duty_norm,
            em.status.state,
            em.status.latched_faults,
            em.status.override_active,
        });
        out_telemetry->addMessage(devs::TelemetryLogMsg{
            out_ns,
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

    [[nodiscard]] double timeAdvance(const SafetySupervisorRtlDevsState& s) const override {
        if (!s.pending_outputs.empty()) {
            const core::SimTimeNs rem_ns =
                std::max<core::SimTimeNs>(0LL, s.pending_outputs.front().emit_at_ns - s.now_ns);
            return core::ns_to_seconds(rem_ns);
        }
        const std::int64_t t_next_ns = s.rtl->next_timeout_ns();
        if (t_next_ns < 0) {
            return std::numeric_limits<double>::infinity();
        }
        const core::SimTimeNs rem_ns = std::max<core::SimTimeNs>(0LL, t_next_ns - s.now_ns);
        return core::ns_to_seconds(rem_ns);
    }

  private:
    static void enqueue_request(SafetySupervisorRtlDevsState& s,
                                core::SimTimeNs accepted_ns,
                                const models::SafetyInputs& inputs,
                                double temp_c,
                                double setpoint_c,
                                std::uint16_t req_duty_pm) {
        if (s.queued_tx.size() >= SafetySupervisorRtlDevsState::kMaxQueuedTransactions) {
            throw std::runtime_error("SafetySupervisorRtlDevs transaction queue overflow");
        }
        s.queued_tx.push_back(RtlTxRequest{
            accepted_ns, s.next_tx_seq++, inputs, temp_c, setpoint_c, req_duty_pm});
    }

    static void start_next_tx_if_idle(SafetySupervisorRtlDevsState& s) {
        if (!s.pending_outputs.empty() || s.queued_tx.empty()) {
            return;
        }
        const core::SimTimeNs tx_start_ns = std::max(s.now_ns, s.bus_busy_until_ns);
        const RtlTxRequest req = s.queued_tx.front();
        s.queued_tx.pop_front();

        models::SafetyInputs eval_in = req.inputs;
        eval_in.current_time_s = core::ns_to_seconds(tx_start_ns);
        const models::SafetyStatus& st = s.rtl->evaluate_at_ns(tx_start_ns, eval_in);
        // Prevent zero-time self-loops while publishing strictly at or after RTL completion
        // and surfacing any autonomous intermediate pin transitions at their exact virtual clock edges.
        const core::SimTimeNs comp_ns =
            std::max<core::SimTimeNs>(tx_start_ns + 1LL, s.rtl->last_completion_ns());
        s.bus_busy_until_ns = comp_ns;

        const auto& edges = s.rtl->last_tx_transitions();
        core::SimTimeNs last_sched_ns = s.now_ns;
        models::SafetyStatus prev_emitted = s.last_status;
        for (const auto& ed : edges) {
            const bool differs_from_prev =
                (ed.state != prev_emitted.state) ||
                (ed.override_active != prev_emitted.override_active) ||
                (ed.eff_duty_per_mille != prev_emitted.effective_duty_per_mille) ||
                (ed.latched_faults != prev_emitted.latched_faults);
            // Publish genuine pre-flush autonomous / multi-write edge changes prior to completion,
            // while holding 3-cycle pipeline-settling intermediates until transaction completion.
            if (ed.before_final_flush && differs_from_prev && ed.time_ns < comp_ns) {
                const core::SimTimeNs emit_t = std::max<core::SimTimeNs>(last_sched_ns + 1LL, ed.time_ns);
                if (emit_t < comp_ns) {
                    models::SafetyStatus inter = st;
                    inter.state = ed.state;
                    inter.override_active = ed.override_active;
                    inter.effective_duty_per_mille = ed.eff_duty_per_mille;
                    inter.effective_duty_norm = static_cast<double>(ed.eff_duty_per_mille) / 1000.0;
                    inter.latched_faults = ed.latched_faults;
                    inter.deadline_missed_live =
                        (ed.latched_faults & models::FaultFlagBit::kDeadlineMiss) != 0U;
                    inter.wdt_expired_live =
                        (ed.latched_faults & models::FaultFlagBit::kWdtTimeout) != 0U;
                    s.pending_outputs.push_back(PendingRtlEmission{
                        emit_t,
                        inter,
                        req.temp_c,
                        req.setpoint_c,
                        static_cast<double>(req.req_duty_pm) / 1000.0,
                        req.tx_seq,
                    });
                    last_sched_ns = emit_t;
                    prev_emitted = inter;
                }
            }
        }

        s.pending_outputs.push_back(PendingRtlEmission{
            comp_ns,
            st,
            req.temp_c,
            req.setpoint_c,
            static_cast<double>(req.req_duty_pm) / 1000.0,
            req.tx_seq,
        });
    }
};

} // namespace chronos::cosim

#endif // CHRONOS_COSIM_SAFETY_SUPERVISOR_RTL_DEVS_HPP
