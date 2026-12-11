#ifndef CHRONOS_DEVS_ATOMIC_CONTROLLER_HPP
#define CHRONOS_DEVS_ATOMIC_CONTROLLER_HPP

#include "chronos/core/simulation_clock.hpp"
#include "chronos/devs/fault_tracker.hpp"
#include "chronos/devs/messages.hpp"
#include "chronos/models/controllers.hpp"

#include <cadmium/core/modeling/atomic.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <ostream>
#include <string>

namespace chronos::devs {

enum class ControllerMode : std::uint8_t {
    OpenLoop = 0U,
    Hysteresis = 1U,
    PI = 2U
};

struct ControllerDevsConfig {
    ControllerMode mode = ControllerMode::PI;
    models::PIParameters pi_params{};
    models::HysteresisParameters hyst_params{};
    double open_loop_duty = 0.0;
    core::SimTimeNs compute_delay_ns = 0; ///< Optional virtual execution latency
    core::SimTimeNs deadline_limit_ns = core::ms_to_ns(50);
};

struct ControllerDevsState {
    ControllerMode mode = ControllerMode::PI;
    models::PIController pi;
    models::HysteresisController hyst;
    models::OpenLoopController open_loop;
    core::SimTimeNs now_ns = 0;
    core::SimTimeNs compute_delay_ns = 0;
    core::SimTimeNs emit_time_ns = 0;
    bool has_pending = false;
    bool frozen_fault = false;
    bool suppress_heartbeat_fault = false;
    bool deadline_miss_fault = false;
    std::uint64_t hb_seq = 0U;
    double active_setpoint_c = 35.0;
    ControlCommandMsg pending_cmd{};
    HeartbeatMsg pending_hb{};
    ActiveFaultSet active_freeze_ids{};
    ActiveFaultSet active_hb_suppress_ids{};
    ActiveFaultSet active_dl_miss_ids{};
    ActiveFaultParamMap active_compute_delay_ms{};
    core::SimTimeNs baseline_compute_delay_ns = compute_delay_ns;
    core::SimTimeNs deadline_limit_ns = core::ms_to_ns(50);
};

inline std::ostream& operator<<(std::ostream& os, const ControllerDevsState& s) {
    return os << "ControllerState(t_ns=" << s.now_ns << ",sp=" << s.active_setpoint_c
              << ",frozen=" << (s.frozen_fault ? 1 : 0) << ",u=" << s.pending_cmd.duty_norm << ")";
}

/**
 * @brief Formal PDEVS atomic model wrapping OpenLoop / Hysteresis / PI thermal controllers.
 */
class ControllerDevs : public cadmium::Atomic<ControllerDevsState> {
  public:
    cadmium::Port<SensorSampleMsg> in_sensor;
    cadmium::Port<ExperimentCtrlMsg> in_ctrl;
    cadmium::Port<FaultCommandMsg> in_fault;
    cadmium::Port<ControlCommandMsg> out_command;
    cadmium::Port<HeartbeatMsg> out_heartbeat;

    explicit ControllerDevs(const std::string& component_id,
                            const ControllerDevsConfig& cfg = ControllerDevsConfig{})
        : cadmium::Atomic<ControllerDevsState>(
              component_id,
              ControllerDevsState{
                  cfg.mode,
                  models::PIController(cfg.pi_params),
                  models::HysteresisController(cfg.hyst_params),
                  models::OpenLoopController(cfg.open_loop_duty),
                  0,
                  std::max<core::SimTimeNs>(0LL, cfg.compute_delay_ns),
                  0,
                  false,
                  false,
                  false,
                  false,
                  0U,
                  cfg.mode == ControllerMode::Hysteresis ? cfg.hyst_params.setpoint_c
                                                         : cfg.pi_params.setpoint_c,
                  {},
                  {},
                  {},
                  {},
                  {},
                  {},
                  std::max<core::SimTimeNs>(0LL, cfg.compute_delay_ns),
                  std::max<core::SimTimeNs>(core::ms_to_ns(1), cfg.deadline_limit_ns),
              }) {
        in_sensor = addInPort<SensorSampleMsg>("in_sensor");
        in_ctrl = addInPort<ExperimentCtrlMsg>("in_ctrl");
        in_fault = addInPort<FaultCommandMsg>("in_fault");
        out_command = addOutPort<ControlCommandMsg>("out_command");
        out_heartbeat = addOutPort<HeartbeatMsg>("out_heartbeat");
    }

    [[nodiscard]] const ControllerDevsState& current_state() const noexcept { return state; }

    void internalTransition(ControllerDevsState& s) const override {
        if (s.has_pending) {
            s.now_ns = s.emit_time_ns;
            s.has_pending = false;
        }
    }

    void externalTransition(ControllerDevsState& s, double e) const override {
        s.now_ns += core::seconds_to_ns(std::max(0.0, e));

        for (const auto& ctrl : in_ctrl->getBag()) {
            if (ctrl.has_setpoint) {
                s.active_setpoint_c = ctrl.setpoint_c;
                s.pi.set_setpoint_c(ctrl.setpoint_c);
                s.hyst.set_setpoint_c(ctrl.setpoint_c);
            }
            if (ctrl.soft_reset) {
                s.pi.reset();
                s.hyst.reset();
            }
        }

        for (const auto& f : in_fault->getBag()) {
            if (f.target != FaultTarget::Controller) {
                continue;
            }
            switch (f.action) {
            case FaultAction::ControllerFreeze:
                s.active_freeze_ids.activate(f.fault_id);
                s.frozen_fault = s.active_freeze_ids.active();
                break;
            case FaultAction::ControllerMissHeartbeat:
                s.active_hb_suppress_ids.activate(f.fault_id);
                s.suppress_heartbeat_fault = s.active_hb_suppress_ids.active();
                break;
            case FaultAction::ControllerDeadlineMiss:
                s.active_dl_miss_ids.activate(f.fault_id);
                s.deadline_miss_fault = s.active_dl_miss_ids.active();
                break;
            case FaultAction::ControllerComputeDelayMs: {
                s.active_compute_delay_ms.set(f.fault_id, std::max(0.0, f.param));
                const core::SimTimeNs extra_ns =
                    static_cast<core::SimTimeNs>(std::llround(s.active_compute_delay_ms.sum() * 1.0e6));
                s.compute_delay_ns = s.baseline_compute_delay_ns + extra_ns;
                break;
            }
            case FaultAction::ControllerRestore: {
                s.active_freeze_ids.deactivate(f.fault_id);
                s.active_hb_suppress_ids.deactivate(f.fault_id);
                s.active_dl_miss_ids.deactivate(f.fault_id);
                s.active_compute_delay_ms.remove(f.fault_id);
                s.frozen_fault = s.active_freeze_ids.active();
                s.suppress_heartbeat_fault = s.active_hb_suppress_ids.active();
                s.deadline_miss_fault = s.active_dl_miss_ids.active();
                const core::SimTimeNs extra_ns =
                    static_cast<core::SimTimeNs>(std::llround(s.active_compute_delay_ms.sum() * 1.0e6));
                s.compute_delay_ns = s.baseline_compute_delay_ns + extra_ns;
                break;
            }
            default:
                break;
            }
        }

        if (s.frozen_fault || in_sensor->empty()) {
            return;
        }

        // Preserve original sample timestamps while checking freshness against actual s.now_ns.
        const double now_s = core::ns_to_seconds(s.now_ns);
        models::ControlDecision dec;
        bool has_decision = false;
        bool accepted_any = false;
        for (const auto& sample : in_sensor->getBag()) {
            const models::TemperatureReading reading{core::ns_to_seconds(sample.time_ns),
                                                     sample.temperature_c,
                                                     sample.temp_q8_8,
                                                     sample.valid,
                                                     sample.sequence};
            models::ControlDecision candidate;
            switch (s.mode) {
            case ControllerMode::OpenLoop:
                candidate = s.open_loop.update(now_s, reading);
                break;
            case ControllerMode::Hysteresis:
                candidate = s.hyst.update(now_s, reading);
                break;
            case ControllerMode::PI:
                candidate = s.pi.update(now_s, reading);
                break;
            }
            if (candidate.health == models::ControllerHealth::Normal) {
                dec = candidate;
                accepted_any = true;
                has_decision = true;
            } else if (!accepted_any) {
                dec = candidate;
                has_decision = true;
            }
        }
        if (!has_decision) {
            return;
        }

        const core::SimTimeNs ready_ns = s.now_ns + s.compute_delay_ns;
        const auto duty_pm =
            static_cast<std::uint16_t>(std::llround(std::clamp(dec.duty_command, 0.0, 1.0) * 1000.0));
        s.pending_cmd = ControlCommandMsg{
            ready_ns,
            dec.duty_command,
            duty_pm,
            s.active_setpoint_c,
            dec.health == models::ControllerHealth::Normal,
        };
        ++s.hb_seq;
        const bool overran = s.deadline_miss_fault || (s.compute_delay_ns > s.deadline_limit_ns);
        s.pending_hb = HeartbeatMsg{ready_ns, s.hb_seq, true, !overran};
        s.emit_time_ns = ready_ns;
        s.has_pending = true;
    }

    void confluentTransition(ControllerDevsState& s, double e) const override {
        (void)e;
        internalTransition(s);
        externalTransition(s, 0.0);
    }

    void output(const ControllerDevsState& s) const override {
        if (!s.has_pending) {
            return;
        }
        out_command->addMessage(s.pending_cmd);
        if (!s.suppress_heartbeat_fault) {
            out_heartbeat->addMessage(s.pending_hb);
        }
    }

    [[nodiscard]] double timeAdvance(const ControllerDevsState& s) const override {
        if (!s.has_pending) {
            return std::numeric_limits<double>::infinity();
        }
        return core::ns_to_seconds(std::max<core::SimTimeNs>(0LL, s.emit_time_ns - s.now_ns));
    }
};

} // namespace chronos::devs

#endif // CHRONOS_DEVS_ATOMIC_CONTROLLER_HPP
