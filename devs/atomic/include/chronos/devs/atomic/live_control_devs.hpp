#ifndef CHRONOS_DEVS_ATOMIC_LIVE_CONTROL_HPP
#define CHRONOS_DEVS_ATOMIC_LIVE_CONTROL_HPP

#include "chronos/core/simulation_clock.hpp"
#include "chronos/devs/live_control_mailbox.hpp"
#include "chronos/devs/messages.hpp"

#include <cadmium/core/modeling/atomic.hpp>

#include <algorithm>
#include <limits>
#include <memory>
#include <ostream>
#include <string>
#include <vector>

namespace chronos::devs {

struct LiveControlDevsState {
    core::SimTimeNs now_ns = 0;
    core::SimTimeNs poll_period_ns = core::ms_to_ns(50);
    std::shared_ptr<LiveCommandMailbox> mailbox;
    std::vector<ExperimentCtrlMsg> staged_ctrl;
    std::vector<FaultCommandMsg> staged_faults;
    std::vector<ThermalDisturbanceMsg> staged_disturbances;
    bool has_staged = false;
};

inline std::ostream& operator<<(std::ostream& os, const LiveControlDevsState& s) {
    return os << "LiveCtrl(t_ns=" << s.now_ns << ",staged=" << (s.has_staged ? 1 : 0) << ")";
}

/**
 * @brief Periodic DEVS adapter polling a LiveCommandMailbox so interactive operator
 *        commands enter ChronosDevsSystem strictly on scheduled DEVS transition boundaries.
 */
class LiveControlDevs : public cadmium::Atomic<LiveControlDevsState> {
  public:
    cadmium::Port<ExperimentCtrlMsg> out_ctrl;
    cadmium::Port<FaultCommandMsg> out_sensor_fault;
    cadmium::Port<FaultCommandMsg> out_network_fault;
    cadmium::Port<FaultCommandMsg> out_controller_fault;
    cadmium::Port<FaultCommandMsg> out_safety_fault;
    cadmium::Port<ThermalDisturbanceMsg> out_plant_disturbance;

    LiveControlDevs(const std::string& component_id,
                    std::shared_ptr<LiveCommandMailbox> mailbox,
                    core::SimTimeNs poll_period_ns = core::ms_to_ns(50))
        : cadmium::Atomic<LiveControlDevsState>(
              component_id,
              LiveControlDevsState{0,
                                   std::max<core::SimTimeNs>(core::ms_to_ns(1), poll_period_ns),
                                   std::move(mailbox),
                                   {},
                                   {},
                                   {},
                                   false}) {
        out_ctrl = addOutPort<ExperimentCtrlMsg>("out_ctrl");
        out_sensor_fault = addOutPort<FaultCommandMsg>("out_sensor_fault");
        out_network_fault = addOutPort<FaultCommandMsg>("out_network_fault");
        out_controller_fault = addOutPort<FaultCommandMsg>("out_controller_fault");
        out_safety_fault = addOutPort<FaultCommandMsg>("out_safety_fault");
        out_plant_disturbance = addOutPort<ThermalDisturbanceMsg>("out_plant_disturbance");
    }

    void internalTransition(LiveControlDevsState& s) const override {
        if (s.has_staged) {
            s.staged_ctrl.clear();
            s.staged_faults.clear();
            s.staged_disturbances.clear();
            s.has_staged = false;
            return;
        }
        s.now_ns += s.poll_period_ns;
        if (s.mailbox != nullptr) {
            s.mailbox->drain_into(
                s.now_ns, s.staged_ctrl, s.staged_faults, s.staged_disturbances);
            s.has_staged = !s.staged_ctrl.empty() || !s.staged_faults.empty() ||
                           !s.staged_disturbances.empty();
        }
    }

    void externalTransition(LiveControlDevsState& s, double e) const override {
        s.now_ns += core::seconds_to_ns(std::max(0.0, e));
    }

    void confluentTransition(LiveControlDevsState& s, double e) const override {
        (void)e;
        internalTransition(s);
    }

    void output(const LiveControlDevsState& s) const override {
        if (!s.has_staged) {
            return;
        }
        for (const auto& c : s.staged_ctrl) {
            out_ctrl->addMessage(c);
        }
        for (const auto& d : s.staged_disturbances) {
            out_plant_disturbance->addMessage(d);
        }
        for (const auto& f : s.staged_faults) {
            switch (f.target) {
            case FaultTarget::Sensor:
                out_sensor_fault->addMessage(f);
                break;
            case FaultTarget::Network:
                out_network_fault->addMessage(f);
                break;
            case FaultTarget::Controller:
                out_controller_fault->addMessage(f);
                break;
            case FaultTarget::SafetySupervisor:
                out_safety_fault->addMessage(f);
                break;
            case FaultTarget::Plant:
                break;
            }
        }
    }

    [[nodiscard]] double timeAdvance(const LiveControlDevsState& s) const override {
        if (s.has_staged) {
            return 0.0;
        }
        return core::ns_to_seconds(s.poll_period_ns);
    }
};

} // namespace chronos::devs

#endif // CHRONOS_DEVS_ATOMIC_LIVE_CONTROL_HPP
