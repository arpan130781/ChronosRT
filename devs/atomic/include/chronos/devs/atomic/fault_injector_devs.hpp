#ifndef CHRONOS_DEVS_ATOMIC_FAULT_INJECTOR_HPP
#define CHRONOS_DEVS_ATOMIC_FAULT_INJECTOR_HPP

#include "chronos/core/simulation_clock.hpp"
#include "chronos/devs/messages.hpp"

#include <cadmium/core/modeling/atomic.hpp>

#include <algorithm>
#include <cstddef>
#include <limits>
#include <ostream>
#include <string>
#include <vector>

namespace chronos::devs {

struct ScheduledFaultItem {
    FaultCommandMsg fault{};
    ThermalDisturbanceMsg disturbance{};
    bool is_thermal_disturbance = false;
};

struct FaultInjectorDevsState {
    core::SimTimeNs now_ns = 0;
    std::size_t next_index = 0U;
    std::vector<ScheduledFaultItem> schedule;
};

inline std::ostream& operator<<(std::ostream& os, const FaultInjectorDevsState& s) {
    return os << "FaultInjectorState(t_ns=" << s.now_ns << ",idx=" << s.next_index << "/"
              << s.schedule.size() << ")";
}

/**
 * @brief Formal PDEVS atomic model emitting timestamped, reproducible fault & disturbance bags.
 */
class FaultInjectorDevs : public cadmium::Atomic<FaultInjectorDevsState> {
  public:
    cadmium::Port<FaultCommandMsg> out_sensor_fault;
    cadmium::Port<FaultCommandMsg> out_network_fault;
    cadmium::Port<FaultCommandMsg> out_controller_fault;
    cadmium::Port<FaultCommandMsg> out_safety_fault;
    cadmium::Port<ThermalDisturbanceMsg> out_plant_disturbance;

    FaultInjectorDevs(const std::string& component_id, std::vector<ScheduledFaultItem> items = {})
        : cadmium::Atomic<FaultInjectorDevsState>(
              component_id, FaultInjectorDevsState{0, 0U, std::move(items)}) {
        std::stable_sort(state.schedule.begin(),
                         state.schedule.end(),
                         [](const ScheduledFaultItem& a, const ScheduledFaultItem& b) {
                             const auto ta =
                                 a.is_thermal_disturbance ? a.disturbance.time_ns : a.fault.time_ns;
                             const auto tb =
                                 b.is_thermal_disturbance ? b.disturbance.time_ns : b.fault.time_ns;
                             return ta < tb;
                         });
        out_sensor_fault = addOutPort<FaultCommandMsg>("out_sensor_fault");
        out_network_fault = addOutPort<FaultCommandMsg>("out_network_fault");
        out_controller_fault = addOutPort<FaultCommandMsg>("out_controller_fault");
        out_safety_fault = addOutPort<FaultCommandMsg>("out_safety_fault");
        out_plant_disturbance = addOutPort<ThermalDisturbanceMsg>("out_plant_disturbance");
    }

    static core::SimTimeNs item_time_ns(const ScheduledFaultItem& item) noexcept {
        return item.is_thermal_disturbance ? item.disturbance.time_ns : item.fault.time_ns;
    }

    void internalTransition(FaultInjectorDevsState& s) const override {
        if (s.next_index >= s.schedule.size()) {
            return;
        }
        const core::SimTimeNs t_emit = item_time_ns(s.schedule[s.next_index]);
        s.now_ns = std::max(s.now_ns, t_emit);
        while (s.next_index < s.schedule.size() &&
               item_time_ns(s.schedule[s.next_index]) <= t_emit) {
            ++s.next_index;
        }
    }

    void externalTransition(FaultInjectorDevsState& s, double e) const override {
        s.now_ns += core::seconds_to_ns(std::max(0.0, e));
    }

    void confluentTransition(FaultInjectorDevsState& s, double e) const override {
        (void)e;
        internalTransition(s);
    }

    void output(const FaultInjectorDevsState& s) const override {
        if (s.next_index >= s.schedule.size()) {
            return;
        }
        const core::SimTimeNs t_emit = item_time_ns(s.schedule[s.next_index]);
        for (std::size_t i = s.next_index;
             i < s.schedule.size() && item_time_ns(s.schedule[i]) <= t_emit;
             ++i) {
            const auto& item = s.schedule[i];
            if (item.is_thermal_disturbance) {
                out_plant_disturbance->addMessage(item.disturbance);
                continue;
            }
            switch (item.fault.target) {
            case FaultTarget::Sensor:
                out_sensor_fault->addMessage(item.fault);
                break;
            case FaultTarget::Network:
                out_network_fault->addMessage(item.fault);
                break;
            case FaultTarget::Controller:
                out_controller_fault->addMessage(item.fault);
                break;
            case FaultTarget::SafetySupervisor:
                out_safety_fault->addMessage(item.fault);
                break;
            case FaultTarget::Plant:
                break;
            }
        }
    }

    [[nodiscard]] double timeAdvance(const FaultInjectorDevsState& s) const override {
        if (s.next_index >= s.schedule.size()) {
            return std::numeric_limits<double>::infinity();
        }
        const core::SimTimeNs rem_ns =
            std::max<core::SimTimeNs>(0LL, item_time_ns(s.schedule[s.next_index]) - s.now_ns);
        return core::ns_to_seconds(rem_ns);
    }
};

} // namespace chronos::devs

#endif // CHRONOS_DEVS_ATOMIC_FAULT_INJECTOR_HPP
