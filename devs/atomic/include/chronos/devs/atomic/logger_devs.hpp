#ifndef CHRONOS_DEVS_ATOMIC_LOGGER_HPP
#define CHRONOS_DEVS_ATOMIC_LOGGER_HPP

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

struct LoggerDevsState {
    core::SimTimeNs now_ns = 0;
    std::size_t max_records = 500'000U;
    std::uint64_t total_telemetry_events = 0U;
    std::uint64_t total_plant_events = 0U;
    std::uint64_t total_task_events = 0U;
    std::vector<TelemetryLogMsg> telemetry_records;
    std::vector<PlantTemperatureMsg> plant_records;
    std::vector<TaskLifecycleMsg> task_records;
};

inline std::ostream& operator<<(std::ostream& os, const LoggerDevsState& s) {
    return os << "LoggerState(t_ns=" << s.now_ns
              << ",telem=" << s.telemetry_records.size()
              << ",plant=" << s.plant_records.size()
              << ",tasks=" << s.task_records.size() << ")";
}

/**
 * @brief Pure passive DEVS sink recording state/telemetry/scheduler bags without altering timing.
 */
class LoggerDevs : public cadmium::Atomic<LoggerDevsState> {
  public:
    cadmium::Port<TelemetryLogMsg> in_telemetry;
    cadmium::Port<PlantTemperatureMsg> in_plant_temp;
    cadmium::Port<TaskLifecycleMsg> in_task_event;

    explicit LoggerDevs(const std::string& component_id, std::size_t max_records = 500'000U)
        : cadmium::Atomic<LoggerDevsState>(component_id, LoggerDevsState{0, max_records, 0U, 0U, 0U, {}, {}, {}}) {
        in_telemetry = addInPort<TelemetryLogMsg>("in_telemetry");
        in_plant_temp = addInPort<PlantTemperatureMsg>("in_plant_temp");
        in_task_event = addInPort<TaskLifecycleMsg>("in_task_event");
    }

    [[nodiscard]] const LoggerDevsState& current_state() const noexcept { return state; }

    void internalTransition(LoggerDevsState&) const override {}

    void externalTransition(LoggerDevsState& s, double e) const override {
        s.now_ns += core::seconds_to_ns(std::max(0.0, e));
        for (const auto& t : in_telemetry->getBag()) {
            ++s.total_telemetry_events;
            if (s.telemetry_records.size() < s.max_records) {
                s.telemetry_records.push_back(t);
            }
        }
        for (const auto& p : in_plant_temp->getBag()) {
            ++s.total_plant_events;
            if (s.plant_records.size() < s.max_records) {
                s.plant_records.push_back(p);
            }
        }
        for (const auto& ev : in_task_event->getBag()) {
            ++s.total_task_events;
            if (s.task_records.size() < s.max_records) {
                s.task_records.push_back(ev);
            }
        }
    }

    void confluentTransition(LoggerDevsState& s, double e) const override {
        externalTransition(s, e);
    }

    void output(const LoggerDevsState&) const override {}

    [[nodiscard]] double timeAdvance(const LoggerDevsState&) const override {
        return std::numeric_limits<double>::infinity();
    }
};

} // namespace chronos::devs

#endif // CHRONOS_DEVS_ATOMIC_LOGGER_HPP
