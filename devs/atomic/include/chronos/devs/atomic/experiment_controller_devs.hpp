#ifndef CHRONOS_DEVS_ATOMIC_EXPERIMENT_CONTROLLER_HPP
#define CHRONOS_DEVS_ATOMIC_EXPERIMENT_CONTROLLER_HPP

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

struct ExperimentControllerDevsState {
    core::SimTimeNs now_ns = 0;
    std::size_t next_index = 0U;
    std::vector<ExperimentCtrlMsg> commands;
};

inline std::ostream& operator<<(std::ostream& os, const ExperimentControllerDevsState& s) {
    return os << "ExpCtrlState(t_ns=" << s.now_ns << ",idx=" << s.next_index << "/"
              << s.commands.size() << ")";
}

/**
 * @brief Formal PDEVS atomic model orchestrating timed setpoint, clear, and reset events.
 */
class ExperimentControllerDevs : public cadmium::Atomic<ExperimentControllerDevsState> {
  public:
    cadmium::Port<ExperimentCtrlMsg> out_ctrl;

    ExperimentControllerDevs(const std::string& component_id, std::vector<ExperimentCtrlMsg> commands = {})
        : cadmium::Atomic<ExperimentControllerDevsState>(
              component_id, ExperimentControllerDevsState{0, 0U, std::move(commands)}) {
        std::stable_sort(state.commands.begin(),
                         state.commands.end(),
                         [](const ExperimentCtrlMsg& a, const ExperimentCtrlMsg& b) {
                             return a.time_ns < b.time_ns;
                         });
        out_ctrl = addOutPort<ExperimentCtrlMsg>("out_ctrl");
    }

    void internalTransition(ExperimentControllerDevsState& s) const override {
        if (s.next_index >= s.commands.size()) {
            return;
        }
        const core::SimTimeNs t_emit = s.commands[s.next_index].time_ns;
        s.now_ns = std::max(s.now_ns, t_emit);
        while (s.next_index < s.commands.size() && s.commands[s.next_index].time_ns <= t_emit) {
            ++s.next_index;
        }
    }

    void externalTransition(ExperimentControllerDevsState& s, double e) const override {
        s.now_ns += core::seconds_to_ns(std::max(0.0, e));
    }

    void confluentTransition(ExperimentControllerDevsState& s, double e) const override {
        (void)e;
        internalTransition(s);
    }

    void output(const ExperimentControllerDevsState& s) const override {
        if (s.next_index >= s.commands.size()) {
            return;
        }
        const core::SimTimeNs t_emit = s.commands[s.next_index].time_ns;
        for (std::size_t i = s.next_index;
             i < s.commands.size() && s.commands[i].time_ns <= t_emit;
             ++i) {
            out_ctrl->addMessage(s.commands[i]);
        }
    }

    [[nodiscard]] double timeAdvance(const ExperimentControllerDevsState& s) const override {
        if (s.next_index >= s.commands.size()) {
            return std::numeric_limits<double>::infinity();
        }
        const core::SimTimeNs rem_ns =
            std::max<core::SimTimeNs>(0LL, s.commands[s.next_index].time_ns - s.now_ns);
        return core::ns_to_seconds(rem_ns);
    }
};

} // namespace chronos::devs

#endif // CHRONOS_DEVS_ATOMIC_EXPERIMENT_CONTROLLER_HPP
