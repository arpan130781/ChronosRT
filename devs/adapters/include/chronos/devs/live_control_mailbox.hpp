#ifndef CHRONOS_DEVS_LIVE_CONTROL_MAILBOX_HPP
#define CHRONOS_DEVS_LIVE_CONTROL_MAILBOX_HPP

#include "chronos/core/simulation_clock.hpp"
#include "chronos/devs/messages.hpp"

#include <cstdint>
#include <mutex>
#include <string>
#include <vector>

namespace chronos::devs {

/**
 * @brief Thread-safe command ingress buffer bridging asynchronous external operator commands
 *        (live TCP / dashboard / test driver) into scheduled synchronous DEVS atomic transitions.
 */
struct LiveCommandMailbox {
    std::mutex mtx{};
    std::vector<ExperimentCtrlMsg> ctrl_queue{};
    std::vector<FaultCommandMsg> fault_queue{};
    std::vector<ThermalDisturbanceMsg> disturbance_queue{};
    std::vector<std::string> event_notes{};
    std::uint32_t next_fault_id = 10'000U;

    void push_ctrl(const ExperimentCtrlMsg& msg, std::string note = {}) {
        std::lock_guard<std::mutex> lk(mtx);
        ctrl_queue.push_back(msg);
        if (!note.empty()) {
            event_notes.push_back(std::move(note));
        }
    }

    void push_fault(FaultCommandMsg msg, std::string note = {}) {
        std::lock_guard<std::mutex> lk(mtx);
        if (msg.fault_id == 0U && msg.action != FaultAction::SensorHealthy &&
            msg.action != FaultAction::ControllerRestore &&
            msg.action != FaultAction::NetworkRestore &&
            msg.action != FaultAction::SafetyClearFaults &&
            msg.action != FaultAction::SafetySoftReset) {
            msg.fault_id = next_fault_id++;
        }
        fault_queue.push_back(msg);
        if (!note.empty()) {
            event_notes.push_back(std::move(note));
        }
    }

    void push_disturbance(const ThermalDisturbanceMsg& msg, std::string note = {}) {
        std::lock_guard<std::mutex> lk(mtx);
        disturbance_queue.push_back(msg);
        if (!note.empty()) {
            event_notes.push_back(std::move(note));
        }
    }

    void drain_into(core::SimTimeNs stamp_ns,
                    std::vector<ExperimentCtrlMsg>& out_ctrl,
                    std::vector<FaultCommandMsg>& out_faults,
                    std::vector<ThermalDisturbanceMsg>& out_disturb) {
        std::lock_guard<std::mutex> lk(mtx);
        for (auto m : ctrl_queue) {
            m.time_ns = stamp_ns;
            out_ctrl.push_back(m);
        }
        ctrl_queue.clear();
        for (auto m : fault_queue) {
            m.time_ns = stamp_ns;
            out_faults.push_back(m);
        }
        fault_queue.clear();
        for (auto m : disturbance_queue) {
            m.time_ns = stamp_ns;
            out_disturb.push_back(m);
        }
        disturbance_queue.clear();
    }

    [[nodiscard]] std::vector<std::string> take_notes() {
        std::lock_guard<std::mutex> lk(mtx);
        std::vector<std::string> copy;
        copy.swap(event_notes);
        return copy;
    }
};

} // namespace chronos::devs

#endif // CHRONOS_DEVS_LIVE_CONTROL_MAILBOX_HPP
