#ifndef CHRONOS_DEVS_ATOMIC_CAN_NETWORK_HPP
#define CHRONOS_DEVS_ATOMIC_CAN_NETWORK_HPP

#include "chronos/core/simulation_clock.hpp"
#include "chronos/devs/fault_tracker.hpp"
#include "chronos/devs/messages.hpp"
#include "chronos/network/virtual_can_bus.hpp"

#include <cadmium/core/modeling/atomic.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <ostream>
#include <string>
#include <unordered_map>
#include <vector>

namespace chronos::devs {

template <typename MsgT>
struct CanNetworkDevsConfig {
    network::CanBusConfig bus_config{};
    std::uint16_t payload_cob_id = 0x120U;
    std::uint8_t payload_dlc = 8U;
    std::vector<network::CanFlowSpec> background_flows{};
};

template <typename MsgT>
struct CanNetworkDevsState {
    CanNetworkDevsConfig<MsgT> cfg;
    network::VirtualCanBus bus;
    core::SimTimeNs now_ns = 0;
    std::vector<core::SimTimeNs> bg_next_release_ns;
    std::vector<std::uint64_t> bg_seq;
    std::unordered_map<std::uint64_t, MsgT> in_flight_payloads;
    std::vector<MsgT> pending_out;

    double baseline_drop_prob = 0.0;
    bool drop_all_fault = false;
    ActiveFaultSet active_drop_ids{};
    ActiveFaultParamMap active_drop_prob{};
    ActiveFaultParamMap active_extra_delay_ns{};

    CanNetworkDevsState(CanNetworkDevsConfig<MsgT> c, network::VirtualCanBus b)
        : cfg(std::move(c)),
          bus(std::move(b)),
          baseline_drop_prob(cfg.bus_config.frame_drop_probability) {}
};

template <typename MsgT>
inline std::ostream& operator<<(std::ostream& os, const CanNetworkDevsState<MsgT>& s) {
    const auto& st = s.bus.accum_stats();
    return os << "CanNetState(t_ns=" << s.now_ns << ",q=" << s.bus.queue_size()
              << ",deliv=" << st.delivered_count << ",drop=" << st.dropped_count << ")";
}

/**
 * @brief Cadmium PDEVS atomic adapter wrapping VirtualCanBus with arbitration and background contention.
 */
template <typename MsgT>
class CanNetworkDevs : public cadmium::Atomic<CanNetworkDevsState<MsgT>> {
  public:
    cadmium::Port<MsgT> in_msg;
    cadmium::Port<FaultCommandMsg> in_fault;
    cadmium::Port<MsgT> out_msg;

    explicit CanNetworkDevs(const std::string& component_id,
                            CanNetworkDevsConfig<MsgT> cfg = CanNetworkDevsConfig<MsgT>{})
        : cadmium::Atomic<CanNetworkDevsState<MsgT>>(
              component_id,
              CanNetworkDevsState<MsgT>(cfg, network::VirtualCanBus(cfg.bus_config))) {
        if (cfg.payload_cob_id > 0x7FFU || cfg.payload_dlc > 8U) {
            throw std::invalid_argument("Invalid CAN payload cob_id or dlc");
        }
        auto& st = this->state;
        st.bg_next_release_ns.reserve(cfg.background_flows.size());
        st.bg_seq.assign(cfg.background_flows.size(), 1U);
        for (const auto& flow : cfg.background_flows) {
            if (flow.period_ns <= 0 || flow.cob_id > 0x7FFU || flow.dlc > 8U) {
                throw std::invalid_argument("Invalid background CAN flow specification");
            }
            st.bg_next_release_ns.push_back(0);
        }
        in_msg = this->template addInPort<MsgT>("in_msg");
        in_fault = this->template addInPort<FaultCommandMsg>("in_fault");
        out_msg = this->template addOutPort<MsgT>("out_msg");
    }

    [[nodiscard]] const CanNetworkDevsState<MsgT>& current_state() const noexcept {
        return this->state;
    }

    void internalTransition(CanNetworkDevsState<MsgT>& s) const override {
        if (!s.pending_out.empty()) {
            s.pending_out.clear();
            return;
        }
        const core::SimTimeNs t_next = next_internal_time(s);
        if (t_next < 0) {
            return;
        }
        advance_bus_to(s, t_next);
    }

    void externalTransition(CanNetworkDevsState<MsgT>& s, double e) const override {
        const core::SimTimeNs target_ns = s.now_ns + core::seconds_to_ns(std::max(0.0, e));
        advance_bus_to(s, target_ns);

        for (const auto& f : in_fault->getBag()) {
            if (f.target != FaultTarget::Network) {
                continue;
            }
            if (f.action == FaultAction::NetworkDropAll) {
                s.active_drop_ids.activate(f.fault_id);
            } else if (f.action == FaultAction::NetworkDropProb) {
                s.active_drop_prob.set(f.fault_id, std::clamp(f.param, 0.0, 1.0));
            } else if (f.action == FaultAction::NetworkExtraDelayNs) {
                s.active_extra_delay_ns.set(f.fault_id, std::max(0.0, f.param));
            } else if (f.action == FaultAction::NetworkRestore) {
                s.active_drop_ids.deactivate(f.fault_id);
                s.active_drop_prob.remove(f.fault_id);
                s.active_extra_delay_ns.remove(f.fault_id);
            }
            s.drop_all_fault = s.active_drop_ids.active();
            s.bus.set_drop_all(s.drop_all_fault);
            s.bus.set_drop_probability(
                std::clamp(s.active_drop_prob.max_or(s.baseline_drop_prob), 0.0, 1.0));
        }

        // Inject synthetic high-priority CAN contention frames matching active NetworkExtraDelayNs.
        const core::SimTimeNs blocker_ns =
            static_cast<core::SimTimeNs>(std::llround(s.active_extra_delay_ns.sum()));
        if (blocker_ns > 0 && !in_msg->empty()) {
            const core::SimTimeNs per_frame_ns = std::max<core::SimTimeNs>(1LL, s.bus.frame_duration_ns(8U));
            const core::SimTimeNs count = (blocker_ns + per_frame_ns - 1LL) / per_frame_ns;
            for (core::SimTimeNs k = 0; k < count && k < 64; ++k) {
                network::CanFrame blk{};
                blk.cob_id = 0x010U; // Higher priority than sensor frame
                blk.dlc = 8U;
                (void)s.bus.enqueue(blk, s.now_ns);
            }
        }

        for (const auto& msg : in_msg->getBag()) {
            network::CanFrame frame{};
            frame.cob_id = s.cfg.payload_cob_id;
            frame.dlc = s.cfg.payload_dlc;
            if (s.bus.enqueue(frame, s.now_ns)) {
                s.in_flight_payloads[s.bus.last_assigned_seq()] = msg;
            }
        }
    }

    void confluentTransition(CanNetworkDevsState<MsgT>& s, double e) const override {
        (void)e;
        internalTransition(s);
        externalTransition(s, 0.0);
    }

    void output(const CanNetworkDevsState<MsgT>& s) const override {
        for (const auto& msg : s.pending_out) {
            out_msg->addMessage(msg);
        }
    }

    [[nodiscard]] double timeAdvance(const CanNetworkDevsState<MsgT>& s) const override {
        if (!s.pending_out.empty()) {
            return 0.0;
        }
        const core::SimTimeNs t_next = next_internal_time(s);
        if (t_next < 0) {
            return std::numeric_limits<double>::infinity();
        }
        return core::ns_to_seconds(std::max<core::SimTimeNs>(0LL, t_next - s.now_ns));
    }

  private:
    [[nodiscard]] static core::SimTimeNs next_internal_time(const CanNetworkDevsState<MsgT>& s) noexcept {
        core::SimTimeNs t_next = s.bus.next_event_time_ns();
        for (const auto rel_ns : s.bg_next_release_ns) {
            if (t_next < 0 || rel_ns < t_next) {
                t_next = rel_ns;
            }
        }
        return t_next;
    }

    static void advance_bus_to(CanNetworkDevsState<MsgT>& s, core::SimTimeNs target_ns) {
        while (true) {
            core::SimTimeNs step_ns = target_ns;
            std::size_t due_flow = std::numeric_limits<std::size_t>::max();
            for (std::size_t i = 0; i < s.bg_next_release_ns.size(); ++i) {
                if (s.bg_next_release_ns[i] <= step_ns) {
                    step_ns = s.bg_next_release_ns[i];
                    due_flow = i;
                }
            }

            if (step_ns > s.now_ns || (due_flow == std::numeric_limits<std::size_t>::max() && step_ns >= s.now_ns)) {
                auto delivered = s.bus.advance_until(step_ns);
                s.now_ns = step_ns;
                for (const auto& f : delivered) {
                    const auto it = s.in_flight_payloads.find(f.seq);
                    if (it != s.in_flight_payloads.end()) {
                        s.pending_out.push_back(it->second);
                        s.in_flight_payloads.erase(it);
                    }
                }
            }

            if (due_flow == std::numeric_limits<std::size_t>::max()) {
                break;
            }

            const auto& spec = s.cfg.background_flows[due_flow];
            network::CanFrame bg_frame{};
            bg_frame.cob_id = spec.cob_id;
            bg_frame.dlc = spec.dlc;
            (void)s.bus.enqueue(bg_frame, s.now_ns);
            s.bg_next_release_ns[due_flow] += spec.period_ns;
            ++s.bg_seq[due_flow];
        }

        // Prune payload map entries whose frames were dropped inside bus retransmissions.
        if (s.in_flight_payloads.size() > s.bus.queue_size() + 64U) {
            const std::uint64_t cutoff =
                s.bus.last_assigned_seq() > (s.bus.queue_size() + 64U)
                    ? s.bus.last_assigned_seq() - (s.bus.queue_size() + 64U)
                    : 0U;
            for (auto it = s.in_flight_payloads.begin(); it != s.in_flight_payloads.end();) {
                if (it->first < cutoff) {
                    it = s.in_flight_payloads.erase(it);
                } else {
                    ++it;
                }
            }
        }
    }
};

} // namespace chronos::devs

#endif // CHRONOS_DEVS_ATOMIC_CAN_NETWORK_HPP
