#ifndef CHRONOS_DEVS_ATOMIC_COMMUNICATION_NETWORK_HPP
#define CHRONOS_DEVS_ATOMIC_COMMUNICATION_NETWORK_HPP

#include "chronos/core/simulation_clock.hpp"
#include "chronos/devs/fault_tracker.hpp"
#include "chronos/devs/messages.hpp"

#include <cadmium/core/modeling/atomic.hpp>

#include <algorithm>
#include <cstdint>
#include <limits>
#include <ostream>
#include <queue>
#include <random>
#include <string>
#include <vector>

namespace chronos::devs {

struct NetworkConfig {
    core::SimTimeNs base_delay_ns = 0;
    core::SimTimeNs max_jitter_ns = 0;
    double drop_probability = 0.0;
    std::uint64_t seed = 9001ULL;
    std::size_t max_queue_depth = 10'000U;
};

template <typename MsgT>
struct NetworkQueuedItem {
    core::SimTimeNs deliver_time_ns = 0;
    std::uint64_t seq = 0U;
    MsgT msg{};
};

template <typename MsgT>
struct NetworkItemLater {
    [[nodiscard]] bool operator()(const NetworkQueuedItem<MsgT>& a,
                                  const NetworkQueuedItem<MsgT>& b) const noexcept {
        if (a.deliver_time_ns != b.deliver_time_ns) {
            return a.deliver_time_ns > b.deliver_time_ns;
        }
        return a.seq > b.seq;
    }
};

template <typename MsgT>
struct CommunicationNetworkDevsState {
    NetworkConfig cfg;
    core::SimTimeNs now_ns = 0;
    core::SimTimeNs extra_delay_ns = 0;
    bool drop_all_fault = false;
    std::uint64_t next_seq = 1U;
    std::uint64_t delivered_count = 0U;
    std::uint64_t dropped_count = 0U;
    std::mt19937_64 rng{9001ULL};
    std::priority_queue<NetworkQueuedItem<MsgT>,
                        std::vector<NetworkQueuedItem<MsgT>>,
                        NetworkItemLater<MsgT>>
        queue;
    core::SimTimeNs baseline_jitter_ns = cfg.max_jitter_ns;
    double baseline_drop_prob = cfg.drop_probability;
    ActiveFaultSet active_drop_ids{};
    ActiveFaultParamMap active_extra_delay_ns{};
    ActiveFaultParamMap active_jitter_ns{};
    ActiveFaultParamMap active_drop_prob{};
};

template <typename MsgT>
inline std::ostream& operator<<(std::ostream& os, const CommunicationNetworkDevsState<MsgT>& s) {
    return os << "NetState(t_ns=" << s.now_ns << ",q=" << s.queue.size()
              << ",deliv=" << s.delivered_count << ",drop=" << s.dropped_count << ")";
}

/**
 * @brief Formal PDEVS atomic model representing delayed, jittered, and lossy packet transport.
 */
template <typename MsgT>
class CommunicationNetworkDevs : public cadmium::Atomic<CommunicationNetworkDevsState<MsgT>> {
  public:
    cadmium::Port<MsgT> in_msg;
    cadmium::Port<FaultCommandMsg> in_fault;
    cadmium::Port<MsgT> out_msg;

    explicit CommunicationNetworkDevs(const std::string& id, NetworkConfig cfg = NetworkConfig{})
        : cadmium::Atomic<CommunicationNetworkDevsState<MsgT>>(
              id,
              CommunicationNetworkDevsState<MsgT>{
                  cfg, 0, 0, false, 1U, 0U, 0U, std::mt19937_64{cfg.seed}, {}}) {
        if (cfg.base_delay_ns < 0 || cfg.max_jitter_ns < 0) {
            throw std::invalid_argument("network delays and jitter must be non-negative");
        }
        if (cfg.drop_probability < 0.0 || cfg.drop_probability > 1.0) {
            throw std::invalid_argument("drop_probability must be in [0, 1]");
        }
        in_msg = this->template addInPort<MsgT>("in_msg");
        in_fault = this->template addInPort<FaultCommandMsg>("in_fault");
        out_msg = this->template addOutPort<MsgT>("out_msg");
    }

    [[nodiscard]] const CommunicationNetworkDevsState<MsgT>& current_state() const noexcept {
        return this->state;
    }

    void internalTransition(CommunicationNetworkDevsState<MsgT>& s) const override {
        if (s.queue.empty()) {
            return;
        }
        const core::SimTimeNs t_emit = s.queue.top().deliver_time_ns;
        s.now_ns = std::max(s.now_ns, t_emit);
        while (!s.queue.empty() && s.queue.top().deliver_time_ns <= t_emit) {
            s.queue.pop();
            ++s.delivered_count;
        }
    }

    void externalTransition(CommunicationNetworkDevsState<MsgT>& s, double e) const override {
        s.now_ns += core::seconds_to_ns(std::max(0.0, e));

        for (const auto& f : in_fault->getBag()) {
            if (f.target != FaultTarget::Network) {
                continue;
            }
            if (f.action == FaultAction::NetworkDropAll) {
                s.active_drop_ids.activate(f.fault_id);
            } else if (f.action == FaultAction::NetworkRestore) {
                const bool matched = s.active_drop_ids.contains(f.fault_id) ||
                                     s.active_extra_delay_ns.contains(f.fault_id) ||
                                     s.active_jitter_ns.contains(f.fault_id) ||
                                     s.active_drop_prob.contains(f.fault_id);
                const std::uint32_t target_id = matched ? f.fault_id : 0U;
                s.active_drop_ids.deactivate(target_id);
                s.active_extra_delay_ns.remove(target_id);
                s.active_jitter_ns.remove(target_id);
                s.active_drop_prob.remove(target_id);
            } else if (f.action == FaultAction::NetworkExtraDelayNs) {
                s.active_extra_delay_ns.set(f.fault_id, std::max(0.0, f.param));
            } else if (f.action == FaultAction::NetworkJitterNs) {
                s.active_jitter_ns.set(f.fault_id, std::max(0.0, f.param));
            } else if (f.action == FaultAction::NetworkDropProb) {
                s.active_drop_prob.set(f.fault_id, std::clamp(f.param, 0.0, 1.0));
            }
            s.drop_all_fault = s.active_drop_ids.active();
            s.extra_delay_ns = static_cast<core::SimTimeNs>(std::llround(s.active_extra_delay_ns.sum()));
            s.cfg.max_jitter_ns = static_cast<core::SimTimeNs>(
                std::llround(s.active_jitter_ns.max_or(static_cast<double>(s.baseline_jitter_ns))));
            s.cfg.drop_probability = std::clamp(s.active_drop_prob.max_or(s.baseline_drop_prob), 0.0, 1.0);
        }

        std::uniform_real_distribution<double> u01(0.0, 1.0);
        for (const auto& incoming : in_msg->getBag()) {
            if (s.drop_all_fault ||
                (s.cfg.drop_probability > 0.0 && u01(s.rng) < s.cfg.drop_probability) ||
                s.queue.size() >= s.cfg.max_queue_depth) {
                ++s.dropped_count;
                continue;
            }
            core::SimTimeNs jitter_ns = 0;
            if (s.cfg.max_jitter_ns > 0) {
                std::uniform_int_distribution<core::SimTimeNs> jdist(0, s.cfg.max_jitter_ns);
                jitter_ns = jdist(s.rng);
            }
            const core::SimTimeNs deliver_ns =
                s.now_ns + s.cfg.base_delay_ns + s.extra_delay_ns + jitter_ns;
            s.queue.push(NetworkQueuedItem<MsgT>{deliver_ns, s.next_seq++, incoming});
        }
    }

    void confluentTransition(CommunicationNetworkDevsState<MsgT>& s, double e) const override {
        (void)e;
        internalTransition(s);
        externalTransition(s, 0.0);
    }

    void output(const CommunicationNetworkDevsState<MsgT>& s) const override {
        if (s.queue.empty()) {
            return;
        }
        // Copy min-head items due at earliest timestamp without mutating state
        auto qcopy = s.queue;
        const core::SimTimeNs t_emit = qcopy.top().deliver_time_ns;
        while (!qcopy.empty() && qcopy.top().deliver_time_ns <= t_emit) {
            out_msg->addMessage(qcopy.top().msg);
            qcopy.pop();
        }
    }

    [[nodiscard]] double timeAdvance(const CommunicationNetworkDevsState<MsgT>& s) const override {
        if (s.queue.empty()) {
            return std::numeric_limits<double>::infinity();
        }
        const core::SimTimeNs rem_ns =
            std::max<core::SimTimeNs>(0LL, s.queue.top().deliver_time_ns - s.now_ns);
        return core::ns_to_seconds(rem_ns);
    }
};

} // namespace chronos::devs

#endif // CHRONOS_DEVS_ATOMIC_COMMUNICATION_NETWORK_HPP
