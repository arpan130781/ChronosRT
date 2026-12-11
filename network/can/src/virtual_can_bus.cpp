#include "chronos/network/virtual_can_bus.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace chronos::network {

namespace {

bool frame_higher_priority(const CanFrame& a, const CanFrame& b) noexcept {
    if (a.cob_id != b.cob_id) {
        return a.cob_id < b.cob_id;
    }
    return a.seq < b.seq;
}

double percentile_sorted(const std::vector<double>& sorted, double q) {
    if (sorted.empty()) {
        return 0.0;
    }
    const double idx = q * static_cast<double>(sorted.size() - 1U);
    const auto lo = static_cast<std::size_t>(std::floor(idx));
    const auto hi = static_cast<std::size_t>(std::ceil(idx));
    const double frac = idx - static_cast<double>(lo);
    return sorted[lo] * (1.0 - frac) + sorted[hi] * frac;
}

} // namespace

VirtualCanBus::VirtualCanBus(CanBusConfig cfg) : cfg_(cfg), rng_(cfg.seed) {
    validate_config(cfg_);
    reset();
}

void VirtualCanBus::validate_config(const CanBusConfig& cfg) {
    if (cfg.bitrate_bps == 0U) {
        throw std::invalid_argument("bitrate_bps must be positive");
    }
    if (cfg.average_stuffing_factor < 1.0) {
        throw std::invalid_argument("average_stuffing_factor must be >= 1.0");
    }
    if (cfg.frame_drop_probability < 0.0 || cfg.frame_drop_probability > 1.0) {
        throw std::invalid_argument("frame_drop_probability must be in [0, 1]");
    }
    if (cfg.frame_error_retry_probability < 0.0 || cfg.frame_error_retry_probability > 1.0) {
        throw std::invalid_argument("frame_error_retry_probability must be in [0, 1]");
    }
    if (cfg.max_tx_queue_frames == 0U) {
        throw std::invalid_argument("max_tx_queue_frames must be positive");
    }
}

core::SimTimeNs VirtualCanBus::frame_duration_ns(std::uint8_t dlc) const {
    if (dlc > 8U) {
        throw std::invalid_argument("CAN standard frame DLC cannot exceed 8 bytes");
    }
    double bits = 0.0;
    const int base_bits = 47 + 8 * static_cast<int>(dlc);
    switch (cfg_.stuffing_model) {
    case BitStuffingModel::NominalZeroStuffing:
        bits = static_cast<double>(base_bits);
        break;
    case BitStuffingModel::WorstCaseIso11898: {
        // Davis et al. (2007): SOF(1)+Arb(11)+RTR(1)+IDE(1)+r0(1)+DLC(4)+Data(8*dlc)+CRC(15) = 34 + 8*dlc stuffed
        const int stuffed_span = 34 + 8 * static_cast<int>(dlc);
        const int worst_stuff = (stuffed_span - 1) / 4;
        bits = static_cast<double>(base_bits + worst_stuff);
        break;
    }
    case BitStuffingModel::ExpectedAverage:
        bits = static_cast<double>(base_bits) * cfg_.average_stuffing_factor;
        break;
    }
    const double ns = (bits * 1'000'000'000.0) / static_cast<double>(cfg_.bitrate_bps);
    return static_cast<core::SimTimeNs>(std::llround(ns));
}

std::vector<CanFlowWcrt> VirtualCanBus::analyze_davis_wcrt(const std::vector<CanFlowSpec>& flows,
                                                             const CanBusConfig& cfg) {
    validate_config(cfg);
    VirtualCanBus helper(cfg);
    if (flows.empty()) {
        return {};
    }

    auto ordered = flows;
    std::sort(ordered.begin(), ordered.end(), [](const CanFlowSpec& a, const CanFlowSpec& b) {
        return a.cob_id < b.cob_id;
    });

    const core::SimTimeNs tau_bit_ns = static_cast<core::SimTimeNs>(
        std::llround(1'000'000'000.0 / static_cast<double>(cfg.bitrate_bps)));

    std::vector<CanFlowWcrt> results;
    results.reserve(ordered.size());

    for (std::size_t m = 0; m < ordered.size(); ++m) {
        const auto& fm = ordered[m];
        const core::SimTimeNs c_m = helper.frame_duration_ns(fm.dlc);
        const core::SimTimeNs d_m = (fm.deadline_ns > 0) ? fm.deadline_ns : fm.period_ns;

        // Non-preemptive blocking B_m = max C_k across strictly lower-priority flows
        core::SimTimeNs b_m = 0;
        for (std::size_t k = m + 1U; k < ordered.size(); ++k) {
            b_m = std::max(b_m, helper.frame_duration_ns(ordered[k].dlc));
        }

        // Compute length of priority level-m busy period t_m
        core::SimTimeNs t_m = b_m + c_m;
        for (int iter = 0; iter < 5000; ++iter) {
            core::SimTimeNs next_t = b_m;
            for (std::size_t k = 0; k <= m; ++k) {
                const auto& fk = ordered[k];
                const core::SimTimeNs ck = helper.frame_duration_ns(fk.dlc);
                const core::SimTimeNs span = t_m + fk.jitter_ns;
                const core::SimTimeNs count = (span + fk.period_ns - 1) / fk.period_ns;
                next_t += count * ck;
            }
            if (next_t == t_m) {
                break;
            }
            t_m = next_t;
            if (t_m > 10'000'000'000LL) {
                break;
            }
        }

        // Check every instance q inside busy period [0, t_m) per Davis et al. (2007)
        const core::SimTimeNs num_instances =
            std::max<core::SimTimeNs>(1LL, (t_m + fm.jitter_ns + fm.period_ns - 1) / fm.period_ns);
        core::SimTimeNs max_r_m = 0;

        for (core::SimTimeNs q = 0; q < num_instances && q < 200; ++q) {
            core::SimTimeNs w = b_m + q * c_m;
            for (int iter = 0; iter < 5000; ++iter) {
                core::SimTimeNs interference = 0;
                for (std::size_t j = 0; j < m; ++j) {
                    const auto& fj = ordered[j];
                    const core::SimTimeNs cj = helper.frame_duration_ns(fj.dlc);
                    const core::SimTimeNs span = w + fj.jitter_ns + tau_bit_ns;
                    const core::SimTimeNs releases = (span + fj.period_ns - 1) / fj.period_ns;
                    interference += releases * cj;
                }
                const core::SimTimeNs w_next = b_m + q * c_m + interference;
                if (w_next == w) {
                    break;
                }
                w = w_next;
                if (w > 10'000'000'000LL) {
                    break;
                }
            }
            const core::SimTimeNs r_q = fm.jitter_ns + w + c_m - q * fm.period_ns;
            max_r_m = std::max(max_r_m, r_q);
        }

        results.push_back(CanFlowWcrt{
            fm.cob_id,
            c_m,
            max_r_m,
            max_r_m <= d_m,
        });
    }

    return results;
}

void VirtualCanBus::set_drop_probability(double p) {
    if (!std::isfinite(p) || p < 0.0 || p > 1.0) {
        throw std::invalid_argument("frame_drop_probability must be in [0, 1]");
    }
    cfg_.frame_drop_probability = p;
}

void VirtualCanBus::reset() {
    rng_.seed(cfg_.seed);
    now_ns_ = 0;
    next_seq_ = 1U;
    bus_busy_ = false;
    drop_all_ = false;
    tx_queue_.clear();
    delivered_history_.clear();
    cob_counters_.clear();
    accum_ = CanBusStats{};
}

bool VirtualCanBus::enqueue(CanFrame frame, core::SimTimeNs now_ns) {
    if (now_ns < now_ns_) {
        throw std::invalid_argument("CAN enqueue timestamp cannot move backwards");
    }
    if (frame.cob_id > 0x7FFU) {
        throw std::invalid_argument("Standard CAN cob_id must fit in 11 bits (<= 0x7FF)");
    }
    if (frame.dlc > 8U) {
        throw std::invalid_argument("Standard CAN dlc must be <= 8");
    }
    advance_until(now_ns);

    ++accum_.enqueued_count;
    ++cob_counters_[frame.cob_id].enqueued_count;
    std::uniform_real_distribution<double> u01(0.0, 1.0);
    if (drop_all_ ||
        (cfg_.frame_drop_probability > 0.0 && u01(rng_) < cfg_.frame_drop_probability) ||
        tx_queue_.size() >= cfg_.max_tx_queue_frames) {
        ++accum_.dropped_count;
        ++cob_counters_[frame.cob_id].dropped_count;
        return false;
    }

    frame.seq = next_seq_++;
    frame.enqueue_time_ns = now_ns;
    tx_queue_.push_back(frame);
    accum_.max_queue_occupancy = std::max(accum_.max_queue_occupancy, tx_queue_.size());
    start_next_frame_if_idle(now_ns);
    return true;
}

void VirtualCanBus::start_next_frame_if_idle(core::SimTimeNs now_ns) {
    if (bus_busy_ || tx_queue_.empty()) {
        return;
    }
    auto best_it = std::min_element(tx_queue_.begin(),
                                    tx_queue_.end(),
                                    [](const CanFrame& a, const CanFrame& b) {
                                        return frame_higher_priority(a, b);
                                    });
    in_flight_ = *best_it;
    tx_queue_.erase(best_it);

    const core::SimTimeNs tx_ns = frame_duration_ns(in_flight_.dlc);
    in_flight_.start_tx_time_ns = now_ns;
    in_flight_.deliver_time_ns = now_ns + tx_ns;
    bus_busy_ = true;
}

std::vector<CanFrame> VirtualCanBus::advance_until(core::SimTimeNs target_ns) {
    if (target_ns < now_ns_) {
        throw std::invalid_argument("CAN target_ns cannot precede current bus clock");
    }
    std::vector<CanFrame> delivered;
    std::uniform_real_distribution<double> u01(0.0, 1.0);

    while (bus_busy_ && in_flight_.deliver_time_ns <= target_ns) {
        const core::SimTimeNs t_done = in_flight_.deliver_time_ns;
        const core::SimTimeNs tx_span = t_done - in_flight_.start_tx_time_ns;
        accum_.busy_time_ns += tx_span;
        cob_counters_[in_flight_.cob_id].busy_time_ns += tx_span;
        now_ns_ = t_done;
        bus_busy_ = false;

        // Check probabilistic transmission error requiring automatic CAN retransmission
        if (cfg_.frame_error_retry_probability > 0.0 &&
            u01(rng_) < cfg_.frame_error_retry_probability) {
            if (in_flight_.retransmission_count < cfg_.max_retransmissions) {
                ++in_flight_.retransmission_count;
                ++accum_.retransmission_count;
                ++cob_counters_[in_flight_.cob_id].retransmission_count;
                tx_queue_.push_back(in_flight_);
                accum_.max_queue_occupancy = std::max(accum_.max_queue_occupancy, tx_queue_.size());
            } else {
                ++accum_.dropped_count;
                ++cob_counters_[in_flight_.cob_id].dropped_count;
            }
        } else {
            ++accum_.delivered_count;
            ++cob_counters_[in_flight_.cob_id].delivered_count;
            delivered.push_back(in_flight_);
            delivered_history_.push_back(in_flight_);
        }
        start_next_frame_if_idle(now_ns_);
    }

    now_ns_ = target_ns;
    return delivered;
}

core::SimTimeNs VirtualCanBus::next_event_time_ns() const noexcept {
    return bus_busy_ ? in_flight_.deliver_time_ns : -1;
}

namespace {

void populate_latency_summary(CanBusStats& s,
                              const std::vector<double>& sorted_lats,
                              double sum,
                              core::SimTimeNs total_duration_ns) {
    if (total_duration_ns > 0) {
        s.bus_utilization =
            static_cast<double>(s.busy_time_ns) / static_cast<double>(total_duration_ns);
        s.throughput_fps = (static_cast<double>(s.delivered_count) * 1'000'000'000.0) /
                           static_cast<double>(total_duration_ns);
    }
    if (s.enqueued_count > 0U) {
        s.loss_ratio =
            static_cast<double>(s.dropped_count) / static_cast<double>(s.enqueued_count);
    }
    if (!sorted_lats.empty()) {
        s.mean_latency_ns = sum / static_cast<double>(sorted_lats.size());
        s.median_latency_ns = percentile_sorted(sorted_lats, 0.50);
        s.p95_latency_ns = percentile_sorted(sorted_lats, 0.95);
        s.p99_latency_ns = percentile_sorted(sorted_lats, 0.99);

        double sq_diff = 0.0;
        for (const double v : sorted_lats) {
            const double d = v - s.mean_latency_ns;
            sq_diff += d * d;
        }
        s.jitter_stddev_ns = std::sqrt(sq_diff / static_cast<double>(sorted_lats.size()));
    }
}

} // namespace

CanBusStats VirtualCanBus::compute_stats(core::SimTimeNs total_duration_ns) const {
    CanBusStats s = accum_;
    std::vector<double> lats;
    lats.reserve(delivered_history_.size());
    double sum = 0.0;
    for (const auto& f : delivered_history_) {
        const double lat = static_cast<double>(f.deliver_time_ns - f.enqueue_time_ns);
        lats.push_back(lat);
        sum += lat;
    }
    std::sort(lats.begin(), lats.end());
    populate_latency_summary(s, lats, sum, total_duration_ns);
    return s;
}

CanBusStats VirtualCanBus::compute_stats_for_cob(std::uint16_t cob_id,
                                                 core::SimTimeNs total_duration_ns) const {
    CanBusStats s;
    const auto it = cob_counters_.find(cob_id);
    if (it != cob_counters_.end()) {
        s.enqueued_count = it->second.enqueued_count;
        s.delivered_count = it->second.delivered_count;
        s.dropped_count = it->second.dropped_count;
        s.retransmission_count = it->second.retransmission_count;
        s.busy_time_ns = it->second.busy_time_ns;
    }
    std::vector<double> lats;
    double sum = 0.0;
    for (const auto& f : delivered_history_) {
        if (f.cob_id == cob_id) {
            const double lat = static_cast<double>(f.deliver_time_ns - f.enqueue_time_ns);
            lats.push_back(lat);
            sum += lat;
        }
    }
    std::sort(lats.begin(), lats.end());
    populate_latency_summary(s, lats, sum, total_duration_ns);
    return s;
}

} // namespace chronos::network
