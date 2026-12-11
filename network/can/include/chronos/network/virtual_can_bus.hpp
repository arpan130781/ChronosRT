#ifndef CHRONOS_NETWORK_VIRTUAL_CAN_BUS_HPP
#define CHRONOS_NETWORK_VIRTUAL_CAN_BUS_HPP

#include "chronos/core/simulation_clock.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <random>
#include <unordered_map>
#include <vector>

namespace chronos::network {

enum class BitStuffingModel : std::uint8_t {
    NominalZeroStuffing = 0U, ///< 47 + 8*DLC base bits (+ 3 IFS already in 47)
    WorstCaseIso11898 = 1U,   ///< Davis et al. (2007): 47 + 8*DLC + floor((34 + 8*DLC - 1)/4)
    ExpectedAverage = 2U      ///< Configurable fractional stuffing factor (e.g. 1.05)
};

struct CanBusConfig {
    std::uint32_t bitrate_bps = 500'000U;
    BitStuffingModel stuffing_model = BitStuffingModel::WorstCaseIso11898;
    double average_stuffing_factor = 1.05;
    double frame_drop_probability = 0.0;
    double frame_error_retry_probability = 0.0;
    std::uint32_t max_retransmissions = 3U;
    std::size_t max_tx_queue_frames = 1024U;
    std::uint64_t seed = 5555ULL;
};

struct CanFrame {
    std::uint16_t cob_id = 0x100U; ///< Standard 11-bit identifier (0..2047, lower = higher prio)
    std::uint8_t dlc = 8U;         ///< Payload length 0..8 bytes
    std::array<std::uint8_t, 8> data{};
    std::uint64_t seq = 0U;
    core::SimTimeNs enqueue_time_ns = 0;
    core::SimTimeNs start_tx_time_ns = 0;
    core::SimTimeNs deliver_time_ns = 0;
    std::uint32_t retransmission_count = 0U;
};

struct CanFlowSpec {
    std::uint16_t cob_id = 0x100U;
    std::uint8_t dlc = 8U;
    core::SimTimeNs period_ns = 0;
    core::SimTimeNs deadline_ns = 0;
    core::SimTimeNs jitter_ns = 0;
};

struct CanFlowWcrt {
    std::uint16_t cob_id = 0x100U;
    core::SimTimeNs tx_duration_ns = 0;
    core::SimTimeNs worst_case_response_ns = 0;
    bool schedulable = false;
};

struct CanBusStats {
    std::uint64_t enqueued_count = 0U;
    std::uint64_t delivered_count = 0U;
    std::uint64_t dropped_count = 0U;
    std::uint64_t retransmission_count = 0U;
    std::size_t max_queue_occupancy = 0U;
    core::SimTimeNs busy_time_ns = 0;
    double bus_utilization = 0.0;
    double loss_ratio = 0.0;
    double mean_latency_ns = 0.0;
    double median_latency_ns = 0.0;
    double p95_latency_ns = 0.0;
    double p99_latency_ns = 0.0;
    double jitter_stddev_ns = 0.0;
    double throughput_fps = 0.0;
};

/**
 * @brief Message-level non-preemptive priority-arbitrated Virtual CAN Bus model.
 */
class VirtualCanBus {
  public:
    explicit VirtualCanBus(CanBusConfig cfg = CanBusConfig{});

    static void validate_config(const CanBusConfig& cfg);

    /// Compute frame bit count and transmission duration [ns] for a standard 11-bit CAN frame.
    [[nodiscard]] core::SimTimeNs frame_duration_ns(std::uint8_t dlc) const;

    /// Compute Davis et al. (2007) exact worst-case CAN response time bounds for periodic flows.
    [[nodiscard]] static std::vector<CanFlowWcrt> analyze_davis_wcrt(
        const std::vector<CanFlowSpec>& flows,
        const CanBusConfig& cfg);

    void reset();

    /// Enqueue a CAN frame at now_ns; returns false if dropped by queue full or loss injection.
    bool enqueue(CanFrame frame, core::SimTimeNs now_ns);

    /// Advance bus simulation up to target_ns, returning frames delivered during (last, target_ns].
    std::vector<CanFrame> advance_until(core::SimTimeNs target_ns);

    /// Next internal event timestamp (frame completion), or -1 if bus is idle.
    [[nodiscard]] core::SimTimeNs next_event_time_ns() const noexcept;

    [[nodiscard]] CanBusStats compute_stats(core::SimTimeNs total_duration_ns) const;
    [[nodiscard]] CanBusStats compute_stats_for_cob(std::uint16_t cob_id,
                                                    core::SimTimeNs total_duration_ns) const;
    [[nodiscard]] const CanBusStats& accum_stats() const noexcept { return accum_; }
    [[nodiscard]] const std::vector<CanFrame>& delivered_history() const noexcept {
        return delivered_history_;
    }
    [[nodiscard]] std::size_t queue_size() const noexcept { return tx_queue_.size(); }
    [[nodiscard]] bool bus_busy() const noexcept { return bus_busy_; }
    [[nodiscard]] std::uint64_t last_assigned_seq() const noexcept {
        return next_seq_ > 1U ? (next_seq_ - 1U) : 0U;
    }

    void set_drop_probability(double p);
    void set_drop_all(bool drop_all) noexcept { drop_all_ = drop_all; }

  private:
    struct CobCounters {
        std::uint64_t enqueued_count = 0U;
        std::uint64_t delivered_count = 0U;
        std::uint64_t dropped_count = 0U;
        std::uint64_t retransmission_count = 0U;
        core::SimTimeNs busy_time_ns = 0;
    };

    void start_next_frame_if_idle(core::SimTimeNs now_ns);

    CanBusConfig cfg_;
    std::mt19937_64 rng_;
    core::SimTimeNs now_ns_ = 0;
    std::uint64_t next_seq_ = 1U;
    bool bus_busy_ = false;
    bool drop_all_ = false;
    CanFrame in_flight_{};
    std::vector<CanFrame> tx_queue_;
    std::vector<CanFrame> delivered_history_;
    std::unordered_map<std::uint16_t, CobCounters> cob_counters_;
    CanBusStats accum_;
};

} // namespace chronos::network

#endif // CHRONOS_NETWORK_VIRTUAL_CAN_BUS_HPP
