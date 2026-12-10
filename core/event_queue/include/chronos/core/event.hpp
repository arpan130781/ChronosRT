#ifndef CHRONOS_CORE_EVENT_HPP
#define CHRONOS_CORE_EVENT_HPP

#include "chronos/core/simulation_clock.hpp"

#include <cstdint>
#include <string>
#include <variant>

namespace chronos::core {

using EventId = std::uint64_t;
using SequenceId = std::uint64_t;
using EventPayload = std::variant<std::monostate, double, std::int64_t, bool, std::string>;

/// Convert an EventPayload to a human-readable, deterministic string representation.
[[nodiscard]] std::string format_payload(const EventPayload& payload);

/**
 * @brief Timestamped discrete event with deterministic tie-breaking fields.
 *
 * Ordering rule (strict total order):
 *   1. Earlier timestamp_ns executes first.
 *   2. Lower integer priority executes first (e.g., priority 0 before priority 10).
 *   3. Lower sequence_id (earlier scheduled) executes first (FIFO tie-break).
 */
struct Event {
    EventId id = 0;
    SimTimeNs timestamp_ns = 0;
    std::int32_t priority = 0;
    SequenceId sequence_id = 0;
    std::string source_model;
    std::string source_port;
    std::string target_model;
    std::string target_port;
    std::string event_type;
    EventPayload payload;
};

/**
 * @brief Min-heap comparator returning true if lhs has strictly LOWER precedence than rhs.
 */
struct EventLater {
    [[nodiscard]] bool operator()(const Event& lhs, const Event& rhs) const noexcept {
        if (lhs.timestamp_ns != rhs.timestamp_ns) {
            return lhs.timestamp_ns > rhs.timestamp_ns;
        }
        if (lhs.priority != rhs.priority) {
            return lhs.priority > rhs.priority;
        }
        return lhs.sequence_id > rhs.sequence_id;
    }
};

} // namespace chronos::core

#endif // CHRONOS_CORE_EVENT_HPP
