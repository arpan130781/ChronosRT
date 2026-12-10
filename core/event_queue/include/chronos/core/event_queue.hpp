#ifndef CHRONOS_CORE_EVENT_QUEUE_HPP
#define CHRONOS_CORE_EVENT_QUEUE_HPP

#include "chronos/core/event.hpp"

#include <cstddef>
#include <optional>
#include <queue>
#include <unordered_set>
#include <vector>

namespace chronos::core {

/**
 * @brief Deterministic priority queue with O(1) lazy event cancellation and bounded capacity.
 */
class EventQueue {
  public:
    explicit EventQueue(std::size_t max_active_events = 1'000'000U);

    /// Schedule a new event and assign its unique EventId and monotonic SequenceId.
    EventId push(Event event);

    /// Cancel an active pending event by ID; returns false if already popped/cancelled/unknown.
    bool cancel(EventId event_id);

    /// Remove cancelled entries from the top and return true if no active events remain.
    [[nodiscard]] bool empty();

    /// Number of active (non-cancelled) queued events.
    [[nodiscard]] std::size_t active_size() const noexcept { return active_ids_.size(); }

    /// Total number of events popped as cancelled (diagnostic metric).
    [[nodiscard]] std::size_t cancelled_count() const noexcept { return cancelled_count_; }

    /// Timestamp of the next active event, or std::nullopt if empty.
    [[nodiscard]] std::optional<SimTimeNs> peek_next_time();

    /// Pop and return the highest-precedence active event; throws std::out_of_range if empty.
    Event pop_next();

    /// Clear all events and reset ID/sequence counters.
    void clear();

  private:
    void prune_top();
    void compact_if_needed();

    std::size_t max_active_events_;
    EventId next_event_id_ = 1U;
    SequenceId next_sequence_id_ = 1U;
    std::size_t cancelled_count_ = 0U;
    std::priority_queue<Event, std::vector<Event>, EventLater> heap_;
    std::unordered_set<EventId> active_ids_;
};

} // namespace chronos::core

#endif // CHRONOS_CORE_EVENT_QUEUE_HPP
