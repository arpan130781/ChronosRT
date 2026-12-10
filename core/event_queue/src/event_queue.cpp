#include "chronos/core/event_queue.hpp"

#include <sstream>
#include <stdexcept>
#include <utility>

namespace chronos::core {

std::string format_payload(const EventPayload& payload) {
    struct Visitor {
        std::string operator()(std::monostate) const { return ""; }
        std::string operator()(double v) const {
            std::ostringstream oss;
            oss << v;
            return oss.str();
        }
        std::string operator()(std::int64_t v) const { return std::to_string(v); }
        std::string operator()(bool v) const { return v ? "true" : "false"; }
        std::string operator()(const std::string& v) const { return v; }
    };
    return std::visit(Visitor{}, payload);
}

EventQueue::EventQueue(std::size_t max_active_events) : max_active_events_(max_active_events) {
    if (max_active_events_ == 0U) {
        throw std::invalid_argument("max_active_events must be at least 1");
    }
}

EventId EventQueue::push(Event event) {
    if (event.timestamp_ns < 0) {
        throw InvalidTimestampException("cannot enqueue event with negative timestamp");
    }
    if (active_ids_.size() >= max_active_events_) {
        throw std::length_error("EventQueue active capacity limit exceeded");
    }

    event.id = next_event_id_++;
    event.sequence_id = next_sequence_id_++;
    active_ids_.insert(event.id);
    heap_.push(std::move(event));
    return event.id;
}

bool EventQueue::cancel(EventId event_id) {
    const auto it = active_ids_.find(event_id);
    if (it == active_ids_.end()) {
        return false;
    }
    active_ids_.erase(it);
    ++cancelled_count_;
    compact_if_needed();
    return true;
}

void EventQueue::prune_top() {
    while (!heap_.empty() && active_ids_.find(heap_.top().id) == active_ids_.end()) {
        heap_.pop();
    }
}

void EventQueue::compact_if_needed() {
    // Reclaim stale cancelled nodes only when dead entries dominate a nontrivial heap.
    if (heap_.size() > 1024U && heap_.size() > 2U * active_ids_.size()) {
        std::vector<Event> live;
        live.reserve(active_ids_.size());
        while (!heap_.empty()) {
            if (active_ids_.find(heap_.top().id) != active_ids_.end()) {
                live.push_back(heap_.top());
            }
            heap_.pop();
        }
        heap_ = std::priority_queue<Event, std::vector<Event>, EventLater>(EventLater{},
                                                                           std::move(live));
    }
}

bool EventQueue::empty() {
    prune_top();
    return heap_.empty();
}

std::optional<SimTimeNs> EventQueue::peek_next_time() {
    prune_top();
    if (heap_.empty()) {
        return std::nullopt;
    }
    return heap_.top().timestamp_ns;
}

Event EventQueue::pop_next() {
    prune_top();
    if (heap_.empty()) {
        throw std::out_of_range("cannot pop from an empty EventQueue");
    }
    Event next = heap_.top();
    heap_.pop();
    active_ids_.erase(next.id);
    return next;
}

void EventQueue::clear() {
    while (!heap_.empty()) {
        heap_.pop();
    }
    active_ids_.clear();
    next_event_id_ = 1U;
    next_sequence_id_ = 1U;
    cancelled_count_ = 0U;
}

} // namespace chronos::core
