#include "chronos/core/event_engine.hpp"

#include <algorithm>
#include <stdexcept>
#include <utility>

namespace chronos::core {

const char* to_string(TerminationReason reason) noexcept {
    switch (reason) {
    case TerminationReason::EmptyQueue:
        return "EMPTY_QUEUE";
    case TerminationReason::HorizonReached:
        return "HORIZON_REACHED";
    case TerminationReason::MaxEventsReached:
        return "MAX_EVENTS_REACHED";
    }
    return "UNKNOWN";
}

SimTimeNs EngineContext::now_ns() const noexcept {
    return engine_.now_ns();
}

double EngineContext::now_seconds() const noexcept {
    return ns_to_seconds(engine_.now_ns());
}

EventId EngineContext::schedule_at(SimTimeNs timestamp_ns,
                                   std::string target_model,
                                   std::string target_port,
                                   std::string event_type,
                                   EventPayload payload,
                                   std::int32_t priority,
                                   std::string source_model,
                                   std::string source_port) {
    return engine_.schedule_at(timestamp_ns,
                               std::move(target_model),
                               std::move(target_port),
                               std::move(event_type),
                               std::move(payload),
                               priority,
                               std::move(source_model),
                               std::move(source_port));
}

EventId EngineContext::schedule_after(SimTimeNs delay_ns,
                                      std::string target_model,
                                      std::string target_port,
                                      std::string event_type,
                                      EventPayload payload,
                                      std::int32_t priority,
                                      std::string source_model,
                                      std::string source_port) {
    return engine_.schedule_after(delay_ns,
                                  std::move(target_model),
                                  std::move(target_port),
                                  std::move(event_type),
                                  std::move(payload),
                                  priority,
                                  std::move(source_model),
                                  std::move(source_port));
}

std::vector<EventId> EngineContext::emit(const std::string& source_model,
                                         const std::string& source_port,
                                         const std::string& event_type,
                                         const EventPayload& payload,
                                         SimTimeNs delay_ns,
                                         std::int32_t priority) {
    return engine_.emit(source_model, source_port, event_type, payload, delay_ns, priority);
}

bool EngineContext::cancel(EventId event_id) {
    return engine_.cancel(event_id);
}

std::mt19937_64& EngineContext::rng() noexcept {
    return engine_.rng();
}

double EngineContext::sample_uniform(double min_val, double max_val) {
    if (min_val > max_val) {
        throw std::invalid_argument("sample_uniform requires min_val <= max_val");
    }
    std::uniform_real_distribution<double> dist(min_val, max_val);
    return dist(engine_.rng());
}

double EngineContext::sample_normal(double mean, double stddev) {
    if (stddev < 0.0) {
        throw std::invalid_argument("sample_normal requires non-negative stddev");
    }
    std::normal_distribution<double> dist(mean, stddev);
    return dist(engine_.rng());
}

EventEngine::EventEngine(EngineConfig config)
    : config_(config),
      clock_(0),
      queue_(config.max_queue_events),
      logger_(config.retain_trace_in_memory),
      rng_(config.seed) {
    if (config_.horizon_ns < 0) {
        throw InvalidTimestampException("EngineConfig.horizon_ns must be non-negative");
    }
    if (config_.max_zero_time_consecutive_events == 0U) {
        throw std::invalid_argument("max_zero_time_consecutive_events must be at least 1");
    }
}

void EventEngine::register_model(std::shared_ptr<SimModel> model) {
    if (!model) {
        throw std::invalid_argument("cannot register null SimModel");
    }
    if (model->id().empty()) {
        throw std::invalid_argument("SimModel ID must be non-empty");
    }
    if (models_.find(model->id()) != models_.end()) {
        throw std::invalid_argument("duplicate SimModel ID: " + model->id());
    }
    registration_order_.push_back(model->id());
    models_.emplace(model->id(), std::move(model));
}

void EventEngine::connect(const PortEndpoint& source, const PortEndpoint& target) {
    if (models_.find(source.model_id) == models_.end()) {
        throw std::invalid_argument("source model not registered: " + source.model_id);
    }
    if (models_.find(target.model_id) == models_.end()) {
        throw std::invalid_argument("target model not registered: " + target.model_id);
    }
    bus_.connect(source, target);
}

EventId EventEngine::schedule_at(SimTimeNs timestamp_ns,
                                 std::string target_model,
                                 std::string target_port,
                                 std::string event_type,
                                 EventPayload payload,
                                 std::int32_t priority,
                                 std::string source_model,
                                 std::string source_port) {
    if (timestamp_ns < 0) {
        throw InvalidTimestampException("cannot schedule event at negative timestamp");
    }
    if (timestamp_ns < clock_.now_ns()) {
        throw InvalidTimestampException("cannot schedule event in the past: target=" +
                                        std::to_string(timestamp_ns) +
                                        " < now=" + std::to_string(clock_.now_ns()));
    }
    if (models_.find(target_model) == models_.end()) {
        throw std::invalid_argument("cannot schedule event for unknown target model: " +
                                    target_model);
    }

    Event event;
    event.timestamp_ns = timestamp_ns;
    event.priority = priority;
    event.source_model = std::move(source_model);
    event.source_port = std::move(source_port);
    event.target_model = std::move(target_model);
    event.target_port = std::move(target_port);
    event.event_type = std::move(event_type);
    event.payload = std::move(payload);

    const EventId id = queue_.push(event);
    event.id = id;
    ++stats_.events_scheduled;
    stats_.max_queue_depth = std::max(stats_.max_queue_depth, queue_.active_size());
    if (config_.log_scheduled_events) {
        logger_.record(event, TraceDisposition::Scheduled);
    }
    return id;
}

EventId EventEngine::schedule_after(SimTimeNs delay_ns,
                                    std::string target_model,
                                    std::string target_port,
                                    std::string event_type,
                                    EventPayload payload,
                                    std::int32_t priority,
                                    std::string source_model,
                                    std::string source_port) {
    if (delay_ns < 0) {
        throw InvalidTimestampException("cannot schedule event with negative delay");
    }
    return schedule_at(clock_.now_ns() + delay_ns,
                       std::move(target_model),
                       std::move(target_port),
                       std::move(event_type),
                       std::move(payload),
                       priority,
                       std::move(source_model),
                       std::move(source_port));
}

std::vector<EventId> EventEngine::emit(const std::string& source_model,
                                       const std::string& source_port,
                                       const std::string& event_type,
                                       const EventPayload& payload,
                                       SimTimeNs delay_ns,
                                       std::int32_t priority) {
    if (delay_ns < 0) {
        throw InvalidTimestampException("cannot emit message with negative delay");
    }
    const auto& targets = bus_.targets_for(source_model, source_port);
    std::vector<EventId> ids;
    ids.reserve(targets.size());
    for (const auto& dest : targets) {
        ids.push_back(schedule_after(delay_ns,
                                     dest.model_id,
                                     dest.port_name,
                                     event_type,
                                     payload,
                                     priority,
                                     source_model,
                                     source_port));
    }
    return ids;
}

bool EventEngine::cancel(EventId event_id) {
    const bool cancelled = queue_.cancel(event_id);
    if (cancelled) {
        ++stats_.events_cancelled;
        if (config_.log_scheduled_events) {
            Event stub;
            stub.id = event_id;
            stub.timestamp_ns = clock_.now_ns();
            logger_.record(stub, TraceDisposition::Cancelled);
        }
    }
    return cancelled;
}

SimulationStats EventEngine::run() {
    return run_until(config_.horizon_ns);
}

SimulationStats EventEngine::run_until(SimTimeNs horizon_ns) {
    if (horizon_ns < 0) {
        throw InvalidTimestampException("simulation horizon must be non-negative");
    }

    clock_.reset(0);
    rng_.seed(config_.seed);
    if (!initialized_) {
        EngineContext ctx(*this);
        for (const auto& model_id : registration_order_) {
            models_.at(model_id)->initialize(ctx);
        }
        initialized_ = true;
    }

    EngineContext ctx(*this);
    SimTimeNs last_dispatch_time_ns = -1;
    std::size_t zero_time_streak = 0U;

    while (true) {
        const auto next_time = queue_.peek_next_time();
        if (!next_time.has_value()) {
            stats_.termination_reason = TerminationReason::EmptyQueue;
            break;
        }
        if (*next_time > horizon_ns) {
            clock_.advance_to(horizon_ns);
            stats_.termination_reason = TerminationReason::HorizonReached;
            break;
        }
        if (stats_.events_dispatched >= config_.max_total_events) {
            stats_.termination_reason = TerminationReason::MaxEventsReached;
            break;
        }

        const Event event = queue_.pop_next();
        clock_.advance_to(event.timestamp_ns);

        if (event.timestamp_ns == last_dispatch_time_ns) {
            ++zero_time_streak;
            if (zero_time_streak > config_.max_zero_time_consecutive_events) {
                logger_.record_custom(event.timestamp_ns,
                                      event.target_model,
                                      event.event_type,
                                      "zero-time event loop limit exceeded",
                                      TraceDisposition::AbortedZeno);
                throw ZeroTimeLoopException("Zeno zero-time loop detected at t=" +
                                            std::to_string(event.timestamp_ns) +
                                            " ns targeting model '" + event.target_model + "'");
            }
        } else {
            last_dispatch_time_ns = event.timestamp_ns;
            zero_time_streak = 1U;
        }

        const auto model_it = models_.find(event.target_model);
        if (model_it == models_.end()) {
            throw std::runtime_error("dispatched event targets missing model: " +
                                     event.target_model);
        }

        logger_.record(event, TraceDisposition::Dispatched);
        ++stats_.events_dispatched;
        model_it->second->on_event(event, ctx);
    }

    stats_.final_time_ns = clock_.now_ns();
    stats_.events_cancelled = queue_.cancelled_count();
    return stats_;
}

} // namespace chronos::core
