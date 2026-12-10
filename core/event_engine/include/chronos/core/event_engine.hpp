#ifndef CHRONOS_CORE_EVENT_ENGINE_HPP
#define CHRONOS_CORE_EVENT_ENGINE_HPP

#include "chronos/core/event_logger.hpp"
#include "chronos/core/event_queue.hpp"
#include "chronos/core/message_bus.hpp"
#include "chronos/core/simulation_clock.hpp"

#include <cstddef>
#include <cstdint>
#include <memory>
#include <random>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

namespace chronos::core {

/**
 * @brief Exception thrown when consecutive zero-time events exceed the Zeno guard limit.
 */
class ZeroTimeLoopException : public std::runtime_error {
  public:
    using std::runtime_error::runtime_error;
};

enum class TerminationReason {
    EmptyQueue,
    HorizonReached,
    MaxEventsReached
};

[[nodiscard]] const char* to_string(TerminationReason reason) noexcept;

struct EngineConfig {
    std::uint64_t seed = 42ULL;
    SimTimeNs horizon_ns = ms_to_ns(10'000);
    std::size_t max_zero_time_consecutive_events = 10'000U;
    std::size_t max_queue_events = 1'000'000U;
    std::size_t max_total_events = 10'000'000U;
    bool log_scheduled_events = false;
    bool retain_trace_in_memory = true;
};

struct SimulationStats {
    std::size_t events_scheduled = 0U;
    std::size_t events_dispatched = 0U;
    std::size_t events_cancelled = 0U;
    std::size_t max_queue_depth = 0U;
    SimTimeNs final_time_ns = 0;
    TerminationReason termination_reason = TerminationReason::EmptyQueue;
};

class EventEngine;

/**
 * @brief Restricted simulation context passed to models during initialization and event callbacks.
 */
class EngineContext {
  public:
    explicit EngineContext(EventEngine& engine) noexcept : engine_(engine) {}

    [[nodiscard]] SimTimeNs now_ns() const noexcept;
    [[nodiscard]] double now_seconds() const noexcept;

    EventId schedule_at(SimTimeNs timestamp_ns,
                        std::string target_model,
                        std::string target_port,
                        std::string event_type,
                        EventPayload payload = std::monostate{},
                        std::int32_t priority = 0,
                        std::string source_model = "",
                        std::string source_port = "");

    EventId schedule_after(SimTimeNs delay_ns,
                           std::string target_model,
                           std::string target_port,
                           std::string event_type,
                           EventPayload payload = std::monostate{},
                           std::int32_t priority = 0,
                           std::string source_model = "",
                           std::string source_port = "");

    /// Route an event from (source_model, source_port) to all connected MessageBus targets.
    std::vector<EventId> emit(const std::string& source_model,
                              const std::string& source_port,
                              const std::string& event_type,
                              const EventPayload& payload = std::monostate{},
                              SimTimeNs delay_ns = 0,
                              std::int32_t priority = 0);

    bool cancel(EventId event_id);

    [[nodiscard]] std::mt19937_64& rng() noexcept;
    [[nodiscard]] double sample_uniform(double min_val, double max_val);
    [[nodiscard]] double sample_normal(double mean, double stddev);

  private:
    EventEngine& engine_;
};

/**
 * @brief Interface implemented by discrete-event models hosted in the educational DES engine.
 */
class SimModel {
  public:
    explicit SimModel(std::string id) : id_(std::move(id)) {}
    virtual ~SimModel() = default;

    [[nodiscard]] const std::string& id() const noexcept { return id_; }

    /// Called once at t = 0 before event processing begins.
    virtual void initialize(EngineContext& ctx) = 0;

    /// Called when an event targeting this model is dispatched at ctx.now_ns().
    virtual void on_event(const Event& event, EngineContext& ctx) = 0;

  private:
    std::string id_;
};

/**
 * @brief Pedagogical single-threaded discrete-event simulation kernel (Module A).
 *
 * Distinct from Cadmium v2: used to teach and test core DES mechanics (priority-queue event
 * ordering, lazy cancellation, message routing, reproducible PRNG, and Zeno-loop protection).
 */
class EventEngine {
  public:
    explicit EventEngine(EngineConfig config = EngineConfig{});

    /// Register a model; throws if ID is empty or already registered.
    void register_model(std::shared_ptr<SimModel> model);

    /// Connect two model ports on the internal MessageBus.
    void connect(const PortEndpoint& source, const PortEndpoint& target);

    /// Schedule an external initial event prior to or during execution.
    EventId schedule_at(SimTimeNs timestamp_ns,
                        std::string target_model,
                        std::string target_port,
                        std::string event_type,
                        EventPayload payload = std::monostate{},
                        std::int32_t priority = 0,
                        std::string source_model = "",
                        std::string source_port = "");

    EventId schedule_after(SimTimeNs delay_ns,
                           std::string target_model,
                           std::string target_port,
                           std::string event_type,
                           EventPayload payload = std::monostate{},
                           std::int32_t priority = 0,
                           std::string source_model = "",
                           std::string source_port = "");

    std::vector<EventId> emit(const std::string& source_model,
                              const std::string& source_port,
                              const std::string& event_type,
                              const EventPayload& payload = std::monostate{},
                              SimTimeNs delay_ns = 0,
                              std::int32_t priority = 0);

    bool cancel(EventId event_id);

    /// Reset clock, queue, RNG, and logger, then initialize all models and run until horizon_ns.
    SimulationStats run();

    /// Override horizon for this run.
    SimulationStats run_until(SimTimeNs horizon_ns);

    [[nodiscard]] SimTimeNs now_ns() const noexcept { return clock_.now_ns(); }
    [[nodiscard]] std::mt19937_64& rng() noexcept { return rng_; }
    [[nodiscard]] const EngineConfig& config() const noexcept { return config_; }
    [[nodiscard]] EventLogger& logger() noexcept { return logger_; }
    [[nodiscard]] const EventLogger& logger() const noexcept { return logger_; }
    [[nodiscard]] const SimulationStats& stats() const noexcept { return stats_; }

  private:
    friend class EngineContext;

    EngineConfig config_;
    SimulationClock clock_;
    EventQueue queue_;
    MessageBus bus_;
    EventLogger logger_;
    std::mt19937_64 rng_;
    std::unordered_map<std::string, std::shared_ptr<SimModel>> models_;
    std::vector<std::string> registration_order_;
    SimulationStats stats_;
    bool initialized_ = false;
};

} // namespace chronos::core

#endif // CHRONOS_CORE_EVENT_ENGINE_HPP
