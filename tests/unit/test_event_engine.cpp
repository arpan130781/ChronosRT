#include "chronos/core/event_engine.hpp"

#include <catch2/catch_test_macros.hpp>

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

using chronos::core::EngineConfig;
using chronos::core::EngineContext;
using chronos::core::Event;
using chronos::core::EventEngine;
using chronos::core::EventId;
using chronos::core::InvalidTimestampException;
using chronos::core::ms_to_ns;
using chronos::core::PortEndpoint;
using chronos::core::SimModel;
using chronos::core::SimTimeNs;
using chronos::core::TerminationReason;
using chronos::core::ZeroTimeLoopException;

namespace {

struct RecordedEvent {
    SimTimeNs timestamp_ns = 0;
    std::string target;
    std::string event_type;
    std::string payload;
    std::int32_t priority = 0;
};

class RecordingModel final : public SimModel {
  public:
    explicit RecordingModel(std::string id) : SimModel(std::move(id)) {}

    void initialize(EngineContext&) override {}

    void on_event(const Event& event, EngineContext&) override {
        received.push_back(RecordedEvent{
            event.timestamp_ns,
            event.target_model,
            event.event_type,
            chronos::core::format_payload(event.payload),
            event.priority,
        });
    }

    std::vector<RecordedEvent> received;
};

class PingPongModel final : public SimModel {
  public:
    PingPongModel(std::string id, SimTimeNs hop_delay_ns, int max_hops)
        : SimModel(std::move(id)), hop_delay_ns_(hop_delay_ns), max_hops_(max_hops) {}

    void initialize(EngineContext& ctx) override {
        if (id() == "ping") {
            ctx.emit(id(), "out", "HOP", std::int64_t{1}, hop_delay_ns_);
        }
    }

    void on_event(const Event& event, EngineContext& ctx) override {
        const auto hop = std::get<std::int64_t>(event.payload);
        hops_seen.push_back({ctx.now_ns(), hop});
        if (hop < max_hops_) {
            ctx.emit(id(), "out", "HOP", hop + 1, hop_delay_ns_);
        }
    }

    std::vector<std::pair<SimTimeNs, std::int64_t>> hops_seen;

  private:
    SimTimeNs hop_delay_ns_;
    int max_hops_;
};

class ZenoModel final : public SimModel {
  public:
    explicit ZenoModel(std::string id) : SimModel(std::move(id)) {}
    void initialize(EngineContext& ctx) override {
        ctx.schedule_after(ms_to_ns(5), id(), "in", "ZERO_LOOP");
    }
    void on_event(const Event&, EngineContext& ctx) override {
        ctx.schedule_after(0, id(), "in", "ZERO_LOOP");
    }
};

class StochasticModel final : public SimModel {
  public:
    explicit StochasticModel(std::string id) : SimModel(std::move(id)) {}
    void initialize(EngineContext& ctx) override {
        ctx.schedule_after(ms_to_ns(1), id(), "in", "SAMPLE");
    }
    void on_event(const Event&, EngineContext& ctx) override {
        samples.push_back(ctx.sample_normal(25.0, 0.5));
        if (samples.size() < 5U) {
            const auto delay = static_cast<SimTimeNs>(ctx.sample_uniform(1000.0, 5000.0));
            ctx.schedule_after(delay, id(), "in", "SAMPLE");
        }
    }
    std::vector<double> samples;
};

} // namespace

TEST_CASE("EventEngine executes out-of-order scheduled events chronologically", "[des][chronology]") {
    EngineConfig cfg;
    cfg.horizon_ns = ms_to_ns(100);
    EventEngine engine(cfg);
    auto m = std::make_shared<RecordingModel>("m1");
    engine.register_model(m);

    engine.schedule_at(ms_to_ns(30), "m1", "in", "T30");
    engine.schedule_at(ms_to_ns(10), "m1", "in", "T10");
    engine.schedule_at(ms_to_ns(20), "m1", "in", "T20");

    const auto stats = engine.run();
    REQUIRE(stats.termination_reason == TerminationReason::EmptyQueue);
    REQUIRE(stats.events_dispatched == 3U);
    REQUIRE(m->received.size() == 3U);
    REQUIRE(m->received[0].event_type == "T10");
    REQUIRE(m->received[1].event_type == "T20");
    REQUIRE(m->received[2].event_type == "T30");
}

TEST_CASE("EventEngine applies deterministic priority and FIFO sequence tie-breaking", "[des][ordering]") {
    EngineConfig cfg;
    cfg.horizon_ns = ms_to_ns(50);
    EventEngine engine(cfg);
    auto m = std::make_shared<RecordingModel>("m1");
    engine.register_model(m);

    const SimTimeNs t = ms_to_ns(10);
    // Same timestamp: priority 5, priority 1 (first), priority 1 (second), priority -2
    engine.schedule_at(t, "m1", "in", "P5", std::monostate{}, 5);
    engine.schedule_at(t, "m1", "in", "P1_FIRST", std::monostate{}, 1);
    engine.schedule_at(t, "m1", "in", "P1_SECOND", std::monostate{}, 1);
    engine.schedule_at(t, "m1", "in", "P_NEG2", std::monostate{}, -2);

    engine.run();
    REQUIRE(m->received.size() == 4U);
    REQUIRE(m->received[0].event_type == "P_NEG2");
    REQUIRE(m->received[1].event_type == "P1_FIRST");
    REQUIRE(m->received[2].event_type == "P1_SECOND");
    REQUIRE(m->received[3].event_type == "P5");
}

TEST_CASE("EventEngine supports event cancellation and ignores double/invalid cancels", "[des][cancel]") {
    EngineConfig cfg;
    cfg.horizon_ns = ms_to_ns(50);
    EventEngine engine(cfg);
    auto m = std::make_shared<RecordingModel>("m1");
    engine.register_model(m);

    const EventId id1 = engine.schedule_at(ms_to_ns(5), "m1", "in", "KEEP_1");
    const EventId id2 = engine.schedule_at(ms_to_ns(10), "m1", "in", "DROP_2");
    const EventId id3 = engine.schedule_at(ms_to_ns(15), "m1", "in", "KEEP_3");

    REQUIRE(engine.cancel(id2));
    REQUIRE_FALSE(engine.cancel(id2)); // Already cancelled
    REQUIRE_FALSE(engine.cancel(999999ULL)); // Unknown

    const auto stats = engine.run();
    REQUIRE(stats.events_dispatched == 2U);
    REQUIRE(stats.events_cancelled == 1U);
    REQUIRE(m->received[0].event_type == "KEEP_1");
    REQUIRE(m->received[1].event_type == "KEEP_3");
    REQUIRE_FALSE(engine.cancel(id1)); // Already dispatched
    REQUIRE_FALSE(engine.cancel(id3));
}

TEST_CASE("EventEngine handles empty queue and horizon termination cleanly", "[des][termination]") {
    EngineConfig cfg;
    cfg.horizon_ns = ms_to_ns(20);
    EventEngine empty_engine(cfg);
    const auto empty_stats = empty_engine.run();
    REQUIRE(empty_stats.termination_reason == TerminationReason::EmptyQueue);
    REQUIRE(empty_stats.events_dispatched == 0U);
    REQUIRE(empty_stats.final_time_ns == 0);

    EventEngine horizon_engine(cfg);
    auto m = std::make_shared<RecordingModel>("m1");
    horizon_engine.register_model(m);
    horizon_engine.schedule_at(ms_to_ns(10), "m1", "in", "BEFORE");
    horizon_engine.schedule_at(ms_to_ns(20), "m1", "in", "AT_HORIZON");
    horizon_engine.schedule_at(ms_to_ns(25), "m1", "in", "PAST_HORIZON");

    const auto h_stats = horizon_engine.run();
    REQUIRE(h_stats.termination_reason == TerminationReason::HorizonReached);
    REQUIRE(h_stats.final_time_ns == ms_to_ns(20));
    REQUIRE(m->received.size() == 2U);
    REQUIRE(m->received[0].event_type == "BEFORE");
    REQUIRE(m->received[1].event_type == "AT_HORIZON");
}

TEST_CASE("EventEngine routes dynamic events across MessageBus deterministically", "[des][routing]") {
    EngineConfig cfg;
    cfg.horizon_ns = ms_to_ns(100);
    EventEngine engine(cfg);
    auto ping = std::make_shared<PingPongModel>("ping", ms_to_ns(5), 4);
    auto pong = std::make_shared<PingPongModel>("pong", ms_to_ns(5), 4);
    engine.register_model(ping);
    engine.register_model(pong);
    engine.connect(PortEndpoint{"ping", "out"}, PortEndpoint{"pong", "in"});
    engine.connect(PortEndpoint{"pong", "out"}, PortEndpoint{"ping", "in"});

    const auto stats = engine.run();
    REQUIRE(stats.events_dispatched == 4U);
    REQUIRE(pong->hops_seen == std::vector<std::pair<SimTimeNs, std::int64_t>>{
                                   {ms_to_ns(5), 1}, {ms_to_ns(15), 3}});
    REQUIRE(ping->hops_seen == std::vector<std::pair<SimTimeNs, std::int64_t>>{
                                   {ms_to_ns(10), 2}, {ms_to_ns(20), 4}});
}

TEST_CASE("EventEngine repeated runs with identical seed are bit-for-bit identical", "[des][determinism]") {
    auto run_with_seed = [](std::uint64_t seed) {
        EngineConfig cfg;
        cfg.seed = seed;
        cfg.horizon_ns = ms_to_ns(50);
        EventEngine engine(cfg);
        auto m = std::make_shared<StochasticModel>("stoch");
        engine.register_model(m);
        engine.run();
        return std::make_pair(m->samples, engine.logger().entries().size());
    };

    const auto [s1, n1] = run_with_seed(1337ULL);
    const auto [s2, n2] = run_with_seed(1337ULL);
    const auto [s3, n3] = run_with_seed(42ULL);

    REQUIRE(n1 == n2);
    REQUIRE(s1 == s2);
    REQUIRE(s1 != s3);
}

TEST_CASE("EventEngine rejects invalid timestamps and protects against Zeno loops", "[des][safety]") {
    EngineConfig cfg;
    cfg.horizon_ns = ms_to_ns(50);
    cfg.max_zero_time_consecutive_events = 25U;
    EventEngine engine(cfg);
    auto m = std::make_shared<RecordingModel>("m1");
    engine.register_model(m);

    REQUIRE_THROWS_AS(engine.schedule_at(-1, "m1", "in", "NEG"), InvalidTimestampException);
    REQUIRE_THROWS_AS(engine.schedule_after(-5, "m1", "in", "NEG_DELAY"), InvalidTimestampException);
    REQUIRE_THROWS_AS(engine.run_until(-10), InvalidTimestampException);

    // Past scheduling test during callback
    struct PastScheduler : SimModel {
        explicit PastScheduler(std::string id) : SimModel(std::move(id)) {}
        void initialize(EngineContext& ctx) override {
            ctx.schedule_at(ms_to_ns(10), id(), "in", "STEP");
        }
        void on_event(const Event&, EngineContext& ctx) override {
            ctx.schedule_at(ms_to_ns(5), id(), "in", "PAST");
        }
    };
    EventEngine past_engine(cfg);
    past_engine.register_model(std::make_shared<PastScheduler>("bad"));
    REQUIRE_THROWS_AS(past_engine.run(), InvalidTimestampException);

    // Zeno zero-time loop test
    EventEngine zeno_engine(cfg);
    zeno_engine.register_model(std::make_shared<ZenoModel>("zeno"));
    REQUIRE_THROWS_AS(zeno_engine.run(), ZeroTimeLoopException);
}

TEST_CASE("EventQueue enforces configured capacity bound", "[des][capacity]") {
    EngineConfig cfg;
    cfg.max_queue_events = 3U;
    EventEngine engine(cfg);
    auto m = std::make_shared<RecordingModel>("m1");
    engine.register_model(m);

    engine.schedule_at(ms_to_ns(1), "m1", "in", "E1");
    engine.schedule_at(ms_to_ns(2), "m1", "in", "E2");
    engine.schedule_at(ms_to_ns(3), "m1", "in", "E3");
    REQUIRE_THROWS_AS(engine.schedule_at(ms_to_ns(4), "m1", "in", "E4"), std::length_error);
}
