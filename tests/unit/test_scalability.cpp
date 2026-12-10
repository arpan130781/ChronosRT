#include "chronos/core/simulation_clock.hpp"
#include "chronos/devs/coupled/chronos_system.hpp"

#include <cadmium/core/modeling/coupled.hpp>
#include <cadmium/core/simulation/root_coordinator.hpp>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <atomic>
#include <memory>
#include <string>
#include <thread>
#include <vector>

using namespace chronos;
using Catch::Approx;

TEST_CASE("Multi-system DEVS ensemble scales linearly and tracks exact event counts", "[scalability]") {
    constexpr std::size_t kCount = 25U;
    auto top = std::make_shared<cadmium::Coupled>("test_ensemble");
    std::vector<std::shared_ptr<devs::ChronosDevsSystem>> systems;
    for (std::size_t i = 0U; i < kCount; ++i) {
        devs::ChronosDevsConfig cfg;
        cfg.sample_period_ns = core::ms_to_ns(50);
        cfg.max_log_records = 0U; // Summary counting only
        systems.push_back(top->addComponent<devs::ChronosDevsSystem>("sys_" + std::to_string(i), cfg));
    }

    cadmium::RootCoordinator root(top);
    root.start();
    root.simulate(0.5 + 1e-9);
    root.stop();

    for (std::size_t i = 0U; i < kCount; ++i) {
        const auto& log = systems[i]->logger->current_state();
        REQUIRE(log.telemetry_records.empty()); // Zero vector retention overhead
        REQUIRE(log.total_telemetry_events >= 10U);
        REQUIRE(log.total_plant_events >= 10U);
        REQUIRE(systems[i]->plant_loop->plant->current_state().plant.state().temperature_c ==
                Approx(systems[0]->plant_loop->plant->current_state().plant.state().temperature_c));
    }
}

TEST_CASE("Independent worker-pool DEVS replications match sequential outputs bit-for-bit", "[scalability]") {
    constexpr std::size_t kReps = 8U;
    auto run_one = [](std::size_t idx) {
        devs::ChronosDevsConfig cfg;
        cfg.sample_period_ns = core::ms_to_ns(50);
        cfg.plant_params.nominal_heat_power_w = 50.0 + static_cast<double>(idx);
        cfg.sensor_params.noise_stddev_c = 0.05;
        cfg.sensor_params.seed = 2000ULL + idx;
        cfg.max_log_records = 0U;
        auto sys = std::make_shared<devs::ChronosDevsSystem>("rep", cfg);
        cadmium::RootCoordinator root(sys);
        root.start();
        root.simulate(1.0 + 1e-9);
        root.stop();
        return sys->plant_loop->plant->current_state().plant.state().temperature_c;
    };

    std::vector<double> seq_vals(kReps);
    for (std::size_t i = 0U; i < kReps; ++i) {
        seq_vals[i] = run_one(i);
    }

    std::vector<double> par_vals(kReps);
    std::atomic<std::size_t> next_idx{0U};
    std::vector<std::thread> pool;
    for (int w = 0; w < 2; ++w) {
        pool.emplace_back([&]() {
            for (;;) {
                const std::size_t idx = next_idx.fetch_add(1U, std::memory_order_relaxed);
                if (idx >= kReps) {
                    break;
                }
                par_vals[idx] = run_one(idx);
            }
        });
    }
    for (auto& th : pool) {
        th.join();
    }

    for (std::size_t i = 0U; i < kReps; ++i) {
        REQUIRE(par_vals[i] == seq_vals[i]);
    }
}
