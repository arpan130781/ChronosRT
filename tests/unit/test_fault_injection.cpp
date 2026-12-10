#include "chronos/core/simulation_clock.hpp"
#include "chronos/devs/coupled/chronos_system.hpp"
#include "chronos/fault_injection/fault_framework.hpp"

#include <cadmium/core/simulation/root_coordinator.hpp>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <filesystem>

namespace fi = chronos::fault_injection;
namespace devs = chronos::devs;
namespace models = chronos::models;
namespace core = chronos::core;

TEST_CASE("FaultCampaignEngine validates duplicate IDs and negative timings", "[faults]") {
    fi::FaultCampaign camp;
    camp.experiment_id = "TEST";
    fi::FaultSpec f1;
    f1.id = 10U;
    f1.name = "f1";
    f1.activation_time_ns = core::seconds_to_ns(5.0);
    camp.faults.push_back(f1);
    camp.faults.push_back(f1); // Duplicate ID!

    REQUIRE_THROWS_AS(fi::FaultCampaignEngine::validate_campaign(camp), std::invalid_argument);

    camp.faults.pop_back();
    camp.faults[0].activation_time_ns = -100;
    REQUIRE_THROWS_AS(fi::FaultCampaignEngine::validate_campaign(camp), std::invalid_argument);
}

TEST_CASE("FaultCampaignEngine round-trips JSON config and compiles deterministic schedules", "[faults]") {
    fi::FaultCampaign camp;
    camp.experiment_id = "ROUNDTRIP";
    camp.duration_s = 25.0;

    fi::FaultSpec s1;
    s1.id = 1U;
    s1.name = "cpu_overload";
    s1.type = fi::FaultType::ProcessorOverload;
    s1.activation_time_ns = core::seconds_to_ns(4.0);
    s1.duration_ns = core::seconds_to_ns(3.0);
    s1.seed = 4242ULL;
    s1.expected.expected_state = models::SafetyState::FailSafe;
    s1.expected.expected_fault_mask = models::FaultFlagBit::kDeadlineMiss;
    camp.faults.push_back(s1);

    const std::filesystem::path tmp = std::filesystem::temp_directory_path() / "chronos_test_fi.json";
    fi::FaultCampaignEngine::save_to_json_file(camp, tmp);
    const auto loaded = fi::FaultCampaignEngine::load_from_json_file(tmp);
    std::filesystem::remove(tmp);

    REQUIRE(loaded.experiment_id == "ROUNDTRIP");
    REQUIRE(loaded.faults.size() == 1U);
    REQUIRE(loaded.faults[0].type == fi::FaultType::ProcessorOverload);

    const auto sched1 = fi::FaultCampaignEngine::compile_devs_schedule(loaded);
    const auto sched2 = fi::FaultCampaignEngine::compile_devs_schedule(loaded);
    REQUIRE(sched1.size() == sched2.size());
    REQUIRE(sched1.size() == 3U); // activate, restore, clear
    for (std::size_t i = 0U; i < sched1.size(); ++i) {
        REQUIRE(devs::FaultInjectorDevs::item_time_ns(sched1[i]) ==
                devs::FaultInjectorDevs::item_time_ns(sched2[i]));
    }
}

TEST_CASE("FaultCampaignEngine detects multi-fault timeline and recovery metrics cleanly", "[faults]") {
    fi::FaultCampaign camp;
    camp.experiment_id = "MULTI_UNIT";
    camp.duration_s = 12.0;
    camp.deadline_limit_s = 0.025;
    camp.watchdog_timeout_s = 0.250;

    fi::FaultSpec dl;
    dl.id = 101U;
    dl.name = "dl_miss";
    dl.type = fi::FaultType::ControllerDeadlineMiss;
    dl.activation_time_ns = core::seconds_to_ns(2.0);
    dl.duration_ns = core::seconds_to_ns(1.5);
    dl.expected.expected_state = models::SafetyState::FailSafe;
    dl.expected.expected_fault_mask = models::FaultFlagBit::kDeadlineMiss;
    dl.expected.max_detection_latency_ns = core::ms_to_ns(120);
    dl.expected.expect_recovery = true;

    fi::FaultSpec wdt;
    wdt.id = 102U;
    wdt.name = "wdt_halt";
    wdt.type = fi::FaultType::MissingHeartbeat;
    wdt.activation_time_ns = core::seconds_to_ns(2.5);
    wdt.duration_ns = core::seconds_to_ns(2.0);
    wdt.expected.expected_state = models::SafetyState::FailSafe;
    wdt.expected.expected_fault_mask = models::FaultFlagBit::kWdtTimeout;
    wdt.expected.max_detection_latency_ns = core::ms_to_ns(350);
    wdt.expected.expect_recovery = true;

    camp.faults = {dl, wdt};
    const auto cfg = fi::FaultCampaignEngine::build_devs_config(camp);
    auto sys = std::make_shared<devs::ChronosDevsSystem>("fi_test_sys", cfg);
    cadmium::RootCoordinator root(sys);
    root.start();
    root.simulate(camp.duration_s);
    root.stop();

    const auto timeline = fi::FaultCampaignEngine::analyze_timeline(
        camp,
        sys->logger->current_state().telemetry_records,
        sys->logger->current_state().plant_records);

    REQUIRE(timeline.size() == 2U);
    REQUIRE(timeline[0].expectation_met);
    REQUIRE(timeline[1].expectation_met);
    REQUIRE(timeline[0].recovered_s >= 4.5); // Could not recover until overlapping WDT fault resolved at 4.5s!
}
