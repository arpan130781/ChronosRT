#include "chronos/devs/coupled/chronos_system.hpp"

#include <cadmium/core/simulation/parallel_root_coordinator.hpp>
#include <cadmium/core/simulation/root_coordinator.hpp>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <memory>
#include <vector>

using Catch::Approx;
using namespace chronos::core;
using namespace chronos::devs;
using namespace chronos::models;

namespace {

ChronosDevsConfig make_baseline_devs_config() {
    ChronosDevsConfig cfg;
    cfg.sample_period_ns = ms_to_ns(50);
    cfg.sensor_params.sampling_period_s = 0.05;
    cfg.sensor_params.noise_stddev_c = 0.0;
    cfg.sensor_params.quantization_step_c = 0.0;

    const auto [kp, ki] = PIController::tune_pole_placement(100.0, 50.0, 0.85, 0.08);
    cfg.controller_config.mode = ControllerMode::PI;
    cfg.controller_config.pi_params.setpoint_c = 35.0;
    cfg.controller_config.pi_params.kp = kp;
    cfg.controller_config.pi_params.ki = ki;
    cfg.controller_config.pi_params.sample_time_s = 0.05;
    cfg.safety_config.watchdog_timeout_s = 0.250;
    cfg.safety_config.deadline_limit_s = 0.050;
    return cfg;
}

} // namespace

TEST_CASE("Cadmium DEVS closed-loop matches Phase 2 direct reference to machine precision", "[devs][equivalence]") {
    const auto cfg = make_baseline_devs_config();
    auto sys = std::make_shared<ChronosDevsSystem>("chronos", cfg);
    auto logger = sys->logger;

    cadmium::RootCoordinator root(sys);
    root.start();
    root.simulate(400.0 + 1e-9);
    root.stop();

    // Direct Phase 2 loop reference
    ThermalPlant plant(cfg.plant_params);
    TemperatureSensor sensor(cfg.sensor_params);
    PIController pi(cfg.controller_config.pi_params);
    CoolingActuator act(cfg.actuator_params);

    const auto& devs_plant = logger->current_state().plant_records;
    REQUIRE(devs_plant.size() == 8001U);

    double max_temp_diff = 0.0;
    for (std::size_t k = 0; k <= 8000U; ++k) {
        const double t = static_cast<double>(k) * 0.05;
        max_temp_diff = std::max(max_temp_diff,
                                 std::abs(devs_plant[k].temperature_c - plant.state().temperature_c));
        const auto r = sensor.sample(t, plant.state().temperature_c);
        const auto dec = pi.update(t, r);
        const auto act_st = act.apply(dec.duty_command, false, 0.05);
        if (k < 8000U) {
            plant.step(0.05, ThermalInputs{25.0, 60.0, act_st.effective_duty}, IntegrationMethod::ExactAnalytical);
        }
    }

    REQUIRE(max_temp_diff < 1e-11);
    REQUIRE(devs_plant.back().temperature_c == Approx(35.0).margin(1e-4));
}

TEST_CASE("Cadmium DEVS hierarchical, flattened, and OpenMP parallel coordinators agree", "[devs][parallel]") {
    const auto cfg = make_baseline_devs_config();

    auto run_mode = [&](bool flatten, bool parallel) {
        auto sys = std::make_shared<ChronosDevsSystem>("chronos", cfg);
        auto logger = sys->logger;
        if (parallel) {
            cadmium::ParallelRootCoordinator root(sys);
            root.start();
            root.simulate(100.0 + 1e-9, 2U);
            root.stop();
        } else {
            if (flatten) {
                sys->flatten();
            }
            cadmium::RootCoordinator root(sys);
            root.start();
            root.simulate(100.0 + 1e-9);
            root.stop();
        }
        return logger->current_state().plant_records;
    };

    const auto hier = run_mode(false, false);
    const auto flat = run_mode(true, false);
    const auto omp = run_mode(true, true);

    REQUIRE(hier.size() == flat.size());
    REQUIRE(hier.size() == omp.size());
    REQUIRE(hier.back().temperature_c == Approx(flat.back().temperature_c).margin(1e-12));
    REQUIRE(hier.back().temperature_c == Approx(omp.back().temperature_c).margin(1e-12));
}

TEST_CASE("Cadmium DEVS simulation with stochastic noise, jitter, and packet drops is deterministic", "[devs][determinism]") {
    auto cfg = make_baseline_devs_config();
    cfg.sensor_params.noise_stddev_c = 0.25;
    cfg.sensor_params.seed = 4242ULL;
    cfg.network_config.base_delay_ns = ms_to_ns(5);
    cfg.network_config.max_jitter_ns = ms_to_ns(4);
    cfg.network_config.drop_probability = 0.1;
    cfg.network_config.seed = 9001ULL;

    auto run_once = [](const ChronosDevsConfig& c) {
        auto sys = std::make_shared<ChronosDevsSystem>("chronos", c);
        auto logger = sys->logger;
        cadmium::RootCoordinator root(sys);
        root.start();
        root.simulate(50.0 + 1e-9);
        root.stop();
        return logger->current_state().plant_records;
    };

    const auto r1 = run_once(cfg);
    const auto r2 = run_once(cfg);
    REQUIRE(r1.size() == r2.size());
    for (std::size_t i = 0; i < r1.size(); ++i) {
        REQUIRE(r1[i].time_ns == r2[i].time_ns);
        REQUIRE(r1[i].temperature_c == r2[i].temperature_c);
    }
}

TEST_CASE("ThermalPlantDevs handles confluent simultaneous internal and external events accurately", "[devs][confluent]") {
    // Schedule disturbance & actuator step at the exact internal report boundary t = 50 ms
    auto cfg = make_baseline_devs_config();
    cfg.faults.push_back(ScheduledFaultItem{
        {},
        ThermalDisturbanceMsg{ms_to_ns(50), true, 120.0, false, 25.0},
        true,
    });

    auto sys = std::make_shared<ChronosDevsSystem>("chronos", cfg);
    auto logger = sys->logger;
    cadmium::RootCoordinator root(sys);
    root.start();
    root.simulate(0.100 + 1e-9);
    root.stop();

    const auto& recs = logger->current_state().plant_records;
    REQUIRE(recs.size() == 3U);
    REQUIRE(recs[0].time_ns == 0);
    REQUIRE(recs[1].time_ns == ms_to_ns(50));
    // At t = 50 ms, heat power was still 60 W during [0, 50 ms]
    REQUIRE(recs[1].heat_power_w == Approx(60.0));
    REQUIRE(recs[2].time_ns == ms_to_ns(100));
    // During [50 ms, 100 ms], confluent transition applied P_heat = 120 W
    REQUIRE(recs[2].heat_power_w == Approx(120.0));
}

TEST_CASE("Cadmium DEVS FaultInjector triggers SafetySupervisor FailSafe override and recovery", "[devs][faults]") {
    auto cfg = make_baseline_devs_config();
    // Disconnect sensor at t = 100 s, restore at t = 110 s, clear faults at t = 111 s
    cfg.faults.push_back(ScheduledFaultItem{
        FaultCommandMsg{seconds_to_ns(100.0), 1U, FaultTarget::Sensor, FaultAction::SensorDisconnect, 0.0},
        {},
        false,
    });
    cfg.faults.push_back(ScheduledFaultItem{
        FaultCommandMsg{seconds_to_ns(110.0), 2U, FaultTarget::Sensor, FaultAction::SensorHealthy, 0.0},
        {},
        false,
    });
    cfg.experiment_commands.push_back(
        ExperimentCtrlMsg{seconds_to_ns(111.0), false, 35.0, true, false});

    auto sys = std::make_shared<ChronosDevsSystem>("chronos", cfg);
    auto logger = sys->logger;
    auto safety = sys->control_safety->safety;

    cadmium::RootCoordinator root(sys);
    root.start();
    root.simulate(120.0 + 1e-9);
    root.stop();

    const auto& telem = logger->current_state().telemetry_records;
    bool saw_failsafe_during_fault = false;
    bool recovered_normal = false;
    for (const auto& t : telem) {
        if (t.time_ns >= seconds_to_ns(100.0) && t.time_ns < seconds_to_ns(111.0) &&
            t.safety_state == SafetyState::FailSafe && t.override_active &&
            t.effective_duty == Approx(1.0)) {
            saw_failsafe_during_fault = true;
        }
        if (t.time_ns >= seconds_to_ns(112.0) && t.safety_state == SafetyState::Normal &&
            !t.override_active) {
            recovered_normal = true;
        }
    }
    REQUIRE(saw_failsafe_during_fault);
    REQUIRE(recovered_normal);
    REQUIRE(safety->current_state().last_status.state == SafetyState::Normal);
}

TEST_CASE("Cadmium DEVS SafetySupervisor detects missed controller heartbeat within watchdog timeout", "[devs][watchdog]") {
    auto cfg = make_baseline_devs_config();
    cfg.safety_config.watchdog_timeout_s = 0.250;
    // Suppress controller heartbeats starting at t = 10.0 s
    cfg.faults.push_back(ScheduledFaultItem{
        FaultCommandMsg{seconds_to_ns(10.0), 1U, FaultTarget::Controller, FaultAction::ControllerMissHeartbeat, 0.0},
        {},
        false,
    });

    auto sys = std::make_shared<ChronosDevsSystem>("chronos", cfg);
    auto logger = sys->logger;

    cadmium::RootCoordinator root(sys);
    root.start();
    root.simulate(12.0 + 1e-9);
    root.stop();

    const auto& telem = logger->current_state().telemetry_records;
    bool detected_within_bound = false;
    for (const auto& t : telem) {
        if (t.time_ns > seconds_to_ns(10.0) && t.safety_state == SafetyState::FailSafe &&
            (t.fault_flags & FaultFlagBit::kWdtTimeout) != 0U) {
            // Last heartbeat before 10.0 s was at 9.95 s, so timeout <= 10.20 s (<= 0.25 s after last hb)
            REQUIRE(t.time_ns <= seconds_to_ns(10.26));
            REQUIRE(t.effective_duty == Approx(1.0));
            detected_within_bound = true;
            break;
        }
    }
    REQUIRE(detected_within_bound);
}
