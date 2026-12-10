#include "chronos/core/simulation_clock.hpp"
#include "chronos/devs/coupled/chronos_system.hpp"
#include "chronos/devs/live_control_mailbox.hpp"
#include "chronos/realtime/wall_clock_pacer.hpp"

#include <cadmium/core/simulation/root_coordinator.hpp>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <chrono>
#include <memory>
#include <thread>
#include <vector>

using namespace chronos;
using Catch::Approx;

TEST_CASE("WallClockPacer summarizes jitter, overruns, CPU util, and RTF accurately", "[realtime][wallclock]") {
    std::vector<realtime::WallClockStepSample> samples = {
        {0U, 0.05, 0.05, 0.0505, 500.0, -0.5, false},
        {1U, 0.10, 0.10, 0.1010, 1000.0, -1.0, false},
        {2U, 0.15, 0.15, 0.1540, 4000.0, -4.0, true},
    };
    const auto m = realtime::WallClockPacer::summarize_samples(samples, 0.15, 0.154, 1.0, 0.005);
    REQUIRE(m.total_steps == 3U);
    REQUIRE(m.overrun_count == 1U);
    REQUIRE(m.overrun_ratio == Approx(1.0 / 3.0));
    REQUIRE(m.max_overrun_us == Approx(4000.0));
    REQUIRE(m.real_time_factor == Approx(0.15 / 0.154));
    REQUIRE(m.host_cpu_util_pct == Approx(100.0 * 0.005 / 0.154));
    REQUIRE(m.median_abs_jitter_us == Approx(1000.0));
}

TEST_CASE("WallClockPacer paces DEVS simulation with zero loss of virtual-time equivalence", "[realtime][wallclock]") {
    devs::ChronosDevsConfig cfg;
    cfg.sample_period_ns = core::ms_to_ns(50);
    cfg.controller_config.mode = devs::ControllerMode::PI;
    cfg.controller_config.pi_params.sample_time_s = 0.05;

    auto unpaced_sys = std::make_shared<devs::ChronosDevsSystem>("unpaced", cfg);
    cadmium::RootCoordinator rc_unpaced(unpaced_sys);
    rc_unpaced.start();
    rc_unpaced.simulate(1.0 + 1e-9);
    rc_unpaced.stop();

    auto paced_sys = std::make_shared<devs::ChronosDevsSystem>("paced", cfg);
    cadmium::RootCoordinator rc_paced(paced_sys);
    realtime::WallClockPacer pacer(realtime::WallClockPacer::Config{20.0, 5000.0, true}); // 20x speed -> ~50ms wall
    rc_paced.start();
    pacer.reset(0.0);
    auto top = rc_paced.getTopCoordinator();
    while (top->getTimeNext() <= 1.0 + 1e-9) {
        if (!pacer.wait_until_sim_time(top->getTimeNext())) {
            break;
        }
        rc_paced.simulate(1L);
        pacer.mark_step_completed(top->getTimeLast());
    }
    const auto metrics = pacer.finalize(top->getTimeLast());
    rc_paced.stop();

    REQUIRE(metrics.simulated_duration_s == Approx(1.0).margin(1e-6));
    REQUIRE(metrics.real_time_factor > 5.0);
    REQUIRE(paced_sys->logger->current_state().telemetry_records.size() ==
            unpaced_sys->logger->current_state().telemetry_records.size());
    REQUIRE(paced_sys->plant_loop->plant->current_state().plant.state().temperature_c ==
            Approx(unpaced_sys->plant_loop->plant->current_state().plant.state().temperature_c)
                .margin(1e-12));
}

TEST_CASE("LiveCommandMailbox delivers live setpoint and fault changes cleanly into DEVS", "[devs][live]") {
    auto mailbox = std::make_shared<devs::LiveCommandMailbox>();
    devs::ChronosDevsConfig cfg;
    cfg.sample_period_ns = core::ms_to_ns(50);
    cfg.controller_config.mode = devs::ControllerMode::PI;
    cfg.controller_config.pi_params.sample_time_s = 0.05;
    cfg.live_mailbox = mailbox;
    cfg.live_poll_period_ns = core::ms_to_ns(50);

    auto sys = std::make_shared<devs::ChronosDevsSystem>("live_devs", cfg);
    cadmium::RootCoordinator root(sys);
    root.start();

    // Update setpoint cleanly before t=1.0s and inject/clear fault cleanly
    root.simulate(0.5);
    mailbox->push_ctrl(devs::ExperimentCtrlMsg{0, true, 40.0, false, false}, "sp=40");
    root.simulate(0.5);
    REQUIRE(sys->control_safety->controller->current_state().active_setpoint_c == Approx(40.0));

    mailbox->push_fault(
        devs::FaultCommandMsg{0, 0U, devs::FaultTarget::Sensor, devs::FaultAction::SensorDisconnect, 0.0},
        "sensor disconnect");
    root.simulate(0.25);
    REQUIRE(sys->control_safety->safety->current_state().last_status.state ==
            models::SafetyState::FailSafe);

    mailbox->push_fault(
        devs::FaultCommandMsg{0, 0U, devs::FaultTarget::Sensor, devs::FaultAction::SensorHealthy, 0.0},
        "sensor restore");
    root.simulate(0.15); // Allow healthy sensor sample to reach SafetySupervisor before clearing latch
    mailbox->push_fault(
        devs::FaultCommandMsg{0, 0U, devs::FaultTarget::SafetySupervisor,
                              devs::FaultAction::SafetyClearFaults, 0.0},
        "clear faults");
    root.simulate(0.15);
    root.stop();
    REQUIRE(sys->control_safety->safety->current_state().last_status.state ==
            models::SafetyState::Normal);
}
