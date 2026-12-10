#include "chronos/core/simulation_clock.hpp"
#include "chronos/cosim/chronos_system_cosim.hpp"
#include "chronos/cosim/equivalence_checker.hpp"
#include "chronos/cosim/rtl_register_map.hpp"
#include "chronos/cosim/verilator_safety_bridge.hpp"
#include "chronos/cosim/virtual_time_sync.hpp"

#include <cadmium/core/simulation/root_coordinator.hpp>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <vector>

namespace cosim = chronos::cosim;
namespace models = chronos::models;
namespace devs = chronos::devs;
namespace core = chronos::core;

TEST_CASE("VirtualTimeSync avoids floating-point drift at 25 MHz and 27 MHz", "[cosim][time]") {
    cosim::VirtualTimeSync sync27(cosim::TimeSyncConfig{
        cosim::CoSimMode::CycleAccurate, cosim::CoSimBusMode::MmioDirect, 27'000'000ULL, 27'000U});
    // 1 hour at 27 MHz = 97,200,000,000 cycles; must not overflow or lose integer ns precision
    const std::int64_t one_hour_ns = 3'600LL * 1'000'000'000LL;
    const auto cyc_1h = sync27.cycles_for_ns(one_hour_ns);
    REQUIRE(cyc_1h == 97'200'000'000ULL);
    REQUIRE(sync27.ns_for_cycles(cyc_1h) == one_hour_ns);
    REQUIRE(sync27.tick_period_ns() == 1'000'000LL);
    REQUIRE(sync27.seconds_to_ticks(0.250) == 250U);

    cosim::VirtualTimeSync sync25(cosim::TimeSyncConfig{
        cosim::CoSimMode::CycleAccurate, cosim::CoSimBusMode::MmioDirect, 25'000'000ULL, 25'000U});
    REQUIRE(sync25.clk_period_ns_exact() == Catch::Approx(40.0));
    REQUIRE(sync25.cycles_for_ns(50'000'000LL) == 1'250'000ULL);
}

TEST_CASE("RTL register helpers encode and decode Q8.8, CTRL, CMD, STATUS, and SPI frames", "[cosim][reg]") {
    REQUIRE(cosim::reg::float_c_to_q8_8(25.0) == 0x1900);
    REQUIRE(cosim::reg::float_c_to_q8_8(45.0) == 0x2D00);
    REQUIRE(cosim::reg::float_c_to_q8_8(55.0) == 0x3700);
    REQUIRE(cosim::reg::float_c_to_q8_8(-10.0) == static_cast<std::int16_t>(0xF600));
    REQUIRE(cosim::reg::float_c_to_q8_8(std::numeric_limits<double>::quiet_NaN()) ==
            cosim::reg::kInvalidTempQ8_8);

    const std::uint16_t ctrl = cosim::reg::encode_ctrl_reg(true, true, true, false, true);
    REQUIRE(ctrl == 0xA507U);

    const std::uint32_t frame = cosim::reg::encode_spi_frame24(false, cosim::reg::kAddrIdVersion, 0U);
    REQUIRE(frame == 0x003C0000U);
}

TEST_CASE("VerilatorSafetyBridge supports both MMIO and bit-level SPI Mode-0 reads/writes", "[cosim][bridge]") {
    cosim::CoSimConfig cfg;
    cfg.mode = cosim::CoSimMode::CycleAccurate;
    cfg.bus_mode = cosim::CoSimBusMode::SpiMode0;
    cfg.safety_config.watchdog_timeout_s = 0.250;

    cosim::VerilatorSafetyBridge bridge(cfg);
    REQUIRE(bridge.read_reg(cosim::reg::kAddrIdVersion) == cosim::reg::kExpectedIdVer);

    bridge.write_reg(cosim::reg::kAddrReqDuty, 420U);
    REQUIRE(bridge.read_reg(cosim::reg::kAddrReqDuty) == 420U);

    // Invalid register read returns 0xDEAD and sets BUS_ERR [bit 6]
    REQUIRE(bridge.read_reg(0x55U) == cosim::reg::kInvalidAddrRsp);
    const auto snap = bridge.snapshot();
    REQUIRE((snap.latched_faults & models::FaultFlagBit::kBusErr) != 0U);
    REQUIRE(snap.bus_err_count >= 1U);
    REQUIRE(bridge.spi_transactions() > 0U);
}

TEST_CASE("EquivalenceChecker proves Cycle-Accurate and Hybrid RTL match SafetySupervisorRef", "[cosim][eq]") {
    std::vector<models::SafetyInputs> trace;
    auto push = [&](double t_s, std::int16_t temp_q8_8, bool valid, std::uint16_t duty,
                    bool kick, bool clear_f, bool sw_fault = false) {
        models::SafetyInputs in;
        in.current_time_s = t_s;
        in.temp_q8_8 = temp_q8_8;
        in.sensor_valid = valid;
        in.requested_duty_per_mille = duty;
        in.heartbeat_kick = kick;
        in.clear_faults = clear_f;
        in.sw_fault_inject = sw_fault;
        trace.push_back(in);
    };

    // t=0.05..0.20: healthy kicks
    push(0.05, 0x1900, true, 300U, true, false);
    push(0.10, 0x2D00, true, 450U, true, false); // exact warning (45.0 C)
    push(0.15, 0x3700, true, 450U, true, false); // exact critical (55.0 C -> FAIL_SAFE)
    push(0.20, 0x3700, true, 450U, true, true);  // premature clear ignored
    push(0.25, 0x1900, true, 450U, true, true);  // cooled -> clean recovery to NORMAL
    push(0.30, 0x1900, false, 450U, true, false); // sensor disconnected -> FAIL_SAFE
    push(0.35, 0x1900, true, 250U, true, true);  // sensor restored + cleared -> NORMAL
    push(0.65, 0x1900, true, 250U, false, false); // WDT timeout (> 0.250 s without kick) -> FAIL_SAFE
    push(0.70, 0x1900, true, 250U, true, true);  // WDT recovered -> NORMAL

    for (auto mode : {cosim::CoSimMode::CycleAccurate, cosim::CoSimMode::HybridScaledClock}) {
        cosim::CoSimConfig cfg;
        cfg.mode = mode;
        cfg.bus_mode = cosim::CoSimBusMode::MmioDirect;
        cfg.safety_config.watchdog_timeout_s = 0.250;
        const auto summary = cosim::EquivalenceChecker::run_trace(trace, cfg);

        REQUIRE(summary.total_steps == trace.size());
        REQUIRE(summary.state_mismatches == 0U);
        REQUIRE(summary.override_mismatches == 0U);
        REQUIRE(summary.duty_mismatches == 0U);
        REQUIRE(summary.fault_flag_mismatches == 0U);
        REQUIRE(summary.equivalence_ratio == Catch::Approx(1.0));
    }
}

TEST_CASE("Closed-loop Cadmium DEVS simulation with Verilator RTL matches Abstract DEVS", "[cosim][devs]") {
    devs::ChronosDevsConfig cfg;
    cfg.sample_period_ns = core::ms_to_ns(50);
    cfg.controller_config.mode = devs::ControllerMode::PI;
    cfg.controller_config.pi_params.sample_time_s = 0.05;
    cfg.safety_config.watchdog_timeout_s = 0.250;
    cfg.faults = {
        devs::ScheduledFaultItem{
            devs::FaultCommandMsg{core::seconds_to_ns(2.0), 1U, devs::FaultTarget::SafetySupervisor,
                                  devs::FaultAction::SafetySwFault, 1.0},
            {},
            false},
        devs::ScheduledFaultItem{
            devs::FaultCommandMsg{core::seconds_to_ns(4.0), 1U, devs::FaultTarget::SafetySupervisor,
                                  devs::FaultAction::SafetyClearFaults, 0.0},
            {},
            false},
    };

    auto abs_sys = std::make_shared<devs::ChronosDevsSystem>("abs_sys", cfg);
    cadmium::RootCoordinator abs_root(abs_sys);
    abs_root.start();
    abs_root.simulate(6.0);
    abs_root.stop();

    cosim::CoSimConfig cosim_cfg;
    cosim_cfg.mode = cosim::CoSimMode::HybridScaledClock;
    cosim_cfg.bus_mode = cosim::CoSimBusMode::MmioDirect;
    cosim_cfg.safety_config = cfg.safety_config;

    auto rtl_sys = std::make_shared<cosim::ChronosDevsRtlSystem>("rtl_sys", cfg, cosim_cfg);
    cadmium::RootCoordinator rtl_root(rtl_sys);
    rtl_root.start();
    rtl_root.simulate(6.0);
    rtl_root.stop();

    const auto& abs_tele = abs_sys->logger->current_state().telemetry_records;
    const auto& rtl_tele = rtl_sys->logger->current_state().telemetry_records;
    REQUIRE(abs_tele.size() == rtl_tele.size());
    REQUIRE(abs_tele.size() > 100U);

    for (std::size_t i = 0U; i < abs_tele.size(); ++i) {
        REQUIRE(abs_tele[i].safety_state == rtl_tele[i].safety_state);
        REQUIRE(abs_tele[i].override_active == rtl_tele[i].override_active);
        REQUIRE(abs_tele[i].effective_duty == Catch::Approx(rtl_tele[i].effective_duty).margin(1e-6));
        REQUIRE(abs_tele[i].temperature_c == Catch::Approx(rtl_tele[i].temperature_c).margin(1e-6));
    }
}
