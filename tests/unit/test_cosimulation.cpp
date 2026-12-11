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
#include <filesystem>
#include <fstream>
#include <sstream>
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

TEST_CASE("VirtualTimeSync rejects zero, sub-tick, and overflowing timeouts without silent truncation",
          "[cosim][time][bounds]") {
    cosim::VirtualTimeSync sync1k(cosim::TimeSyncConfig{
        cosim::CoSimMode::CycleAccurate, cosim::CoSimBusMode::MmioDirect, 27'000'000ULL, 27'000U});

    REQUIRE(sync1k.seconds_to_ticks(0.0, true) == 0U);
    REQUIRE_THROWS_AS(sync1k.seconds_to_ticks(0.0, false), std::out_of_range);
    REQUIRE_THROWS_AS(sync1k.seconds_to_ticks(0.0001, false), std::out_of_range);
    REQUIRE(sync1k.seconds_to_ticks(0.001, false) == 1U);
    REQUIRE(sync1k.seconds_to_ticks(65.535, false) == 65535U);
    REQUIRE_THROWS_AS(sync1k.seconds_to_ticks(65.536, false), std::out_of_range);
    REQUIRE_THROWS_AS(sync1k.seconds_to_ticks(120.0, false), std::out_of_range);

    cosim::CoSimConfig bad_cfg;
    bad_cfg.mode = cosim::CoSimMode::CycleAccurate;
    bad_cfg.safety_config.watchdog_timeout_s = 100.0; // > 65.535 s max at 1 kHz tick
    REQUIRE_THROWS_AS(cosim::VerilatorSafetyBridge{bad_cfg}, std::out_of_range);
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
    REQUIRE(abs_tele.size() > 100U);
    REQUIRE(rtl_tele.size() >= 120U);

    // Compare exact end-of-bucket closed-loop state across each 50 ms control frame [k*50ms, (k+1)*50ms),
    // ensuring RTL outputs never precede Abstract causality and regulate identically.
    const auto& abs_plant = abs_sys->logger->current_state().plant_records;
    const auto& rtl_plant = rtl_sys->logger->current_state().plant_records;
    REQUIRE(abs_plant.size() == rtl_plant.size());
    for (std::size_t k = 0U; k < abs_plant.size(); ++k) {
        REQUIRE(rtl_plant[k].time_ns == abs_plant[k].time_ns);
        REQUIRE(rtl_plant[k].temperature_c == Catch::Approx(abs_plant[k].temperature_c).margin(1e-4));
    }

    std::size_t abs_idx = 0U;
    std::size_t rtl_idx = 0U;
    for (core::SimTimeNs bucket_ns = 0; bucket_ns < core::seconds_to_ns(6.0);
         bucket_ns += core::ms_to_ns(50)) {
        const core::SimTimeNs bucket_end = bucket_ns + core::ms_to_ns(50);
        while (abs_idx + 1U < abs_tele.size() && abs_tele[abs_idx + 1U].time_ns < bucket_end) {
            ++abs_idx;
        }
        while (rtl_idx + 1U < rtl_tele.size() && rtl_tele[rtl_idx + 1U].time_ns < bucket_end) {
            ++rtl_idx;
        }
        if (abs_tele[abs_idx].time_ns >= bucket_ns && abs_tele[abs_idx].time_ns < bucket_end &&
            rtl_tele[rtl_idx].time_ns >= bucket_ns && rtl_tele[rtl_idx].time_ns < bucket_end) {
            const auto& abs_rec = abs_tele[abs_idx];
            const auto& rtl_rec = rtl_tele[rtl_idx];
            REQUIRE(rtl_rec.time_ns >= abs_rec.time_ns);
            REQUIRE(rtl_rec.safety_state == abs_rec.safety_state);
            REQUIRE(rtl_rec.override_active == abs_rec.override_active);
            REQUIRE(rtl_rec.effective_duty == Catch::Approx(abs_rec.effective_duty).margin(1e-6));
            REQUIRE(rtl_rec.temperature_c == Catch::Approx(abs_rec.temperature_c).margin(1e-4));
        }
    }
}

TEST_CASE("Co-simulation enforces causal completion timing under dense bursts, fractional clocks, and soft reset",
          "[cosim][burst][boundary]") {
    cosim::CoSimConfig spi_cfg;
    spi_cfg.mode = cosim::CoSimMode::CycleAccurate;
    spi_cfg.bus_mode = cosim::CoSimBusMode::SpiMode0;
    spi_cfg.cycle_accurate_clk_hz = 27'000'000ULL;
    spi_cfg.cycle_accurate_tick_div = 27'000U;
    spi_cfg.safety_config.watchdog_timeout_s = 0.050;
    spi_cfg.safety_config.deadline_limit_s = 0.020;

    cosim::VerilatorSafetyBridge bridge(spi_cfg);
    // Dense event burst every 500 ns (much shorter than SPI Mode-0 transaction duration)
    std::int64_t prev_comp = 0;
    for (int i = 1; i <= 6; ++i) {
        models::SafetyInputs in;
        const std::int64_t t_arr = static_cast<std::int64_t>(i) * 500LL;
        in.current_time_s = core::ns_to_seconds(t_arr);
        in.temp_q8_8 = static_cast<std::int16_t>(0x1900 + i * 16);
        in.requested_duty_per_mille = static_cast<std::uint16_t>(100U * static_cast<unsigned>(i));
        in.heartbeat_kick = true;
        const auto& st = bridge.evaluate_at_ns(t_arr, in);
        REQUIRE(st.state == models::SafetyState::Normal);
        REQUIRE(bridge.last_completion_ns() > t_arr);
        REQUIRE(bridge.last_completion_ns() >= prev_comp);
        REQUIRE(bridge.time_sync().stats().virtual_time_ns == bridge.time_sync().stats().rtl_time_ns);
        prev_comp = bridge.last_completion_ns();
    }

    // Soft reset with explicit settle hold keeps SPI Mode-0 in INITIALIZE until settle time elapses
    spi_cfg.safety_config.initialize_settle_s = 0.005;
    cosim::VerilatorSafetyBridge settle_bridge(spi_cfg);
    models::SafetyInputs rst_in;
    rst_in.current_time_s = 0.010;
    rst_in.soft_reset = true;
    const auto& rst_st = settle_bridge.evaluate_at_ns(core::seconds_to_ns(0.010), rst_in);
    REQUIRE(rst_st.state == models::SafetyState::Initialize);
    REQUIRE(rst_st.override_active);
    REQUIRE(rst_st.latched_faults == 0U);
    REQUIRE(rst_st.override_activation_count == 0U);

    models::SafetyInputs after_settle;
    after_settle.current_time_s = 0.016;
    after_settle.heartbeat_kick = true;
    REQUIRE(settle_bridge.evaluate_at_ns(core::seconds_to_ns(0.016), after_settle).state ==
            models::SafetyState::Normal);
}

TEST_CASE("EquivalenceChecker validates extended register/counter/PWM/boundary equivalence on randomized sequence",
          "[cosim][eq][random]") {
    std::vector<models::SafetyInputs> trace;
    std::uint64_t state = 0x9E3779B97F4A7C15ULL;
    auto next_u64 = [&]() {
        state ^= state << 13U;
        state ^= state >> 7U;
        state ^= state << 17U;
        return state;
    };

    double t_s = 0.020;
    // Boundary checks + 160 randomized fault/recovery/clear steps away from exact 1 ms WDT tick races
    for (int step = 0; step < 180; ++step) {
        models::SafetyInputs in;
        in.current_time_s = t_s;
        if (step == 0) {
            in.temp_q8_8 = 0x2D00; // exact warn 45.0C
            in.requested_duty_per_mille = 0U;
            in.heartbeat_kick = true;
        } else if (step == 1) {
            in.temp_q8_8 = 0x3700; // exact crit 55.0C -> FAIL_SAFE + PWM 100%
            in.requested_duty_per_mille = 200U;
            in.heartbeat_kick = true;
        } else if (step == 2) {
            in.temp_q8_8 = 0x1900;
            in.requested_duty_per_mille = 0U;
            in.heartbeat_kick = true;
            in.clear_faults = true;
        } else if (step == 3) {
            // Simultaneous task_start & task_done while idle -> clean NORMAL
            in.temp_q8_8 = 0x1900;
            in.requested_duty_per_mille = 1000U;
            in.heartbeat_kick = true;
            in.task_start = true;
            in.task_done = true;
        } else {
            const auto r = next_u64();
            in.sensor_valid = (r % 11ULL) != 0ULL;
            const int temp_sel = static_cast<int>((r >> 4U) % 5U);
            in.temp_q8_8 = (temp_sel == 0)   ? 0x1900
                           : (temp_sel == 1) ? 0x2D00
                           : (temp_sel == 2) ? 0x3700
                           : (temp_sel == 3) ? 0x2000
                                             : 0x3000;
            in.requested_duty_per_mille = static_cast<std::uint16_t>(((r >> 8U) % 5U) * 250U);
            in.heartbeat_kick = ((r >> 12U) % 3ULL) != 0ULL;
            in.sw_fault_inject = ((r >> 16U) % 9ULL) == 0ULL;
            in.clear_faults = ((r >> 20U) % 4ULL) == 0ULL;
        }
        trace.push_back(in);
        t_s += 0.005; // 5 ms steps -> exercises 25 MHz CycleAccurate thoroughly while keeping ASan runtime compact
    }

    cosim::CoSimConfig cfg;
    cfg.mode = cosim::CoSimMode::CycleAccurate;
    cfg.bus_mode = cosim::CoSimBusMode::MmioDirect;
    cfg.safety_config.watchdog_timeout_s = 0.050;
    cfg.safety_config.deadline_limit_s = 0.020;

    const auto summary = cosim::EquivalenceChecker::run_trace(trace, cfg);
    REQUIRE(summary.total_steps == trace.size());
    REQUIRE(summary.state_mismatches == 0U);
    REQUIRE(summary.override_mismatches == 0U);
    REQUIRE(summary.duty_mismatches == 0U);
    REQUIRE(summary.fault_flag_mismatches == 0U);
    REQUIRE(summary.live_flag_mismatches == 0U);
    REQUIRE(summary.counter_mismatches == 0U);
    REQUIRE(summary.register_mismatches == 0U);
    REQUIRE(summary.pwm_invariant_failures == 0U);
    REQUIRE(summary.causal_time_violations == 0U);
    REQUIRE(summary.equivalence_ratio == Catch::Approx(1.0));
}

TEST_CASE("VirtualTimeSync handles zero, fractional, large timestamps, extreme freqs, and overflow cleanly",
          "[cosim][time][overflow]") {
    cosim::VirtualTimeSync sync27(cosim::TimeSyncConfig{
        cosim::CoSimMode::CycleAccurate, cosim::CoSimBusMode::MmioDirect, 27'000'000ULL, 27'000U});
    REQUIRE(sync27.cycles_for_ns(0LL) == 0ULL);
    REQUIRE(sync27.ns_for_cycles(0ULL) == 0LL);
    REQUIRE(sync27.cycles_for_ns(37LL) == 0ULL);  // fractional < 1 cycle (37.037 ns)
    REQUIRE(sync27.cycles_for_ns(38LL) == 1ULL);  // crosses exact 1st 27 MHz cycle edge
    REQUIRE_THROWS_AS(sync27.cycles_for_ns(-1LL), std::invalid_argument);
    REQUIRE_THROWS_AS(sync27.commit_transaction(-5LL), std::invalid_argument);

    // 1 year at 27 MHz: 31,536,000 s -> 851,472,000,000,000 cycles (exact multi-10^14 conversion)
    const std::int64_t one_year_ns = 31'536'000LL * 1'000'000'000LL;
    const auto cyc_1y = sync27.cycles_for_ns(one_year_ns);
    REQUIRE(cyc_1y == 851'472'000'000'000ULL);
    REQUIRE(sync27.ns_for_cycles(cyc_1y) == one_year_ns);

    // Extreme low frequency (1 Hz) + arithmetic overflow checks
    cosim::VirtualTimeSync sync1hz(cosim::TimeSyncConfig{
        cosim::CoSimMode::HybridScaledClock, cosim::CoSimBusMode::MmioDirect, 1ULL, 1U});
    REQUIRE(sync1hz.ns_for_cycles(5ULL) == 5'000'000'000LL);
    REQUIRE(sync1hz.tick_period_ns() == 1'000'000'000LL);
    REQUIRE_THROWS_AS(sync1hz.ns_for_cycles(std::numeric_limits<std::uint64_t>::max()),
                      std::overflow_error);

    // Extreme high frequency (100 GHz) + uint64 cycles overflow check
    cosim::VirtualTimeSync sync100ghz(cosim::TimeSyncConfig{
        cosim::CoSimMode::CycleAccurate, cosim::CoSimBusMode::MmioDirect, 100'000'000'000ULL, 100U});
    REQUIRE_THROWS_AS(sync100ghz.cycles_for_ns(std::numeric_limits<std::int64_t>::max()),
                      std::overflow_error);

    // Non-finite / negative durations rejected cleanly
    REQUIRE_THROWS_AS(sync27.seconds_to_ticks(-0.01, true), std::invalid_argument);
    REQUIRE_THROWS_AS(sync27.seconds_to_ticks(std::numeric_limits<double>::quiet_NaN(), true),
                      std::invalid_argument);
    REQUIRE_THROWS_AS(sync27.seconds_to_ticks(std::numeric_limits<double>::infinity(), false),
                      std::invalid_argument);
}

namespace {
struct RtlBurstCaptureState {
    std::vector<chronos::devs::ActuatorCommandMsg> items;
};

inline std::ostream& operator<<(std::ostream& os, const RtlBurstCaptureState& st) {
    return os << "RtlBurstCapture(" << st.items.size() << ")";
}
} // namespace

TEST_CASE("SafetySupervisorRtlDevs serializes dense SPI bursts while preserving intermediate outputs and autonomous WDT",
          "[cosim][devs][burst]") {
    cosim::CoSimConfig spi_cfg;
    spi_cfg.mode = cosim::CoSimMode::CycleAccurate;
    spi_cfg.bus_mode = cosim::CoSimBusMode::SpiMode0;
    spi_cfg.cycle_accurate_clk_hz = 25'000'000ULL;
    spi_cfg.cycle_accurate_tick_div = 25'000U; // 1 kHz tick
    spi_cfg.safety_config.watchdog_timeout_s = 0.010; // 10 ms WDT
    spi_cfg.safety_config.deadline_limit_s = 0.010;
    spi_cfg.safety_config.initialize_settle_s = 0.0005; // 0.5 ms hold (> ~12 us SPI frame)

    // Tiny Cadmium test harness driving SafetySupervisorRtlDevs directly
    class RtlBurstDriver : public cadmium::Atomic<std::size_t> {
      public:
        cadmium::Port<devs::SensorSampleMsg> out_sensor;
        cadmium::Port<devs::ControlCommandMsg> out_cmd;
        cadmium::Port<devs::HeartbeatMsg> out_hb;
        cadmium::Port<devs::FaultCommandMsg> out_fault;
        cadmium::Port<devs::ExperimentCtrlMsg> out_ctrl;

        explicit RtlBurstDriver(const std::string& component_id)
            : cadmium::Atomic<std::size_t>(component_id, 0U) {
            out_sensor = addOutPort<devs::SensorSampleMsg>("out_sensor");
            out_cmd = addOutPort<devs::ControlCommandMsg>("out_cmd");
            out_hb = addOutPort<devs::HeartbeatMsg>("out_hb");
            out_fault = addOutPort<devs::FaultCommandMsg>("out_fault");
            out_ctrl = addOutPort<devs::ExperimentCtrlMsg>("out_ctrl");
        }
        void internalTransition(std::size_t& s) const override { ++s; }
        void externalTransition(std::size_t&, double) const override {}
        void output(const std::size_t& s) const override {
            const core::SimTimeNs base_ns = core::ms_to_ns(1);
            if (s == 0U) {
                // tx0 @ t=1ms (post-settle): NORMAL, duty=150
                out_sensor->addMessage(devs::SensorSampleMsg{base_ns, 25.0, 0x1900, true, 1U});
                out_cmd->addMessage(devs::ControlCommandMsg{base_ns, 0.15, 150U, 35.0, true});
                out_hb->addMessage(devs::HeartbeatMsg{base_ns, 1U, false, false, true, 1U});
            } else if (s == 1U) {
                // tx1 @ t=1ms+500ns (while tx0 SPI still in flight): duty=350 + critical 60 C -> FAIL_SAFE!
                out_sensor->addMessage(devs::SensorSampleMsg{base_ns + 500LL, 60.0, 0x3C00, true, 2U});
                out_cmd->addMessage(devs::ControlCommandMsg{base_ns + 500LL, 0.35, 350U, 35.0, true});
                out_hb->addMessage(devs::HeartbeatMsg{base_ns + 500LL, 2U, false, false, true, 2U});
            } else if (s == 2U) {
                // tx2 @ t=1ms+1000ns (also while tx0 still pending): recover temp 25C + clear!
                out_sensor->addMessage(devs::SensorSampleMsg{base_ns + 1000LL, 25.0, 0x1900, true, 3U});
                out_cmd->addMessage(devs::ControlCommandMsg{base_ns + 1000LL, 0.45, 450U, 35.0, true});
                out_ctrl->addMessage(devs::ExperimentCtrlMsg{base_ns + 1000LL, false, 35.0, true, false});
            } else if (s == 3U) {
                // tx3 @ t=2ms: soft reset back to INITIALIZE, followed by autonomous 0.5ms settle
                out_ctrl->addMessage(devs::ExperimentCtrlMsg{core::ms_to_ns(2), false, 35.0, false, true});
            }
        }
        [[nodiscard]] double timeAdvance(const std::size_t& s) const override {
            if (s == 0U) return core::ns_to_seconds(core::ms_to_ns(1));
            if (s == 1U || s == 2U) return core::ns_to_seconds(500LL);
            if (s == 3U) return core::ns_to_seconds(core::ms_to_ns(1) - 1000LL);
            return std::numeric_limits<double>::infinity();
        }
    };

    class RtlBurstCapture : public cadmium::Atomic<RtlBurstCaptureState> {
      public:
        cadmium::Port<devs::ActuatorCommandMsg> in_act;
        explicit RtlBurstCapture(const std::string& component_id)
            : cadmium::Atomic<RtlBurstCaptureState>(component_id, {}) {
            in_act = addInPort<devs::ActuatorCommandMsg>("in_act");
        }
        void internalTransition(RtlBurstCaptureState&) const override {}
        void externalTransition(RtlBurstCaptureState& s, double) const override {
            for (const auto& m : in_act->getBag()) {
                s.items.push_back(m);
            }
        }
        void output(const RtlBurstCaptureState&) const override {}
        [[nodiscard]] double timeAdvance(const RtlBurstCaptureState&) const override {
            return std::numeric_limits<double>::infinity();
        }
        [[nodiscard]] const std::vector<devs::ActuatorCommandMsg>& log() const noexcept {
            return state.items;
        }
    };

    class RtlBurstTop : public cadmium::Coupled {
      public:
        std::shared_ptr<RtlBurstDriver> drv;
        std::shared_ptr<cosim::SafetySupervisorRtlDevs> rtl;
        std::shared_ptr<RtlBurstCapture> cap;

        RtlBurstTop(const std::string& component_id, const cosim::CoSimConfig& cfg)
            : cadmium::Coupled(component_id) {
            drv = addComponent<RtlBurstDriver>("drv");
            rtl = addComponent<cosim::SafetySupervisorRtlDevs>("rtl", cfg);
            cap = addComponent<RtlBurstCapture>("cap");
            addCoupling(drv->out_sensor, rtl->in_sensor);
            addCoupling(drv->out_cmd, rtl->in_command);
            addCoupling(drv->out_hb, rtl->in_heartbeat);
            addCoupling(drv->out_fault, rtl->in_fault);
            addCoupling(drv->out_ctrl, rtl->in_ctrl);
            addCoupling(rtl->out_actuator, cap->in_act);
        }
    };

    auto top = std::make_shared<RtlBurstTop>("rtl_burst_top", spi_cfg);
    cadmium::RootCoordinator root(top);
    root.start();
    root.simulate(0.025); // Long enough for tx0..tx2, soft reset at 2ms, AND autonomous 10ms WDT trip!
    root.stop();

    const auto& acts = top->cap->log();
    REQUIRE(acts.size() >= 5U);
    // 1. Intermediate tx0 (NORMAL 150) -> tx1 (FAIL_SAFE 1000) -> tx2 (NORMAL 450) MUST NOT be lost!
    bool saw_150 = false, saw_1000_crit = false, saw_450_rec = false, saw_init = false, saw_wdt_fs = false;
    core::SimTimeNs prev_t = -1;
    for (std::size_t idx = 0U; idx < acts.size(); ++idx) {
        const auto& m = acts[idx];
        REQUIRE(m.time_ns > prev_t); // Strictly causal non-zero-time emissions
        prev_t = m.time_ns;
        if (!saw_1000_crit && m.safety_state == models::SafetyState::Normal &&
            m.effective_duty_per_mille == 150U) {
            saw_150 = true;
        }
        if (saw_150 && m.safety_state == models::SafetyState::FailSafe &&
            (m.latched_faults & models::FaultFlagBit::kCritOvertemp) != 0U) {
            saw_1000_crit = true;
        }
        if (saw_1000_crit && m.safety_state == models::SafetyState::Normal &&
            m.effective_duty_per_mille == 450U) {
            saw_450_rec = true;
        }
        if (saw_450_rec && m.safety_state == models::SafetyState::Initialize) {
            saw_init = true;
        }
        if (m.time_ns >= core::ms_to_ns(12) && m.safety_state == models::SafetyState::FailSafe &&
            (m.latched_faults & models::FaultFlagBit::kWdtTimeout) != 0U) {
            saw_wdt_fs = true;
        }
    }
    REQUIRE(saw_150);
    REQUIRE(saw_1000_crit);
    REQUIRE(saw_450_rec);
    REQUIRE(saw_init);
    REQUIRE(saw_wdt_fs);
}

TEST_CASE("EquivalenceChecker event matcher detects missing, duplicated, reordered, and late transitions",
          "[cosim][eq][temporal]") {
    auto mk = [](std::int64_t t_ns, models::SafetyState st, std::uint16_t f, double u) {
        devs::TelemetryLogMsg m;
        m.time_ns = t_ns;
        m.safety_state = st;
        m.fault_flags = f;
        m.override_active = (st == models::SafetyState::FailSafe || st == models::SafetyState::Initialize);
        m.effective_duty = u;
        return m;
    };

    const std::vector<devs::TelemetryLogMsg> abs_tr = {
        mk(0, models::SafetyState::Normal, 0U, 0.2),
        mk(1'000'000LL, models::SafetyState::FailSafe, models::FaultFlagBit::kSwFault, 1.0),
        mk(2'000'000LL, models::SafetyState::Normal, 0U, 0.3),
    };
    const std::vector<devs::TelemetryLogMsg> good_rtl = {
        mk(50'000LL, models::SafetyState::Normal, 0U, 0.2),
        mk(1'080'000LL, models::SafetyState::FailSafe, models::FaultFlagBit::kSwFault, 1.0),
        mk(2'080'000LL, models::SafetyState::Normal, 0U, 0.3),
    };
    const auto ok = cosim::EquivalenceChecker::compare_event_transitions(
        abs_tr, good_rtl, cosim::EventTraceTolerance{core::ms_to_ns(1), 0.002, 2U});
    REQUIRE(ok.bounded_temporal_equivalent);
    REQUIRE(ok.matched_transitions == 3U);

    // 1. Missing transition even when final state matches NORMAL
    const std::vector<devs::TelemetryLogMsg> missing_rtl = {good_rtl[0], good_rtl[2]};
    const auto miss_res = cosim::EquivalenceChecker::compare_event_transitions(abs_tr, missing_rtl);
    REQUIRE_FALSE(miss_res.bounded_temporal_equivalent);
    REQUIRE(miss_res.missing_transitions == 1U);

    // 2. Duplicate/extra transition
    auto dup_rtl = good_rtl;
    dup_rtl.insert(dup_rtl.begin() + 2, mk(1'500'000LL, models::SafetyState::Normal, 0U, 0.1));
    const auto dup_res = cosim::EquivalenceChecker::compare_event_transitions(abs_tr, dup_rtl);
    REQUIRE_FALSE(dup_res.bounded_temporal_equivalent);
    REQUIRE(dup_res.unexpected_or_duplicate_transitions == 1U);

    // 3. Reordered transition
    const std::vector<devs::TelemetryLogMsg> reord_rtl = {good_rtl[0], good_rtl[2], good_rtl[1]};
    const auto reord_res = cosim::EquivalenceChecker::compare_event_transitions(abs_tr, reord_rtl);
    REQUIRE_FALSE(reord_res.bounded_temporal_equivalent);
    REQUIRE(reord_res.reordered_or_mismatched_transitions >= 1U);

    // 4. Excessive timing skew violation (> max_causal_delay_ns)
    auto late_rtl = good_rtl;
    late_rtl[1].time_ns = 3'500'000LL; // 2.5 ms late (> 1 ms tolerance)
    const auto late_res = cosim::EquivalenceChecker::compare_event_transitions(
        abs_tr, late_rtl, cosim::EventTraceTolerance{core::ms_to_ns(1), 0.002, 2U});
    REQUIRE_FALSE(late_res.bounded_temporal_equivalent);
    REQUIRE(late_res.timing_tolerance_violations == 1U);
}

TEST_CASE("Verilator RTL bridge matches SafetySupervisorRef on reproduced late-completion deadline bug, OOO done, and reset",
          "[cosim][phase11][deadline]") {
    for (auto bus : {cosim::CoSimBusMode::MmioDirect, cosim::CoSimBusMode::SpiMode0}) {
        cosim::CoSimConfig cfg;
        cfg.mode = cosim::CoSimMode::CycleAccurate;
        cfg.bus_mode = bus;
        cfg.cycle_accurate_clk_hz = 25'000'000ULL;
        cfg.cycle_accurate_tick_div = 25'000U; // exact 1 ms ticks matching C++ ms probe
        cfg.safety_config.deadline_limit_s = 0.010;
        cfg.safety_config.watchdog_enabled = false;

        cosim::VerilatorSafetyBridge bridge(cfg);
        models::SafetySupervisorRef ref(cfg.safety_config);

        auto eval_both = [&](std::int64_t t_ms,
                             bool start,
                             bool done,
                             std::uint8_t jid,
                             bool clear = false,
                             bool rst = false) {
            models::SafetyInputs in;
            const std::int64_t t_ns = core::ms_to_ns(t_ms);
            in.current_time_s = core::ns_to_seconds(t_ns);
            in.task_start = start;
            in.task_done = done;
            in.task_job_id = jid;
            in.clear_faults = clear;
            in.soft_reset = rst;
            const auto st_ref = ref.evaluate_at_ns(t_ns, in);
            const auto st_rtl = bridge.evaluate_at_ns(t_ns, in);
            REQUIRE(st_rtl.state == st_ref.state);
            REQUIRE((st_rtl.latched_faults & models::FaultFlagBit::kCriticalMask) ==
                    (st_ref.latched_faults & models::FaultFlagBit::kCriticalMask));
            REQUIRE(st_rtl.override_active == st_ref.override_active);
            return st_rtl;
        };

        // Reproduced probe: t=0 release A(1), t=5 release B(2), t=11 A expires,
        // t=11.5 collision attempt with expired ID 1 -> rejected without corrupting A/B,
        // t=12 A finishes late (retires ONLY A), t=13 clear faults, t=16 B expires!
        REQUIRE(eval_both(0, true, false, 1U).state == models::SafetyState::Normal);
        REQUIRE(eval_both(5, true, false, 2U).state == models::SafetyState::Normal);
        REQUIRE(eval_both(11, false, false, 0U).state == models::SafetyState::FailSafe);
        {
            models::SafetyInputs in_dup;
            const std::int64_t t_dup = core::ms_to_ns(11) + core::us_to_ns(500);
            in_dup.current_time_s = core::ns_to_seconds(t_dup);
            in_dup.task_start = true;
            in_dup.task_job_id = 1U;
            const auto ref_dup = ref.evaluate_at_ns(t_dup, in_dup);
            const auto rtl_dup = bridge.evaluate_at_ns(t_dup, in_dup);
            REQUIRE(ref_dup.state == models::SafetyState::FailSafe);
            REQUIRE(rtl_dup.state == models::SafetyState::FailSafe);
            REQUIRE(ref.id_collision_count() == 1U);
            REQUIRE(bridge.id_collision_count() == 1U);
        }
        REQUIRE(eval_both(12, false, true, 1U).state == models::SafetyState::FailSafe);
        REQUIRE(eval_both(13, false, false, 0U, true).state == models::SafetyState::Normal);
        const auto st16 = eval_both(16, false, false, 0U);
        REQUIRE(st16.state == models::SafetyState::FailSafe);
        REQUIRE((st16.latched_faults & models::FaultFlagBit::kDeadlineMiss) != 0U);
        REQUIRE(eval_both(17, false, true, 2U).state == models::SafetyState::FailSafe);
        REQUIRE(eval_both(18, false, false, 0U, true).state == models::SafetyState::Normal);

        // Out-of-order completion + reset with outstanding jobs (with settle hold for SPI Mode-0 visibility)
        REQUIRE(eval_both(20, true, false, 10U).state == models::SafetyState::Normal);
        REQUIRE(eval_both(22, true, false, 11U).state == models::SafetyState::Normal);
        REQUIRE(eval_both(24, false, true, 11U).state == models::SafetyState::Normal); // 11 finishes early
        if (bus == cosim::CoSimBusMode::MmioDirect) {
            REQUIRE(eval_both(26, false, false, 0U, false, true).state == models::SafetyState::Initialize);
            REQUIRE(eval_both(35, false, false, 0U).state == models::SafetyState::Normal);
        } else {
            // In SPI Mode-0, verify explicit initialize_settle_s keeps ST_INITIALIZE across SPI completion
            // and clears outstanding Job 10 across soft reset.
            cosim::CoSimConfig hold_cfg = cfg;
            hold_cfg.safety_config.initialize_settle_s = 0.002;
            cosim::VerilatorSafetyBridge hold_bridge(hold_cfg);
            models::SafetySupervisorRef hold_ref(hold_cfg.safety_config);
            models::SafetyInputs in_arm;
            in_arm.current_time_s = 0.005;
            in_arm.task_start = true;
            in_arm.task_job_id = 21U;
            REQUIRE(hold_ref.evaluate_at_ns(core::ms_to_ns(5), in_arm).state ==
                    hold_bridge.evaluate_at_ns(core::ms_to_ns(5), in_arm).state);
            models::SafetyInputs in_rst;
            in_rst.current_time_s = 0.006;
            in_rst.soft_reset = true;
            REQUIRE(hold_bridge.evaluate_at_ns(core::ms_to_ns(6), in_rst).state ==
                    models::SafetyState::Initialize);
            REQUIRE(hold_ref.evaluate_at_ns(core::ms_to_ns(6), in_rst).state ==
                    models::SafetyState::Initialize);
            models::SafetyInputs in_post;
            in_post.current_time_s = 0.018;
            REQUIRE(hold_bridge.evaluate_at_ns(core::ms_to_ns(18), in_post).state ==
                    models::SafetyState::Normal); // Job 21 cleared by soft reset (would miss @16ms otherwise)
        }
    }
}

TEST_CASE("SafetySupervisorRtlDevs publishes autonomous WDT and deadline transitions during busy SPI transfers",
          "[cosim][devs][phase11][autonomous]") {
    cosim::CoSimConfig spi_cfg;
    spi_cfg.mode = cosim::CoSimMode::CycleAccurate;
    spi_cfg.bus_mode = cosim::CoSimBusMode::SpiMode0;
    spi_cfg.cycle_accurate_clk_hz = 25'000'000ULL;
    spi_cfg.cycle_accurate_tick_div = 25'000U; // Matches Vtop_cycle compiled TICK_CE_DIV (1 ms tick)
    spi_cfg.spi_half_div_cycles = 250U;        // ~760 us per 24-bit SPI frame -> ~3 ms multi-reg burst
    spi_cfg.safety_config.watchdog_timeout_s = 0.002; // 2 ms WDT
    spi_cfg.safety_config.deadline_limit_s = 0.002;   // 2 ms deadline

    class AutonomousBusyDriver : public cadmium::Atomic<std::size_t> {
      public:
        cadmium::Port<devs::SensorSampleMsg> out_sensor;
        cadmium::Port<devs::ControlCommandMsg> out_cmd;
        cadmium::Port<devs::HeartbeatMsg> out_hb;
        cadmium::Port<devs::ExperimentCtrlMsg> out_ctrl;

        explicit AutonomousBusyDriver(const std::string& component_id)
            : cadmium::Atomic<std::size_t>(component_id, 0U) {
            out_sensor = addOutPort<devs::SensorSampleMsg>("out_sensor");
            out_cmd = addOutPort<devs::ControlCommandMsg>("out_cmd");
            out_hb = addOutPort<devs::HeartbeatMsg>("out_hb");
            out_ctrl = addOutPort<devs::ExperimentCtrlMsg>("out_ctrl");
        }
        void internalTransition(std::size_t& s) const override { ++s; }
        void externalTransition(std::size_t&, double) const override {}
        void output(const std::size_t& s) const override {
            if (s == 0U) {
                // t=0: Start NORMAL + kick WDT + arm Job 7 (completes ~1.52 ms -> after 1ms tick)
                out_cmd->addMessage(devs::ControlCommandMsg{0, 0.25, 250U, 35.0, true});
                out_hb->addMessage(devs::HeartbeatMsg{0, 7U, true, false, true, 1U});
            } else if (s == 1U) {
                // t=1.8 ms: Multi-reg SPI write spanning [1.8 ms, ~4.84 ms]:
                // During this transfer (around ~3.0-4.0 ms), WDT and Job 7 autonomously expire
                // on FPGA output pins BEFORE CMD_CTRL clears faults at ~4.84 ms!
                out_sensor->addMessage(devs::SensorSampleMsg{core::us_to_ns(1800), 26.0, 0x1A00, true, 2U});
                out_cmd->addMessage(devs::ControlCommandMsg{core::us_to_ns(1800), 0.55, 550U, 35.0, true});
                out_hb->addMessage(devs::HeartbeatMsg{core::us_to_ns(1800), 7U, false, true, true, 2U});
                out_ctrl->addMessage(devs::ExperimentCtrlMsg{core::us_to_ns(1800), false, 35.0, true, false});
            }
        }
        [[nodiscard]] double timeAdvance(const std::size_t& s) const override {
            if (s == 0U) return 0.0;
            if (s == 1U) return core::ns_to_seconds(core::us_to_ns(1800));
            return std::numeric_limits<double>::infinity();
        }
    };

    class AutonomousCapture : public cadmium::Atomic<RtlBurstCaptureState> {
      public:
        cadmium::Port<devs::ActuatorCommandMsg> in_act;
        explicit AutonomousCapture(const std::string& component_id)
            : cadmium::Atomic<RtlBurstCaptureState>(component_id, {}) {
            in_act = addInPort<devs::ActuatorCommandMsg>("in_act");
        }
        void internalTransition(RtlBurstCaptureState&) const override {}
        void externalTransition(RtlBurstCaptureState& s, double) const override {
            for (const auto& m : in_act->getBag()) {
                s.items.push_back(m);
            }
        }
        void output(const RtlBurstCaptureState&) const override {}
        [[nodiscard]] double timeAdvance(const RtlBurstCaptureState&) const override {
            return std::numeric_limits<double>::infinity();
        }
        [[nodiscard]] const std::vector<devs::ActuatorCommandMsg>& log() const noexcept {
            return state.items;
        }
    };

    class AutonomousTop : public cadmium::Coupled {
      public:
        std::shared_ptr<AutonomousBusyDriver> drv;
        std::shared_ptr<cosim::SafetySupervisorRtlDevs> rtl;
        std::shared_ptr<AutonomousCapture> cap;
        AutonomousTop(const std::string& component_id, const cosim::CoSimConfig& cfg)
            : cadmium::Coupled(component_id) {
            drv = addComponent<AutonomousBusyDriver>("drv");
            rtl = addComponent<cosim::SafetySupervisorRtlDevs>("rtl", cfg);
            cap = addComponent<AutonomousCapture>("cap");
            addCoupling(drv->out_sensor, rtl->in_sensor);
            addCoupling(drv->out_cmd, rtl->in_command);
            addCoupling(drv->out_hb, rtl->in_heartbeat);
            addCoupling(drv->out_ctrl, rtl->in_ctrl);
            addCoupling(rtl->out_actuator, cap->in_act);
        }
    };

    auto top = std::make_shared<AutonomousTop>("auto_busy_top", spi_cfg);
    cadmium::RootCoordinator root(top);
    root.start();
    root.simulate(0.008);
    root.stop();

    const auto& acts = top->cap->log();
    bool saw_normal_250 = false;
    bool saw_mid_tx_autonomous_failsafe = false;
    bool saw_post_clear_normal_550 = false;
    core::SimTimeNs failsafe_t = -1;
    for (const auto& m : acts) {
        if (m.safety_state == models::SafetyState::Normal && m.effective_duty_per_mille == 250U) {
            saw_normal_250 = true;
        }
        if (saw_normal_250 && !saw_post_clear_normal_550 &&
            m.safety_state == models::SafetyState::FailSafe && m.override_active &&
            m.effective_duty_per_mille == 1000U) {
            saw_mid_tx_autonomous_failsafe = true;
            failsafe_t = m.time_ns;
        }
        if (saw_mid_tx_autonomous_failsafe && m.safety_state == models::SafetyState::Normal &&
            !m.override_active && m.effective_duty_per_mille == 550U && m.time_ns > failsafe_t) {
            saw_post_clear_normal_550 = true;
        }
    }
    REQUIRE(saw_normal_250);
    REQUIRE(saw_mid_tx_autonomous_failsafe);
    REQUIRE(saw_post_clear_normal_550);

    // Explicit observation-contract assertions:
    // 1. All emitted timestamps remain strictly causal (>= 0 and monotonic non-decreasing).
    // 2. Autonomous WDT FailSafe transition became observable strictly before the later SPI clear (~5 ms+).
    // 3. No half-settled intermediate (latched WDT bit while still reporting NORMAL) leaked during flush.
    core::SimTimeNs prev_t = -1;
    for (const auto& m : acts) {
        REQUIRE(m.time_ns >= prev_t);
        prev_t = m.time_ns;
        const bool is_wdt_latched = (m.latched_faults & models::FaultFlagBit::kWdtTimeout) != 0U;
        if (is_wdt_latched && m.time_ns == failsafe_t) {
            REQUIRE(m.safety_state == models::SafetyState::FailSafe);
            REQUIRE(m.override_active);
        }
    }
    REQUIRE(failsafe_t >= core::ms_to_ns(2));
    REQUIRE(failsafe_t < core::ms_to_ns(6));
}

TEST_CASE("VerilatorSafetyBridge emits valid non-empty VCD traces in cycle and hybrid modes",
          "[cosim][vcd]") {
    namespace fs = std::filesystem;

    for (const cosim::CoSimMode mode :
         {cosim::CoSimMode::CycleAccurate, cosim::CoSimMode::HybridScaledClock}) {
        const std::string tag = (mode == cosim::CoSimMode::CycleAccurate) ? "cycle" : "hybrid";
        const fs::path vcd_path = fs::temp_directory_path() / ("chronos_smoke_" + tag + ".vcd");
        std::error_code ec;
        fs::remove(vcd_path, ec);

        cosim::CoSimConfig cfg;
        cfg.mode = mode;
        cfg.bus_mode = cosim::CoSimBusMode::MmioDirect;
        cfg.vcd_trace_path = vcd_path.string();
        cfg.safety_config.initialize_settle_s = 0.0;
        cfg.safety_config.watchdog_timeout_s = 0.010;
        cfg.safety_config.deadline_limit_s = 0.010;

        cosim::VerilatorSafetyBridge bridge(cfg);
        models::SafetyInputs in{};
        in.temp_q8_8 = 0x1C00; // 28.0 degC
        in.sensor_valid = true;
        in.requested_duty_per_mille = 320U;
        in.heartbeat_kick = true;
        const auto s1 = bridge.evaluate_at_ns(core::ms_to_ns(1), in);
        REQUIRE(s1.state == models::SafetyState::Normal);
        REQUIRE(s1.effective_duty_per_mille == 320U);

        in.heartbeat_kick = false;
        in.requested_duty_per_mille = 410U;
        const auto s2 = bridge.evaluate_at_ns(core::ms_to_ns(2), in);
        REQUIRE(s2.state == models::SafetyState::Normal);
        REQUIRE(s2.effective_duty_per_mille == 410U);

        bridge.close_trace();

        REQUIRE(fs::exists(vcd_path));
        REQUIRE(fs::file_size(vcd_path) > 100U);

        std::ifstream ifs(vcd_path);
        REQUIRE(ifs.good());
        std::ostringstream oss;
        oss << ifs.rdbuf();
        const std::string content = oss.str();

        REQUIRE(content.find("$timescale") != std::string::npos);
        REQUIRE(content.find("$var") != std::string::npos);
        REQUIRE(content.find("$enddefinitions") != std::string::npos);
        REQUIRE(content.find("#0") != std::string::npos);
        REQUIRE(content.find("\n#") != std::string::npos);

        fs::remove(vcd_path, ec);
    }
}
