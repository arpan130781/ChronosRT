#include "chronos/models/safety_supervisor_ref.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cstdint>
#include <limits>
#include <stdexcept>

using Catch::Approx;
using chronos::models::SafetyConfig;
using chronos::models::SafetyInputs;
using chronos::models::SafetyState;
using chronos::models::SafetySupervisorRef;
namespace FaultFlagBit = chronos::models::FaultFlagBit;

TEST_CASE("SafetySupervisorRef startup, normal, warning, and fail-safe transitions", "[safety_ref]") {
    SafetyConfig cfg;
    cfg.initialize_settle_s = 0.010;
    cfg.watchdog_timeout_s = 0.050;
    cfg.deadline_limit_s = 0.010;
    SafetySupervisorRef ref(cfg);

    REQUIRE(ref.status().state == SafetyState::Initialize);
    REQUIRE(ref.status().override_active);
    REQUIRE(ref.status().effective_duty_per_mille == 1000U);

    // At t = 0.015 s (>= settle), enters NORMAL and passes requested duty
    SafetyInputs in;
    in.current_time_s = 0.015;
    in.temp_q8_8 = 0x2300; // 35.0 C
    in.requested_duty_per_mille = 400U;
    in.heartbeat_kick = true;
    auto st = ref.evaluate(in);
    REQUIRE(st.state == SafetyState::Normal);
    REQUIRE_FALSE(st.override_active);
    REQUIRE(st.effective_duty_per_mille == 400U);

    // Warning threshold at exactly 45.0 C (0x2D00)
    in.current_time_s = 0.030;
    in.temp_q8_8 = 0x2D00;
    in.requested_duty_per_mille = 750U;
    st = ref.evaluate(in);
    REQUIRE(st.state == SafetyState::Warning);
    REQUIRE(st.temp_warn_live);
    REQUIRE_FALSE(st.temp_crit_live);
    REQUIRE((st.latched_faults & FaultFlagBit::kWarnSeen) != 0U);
    REQUIRE(st.effective_duty_per_mille == 750U);

    // Critical threshold at exactly 55.0 C (0x3700) -> FAIL_SAFE override 1000
    in.current_time_s = 0.045;
    in.temp_q8_8 = 0x3700;
    in.requested_duty_per_mille = 200U;
    st = ref.evaluate(in);
    REQUIRE(st.state == SafetyState::FailSafe);
    REQUIRE(st.override_active);
    REQUIRE(st.effective_duty_per_mille == 1000U);
    REQUIRE((st.latched_faults & FaultFlagBit::kCritOvertemp) != 0U);

    // Returning temp to 35 C keeps FAIL_SAFE latched until clear_faults
    in.current_time_s = 0.060;
    in.temp_q8_8 = 0x2300;
    st = ref.evaluate(in);
    REQUIRE(st.state == SafetyState::FailSafe);

    // Clear when fault condition is gone -> returns to NORMAL
    in.current_time_s = 0.075;
    in.clear_faults = true;
    st = ref.evaluate(in);
    REQUIRE(st.state == SafetyState::Normal);
    REQUIRE(st.effective_duty_per_mille == 200U);
    REQUIRE((st.latched_faults & FaultFlagBit::kCriticalMask) == 0U);
}

TEST_CASE("SafetySupervisorRef watchdog timeout, invalid sensor, and clear rejection", "[safety_ref]") {
    SafetyConfig cfg;
    cfg.watchdog_timeout_s = 0.050;
    SafetySupervisorRef ref(cfg);

    SafetyInputs in;
    in.current_time_s = 0.0;
    in.heartbeat_kick = true;
    in.requested_duty_per_mille = 350U;
    REQUIRE(ref.evaluate(in).state == SafetyState::Normal);

    // Just before timeout (49 ms) -> still NORMAL
    in.current_time_s = 0.049;
    in.heartbeat_kick = false;
    REQUIRE(ref.evaluate(in).state == SafetyState::Normal);

    // Exactly at timeout (50 ms) -> FAIL_SAFE + watchdog counter incremented
    in.current_time_s = 0.050;
    auto st = ref.evaluate(in);
    REQUIRE(st.state == SafetyState::FailSafe);
    REQUIRE(st.wdt_expired_live);
    REQUIRE((st.latched_faults & FaultFlagBit::kWdtTimeout) != 0U);
    REQUIRE(st.watchdog_timeout_count == 1U);

    // Attempting clear_faults WITHOUT heartbeat_kick must remain in FAIL_SAFE
    in.current_time_s = 0.055;
    in.clear_faults = true;
    st = ref.evaluate(in);
    REQUIRE(st.state == SafetyState::FailSafe);
    REQUIRE((st.latched_faults & FaultFlagBit::kWdtTimeout) != 0U);

    // Heartbeat kick + clear_faults recovers to NORMAL
    in.current_time_s = 0.060;
    in.heartbeat_kick = true;
    in.clear_faults = true;
    st = ref.evaluate(in);
    REQUIRE(st.state == SafetyState::Normal);

    // Invalid sensor sentinel 0x8000 forces FAIL_SAFE
    in.current_time_s = 0.070;
    in.clear_faults = false;
    in.temp_q8_8 = static_cast<std::int16_t>(0x8000);
    st = ref.evaluate(in);
    REQUIRE(st.state == SafetyState::FailSafe);
    REQUIRE(st.sensor_invalid_live);
    REQUIRE((st.latched_faults & FaultFlagBit::kSensorInvalid) != 0U);
}

TEST_CASE("SafetySupervisorRef detects task deadline miss and handles soft reset", "[safety_ref]") {
    SafetyConfig cfg;
    cfg.deadline_limit_s = 0.010;
    SafetySupervisorRef ref(cfg);

    SafetyInputs in;
    in.current_time_s = 0.0;
    in.heartbeat_kick = true;
    in.task_start = true;
    REQUIRE(ref.evaluate(in).state == SafetyState::Normal);

    // Task completes late at 0.012 s (> 0.010 s limit)
    in.current_time_s = 0.012;
    in.task_start = false;
    in.task_done = true;
    auto st = ref.evaluate(in);
    REQUIRE(st.state == SafetyState::FailSafe);
    REQUIRE(st.deadline_missed_live);
    REQUIRE((st.latched_faults & FaultFlagBit::kDeadlineMiss) != 0U);

    in.current_time_s = 0.015;
    in.task_done = false;
    in.soft_reset = true;
    st = ref.evaluate(in);
    REQUIRE(st.state == SafetyState::Initialize);
    REQUIRE(st.latched_faults == 0U);
}
