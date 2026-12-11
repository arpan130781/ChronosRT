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

TEST_CASE("SafetySupervisorRef handles simultaneous task_start and task_done while idle and overdue",
          "[safety_ref][deadline_boundary]") {
    SafetyConfig cfg;
    cfg.deadline_limit_s = 0.010;
    SafetySupervisorRef ref(cfg);

    SafetyInputs in;
    in.current_time_s = 0.0;
    in.heartbeat_kick = true;
    in.task_start = true;
    in.task_done = true; // zero-duration instant task while idle
    REQUIRE(ref.evaluate(in).state == SafetyState::Normal);
    REQUIRE_FALSE(ref.status().deadline_missed_live);

    // Start task at 0.020 s, then let it go overdue at 0.035 s (> 0.010 limit) with simultaneous start+done
    in.current_time_s = 0.020;
    in.task_start = true;
    in.task_done = false;
    REQUIRE(ref.evaluate(in).state == SafetyState::Normal);

    in.current_time_s = 0.035;
    in.task_start = true;
    in.task_done = true;
    const auto st = ref.evaluate(in);
    REQUIRE(st.state == SafetyState::FailSafe);
    REQUIRE(st.deadline_missed_live);
    REQUIRE((st.latched_faults & FaultFlagBit::kDeadlineMiss) != 0U);
}

TEST_CASE("SafetySupervisorRef tracks multi-slot overlapping jobs, exact deadline boundary, and simultaneous fault clear+activate",
          "[safety_ref][multislot]") {
    SafetyConfig cfg;
    cfg.deadline_limit_s = 0.020;
    cfg.watchdog_timeout_s = 0.100;
    SafetySupervisorRef ref(cfg);

    SafetyInputs in;
    in.temp_q8_8 = 0x1900;
    in.heartbeat_kick = true;

    // Exact deadline completion (20.000 ms == limit) MUST pass without ULP rounding false miss
    in.current_time_s = 0.013; // intentionally binary-inexact decimal timestamp
    in.task_start = true;
    in.task_done = false;
    REQUIRE(ref.evaluate(in).state == SafetyState::Normal);
    in.current_time_s = 0.033; // 0.033 - 0.013 = 0.020000000000000004 in IEEE-754 double!
    in.task_start = false;
    in.task_done = true;
    auto st = ref.evaluate(in);
    REQUIRE(st.state == SafetyState::Normal);
    REQUIRE_FALSE(st.deadline_missed_live);
    REQUIRE(ref.active_deadline_slots() == 0U);

    // Overlapping releases: Job 1 (0.050s) & Job 2 (0.060s); Job 1 finishes on time at 0.065s,
    // Job 2 must STILL be supervised and trigger kDeadlineMiss past 0.080s!
    in.current_time_s = 0.050;
    in.task_start = true;
    in.task_done = false;
    in.task_job_id = 1U;
    REQUIRE(ref.evaluate(in).state == SafetyState::Normal);
    REQUIRE(ref.active_deadline_slots() == 1U);

    in.current_time_s = 0.060;
    in.task_start = true;
    in.task_done = false;
    in.task_job_id = 2U;
    REQUIRE(ref.evaluate(in).state == SafetyState::Normal);
    REQUIRE(ref.active_deadline_slots() == 2U);

    in.current_time_s = 0.065;
    in.task_start = false;
    in.task_done = true; // retires Job 1; Job 2 remains active!
    in.task_job_id = 1U;
    REQUIRE(ref.evaluate(in).state == SafetyState::Normal);
    REQUIRE(ref.active_deadline_slots() == 1U);

    // At 0.081s, heartbeat kick is active, yet Job 2 exceeds 20 ms -> FAIL_SAFE + kDeadlineMiss.
    // Job 2 remains retained in its deadline slot until its late completion arrives!
    in.current_time_s = 0.081;
    in.task_start = false;
    in.task_done = false;
    in.heartbeat_kick = true;
    st = ref.evaluate(in);
    REQUIRE(st.state == SafetyState::FailSafe);
    REQUIRE(st.deadline_missed_live);
    REQUIRE((st.latched_faults & FaultFlagBit::kDeadlineMiss) != 0U);
    REQUIRE(ref.active_deadline_slots() == 1U);
    REQUIRE(ref.expired_deadline_slots() == 1U);

    // Job 2 completes late before clear -> slot retires cleanly
    in.current_time_s = 0.082;
    in.task_done = true;
    in.task_job_id = 2U;
    st = ref.evaluate(in);
    REQUIRE(ref.active_deadline_slots() == 0U);
    in.task_done = false;

    // Recover and test > kHardwareDeadlineSlots overflow with distinct job IDs
    in.current_time_s = 0.085;
    in.clear_faults = true;
    REQUIRE(ref.evaluate(in).state == SafetyState::Normal);
    in.clear_faults = false;
    for (std::size_t slot = 0U; slot < SafetySupervisorRef::kHardwareDeadlineSlots; ++slot) {
        in.current_time_s = 0.090 + 0.0001 * static_cast<double>(slot);
        in.task_start = true;
        in.task_done = false;
        in.task_job_id = static_cast<std::uint8_t>(10U + slot);
        REQUIRE(ref.evaluate(in).state == SafetyState::Normal);
    }
    in.current_time_s = 0.091;
    in.task_start = true; // 9th concurrent uncompleted job -> hardware slot overflow miss!
    in.task_job_id = 99U;
    st = ref.evaluate(in);
    REQUIRE(st.state == SafetyState::FailSafe);
    REQUIRE(st.deadline_missed_live);
}

TEST_CASE("SafetySupervisorRef preserves deadline job identity across expiration, late done, OOO, duplicate, unknown ID, and wraparound",
          "[safety_ref][phase11][deadline]") {
    auto make_cfg = []() {
        SafetyConfig cfg;
        cfg.deadline_limit_s = 0.010;
        cfg.watchdog_enabled = false;
        return cfg;
    };

    SECTION("Reproduced late-completion failure: A@0, B@5, exp@11, done(A)@12, clear@13, B exp@16") {
        SafetySupervisorRef ref(make_cfg());
        constexpr std::uint8_t id_a = 1U;
        constexpr std::uint8_t id_b = 2U;

        SafetyInputs in;
        // t = 0 ms: Release Job A -> active slots = 1
        in.current_time_s = 0.000;
        in.task_start = true;
        in.task_done = false;
        in.task_job_id = id_a;
        REQUIRE(ref.evaluate(in).state == SafetyState::Normal);
        REQUIRE(ref.active_deadline_slots() == 1U);

        // t = 5 ms: Release Job B -> active slots = 2
        in.current_time_s = 0.005;
        in.task_start = true;
        in.task_done = false;
        in.task_job_id = id_b;
        REQUIRE(ref.evaluate(in).state == SafetyState::Normal);
        REQUIRE(ref.active_deadline_slots() == 2U);

        // t = 11 ms: Evaluate -> Job A expires (retained!), FAIL_SAFE, active slots = 2
        in.current_time_s = 0.011;
        in.task_start = false;
        in.task_done = false;
        auto st = ref.evaluate(in);
        REQUIRE(st.state == SafetyState::FailSafe);
        REQUIRE(st.deadline_missed_live);
        REQUIRE(ref.active_deadline_slots() == 2U);
        REQUIRE(ref.expired_deadline_slots() == 1U);

        // t = 12 ms: Job A completes late -> retires ONLY A; Job B MUST stay active (slots = 1)!
        in.current_time_s = 0.012;
        in.task_done = true;
        in.task_job_id = id_a;
        st = ref.evaluate(in);
        REQUIRE(st.deadline_missed_live);
        REQUIRE(ref.active_deadline_slots() == 1U);
        REQUIRE(ref.expired_deadline_slots() == 0U);

        // t = 13 ms: Clear latched faults -> returns Normal, Job B remains in slot 1 (age 8 <= 10)
        in.current_time_s = 0.013;
        in.task_done = false;
        in.clear_faults = true;
        st = ref.evaluate(in);
        REQUIRE(st.state == SafetyState::Normal);
        REQUIRE(ref.active_deadline_slots() == 1U);

        // t = 16 ms: Job B (rel=5 ms, age=11 ms > 10 ms) expires cleanly!
        in.current_time_s = 0.016;
        in.clear_faults = false;
        st = ref.evaluate(in);
        REQUIRE(st.state == SafetyState::FailSafe);
        REQUIRE(st.deadline_missed_live);
        REQUIRE((st.latched_faults & FaultFlagBit::kDeadlineMiss) != 0U);
    }

    SECTION("Unique-ID collision policy rejects duplicate active or expired ID reuse without corruption") {
        SafetySupervisorRef ref(make_cfg());
        SafetyInputs in;

        // 1. Collision while active non-expired Job 7 is outstanding
        in.current_time_s = 0.000;
        in.task_start = true;
        in.task_job_id = 7U;
        REQUIRE(ref.evaluate(in).state == SafetyState::Normal);
        REQUIRE(ref.active_deadline_slots() == 1U);

        in.current_time_s = 0.002;
        in.task_start = true;
        in.task_job_id = 7U; // Collides with active Job 7
        auto st = ref.evaluate(in);
        REQUIRE(st.state == SafetyState::FailSafe);
        REQUIRE(st.deadline_missed_live);
        REQUIRE(ref.id_collision_count() == 1U);
        REQUIRE(ref.active_deadline_slots() == 1U); // Duplicate NOT pushed!

        in.current_time_s = 0.003;
        in.task_start = false;
        in.task_done = true;
        in.task_job_id = 7U;
        (void)ref.evaluate(in);
        REQUIRE(ref.active_deadline_slots() == 0U);

        in.current_time_s = 0.004;
        in.task_done = false;
        in.clear_faults = true;
        REQUIRE(ref.evaluate(in).state == SafetyState::Normal);
        in.clear_faults = false;

        // 2. Identifier reuse while EXPIRED Job 7 remains outstanding
        in.current_time_s = 0.010;
        in.task_start = true;
        in.task_job_id = 7U;
        REQUIRE(ref.evaluate(in).state == SafetyState::Normal);

        in.current_time_s = 0.021; // Job 7 expires at 21ms (> 10ms)
        in.task_start = false;
        st = ref.evaluate(in);
        REQUIRE(st.state == SafetyState::FailSafe);
        REQUIRE(ref.active_deadline_slots() == 1U);
        REQUIRE(ref.expired_deadline_slots() == 1U);

        in.current_time_s = 0.022;
        in.clear_faults = true; // Operator clears latch, but expired Job 7 is STILL open
        REQUIRE(ref.evaluate(in).state == SafetyState::Normal);
        in.clear_faults = false;

        in.current_time_s = 0.023;
        in.task_start = true;
        in.task_job_id = 7U; // Attempt to reuse ID 7 while expired Job 7 is still open -> REJECT!
        st = ref.evaluate(in);
        REQUIRE(st.state == SafetyState::FailSafe);
        REQUIRE(st.deadline_missed_live);
        REQUIRE(ref.id_collision_count() == 2U);
        REQUIRE(ref.active_deadline_slots() == 1U);
        REQUIRE(ref.expired_deadline_slots() == 1U);

        // Late completion of original Job 7 retires it and reveals NO duplicate remained
        in.current_time_s = 0.024;
        in.task_start = false;
        in.task_done = true;
        in.task_job_id = 7U;
        st = ref.evaluate(in);
        REQUIRE(st.deadline_missed_live);
        REQUIRE(ref.active_deadline_slots() == 0U);
        REQUIRE(ref.expired_deadline_slots() == 0U);
    }

    SECTION("Expiration followed by release, simultaneous expirations, and late done after fault clearance") {
        SafetySupervisorRef ref(make_cfg());
        SafetyInputs in;
        // Multiple simultaneous expired jobs A(1) & B(2) released @0ms, C(3) @2ms
        in.current_time_s = 0.000;
        in.task_start = true;
        in.task_job_id = 1U;
        REQUIRE(ref.evaluate(in).state == SafetyState::Normal);
        in.task_job_id = 2U;
        REQUIRE(ref.evaluate(in).state == SafetyState::Normal);
        in.current_time_s = 0.002;
        in.task_job_id = 3U;
        REQUIRE(ref.evaluate(in).state == SafetyState::Normal);
        REQUIRE(ref.active_deadline_slots() == 3U);

        // t = 11 ms: Both A and B expire simultaneously; another job D(4) released @11 ms
        in.current_time_s = 0.011;
        in.task_start = true;
        in.task_job_id = 4U;
        auto st = ref.evaluate(in);
        REQUIRE(st.state == SafetyState::FailSafe);
        REQUIRE(st.deadline_missed_live);
        REQUIRE(ref.active_deadline_slots() == 4U);
        REQUIRE(ref.expired_deadline_slots() == 2U);

        // Clear faults at 11.5ms WHILE A and B remain overdue & incomplete, then late complete A @12ms
        in.current_time_s = 0.0115;
        in.task_start = false;
        in.clear_faults = true;
        st = ref.evaluate(in);
        REQUIRE(st.state == SafetyState::Normal);
        REQUIRE(ref.expired_deadline_slots() == 2U);

        in.current_time_s = 0.012;
        in.clear_faults = false;
        in.task_done = true;
        in.task_job_id = 1U;
        st = ref.evaluate(in);
        REQUIRE(st.state == SafetyState::FailSafe); // Late completion after clearance MUST trigger fault!
        REQUIRE(st.deadline_missed_live);
        REQUIRE(ref.active_deadline_slots() == 3U); // B, C, D still tracked!
    }

    SECTION("Out-of-order, duplicate, unknown ID, exact boundaries, wraparound, and reset") {
        SafetySupervisorRef ref(make_cfg());
        SafetyInputs in;
        // Boundary: 1 tick before (9ms) and exact (10ms) pass; 1 tick after (11ms) misses
        in.current_time_s = 0.000;
        in.task_start = true;
        in.task_job_id = 254U;
        REQUIRE(ref.evaluate(in).state == SafetyState::Normal);

        // Release 255 @ 1ms, wraparound ID 0 @ 2ms
        in.current_time_s = 0.001;
        in.task_job_id = 255U;
        REQUIRE(ref.evaluate(in).state == SafetyState::Normal);
        in.current_time_s = 0.002;
        in.task_job_id = 0U;
        REQUIRE(ref.evaluate(in).state == SafetyState::Normal);

        // Out-of-order completion of 255 at 10ms (age 9ms <= 10ms)
        in.current_time_s = 0.010;
        in.task_start = false;
        in.task_done = true;
        in.task_job_id = 255U;
        auto st = ref.evaluate(in);
        REQUIRE(st.state == SafetyState::Normal);
        REQUIRE(ref.active_deadline_slots() == 2U); // 254 and 0 remain

        // Duplicate completion of 255 + unknown ID 77 leave 254 and 0 intact without false misses
        in.current_time_s = 0.010;
        in.task_job_id = 255U;
        st = ref.evaluate(in);
        REQUIRE(st.state == SafetyState::Normal);
        REQUIRE(ref.active_deadline_slots() == 2U);
        REQUIRE(ref.unmatched_completion_count() == 1U);

        in.task_job_id = 77U;
        st = ref.evaluate(in);
        REQUIRE(st.state == SafetyState::Normal);
        REQUIRE(ref.active_deadline_slots() == 2U);
        REQUIRE(ref.unmatched_completion_count() == 2U);

        // 254 completes AT exact deadline (10.000ms) -> passes; simultaneous start(254) re-arms 254 cleanly
        in.task_start = true;
        in.task_done = true;
        in.task_job_id = 254U;
        st = ref.evaluate(in);
        REQUIRE(st.state == SafetyState::Normal);
        REQUIRE(ref.active_deadline_slots() == 2U); // old 254 retired, new 254 armed alongside 0
        // Retire 0 cleanly on boundary:
        in.task_start = false;
        in.task_done = true;
        in.task_job_id = 0U;
        REQUIRE(ref.evaluate(in).state == SafetyState::Normal);
        REQUIRE(ref.active_deadline_slots() == 1U); // newly armed 254 remains open

        // Reset with outstanding jobs clears everything cleanly
        in.current_time_s = 0.011;
        in.task_done = false;
        in.soft_reset = true;
        st = ref.evaluate(in);
        REQUIRE(st.state == SafetyState::Initialize);
        REQUIRE(ref.active_deadline_slots() == 0U);
        REQUIRE(ref.unmatched_completion_count() == 0U);
    }
}
